"""
离线抓取位姿推理主脚本

流程：
  1. 读取彩色图 + 深度图
  2. GR-ConvNet 推理，得到质量图 / 角度图 / 宽度图
  3. 提取最优抓取像素坐标（裁剪图 → 原始图）
  4. 像素 + 深度 → 相机坐标系 3D 点
  5. 读取末端当前位姿 bHg（current_pose.txt）
  6. 相机坐标 → 机器人基座坐标
  7. 打印 / 保存结果

用法示例：
  cd E:/桌面/robotic-grasping
  python ceshi/run_inference.py --rgb color.png --depth depth.tiff
  python ceshi/run_inference.py --rgb color.png --depth depth.tiff --save
"""

import argparse
import logging
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import cv2
import torch
from PIL import Image

# 将项目根目录加入 Python 路径
_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, _ROOT)

from hardware.device import get_device
from inference.post_process import post_process_output
from utils.data.camera_data import CameraData
from utils.dataset_processing.grasp import detect_grasps, Grasp

import config
from coord_transform import (
    load_bHg,
    pixel_to_camera,
    camera_to_base,
    transform_angle,
    pixel_width_to_mm,
)

logging.basicConfig(level=logging.INFO, format='%(levelname)s: %(message)s')


# ============================================================
# 参数解析
# ============================================================

def parse_args():
    parser = argparse.ArgumentParser(
        description='离线抓取位姿推理（GR-ConvNet + 坐标变换）'
    )
    parser.add_argument('--rgb',   type=str, default="rgb.png",
                        help='彩色图路径（PNG/JPG）')
    parser.add_argument('--depth', type=str, default="depth.png",
                        help='深度图路径（TIFF，uint16，单位 mm）')
    parser.add_argument('--pose',  type=str,
                        default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                             'current_pose.txt'),
                        help='末端当前位姿文件（默认 ceshi/current_pose.txt）')
    parser.add_argument('--model', type=str, default=config.MODEL_PATH,
                        help='预训练模型路径')
    parser.add_argument('--n-grasps', type=int, default=5,
                        help='最多输出几个抓取候选（默认1）')
    parser.add_argument('--cpu',  action='store_true', default=False,
                        help='强制使用 CPU 推理')
    parser.add_argument('--save', action='store_true', default=False,
                        help='保存可视化结果图至 ceshi/results/')
    return parser.parse_args()


# ============================================================
# 主流程
# ============================================================

def main():
    args = parse_args()

    results_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
    if args.save:
        os.makedirs(results_dir, exist_ok=True)

    # ----------------------------------------------------------------
    # 1. 读取图像（原始分辨率，用于深度查询）
    # ----------------------------------------------------------------
    logging.info(f'读取彩色图: {args.rgb}')
    rgb_orig = np.array(Image.open(args.rgb).convert('RGB'))          # 1280×720

    logging.info(f'读取深度图: {args.depth}')
    depth_raw = np.array(Image.open(args.depth), dtype=np.uint16)     # 1280×720，mm

    logging.info(f'  原始 RGB: {rgb_orig.shape}  Depth: {depth_raw.shape}')

    # ----------------------------------------------------------------
    # 1b. 缩小至 640×360 后送入网络
    #     目的：使 224 中心裁剪覆盖比例与训练数据（Cornell 640×480）一致
    #     Cornell: 224/640≈35%；直接用1280: 224/1280≈17.5%（太窄）
    # ----------------------------------------------------------------
    rgb_net   = cv2.resize(rgb_orig, (config.NET_WIDTH, config.NET_HEIGHT),
                           interpolation=cv2.INTER_LINEAR)             # 640×360
    depth_net = cv2.resize(depth_raw, (config.NET_WIDTH, config.NET_HEIGHT),
                           interpolation=cv2.INTER_NEAREST)            # 最近邻，保持深度值整数
    depth_for_net = np.expand_dims(depth_net, axis=2).astype(np.float32)

    logging.info(f'  缩放后送入网络: {rgb_net.shape}')

    # ----------------------------------------------------------------
    # 2. 网络推理
    # ----------------------------------------------------------------
    logging.info(f'加载模型: {args.model}')
    net = torch.load(args.model, weights_only=False)
    net.eval()
    device = get_device(args.cpu)
    net.to(device)

    cam_data = CameraData(
        width=config.NET_WIDTH,    # 640
        height=config.NET_HEIGHT,  # 360
        output_size=config.CROP_SIZE,
        include_depth=True,
        include_rgb=True,
    )
    x, _, _ = cam_data.get_data(rgb=rgb_net, depth=depth_for_net)

    logging.info('推理中...')
    with torch.no_grad():
        pred = net.predict(x.to(device))

    q_img, ang_img, width_img = post_process_output(
        pred['pos'], pred['cos'], pred['sin'], pred['width']
    )

    # ----------------------------------------------------------------
    # 3. 检测最优抓取（裁剪图坐标系）
    # ----------------------------------------------------------------
    grasps = detect_grasps(q_img, ang_img, width_img, no_grasps=args.n_grasps)

    if not grasps:
        logging.error('未检测到有效抓取！q_img 峰值过低，请检查图像质量或更换场景。')
        return

    valid_results = []

    for idx, grasp in enumerate(grasps):
        v_crop = int(grasp.center[0])
        u_crop = int(grasp.center[1])

        # ----------------------------------------------------------------
        # 4. 还原到原始图像坐标（1280×720）
        #    裁剪图(224) → 640×360 图 → 原始 1280×720 图
        #    每步乘以缩放系数倒数（×2）
        # ----------------------------------------------------------------
        scale_inv = int(round(1.0 / config.RESIZE_SCALE))   # = 2
        u_orig = (u_crop + config.CROP_LEFT) * scale_inv
        v_orig = (v_crop + config.CROP_TOP)  * scale_inv

        # 边界保护
        u_orig = min(u_orig, config.ORIG_WIDTH  - 1)
        v_orig = min(v_orig, config.ORIG_HEIGHT - 1)

        # ----------------------------------------------------------------
        # 5. 像素 + 深度 → 相机 3D 坐标
        #    使用原始 1280×720 深度图查值，配合原始内参（已为 1280×720 标定）
        # ----------------------------------------------------------------
        depth_val = int(depth_raw[v_orig, u_orig])

        if depth_val == 0:
            logging.warning(f'抓取 #{idx+1}: 像素 (u={u_orig}, v={v_orig}) 深度为 0，跳过。')
            continue

        P_cam = pixel_to_camera(
            u_orig, v_orig, depth_val,
            config.FX, config.FY, config.CX, config.CY,
            config.DEPTH_SCALE,
        )

        # ----------------------------------------------------------------
        # 6. 读取末端位姿 bHg，坐标变换
        # ----------------------------------------------------------------
        logging.info(f'读取末端位姿: {args.pose}')
        try:
            bHg = load_bHg(args.pose)
        except Exception as e:
            logging.error(f'读取 current_pose.txt 失败：{e}')
            logging.error('请先在 current_pose.txt 中填写机械臂末端当前位姿后再运行。')
            return

        P_base     = camera_to_base(P_cam, bHg, config.G_H_C)
        angle_base = transform_angle(grasp.angle, bHg, config.G_H_C)
        # grasp.length 是 224×224 裁剪图像素值，对应有效焦距为 FX * RESIZE_SCALE（非原图 FX）
        # abs()：网络宽度输出无激活函数限制，背景区域可能输出负值，取绝对值保证物理意义
        width_mm   = pixel_width_to_mm(abs(grasp.length), P_cam[2], config.FX * config.RESIZE_SCALE)

        valid_results.append({
            'idx':        idx + 1,
            'quality':    float(q_img[v_crop, u_crop]),
            'u_orig':     u_orig,
            'v_orig':     v_orig,
            'depth_mm':   depth_val,
            'P_cam':      P_cam,
            'P_base':     P_base,
            'angle_cam':  grasp.angle,
            'angle_base': angle_base,
            'width_mm':   width_mm,
            'grasp_obj':  grasp,
        })

    if not valid_results:
        logging.error('所有检测到的抓取点深度均为 0，无法完成坐标变换。')
        return

    # ----------------------------------------------------------------
    # 7. 打印结果
    # ----------------------------------------------------------------
    print('\n' + '=' * 60)
    print(f'  共检测到 {len(valid_results)} 个有效抓取')
    print('=' * 60)

    for r in valid_results:
        print(f'\n【抓取 #{r["idx"]}】  质量分数: {r["quality"]:.3f}')
        print(f'  图像像素  : u={r["u_orig"]}, v={r["v_orig"]}')
        print(f'  深度原始值: {r["depth_mm"]} mm')
        print(f'  --- 相机坐标系 ---')
        print(f'  位置 (m) : X={r["P_cam"][0]:.4f}  Y={r["P_cam"][1]:.4f}  Z={r["P_cam"][2]:.4f}')
        print(f'  角度     : {np.degrees(r["angle_cam"]):.2f}°  ({r["angle_cam"]:.4f} rad)')
        print(f'  --- 机器人基座坐标系 ---')
        print(f'  位置 (m) : X={r["P_base"][0]:.4f}  Y={r["P_base"][1]:.4f}  Z={r["P_base"][2]:.4f}')
        print(f'  位置 (mm): X={r["P_base"][0]*1000:.2f}  Y={r["P_base"][1]*1000:.2f}  Z={r["P_base"][2]*1000:.2f}')
        print(f'  角度     : {np.degrees(r["angle_base"]):.2f}°  ({r["angle_base"]:.4f} rad)')
        print(f'  夹爪宽度 : {r["width_mm"]:.1f} mm')

    print('\n' + '=' * 60 + '\n')

    # ----------------------------------------------------------------
    # 8. 可视化
    # ----------------------------------------------------------------
    _visualize(rgb_orig, valid_results, q_img, ang_img, width_img,
               save=args.save, save_dir=results_dir)


# ============================================================
# 可视化
# ============================================================

def _visualize(rgb, results, q_img, ang_img, width_img, save=False, save_dir='.'):
    fig, axes = plt.subplots(2, 2, figsize=(12, 9))
    fig.suptitle('GR-ConvNet Grasp Detection', fontsize=14)

    colors = ['lime', 'cyan', 'yellow', 'magenta']

    # 左上：RGB + 抓取框（原始图坐标）
    ax = axes[0, 0]
    ax.imshow(rgb)
    for r in results:
        grasp_full = Grasp(
            center=(r['v_orig'], r['u_orig']),
            angle=r['grasp_obj'].angle,
            length=r['grasp_obj'].length,
            width=r['grasp_obj'].width,
        )
        color = colors[(r['idx'] - 1) % len(colors)]
        grasp_full.plot(ax, color=color)
        ax.plot(r['u_orig'], r['v_orig'], '+', color=color, markersize=10, markeredgewidth=2)
    ax.set_title('RGB + Grasp')
    ax.axis('off')

    # 右上：质量图
    ax = axes[0, 1]
    im = ax.imshow(q_img, cmap='jet', vmin=0, vmax=1)
    for r in results:
        ax.plot(r['grasp_obj'].center[1], r['grasp_obj'].center[0],
                '+', color='white', markersize=10, markeredgewidth=2)
    ax.set_title('Quality Map (224×224 crop)')
    ax.axis('off')
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    # 左下：角度图
    ax = axes[1, 0]
    im = ax.imshow(ang_img, cmap='hsv', vmin=-np.pi / 2, vmax=np.pi / 2)
    ax.set_title('Angle Map')
    ax.axis('off')
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    # 右下：宽度图
    ax = axes[1, 1]
    im = ax.imshow(width_img, cmap='jet', vmin=0, vmax=100)
    ax.set_title('Width Map')
    ax.axis('off')
    plt.colorbar(im, ax=ax, fraction=0.046, pad=0.04)

    plt.tight_layout()

    save_path = os.path.join(save_dir, 'grasp_result.png')
    plt.savefig(save_path, dpi=150, bbox_inches='tight')
    logging.info(f'可视化结果已保存至: {save_path}')
    plt.close(fig)


# ============================================================
# 入口
# ============================================================

if __name__ == '__main__':
    main()
