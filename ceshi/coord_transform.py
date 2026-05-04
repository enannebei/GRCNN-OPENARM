"""
坐标变换模块（模块3 + 模块4）

模块3：图像像素坐标 + 深度值 → 相机坐标系 3D 点
模块4：相机坐标系 → 机器人基座坐标系（眼在手上）

变换链：P_base = bHg @ gHc @ P_cam
  gHc：末端→相机（固定标定值，来自 config.py）
  bHg：基座→末端（拍照时末端实时位姿，来自 current_pose.txt）
"""

import re
import numpy as np


# ------------------------------------------------------------
# 解析 current_pose.txt，返回 bHg（4×4，平移单位 m）
# ------------------------------------------------------------

def load_bHg(filepath):
    """
    从 current_pose.txt 读取末端当前位姿 bHg。
    支持 input_mode: matrix 和 input_mode: euler 两种格式。
    平移输入单位为 mm，内部自动转换为 m 后返回。

    Returns
    -------
    bHg : np.ndarray, shape (4, 4), dtype float64，平移单位 m
    """
    with open(filepath, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    # 去掉注释行（# 开头）和空行，保留有效行
    data_lines = [l.rstrip() for l in lines if l.strip() and not l.strip().startswith('#')]

    # 提取 input_mode
    mode = None
    for l in data_lines:
        m = re.match(r'input_mode\s*:\s*(\w+)', l)
        if m:
            mode = m.group(1).strip().lower()
            break
    if mode is None:
        raise ValueError("current_pose.txt 中未找到 input_mode 字段，请确认文件格式。")

    if mode == 'matrix':
        return _parse_matrix_mode(data_lines)
    elif mode == 'euler':
        return _parse_euler_mode(data_lines)
    else:
        raise ValueError(f"不支持的 input_mode='{mode}'，请填写 matrix 或 euler。")


def _parse_matrix_mode(data_lines):
    """解析 bHg_matrix: 后面的 4×4 矩阵（平移单位 mm → m）"""
    start_idx = None
    for i, l in enumerate(data_lines):
        if re.match(r'bHg_matrix\s*:', l):
            start_idx = i + 1
            break
    if start_idx is None:
        raise ValueError("current_pose.txt matrix 模式下未找到 bHg_matrix: 标记。")

    rows = []
    for l in data_lines[start_idx:]:
        if re.match(r'\w[\w_]*\s*:', l):
            break
        nums = l.split()
        if len(nums) == 4:
            try:
                rows.append([float(x) for x in nums])
            except ValueError:
                continue
        if len(rows) == 4:
            break

    if len(rows) != 4:
        raise ValueError(
            f"bHg_matrix 解析到 {len(rows)} 行，需要4行。\n"
            "请检查 current_pose.txt 中矩阵格式（每行4个数字，空格分隔）。"
        )

    bHg = np.array(rows, dtype=np.float64)

    if not np.allclose(bHg[3], [0, 0, 0, 1], atol=1e-3):
        raise ValueError(f"bHg 第4行应为 [0,0,0,1]，实际为 {bHg[3]}，请检查填写是否正确。")

    # 平移 mm → m
    bHg[0:3, 3] /= 1000.0
    return bHg


def _parse_euler_mode(data_lines):
    """
    解析 position_mm 和 euler_deg，构造 bHg。
    旋转顺序：RPY（roll-pitch-yaw），对应 Rz(yaw) @ Ry(pitch) @ Rx(roll)。
    支持 rx/ry/rz 任意顺序填写。
    """
    pos_line   = None
    euler_line = None
    for l in data_lines:
        if re.match(r'position_mm\s*:', l):
            pos_line = l
        if re.match(r'euler_deg\s*:', l):
            euler_line = l

    if pos_line is None or euler_line is None:
        raise ValueError(
            "current_pose.txt euler 模式下未找到 position_mm 或 euler_deg 行。"
        )

    pm = re.search(r'x\s*=\s*([-\d.eE+]+).*?y\s*=\s*([-\d.eE+]+).*?z\s*=\s*([-\d.eE+]+)', pos_line)
    if not pm:
        raise ValueError(f"position_mm 格式错误，无法解析：{pos_line}")
    tx_mm, ty_mm, tz_mm = float(pm.group(1)), float(pm.group(2)), float(pm.group(3))

    # 分别匹配 rx, ry, rz（支持任意顺序）
    rx_match = re.search(r'rx\s*=\s*([-\d.eE+]+)', euler_line)
    ry_match = re.search(r'ry\s*=\s*([-\d.eE+]+)', euler_line)
    rz_match = re.search(r'rz\s*=\s*([-\d.eE+]+)', euler_line)

    if not (rx_match and ry_match and rz_match):
        raise ValueError(f"euler_deg 格式错误，需包含 rx/ry/rz 三个值：{euler_line}")

    roll_deg  = float(rx_match.group(1))
    pitch_deg = float(ry_match.group(1))
    yaw_deg   = float(rz_match.group(1))

    roll  = np.radians(roll_deg)
    pitch = np.radians(pitch_deg)
    yaw   = np.radians(yaw_deg)

    Rx = np.array([[1.0, 0.0,            0.0           ],
                   [0.0, np.cos(roll), -np.sin(roll)],
                   [0.0, np.sin(roll),  np.cos(roll)]])
    Ry = np.array([[ np.cos(pitch), 0.0, np.sin(pitch)],
                   [0.0,            1.0, 0.0           ],
                   [-np.sin(pitch), 0.0, np.cos(pitch)]])
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0.0],
                   [np.sin(yaw),  np.cos(yaw), 0.0],
                   [0.0,          0.0,          1.0]])

    R = Rz @ Ry @ Rx  # RPY = Rz(yaw) @ Ry(pitch) @ Rx(roll)

    bHg = np.eye(4, dtype=np.float64)
    bHg[0:3, 0:3] = R
    bHg[0:3, 3]   = [tx_mm / 1000.0, ty_mm / 1000.0, tz_mm / 1000.0]
    return bHg


# ------------------------------------------------------------
# 模块3：像素坐标 + 深度 → 相机坐标系 3D 点
# ------------------------------------------------------------

def pixel_to_camera(u, v, depth_raw_mm, fx, fy, cx, cy, depth_scale=0.001):
    """
    Parameters
    ----------
    u : int，列索引（水平方向）
    v : int，行索引（垂直方向）
    depth_raw_mm : int/float，深度图原始值（mm）
    fx, fy, cx, cy : 相机内参
    depth_scale : mm → m 系数，默认 0.001

    Returns
    -------
    P_cam : np.ndarray [X, Y, Z]，单位 m；若深度无效返回 None
    """
    Z = depth_raw_mm * depth_scale
    if Z <= 0.0:
        return None
    X = (u - cx) * Z / fx
    Y = (v - cy) * Z / fy
    return np.array([X, Y, Z], dtype=np.float64)


# ------------------------------------------------------------
# 模块4：相机坐标系 → 机器人基座坐标系（眼在手上）
# ------------------------------------------------------------

def camera_to_base(P_cam, bHg, gHc):
    """
    变换链：P_base = bHg @ gHc @ P_cam

    Parameters
    ----------
    P_cam : np.ndarray [X, Y, Z]，单位 m
    bHg   : 4×4，基座→末端变换，平移单位 m
    gHc   : 4×4，末端→相机变换，平移单位 m

    Returns
    -------
    P_base : np.ndarray [X, Y, Z]，单位 m
    """
    P_h      = np.append(P_cam, 1.0)
    T        = bHg @ gHc
    P_base_h = T @ P_h
    return P_base_h[:3]


def transform_angle(angle_cam_rad, bHg, gHc):
    """
    将相机坐标系中的抓取角转换到机器人基座坐标系。

    原理：
      抓取角 θ 在相机 XY 平面内定义了夹爪长轴方向向量 [cos θ, sin θ, 0]。
      将该向量旋转到基座坐标系后，用 atan2 重新求角度。
      此方法对任意相机安装姿态均成立，不依赖相机 Z 轴与机器人 Z 轴对齐的假设。

    Note：
      原项目 grasp_generator.py 用 [0,0,θ]→R→取Z 的简化写法，
      等价于 R[2,2]*θ，仅在相机朝正下方（Z 轴对齐）时近似成立。
      本项目 gHc 旋转矩阵 R[2,2]=0.832，Z 轴倾斜明显，故采用方向向量法。

    Parameters
    ----------
    angle_cam_rad : float，相机坐标系抓取角（弧度），范围 [-π/2, π/2]
    bHg, gHc      : 同 camera_to_base

    Returns
    -------
    angle_base_rad : float，基座坐标系 XY 平面内抓取角（弧度）
    """
    R      = (bHg @ gHc)[:3, :3]
    d_cam  = np.array([np.cos(angle_cam_rad), np.sin(angle_cam_rad), 0.0])
    d_base = R @ d_cam
    return float(np.arctan2(d_base[1], d_base[0]))


# ------------------------------------------------------------
# 工具：像素宽度 → 实际物理宽度（mm）
# ------------------------------------------------------------

def pixel_width_to_mm(width_px, Z_m, fx):
    """
    利用针孔相机模型将像素宽度转换为实际物理宽度。

    Parameters
    ----------
    width_px : float，夹爪开口宽度（像素）
    Z_m      : float，目标点深度（m）
    fx       : float，相机水平焦距

    Returns
    -------
    width_mm : float，实际宽度（mm）
    """
    return width_px * Z_m / fx * 1000.0
