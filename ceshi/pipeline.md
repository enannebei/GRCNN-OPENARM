# 离线抓取位姿推理流程文档

## 总体流程

```
彩色图 + 深度图
      ↓
  [模块1] 图像预处理（裁剪、归一化）
      ↓
  [模块2] GR-ConvNet 离线推理
      ↓  输出：质量图、角度图、宽度图（均为图像坐标系，224×224）
  [模块3] 抓取像素坐标 → 相机3D坐标
      ↓  依赖：相机内参、深度图原始值、深度尺度因子
  [模块4] 相机坐标 → 机器人基座坐标（眼在手上）
      ↓  依赖：gHc（固定标定结果）+ bHg（当前末端位姿，实时变化）
  [模块5] 输出最终抓取位姿（x, y, z, angle）
```

---

## 模块1：图像预处理

### 关键参数
- 原始图像尺寸：**1280×720**（海康 EB435i 实际输出）
- 裁剪区域左上角偏移量：`top_left = (248, 528)`
- 裁剪后像素坐标 + top_left = 原始图像中的像素坐标

### 注意
- 深度图送入网络前会被归一化（丢失绝对深度值）
- 模块3需要**原始深度图**（uint16，mm），在预处理前单独保存

---

## 模块2：GR-ConvNet 离线推理

### 输出
`detect_grasps()` 返回最优抓取 `Grasp` 对象：
- `grasp.center`：裁剪图中像素坐标 `(row, col)` = `(v_crop, u_crop)`
- `grasp.angle`：抓取角度（弧度，图像平面内旋转，范围 [-π/2, π/2]）
- `grasp.length`：夹爪开口宽度（像素）

### 预训练模型
`trained-models/jacquard-rgbd-grconvnet3-drop0-ch32/epoch_48_iou_0.93`

---

## 模块3：像素坐标 → 相机3D坐标

### 坐标还原
```
u_orig = u_crop + 528
v_orig = v_crop + 248
```

### 3D点计算
```
Z = depth_raw[v_orig, u_orig] * 0.001   # mm → m
X = (u_orig - cx) * Z / fx
Y = (v_orig - cy) * Z / fy
```

### 相机内参（来自 output.txt）
| 参数 | 值 |
|------|----|
| fx   | 657.15180277 |
| fy   | 656.77001486 |
| cx   | 620.4793333  |
| cy   | 367.05791947 |
| depth_scale | 0.001（mm→m） |

---

## 模块4：相机坐标 → 机器人基座坐标（眼在手上）

### 变换链
```
P_base = bHg × gHc × P_cam
```

### gHc（末端→相机，平移单位mm，代码内自动转m）
```
[[-5.47867133e-02  -8.31994131e-01  -5.52072624e-01   3.40596055e+01]
 [ 9.97954728e-01  -2.73881686e-02  -5.77602703e-02   4.57252503e+00]
 [ 3.29359478e-02  -5.54107981e-01   8.31792985e-01  -7.66015754e+01]
 [ 0.              0.               0.               1.             ]]
```

### bHg（末端当前位姿）
- **每次推理前手动填入 `current_pose.txt`**
- 支持 4×4 矩阵（matrix）或 位置+欧拉角（euler）两种格式
- 平移单位填 mm，代码自动转换为 m

---

## 模块5：输出格式

```
位置 (m) : X=...  Y=...  Z=...
位置 (mm): X=...  Y=...  Z=...
角度 (rad): ...
角度 (deg): ...°
夹爪宽度  : ... mm
```

---

## 确认清单

| 项目 | 状态 |
|------|------|
| 相机内参 fx/fy/cx/cy | ✅ |
| 畸变系数 | ✅ |
| gHc 手眼矩阵 | ✅ |
| depth_scale = 0.001 | ✅ |
| 图像尺寸 1280×720 | ✅ |
| 预训练模型 | ✅ |
| 当前末端位姿 bHg | ❌ 待填入 current_pose.txt |

---

## 运行命令

```bash
cd E:/桌面/robotic-grasping
python ceshi/run_inference.py --rgb color.png --depth depth.tiff
python ceshi/run_inference.py --rgb color.png --depth depth.tiff --save
```

## 文件结构

```
ceshi/
├── pipeline.md          # 本文档
├── config.py            # 所有固定参数
├── coord_transform.py   # 坐标变换核心逻辑
├── run_inference.py     # 主推理脚本
├── current_pose.txt     # 末端位姿填写模板（每次推理前更新）
└── results/             # 保存可视化结果
```
