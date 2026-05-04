# grasp_controller.py 使用说明

## 一、前置条件

- OpenArmX 机器（10.10.93.198）已开机
- 脚本位置：`~/grasp_control/grasp_controller.py`
- 需要 3 个终端窗口（SSH 或本地）

---

## 二、仿真模式

### 启动步骤

**终端 1：启动仿真环境**
```bash
source ~/openarmx_ws/install/setup.bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py
```
等待 RViz 窗口出现，机械臂模型加载完成。

**终端 2：启动 MoveIt Commander**
```bash
source ~/openarmx_ws/install/setup.bash
ros2 launch openarmx_bringup moveit_commander.launch.py
```
等待日志输出 `MoveIt Commander ready`。

**终端 3：运行控制脚本**

```bash
source ~/openarmx_ws/install/setup.bash
cd ~/grasp_control

# 示例：推理模块输出 P_base=[0.25, -0.30, 0.05], 姿态 roll=1.534, pitch=0.0, yaw=0.37
python3 grasp_controller.py --mode sim \
    --x 0.4906 --y -0.3149 --z 0.1321 \
    --roll 1.588743 --pitch 0.01615 --yaw 0.688288 \
    --safe-height 0.05
```

### 仿真验证要点

在 RViz 中观察：
1. 机械臂是否正确移动到拍照位置
2. 预抓取位姿是否在目标点上方
3. 下降轨迹是否为直线
4. 提升轨迹是否为直线
5. 夹爪是否正确开合
6. 整个过程有无碰撞（RViz 会高亮显示碰撞）

---

## 三、实物模式

### 启动步骤

**终端 1：启动真机**
```bash
source ~/openarmx_ws/install/setup.bash
ros2 launch openarmx_bringup openarm.bimanual.launch.py
```
等待所有电机使能完成。

**终端 2：启动 MoveIt Commander**

```bash
source ~/openarmx_ws/install/setup.bash
ros2 launch openarmx_bringup moveit_commander.launch.py
```

**终端 3：运行控制脚本**

```bash
source ~/openarmx_ws/install/setup.bash
cd ~/grasp_control

python3 grasp_controller.py --mode real \
    --x 0.4206 --y -0.6149 --z 0.1021 \
    --roll 1.555743 --pitch 1.9151 --yaw 0.118288 \
    --safe-height 0.05
    
python3 grasp_controller.py --mode real \
    --x 0.5515 --y -0.4828 --z 0.1446 \
    --roll 1.555743 --pitch 2.2078 --yaw 0.118288 \
    --safe-height 0.05
```

实物模式会提示 `确认机械臂周围安全后按 Enter 继续...`，确认安全后按 Enter。

### 实物安全注意

- 速度已限制为 10%（VELOCITY_SCALING = 0.1）
- 随时可 Ctrl+C 中断脚本，机械臂会停在当前位置
- 首次测试建议先用较大的 safe-height（如 0.10）
- 人员远离机械臂工作范围

---

## 四、命令行参数说明

| 参数 | 必填 | 默认值 | 说明 |
|------|------|--------|------|
| `--mode` | 否 | `sim` | 运行模式：`sim` 仿真 / `real` 实物 |
| `--x` | 是 | - | 抓取位置 X (m) |
| `--y` | 是 | - | 抓取位置 Y (m) |
| `--z` | 是 | - | 抓取位置 Z (m) |
| `--roll` | 是 | - | 抓取姿态 Roll (rad) |
| `--pitch` | 是 | - | 抓取姿态 Pitch (rad) |
| `--yaw` | 是 | - | 抓取姿态 Yaw (rad) |
| `--safe-height` | 否 | `0.05` | 预抓取安全高度 (m) |
| `--skip-photo-pose` | 否 | `False` | 跳过移动到拍照位置 |
| `--skip-place` | 否 | `False` | 跳过放置动作 |

### 使用示例

```bash
# 完整流程（拍照位置 → 抓取 → 放置 → 回拍照位置）
python3 grasp_controller.py --mode sim \
    --x 0.25 --y -0.30 --z 0.05 \
    --roll 1.534 --pitch 0.0 --yaw 0.37

# 只测试抓取，跳过放置
python3 grasp_controller.py --mode sim \
    --x 0.25 --y -0.30 --z 0.05 \
    --roll 1.534 --pitch 0.0 --yaw 0.37 \
    --skip-place

# 跳过拍照位置，直接抓取
python3 grasp_controller.py --mode sim \
    --x 0.25 --y -0.30 --z 0.05 \
    --roll 1.534 --pitch 0.0 --yaw 0.37 \
    --skip-photo-pose --skip-place

# 调大安全高度（首次实物测试）
python3 grasp_controller.py --mode real \
    --x 0.25 --y -0.30 --z 0.05 \
    --roll 1.534 --pitch 0.0 --yaw 0.37 \
    --safe-height 0.10
```

---

## 五、代码工作流程

```
main()
 │
 ├─ 解析命令行参数（--mode, --x, --y, --z, --roll, --pitch, --yaw, --safe-height）
 │
 ├─ rclpy.init() → 初始化 ROS2
 │
 ├─ GraspController() → 创建 ROS2 节点
 │   ├─ 创建发布者：
 │   │   ├─ right_arm_pose_target    (PoseCommand)   → 位姿控制
 │   │   ├─ right_arm_joint_target   (JointCommand)  → 关节控制
 │   │   ├─ right_arm_named_target   (String)        → 预设位姿
 │   │   └─ right_gripper_named_target (String)      → 夹爪控制
 │   └─ 创建订阅者：
 │       └─ moveit_execution_done    (String)        → 执行完成反馈
 │
 ├─ [实物模式] input('确认安全后按 Enter...')
 │
 ├─ Step 1: go_to_photo_pose()
 │   └─ move_to_joints(PHOTO_JOINTS)
 │       └─ 发布 JointCommand → MoveIt Commander → MoveIt2 规划 → 电机执行
 │       └─ wait_for_done('right_arm_joint') ← 等待 moveit_execution_done 反馈
 │
 ├─ Step 2: execute_grasp(x, y, z, roll, pitch, yaw, safe_height)
 │   │
 │   ├─ 2.1 gripper_open()
 │   │   └─ 发布 String("open") → right_gripper_named_target
 │   │   └─ time.sleep(1.5s)
 │   │
 │   ├─ 2.2 move_to_pose(x, y, z+safe_height, ..., cartesian=False)
 │   │   └─ 发布 PoseCommand(cartesian_path=false) → MoveIt 自由规划到预抓取点
 │   │   └─ wait_for_done()
 │   │
 │   ├─ 2.3 move_to_pose(x, y, z, ..., cartesian=True)
 │   │   └─ 发布 PoseCommand(cartesian_path=true) → 笛卡尔直线下降到抓取点
 │   │   └─ wait_for_done()
 │   │
 │   ├─ 2.4 gripper_close()
 │   │   └─ 发布 String("closed") → 夹爪闭合
 │   │   └─ time.sleep(1.5s)
 │   │
 │   └─ 2.5 move_to_pose(x, y, z+safe_height, ..., cartesian=True)
 │       └─ 笛卡尔直线提升
 │       └─ wait_for_done()
 │
 ├─ Step 3: execute_place(place_x, place_y, place_z, ...)  [可跳过]
 │   ├─ move_to_pose(..., cartesian=False) → 自由规划到放置位置
 │   └─ gripper_open() → 释放物体
 │
 ├─ Step 4: go_to_photo_pose() → 回到拍照位置
 │
 └─ rclpy.shutdown()
```

---

## 六、消息流向

```
grasp_controller.py                MoveIt Commander (C++)              MoveIt2
      │                                    │                              │
      │── PoseCommand ──────────────────→ │                              │
      │   (right_arm_pose_target)          │── plan + execute ─────────→ │
      │                                    │                              │── IK 求解
      │                                    │                              │── 碰撞检测
      │                                    │                              │── 轨迹规划
      │                                    │                              │
      │                                    │ ←── JointTrajectory ────── │
      │                                    │                              │
      │                                    │── 发送到 ros2_control ──→ 电机执行
      │                                    │                              │
      │ ←── String("right_arm_pose") ──── │                              │
      │   (moveit_execution_done)          │                              │
```

---

## 七、修改可配置参数

如需修改默认参数（拍照位置、放置位置、速度等），编辑脚本顶部常量：

```bash
# 本地编辑后重新传输
scp ceshi/grasp_controller.py openarmx@10.10.93.198:~/grasp_control/

# 或直接在远端编辑
ssh openarmx@10.10.93.198
nano ~/grasp_control/grasp_controller.py
```

| 参数 | 位置 | 说明 |
|------|------|------|
| `PHOTO_JOINTS` | 第 27 行 | 拍照位置关节角度 |
| `SAFE_HEIGHT` | 第 30 行 | 预抓取安全高度 |
| `VELOCITY_SCALING` | 第 33 行 | 速度缩放（0~1） |
| `PLACE_POSE` | 第 37 行 | 放置位置 |
| `EXECUTION_TIMEOUT` | 第 47 行 | 执行超时时间 |
| `GRIPPER_WAIT` | 第 48 行 | 夹爪等待时间 |

---

## 八、故障排查

| 问题 | 原因 | 解决 |
|------|------|------|
| `ModuleNotFoundError: openarmx_interfaces` | 未 source 工作空间 | `source ~/openarmx_ws/install/setup.bash` |
| 等待超时 | MoveIt Commander 未启动 | 检查终端 2 是否正常运行 |
| 规划失败 | 目标位姿不可达或有碰撞 | 调整抓取位姿或安全高度 |
| 笛卡尔路径失败 | 直线路径上有碰撞或奇异点 | 增大 safe_height 或改用自由规划 |
| 夹爪不动 | 控制器未加载 | `ros2 control list_controllers` 检查 |
| Ctrl+C 后机械臂不停 | 正在执行轨迹 | 等待当前轨迹段完成后停止 |
