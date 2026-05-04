#!/usr/bin/env python3
"""
OpenArmX 抓取控制模块
功能：接收推理模块输出的抓取位姿，控制右臂执行抓取动作
依赖：ROS2 + MoveIt Commander 节点已启动
"""

import argparse
import time
import rclpy
from rclpy.node import Node
from example_interfaces.msg import String
from openarmx_interfaces.msg import PoseCommand, JointCommand


# ============ 可配置参数 ============

# --- 拍照位姿（右臂基座坐标系，单位 m / rad）---
PHOTO_POSE = {
    'x': 0.387598,
    'y': -0.263497,
    'z': 0.136025,
    'roll': 1.555743,
    'pitch': 0.027774,
    'yaw': 0.118288,
}
PHOTO_JOINTS = [1.299869, 0.727136, -1.504334, 1.430297, 1.476714, -0.678801, -1.286059]

# --- 安全策略 ---
SAFE_HEIGHT = 0.05              # 预抓取安全高度 (m)

# --- 速度 ---
VELOCITY_SCALING = 0.1
ACCELERATION_SCALING = 0.1

# --- 放置位置 ---
PLACE_POSE = {
    'x': 0.387598,
    'y': -0.263497,
    'z': 0.136025,
    'roll': 1.555743,
    'pitch': 0.027774,
    'yaw': 0.118288,
}

# --- 超时 ---
EXECUTION_TIMEOUT = 30.0        # 等待执行完成超时 (s)
GRIPPER_WAIT = 1.5              # 夹爪动作等待时间 (s)


class GraspController(Node):
    """抓取控制器 ROS2 节点"""

    def __init__(self):
        super().__init__('grasp_controller')

        # --- 发布者 ---
        self.pose_pub = self.create_publisher(
            PoseCommand, 'right_arm_pose_target', 10)
        self.joint_pub = self.create_publisher(
            JointCommand, 'right_arm_joint_target', 10)
        self.arm_named_pub = self.create_publisher(
            String, 'right_arm_named_target', 10)
        self.gripper_pub = self.create_publisher(
            String, 'right_gripper_named_target', 10)

        # --- 订阅执行完成反馈 ---
        self.done_event = None
        self.done_sub = self.create_subscription(
            String, 'moveit_execution_done',
            self._done_callback, 10)

        # 等待 MoveIt Commander 就绪
        time.sleep(1.0)
        self.get_logger().info('GraspController 已启动')

    def _done_callback(self, msg):
        """执行完成回调"""
        self.get_logger().info(f'执行完成: {msg.data}')
        self.done_event = msg.data

    def wait_for_done(self, expected, timeout=EXECUTION_TIMEOUT):
        """等待指定动作执行完成"""
        self.done_event = None
        start = time.time()
        while time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.done_event and expected in self.done_event:
                return True
        self.get_logger().warn(f'等待 {expected} 超时 ({timeout}s)')
        return False

    # ========== 运动控制 ==========

    def move_to_pose(self, x, y, z, roll, pitch, yaw, cartesian=False):
        """发送位姿命令并等待完成"""
        msg = PoseCommand()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        msg.roll = float(roll)
        msg.pitch = float(pitch)
        msg.yaw = float(yaw)
        msg.cartesian_path = cartesian

        motion_type = "笛卡尔直线" if cartesian else "自由规划"
        self.get_logger().info(
            f'移动到 ({x:.4f}, {y:.4f}, {z:.4f}) [{motion_type}]')
        self.pose_pub.publish(msg)
        return self.wait_for_done('right_arm_pose')

    def move_to_joints(self, joint_positions):
        """发送关节角度命令并等待完成"""
        msg = JointCommand()
        msg.joint_positions = [float(j) for j in joint_positions]

        self.get_logger().info(f'移动到关节位置: {joint_positions}')
        self.joint_pub.publish(msg)
        return self.wait_for_done('right_arm_joint')

    def move_to_named(self, name):
        """移动到预设位姿"""
        msg = String()
        msg.data = name
        self.get_logger().info(f'移动到预设位姿: {name}')
        self.arm_named_pub.publish(msg)
        return self.wait_for_done('right_arm_named')

    # ========== 夹爪控制 ==========

    def gripper_open(self):
        """打开夹爪"""
        msg = String()
        msg.data = 'open'
        self.get_logger().info('打开夹爪')
        self.gripper_pub.publish(msg)
        time.sleep(GRIPPER_WAIT)

    def gripper_close(self):
        """闭合夹爪"""
        msg = String()
        msg.data = 'closed'
        self.get_logger().info('闭合夹爪')
        self.gripper_pub.publish(msg)
        time.sleep(GRIPPER_WAIT)

    # ========== 抓取流程 ==========

    def confirm(self, prompt):
        """打印提示并等待用户按 Enter 确认"""
        input(f'\n[确认] {prompt} — 按 Enter 继续，Ctrl+C 中止...')

    def go_to_photo_pose(self):
        """移动到拍照位置（使用关节角度，更精确）"""
        self.confirm('即将打开夹爪')
        self.gripper_open()
        self.confirm('即将移动到拍照位置')
        self.get_logger().info('>>> 移动到拍照位置')
        return self.move_to_joints(PHOTO_JOINTS)

    def execute_grasp(self, x, y, z, roll, pitch, yaw, safe_height=SAFE_HEIGHT):
        """
        执行完整抓取序列

        参数（右臂基座坐标系 openarmx_right_link0）：
            x, y, z:          抓取位置 (m)
            roll, pitch, yaw:  抓取姿态 (rad)
            safe_height:       预抓取安全高度 (m)
        """
        self.get_logger().info('========== 开始抓取 ==========')
        self.get_logger().info(
            f'目标: ({x:.4f}, {y:.4f}, {z:.4f}), '
            f'姿态: ({roll:.4f}, {pitch:.4f}, {yaw:.4f}), '
            f'安全高度: {safe_height}m')

        # Step 1: 打开夹爪
        # self.confirm('Step 1: 即将打开夹爪')
        # self.gripper_open()

        # Step 2: 自由规划到预抓取位姿（抓取点上方）
        self.confirm(f'Step 2: 即将自由规划到预抓取位姿 ({x:.4f}, {y + safe_height:.4f}, {z:.4f})')
        self.get_logger().info('>>> Step 2: 移动到预抓取位姿')
        if not self.move_to_pose(x, y + safe_height, z, roll, pitch, yaw, cartesian=False):
            self.get_logger().error('移动到预抓取位姿失败，中止')
            return False

        # Step 3: 笛卡尔直线下降到抓取点
        self.confirm(f'Step 3: 即将直线下降到抓取点 ({x:.4f}, {y:.4f}, {z:.4f})')
        self.get_logger().info('>>> Step 3: 直线下降到抓取点')
        if not self.move_to_pose(x, y, z, roll, pitch, yaw, cartesian=True):
            self.get_logger().error('下降到抓取点失败，中止')
            return False

        # Step 4: 闭合夹爪
        self.confirm('Step 4: 即将闭合夹爪')
        self.get_logger().info('>>> Step 4: 闭合夹爪')
        self.gripper_close()

        # Step 5: 笛卡尔直线提升
        self.confirm(f'Step 5: 即将直线提升到 ({x:.4f}, {y + safe_height:.4f}, {z:.4f})')
        self.get_logger().info('>>> Step 5: 直线提升')
        if not self.move_to_pose(x, y + safe_height, z, roll, pitch, yaw, cartesian=True):
            self.get_logger().error('提升失败，中止')
            return False

        self.get_logger().info('========== 抓取完成 ==========')
        return True

    def execute_place(self, x, y, z, roll, pitch, yaw):
        """执行放置动作"""
        self.get_logger().info('========== 开始放置 ==========')

        # 自由规划到放置位置
        self.confirm(f'即将移动到放置位置 ({x:.4f}, {y:.4f}, {z:.4f})')
        if not self.move_to_pose(x, y, z, roll, pitch, yaw, cartesian=False):
            self.get_logger().error('移动到放置位置失败')
            return False

        # 打开夹爪释放物体
        self.confirm('即将打开夹爪释放物体')
        self.gripper_open()

        self.get_logger().info('========== 放置完成 ==========')
        return True


def main():
    parser = argparse.ArgumentParser(description='OpenArmX 抓取控制')
    parser.add_argument('--mode', choices=['sim', 'real'], default='sim',
                        help='运行模式: sim(仿真) / real(实物)')

    # 抓取位姿输入
    parser.add_argument('--x', type=float, required=True, help='抓取位置 X (m)')
    parser.add_argument('--y', type=float, required=True, help='抓取位置 Y (m)')
    parser.add_argument('--z', type=float, required=True, help='抓取位置 Z (m)')
    parser.add_argument('--roll', type=float, required=True, help='姿态 Roll (rad)')
    parser.add_argument('--pitch', type=float, required=True, help='姿态 Pitch (rad)')
    parser.add_argument('--yaw', type=float, required=True, help='姿态 Yaw (rad)')

    # 可选参数
    parser.add_argument('--safe-height', type=float, default=SAFE_HEIGHT,
                        help=f'预抓取安全高度 (m)，默认 {SAFE_HEIGHT}')
    parser.add_argument('--skip-photo-pose', action='store_true',
                        help='跳过移动到拍照位置')
    parser.add_argument('--skip-place', action='store_true',
                        help='跳过放置动作，抓取提升后停止')

    args = parser.parse_args()

    # 初始化 ROS2
    rclpy.init()
    controller = GraspController()

    try:
        if args.mode == 'sim':
            controller.get_logger().info('=== 仿真模式 ===')
        else:
            controller.get_logger().info('=== 实物模式 ===')
            input('确认机械臂周围安全后按 Enter 继续...')

        # 1. 移动到拍照位置（可跳过）
        if not args.skip_photo_pose:
            controller.go_to_photo_pose()
            controller.confirm('已到达拍照位置，完成拍照和推理后确认继续抓取')

        # 2. 执行抓取
        success = controller.execute_grasp(
            args.x, args.y, args.z,
            args.roll, args.pitch, args.yaw,
            safe_height=args.safe_height,
        )

        # 3. 执行放置（可跳过）
        if success and not args.skip_place:
            controller.execute_place(
                PLACE_POSE['x'], PLACE_POSE['y'], PLACE_POSE['z'],
                PLACE_POSE['roll'], PLACE_POSE['pitch'], PLACE_POSE['yaw'],
            )

        # 4. 回到拍照位置
        controller.confirm('即将回到拍照位置')
        controller.go_to_photo_pose()

    except KeyboardInterrupt:
        controller.get_logger().info('用户中断')
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
