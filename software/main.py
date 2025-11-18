#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
乒乓球收集机器人主程序
Main program for Table Tennis Ball Collector Robot

作者: [作者名]
日期: 2024-01-15
版本: 1.0.0
"""

import os
import sys
import time
import signal
import threading
import logging
from pathlib import Path

# 添加项目根目录到Python路径
project_root = Path(__file__).parent.parent
sys.path.insert(0, str(project_root))

# 导入项目模块
from src.config import Config
from src.vision.ball_detector import BallDetector
from src.navigation.navigation_planner import NavigationPlanner
from src.motion.motor_controller import MotorController
from src.state.state_machine import StateMachine, RobotState
from src.utils.logger import setup_logger
from src.utils.performance_monitor import PerformanceMonitor


class BallCollectorRobot:
    """乒乓球收集机器人主控制器"""

    def __init__(self, config_file='config/default.ini'):
        """初始化机器人系统"""
        # 加载配置
        self.config = Config(config_file)

        # 设置日志
        self.logger = setup_logger(
            'robot_main',
            self.config.get('logging', 'main_log_file', 'logs/robot_main.log'),
            level=getattr(logging, self.config.get('logging', 'level', 'INFO'))
        )

        self.logger.info("=" * 50)
        self.logger.info("乒乓球收集机器人启动中...")
        self.logger.info("=" * 50)

        # 性能监控
        self.performance_monitor = PerformanceMonitor()

        # 初始化各模块
        self._initialize_modules()

        # 运行控制
        self.running = False
        self.control_frequency = self.config.getfloat('control', 'frequency', 10.0)

        # 统计数据
        self.start_time = time.time()
        self.working_time = 0
        self.collected_balls = 0
        self.total_distance = 0

        # 信号处理
        signal.signal(signal.SIGINT, self._signal_handler)
        signal.signal(signal.SIGTERM, self._signal_handler)

    def _initialize_modules(self):
        """初始化各个功能模块"""
        try:
            self.logger.info("初始化视觉检测模块...")
            self.vision = BallDetector(self.config)

            self.logger.info("初始化导航规划模块...")
            self.navigation = NavigationPlanner(self.config)

            self.logger.info("初始化运动控制模块...")
            self.motion = MotorController(self.config)

            self.logger.info("初始化状态机模块...")
            self.state_machine = StateMachine(self.config)

            self.logger.info("所有模块初始化完成")

        except Exception as e:
            self.logger.error(f"模块初始化失败: {e}")
            sys.exit(1)

    def run(self):
        """主运行循环"""
        self.logger.info("启动主控制循环...")
        self.running = True

        # 启动后台线程
        self._start_background_threads()

        try:
            # 主控制循环
            while self.running:
                loop_start = time.time()

                # 获取当前状态
                current_state = self.state_machine.get_current_state()

                # 根据状态执行相应动作
                self._execute_state_action(current_state)

                # 更新统计信息
                self._update_statistics()

                # 性能监控
                loop_time = time.time() - loop_start
                self.performance_monitor.update_loop_time(loop_time)

                # 检查状态超时
                if self.state_machine.is_timeout():
                    self._handle_state_timeout()

                # 控制频率限制
                sleep_time = max(0, 1.0/self.control_frequency - loop_time)
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            self.logger.info("接收到键盘中断信号")
        except Exception as e:
            self.logger.error(f"主循环出现异常: {e}")
            self.state_machine.change_state(RobotState.ERROR)
        finally:
            self.shutdown()

    def _start_background_threads(self):
        """启动后台处理线程"""
        # 数据记录线程
        self.data_recording_thread = threading.Thread(
            target=self._data_recording_loop,
            daemon=True
        )
        self.data_recording_thread.start()

        # 性能监控线程
        self.performance_thread = threading.Thread(
            target=self._performance_monitoring_loop,
            daemon=True
        )
        self.performance_thread.start()

    def _execute_state_action(self, state):
        """根据当前状态执行相应动作"""
        if state == RobotState.IDLE:
            self._handle_idle_state()
        elif state == RobotState.SCANNING:
            self._handle_scanning_state()
        elif state == RobotState.MOVING_TO_BALL:
            self._handle_moving_to_ball_state()
        elif state == RobotState.COLLECTING:
            self._handle_collecting_state()
        elif state == RobotState.AVOIDING_OBSTACLE:
            self._handle_avoiding_obstacle_state()
        elif state == RobotState.ERROR:
            self._handle_error_state()
        else:
            self.logger.warning(f"未知状态: {state}")

    def _handle_idle_state(self):
        """处理空闲状态"""
        # 检查启动条件
        if self._check_start_conditions():
            self.state_machine.change_state(RobotState.SCANNING)
            self.logger.info("从空闲状态切换到扫描状态")

    def _handle_scanning_state(self):
        """处理扫描状态"""
        try:
            # 获取摄像头图像
            ret, frame = self.vision.get_frame()
            if not ret:
                self.logger.warning("无法获取摄像头图像")
                return

            # 检测乒乓球
            balls = self.vision.detect_balls(frame)

            if balls:
                # 选择最近的目标
                target = min(balls, key=lambda x: x.get('distance', float('inf')))
                self.target_ball = target
                self.state_machine.change_state(RobotState.MOVING_TO_BALL)
                self.logger.info(f"发现目标球体，距离: {target.get('distance', 0):.2f}m")
            else:
                # 执行覆盖模式
                self._execute_coverage_pattern()

        except Exception as e:
            self.logger.error(f"扫描状态处理异常: {e}")
            self.state_machine.change_state(RobotState.ERROR)

    def _handle_moving_to_ball_state(self):
        """处理移动到球状态"""
        try:
            if not hasattr(self, 'target_ball') or self.target_ball is None:
                self.state_machine.change_state(RobotState.SCANNING)
                return

            # 获取障碍物信息
            obstacles = self._get_obstacles()

            # 更新导航地图
            self.navigation.update_occupancy_map(obstacles)

            # 计算目标位置
            target_pos = self._convert_image_to_world(self.target_ball)

            # 获取当前位置
            current_pos = self.navigation.get_current_position()

            # 计算运动指令
            linear_speed, angular_speed = self.navigation.calculate_movement_commands(
                current_pos, target_pos
            )

            # 发送运动指令
            self.motion.move(linear_speed, angular_speed)

            # 检查是否到达目标
            distance = self.navigation.calculate_distance(current_pos, target_pos)
            if distance < self.config.getfloat('navigation', 'goal_tolerance', 0.1):
                self.state_machine.change_state(RobotState.COLLECTING)
                self.logger.info("到达目标位置，开始收集")

        except Exception as e:
            self.logger.error(f"移动状态处理异常: {e}")
            self.motion.stop()
            self.state_machine.change_state(RobotState.SCANNING)

    def _handle_collecting_state(self):
        """处理收集状态"""
        try:
            self.logger.info("开始收集乒乓球")

            # 启动收集机构
            self.motion.start_collect()

            # 前进一小段距离确保收集
            self.motion.move(
                self.config.getfloat('collect', 'approach_speed', 0.2),
                0
            )
            time.sleep(self.config.getfloat('collect', 'approach_time', 1.0))

            # 停止收集机构
            self.motion.stop_collect()
            self.motion.stop()

            # 更新统计
            self.collected_balls += 1
            self.logger.info(f"收集完成，已收集 {self.collected_balls} 个球")

            # 清除目标
            self.target_ball = None

            # 返回扫描状态
            self.state_machine.change_state(RobotState.SCANNING)

        except Exception as e:
            self.logger.error(f"收集状态处理异常: {e}")
            self.motion.stop()
            self.motion.stop_collect()
            self.state_machine.change_state(RobotState.SCANNING)

    def _handle_avoiding_obstacle_state(self):
        """处理避障状态"""
        try:
            self.logger.info("执行避障动作")

            # 简单的避障策略
            avoid_speed = self.config.getfloat('avoidance', 'backward_speed', -0.3)
            avoid_time = self.config.getfloat('avoidance', 'backward_time', 1.0)

            # 后退
            self.motion.move(avoid_speed, 0)
            time.sleep(avoid_time)

            # 转向
            turn_speed = self.config.getfloat('avoidance', 'turn_speed', 0.5)
            turn_time = self.config.getfloat('avoidance', 'turn_time', 1.0)
            self.motion.move(0, turn_speed)
            time.sleep(turn_time)

            # 停止
            self.motion.stop()

            # 返回扫描状态
            self.state_machine.change_state(RobotState.SCANNING)

        except Exception as e:
            self.logger.error(f"避障状态处理异常: {e}")
            self.motion.stop()
            self.state_machine.change_state(RobotState.SCANNING)

    def _handle_error_state(self):
        """处理错误状态"""
        self.logger.error("系统进入错误状态，停止所有动作")
        self.motion.stop()
        self.running = False

    def _handle_state_timeout(self):
        """处理状态超时"""
        current_state = self.state_machine.get_current_state()
        self.logger.warning(f"状态 {current_state} 执行超时")

        self.motion.stop()
        self.state_machine.change_state(RobotState.SCANNING)

    def _check_start_conditions(self):
        """检查启动条件"""
        # 可以添加各种启动条件检查
        # 例如：电量检查、系统自检等
        return True

    def _execute_coverage_pattern(self):
        """执行覆盖模式"""
        # 简单的覆盖策略：在场地内来回移动
        current_pos = self.navigation.get_current_position()

        # 假设场地为4x6米的矩形
        field_width = 4.0
        field_length = 6.0

        if current_pos[0] < field_length / 2:
            # 向前移动
            speed = self.config.getfloat('coverage', 'forward_speed', 0.3)
        else:
            # 向后移动
            speed = -self.config.getfloat('coverage', 'backward_speed', 0.3)

        self.motion.move(speed, 0)

    def _get_obstacles(self):
        """获取障碍物信息"""
        obstacles = []

        # 从超声波传感器读取障碍物
        sensor_data = self.motion.get_sensor_data()

        # 转换传感器数据为障碍物坐标
        # 这里需要根据实际传感器位置和角度进行坐标转换

        return obstacles

    def _convert_image_to_world(self, ball_info):
        """将图像坐标转换为世界坐标"""
        # 获取球体在图像中的位置
        image_x, image_y = ball_info.get('center', (0, 0))
        distance = ball_info.get('distance', 1.0)

        # 简单的坐标转换（需要根据实际标定参数调整）
        # 假设摄像头安装在机器人中心前方
        camera_height = self.config.getfloat('camera', 'height', 0.2)
        camera_angle = self.config.getfloat('camera', 'angle', 30)  # 度

        # 转换为世界坐标
        world_x = distance * 0.8  # 前方距离
        world_y = (image_y - 240) * distance * 0.001  # 左右偏移

        return (world_x, world_y)

    def _update_statistics(self):
        """更新统计信息"""
        self.working_time = time.time() - self.start_time

        # 获取行驶距离
        sensor_data = self.motion.get_sensor_data()
        encoder_left = sensor_data.get('encoder_left', 0)
        encoder_right = sensor_data.get('encoder_right', 0)

        # 简单的距离估算（需要根据实际参数调整）
        wheel_radius = self.config.getfloat('hardware', 'wheel_radius', 0.0325)
        avg_encoder = (abs(encoder_left) + abs(encoder_right)) / 2
        self.total_distance += avg_encoder * wheel_radius

    def _data_recording_loop(self):
        """数据记录循环"""
        while self.running:
            try:
                # 记录系统状态
                log_data = {
                    'timestamp': time.time(),
                    'state': self.state_machine.get_current_state().value,
                    'collected_balls': self.collected_balls,
                    'working_time': self.working_time,
                    'total_distance': self.total_distance,
                    'performance': self.performance_monitor.get_stats()
                }

                # 这里可以将数据保存到文件或数据库
                # self.data_logger.log(log_data)

                time.sleep(1.0)  # 每秒记录一次

            except Exception as e:
                self.logger.error(f"数据记录异常: {e}")

    def _performance_monitoring_loop(self):
        """性能监控循环"""
        while self.running:
            try:
                stats = self.performance_monitor.get_stats()

                # 检查性能指标
                if stats.get('avg_loop_time', 0) > 0.2:  # 超过200ms
                    self.logger.warning(f"控制循环延迟过高: {stats.get('avg_loop_time', 0):.3f}s")

                if stats.get('fps', 0) < 15:  # 帧率过低
                    self.logger.warning(f"处理帧率过低: {stats.get('fps', 0):.1f} FPS")

                time.sleep(5.0)  # 每5秒检查一次

            except Exception as e:
                self.logger.error(f"性能监控异常: {e}")

    def get_statistics(self):
        """获取运行统计信息"""
        return {
            'collected_balls': self.collected_balls,
            'working_time': self.working_time,
            'total_distance': self.total_distance,
            'efficiency': self.collected_balls / max(self.working_time / 3600, 0.1),  # 个/小时
            'average_speed': self.total_distance / max(self.working_time, 0.1),  # m/s
            'performance': self.performance_monitor.get_stats()
        }

    def _signal_handler(self, signum, frame):
        """信号处理器"""
        self.logger.info(f"接收到信号 {signum}，准备关闭系统...")
        self.running = False

    def shutdown(self):
        """关闭系统"""
        self.logger.info("正在关闭机器人系统...")

        # 停止所有运动
        self.motion.stop()

        # 关闭摄像头
        if hasattr(self, 'vision'):
            self.vision.close()

        # 关闭串口连接
        if hasattr(self, 'motion'):
            self.motion.close()

        # 打印最终统计
        stats = self.get_statistics()
        self.logger.info("=" * 50)
        self.logger.info("运行统计信息:")
        self.logger.info(f"  收集球数: {stats['collected_balls']} 个")
        self.logger.info(f"  工作时间: {stats['working_time']:.1f} 秒")
        self.logger.info(f"  行驶距离: {stats['total_distance']:.1f} 米")
        self.logger.info(f"  收集效率: {stats['efficiency']:.1f} 个/小时")
        self.logger.info("=" * 50)

        self.logger.info("机器人系统关闭完成")


def main():
    """主函数"""
    import argparse

    # 命令行参数解析
    parser = argparse.ArgumentParser(description='乒乓球收集机器人')
    parser.add_argument('--config', '-c', default='config/default.ini',
                       help='配置文件路径')
    parser.add_argument('--verbose', '-v', action='store_true',
                       help='详细输出')
    parser.add_argument('--test', '-t', action='store_true',
                       help='测试模式')

    args = parser.parse_args()

    # 设置日志级别
    if args.verbose:
        logging.getLogger().setLevel(logging.DEBUG)

    try:
        # 创建机器人实例
        robot = BallCollectorRobot(args.config)

        # 运行机器人
        robot.run()

    except Exception as e:
        print(f"程序启动失败: {e}")
        sys.exit(1)


if __name__ == "__main__":
    main()