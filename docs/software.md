# 软件架构文档

## 1. 软件总体架构

### 1.1 架构概述
乒乓球收集机器人软件系统采用分层架构设计，分为应用层、算法层、接口层和硬件层。系统支持实时图像处理、智能导航、精确控制和用户交互。

### 1.2 技术栈
- **主控平台**：Raspberry Pi OS (Linux)
- **编程语言**：Python 3.9+, C++
- **图像处理**：OpenCV 4.5+
- **机器学习**：TensorFlow Lite (可选)
- **通信协议**：UART, I2C, SPI
- **开发框架**：ROS2 (可选), Flask (Web界面)

### 1.3 架构图
```
┌─────────────────────────────────────────────────────────┐
│                    用户界面层                             │
│  Web界面  │  命令行界面  │  状态显示  │  远程监控       │
├─────────────────────────────────────────────────────────┤
│                    应用逻辑层                             │
│  任务调度  │  状态管理  │  故障处理  │  数据记录        │
├─────────────────────────────────────────────────────────┤
│                    算法处理层                             │
│  视觉检测  │  路径规划  │  运动控制  │  决策算法        │
├─────────────────────────────────────────────────────────┤
│                    硬件接口层                             │
│  串口通信  │  I2C设备  │  GPIO控制  │  传感器读取      │
├─────────────────────────────────────────────────────────┤
│                    硬件驱动层                             │
│  Arduino  │  摄像头   │  电机驱动  │  传感器驱动      │
└─────────────────────────────────────────────────────────┘
```

## 2. 模块设计

### 2.1 视觉检测模块 (Vision)

#### 2.1.1 模块职责
- 图像采集和预处理
- 乒乓球识别和定位
- 距离估算和三维坐标计算
- 目标跟踪和预测

#### 2.1.2 核心算法
```python
class BallDetector:
    """乒乓球检测器"""

    def __init__(self, camera_id=0):
        self.camera = cv2.VideoCapture(camera_id)
        self.setup_camera()
        self.color_ranges = self.get_color_ranges()

    def setup_camera(self):
        """设置摄像头参数"""
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.camera.set(cv2.CAP_PROP_FPS, 30)

    def get_color_ranges(self):
        """定义检测颜色范围（HSV空间）"""
        return {
            'white': {
                'lower': np.array([0, 0, 200]),
                'upper': np.array([180, 30, 255])
            },
            'orange': {
                'lower': np.array([5, 100, 100]),
                'upper': np.array([15, 255, 255])
            }
        }

    def detect_balls(self, frame):
        """检测图像中的乒乓球"""
        # 转换到HSV颜色空间
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        ball_candidates = []

        for color_name, color_range in self.color_ranges.items():
            # 颜色分割
            mask = cv2.inRange(hsv, color_range['lower'], color_range['upper'])

            # 形态学操作去除噪声
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # 查找轮廓
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                          cv2.CHAIN_APPROX_SIMPLE)

            # 筛选乒乓球候选
            for contour in contours:
                if self.is_valid_ball(contour):
                    center, radius, confidence = self.analyze_ball(contour, frame)
                    if confidence > 0.7:
                        ball_candidates.append({
                            'center': center,
                            'radius': radius,
                            'confidence': confidence,
                            'color': color_name,
                            'distance': self.estimate_distance(radius)
                        })

        return self.filter_overlaps(ball_candidates)

    def is_valid_ball(self, contour):
        """判断轮廓是否符合乒乓球特征"""
        area = cv2.contourArea(contour)
        if area < 100 or area > 5000:  # 面积过滤
            return False

        # 圆度检测
        perimeter = cv2.arcLength(contour, True)
        if perimeter == 0:
            return False
        circularity = 4 * np.pi * area / (perimeter ** 2)

        return 0.7 < circularity < 1.3  # 圆度阈值

    def analyze_ball(self, contour, frame):
        """分析候选球体"""
        # 最小外接圆
        (x, y), radius = cv2.minEnclosingCircle(contour)
        center = (int(x), int(y))

        # 计算置信度
        confidence = self.calculate_confidence(contour, center, radius)

        return center, radius, confidence

    def calculate_confidence(self, contour, center, radius):
        """计算检测置信度"""
        # 面积匹配度
        area = cv2.contourArea(contour)
        expected_area = np.pi * radius ** 2
        area_ratio = area / expected_area

        # 边缘检测
        # 这里可以添加更多的置信度计算方法

        return min(area_ratio, 1.0)

    def estimate_distance(self, pixel_radius):
        """根据像素半径估算距离"""
        # 使用标定参数：距离 = (实际半径 * 焦距) / 像素半径
        REAL_BALL_RADIUS = 20  # mm (乒乓球半径)
        FOCAL_LENGTH = 800     # 焦距系数（需要标定）

        if pixel_radius > 0:
            return (REAL_BALL_RADIUS * FOCAL_LENGTH) / pixel_radius
        return float('inf')

    def filter_overlaps(self, candidates):
        """过滤重叠的检测结果"""
        if len(candidates) <= 1:
            return candidates

        # 按置信度排序
        candidates.sort(key=lambda x: x['confidence'], reverse=True)
        filtered = []

        for candidate in candidates:
            # 检查与已选结果的距离
            overlap = False
            for selected in filtered:
                dist = np.sqrt((candidate['center'][0] - selected['center'][0])**2 +
                             (candidate['center'][1] - selected['center'][1])**2)
                if dist < (candidate['radius'] + selected['radius']) * 0.8:
                    overlap = True
                    break

            if not overlap:
                filtered.append(candidate)

        return filtered
```

#### 2.1.3 性能优化
- **多线程处理**：图像采集与处理分离
- **ROI区域检测**：重点关注地面区域
- **帧率控制**：自适应处理频率
- **内存管理**：避免内存泄漏

### 2.2 导航规划模块 (Navigation)

#### 2.2.1 模块职责
- 路径规划和轨迹生成
- 避障算法执行
- 位置估计和地图构建
- 运动控制指令生成

#### 2.2.2 核心算法
```python
class NavigationPlanner:
    """导航规划器"""

    def __init__(self, map_size=(200, 200), resolution=0.05):
        self.map_size = map_size  # 地图尺寸 (格数)
        self.resolution = resolution  # 分辨率 (米/格)
        self.occupancy_map = np.zeros(map_size)
        self.current_pos = [map_size[0]//2, map_size[1]//2, 0]  # x, y, theta
        self.target_pos = None
        self.path = []

    def update_occupancy_map(self, obstacles):
        """更新障碍物地图"""
        self.occupancy_map.fill(0)  # 清空地图

        for obstacle in obstacles:
            x, y = obstacle['position']
            radius = obstacle.get('radius', 5)

            # 在地图上标记障碍物
            for i in range(-radius, radius+1):
                for j in range(-radius, radius+1):
                    map_x = int(x * self.resolution) + i
                    map_y = int(y * self.resolution) + j

                    if (0 <= map_x < self.map_size[0] and
                        0 <= map_y < self.map_size[1]):
                        self.occupancy_map[map_x, map_y] = 100  # 障碍物

    def plan_path(self, start, goal):
        """A*路径规划"""
        def heuristic(a, b):
            return np.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

        def get_neighbors(pos):
            neighbors = []
            for dx, dy in [(0,1), (1,0), (0,-1), (-1,0),
                          (1,1), (-1,1), (1,-1), (-1,-1)]:
                new_pos = (pos[0]+dx, pos[1]+dy)
                if (0 <= new_pos[0] < self.map_size[0] and
                    0 <= new_pos[1] < self.map_size[1] and
                    self.occupancy_map[new_pos] < 50):
                    neighbors.append(new_pos)
            return neighbors

        start_map = (int(start[0]), int(start[1]))
        goal_map = (int(goal[0]), int(goal[1]))

        # A*算法实现
        open_set = [(start_map, 0)]
        came_from = {}
        g_score = {start_map: 0}
        f_score = {start_map: heuristic(start_map, goal_map)}

        while open_set:
            current, _ = min(open_set, key=lambda x: f_score.get(x[0], float('inf')))
            open_set.remove((current, _))

            if current == goal_map:
                # 重建路径
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start_map)
                return path[::-1]

            for neighbor in get_neighbors(current):
                tentative_g = g_score[current] + heuristic(current, neighbor)

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score[neighbor] = tentative_g + heuristic(neighbor, goal_map)
                    if (neighbor, tentative_g) not in open_set:
                        open_set.append((neighbor, tentative_g))

        return []  # 无路径

    def generate_coverage_pattern(self, area_width, area_height, spacing=0.8):
        """生成覆盖模式（往返式）"""
        pattern = []
        y = 0

        while y < area_height:
            if int(y / spacing) % 2 == 0:
                # 从左到右
                pattern.append((0, y))
                pattern.append((area_width, y))
            else:
                # 从右到左
                pattern.append((area_width, y))
                pattern.append((0, y))

            y += spacing

        return pattern

    def calculate_movement_commands(self, current_pos, target_pos):
        """计算运动控制指令"""
        # 位置差
        dx = target_pos[0] - current_pos[0]
        dy = target_pos[1] - current_pos[1]

        # 期望角度
        target_angle = np.arctan2(dy, dx)

        # 角度差
        angle_diff = target_angle - current_pos[2]

        # 归一化角度差到[-π, π]
        while angle_diff > np.pi:
            angle_diff -= 2 * np.pi
        while angle_diff < -np.pi:
            angle_diff += 2 * np.pi

        # 距离
        distance = np.sqrt(dx**2 + dy**2)

        # 控制参数
        linear_speed = min(0.5, distance * 0.3)  # 最大0.5m/s
        angular_speed = np.clip(angle_diff * 2.0, -1.0, 1.0)  # 最大±1rad/s

        # 如果距离很近，优先调整角度
        if distance < 0.1:
            linear_speed *= 0.3

        return linear_speed, angular_speed

    def update_position(self, linear_vel, angular_vel, dt):
        """更新位置估计（里程计算）"""
        # 简单的里程计算模型
        current_x, current_y, current_theta = self.current_pos

        # 新位置
        new_x = current_x + linear_vel * np.cos(current_theta) * dt
        new_y = current_y + linear_vel * np.sin(current_theta) * dt
        new_theta = current_theta + angular_vel * dt

        # 归一化角度
        while new_theta > np.pi:
            new_theta -= 2 * np.pi
        while new_theta < -np.pi:
            new_theta += 2 * np.pi

        self.current_pos = [new_x, new_y, new_theta]
        return self.current_pos
```

### 2.3 运动控制模块 (Motion)

#### 2.3.1 模块职责
- 电机PID控制
- 轮速协调控制
- 编码器数据处理
- 安全运动监控

#### 2.3.2 Arduino端代码
```cpp
// Arduino运动控制代码
#include <PID_v1.h>
#include <Encoder.h>

// 电机引脚定义
#define LEFT_MOTOR_PWM 5
#define LEFT_MOTOR_DIR1 7
#define LEFT_MOTOR_DIR2 8
#define RIGHT_MOTOR_PWM 6
#define RIGHT_MOTOR_DIR1 9
#define RIGHT_MOTOR_DIR2 10

// 编码器引脚定义
#define LEFT_ENCODER_A 2
#define LEFT_ENCODER_B 3
#define RIGHT_ENCODER_A 4
#define RIGHT_ENCODER_B 11

// PID参数
double Kp = 0.8, Ki = 0.5, Kd = 0.1;

// PID控制器
PID leftPID(&leftInput, &leftOutput, &leftSetpoint, Kp, Ki, Kd, DIRECT);
PID rightPID(&rightInput, &rightOutput, &rightSetpoint, Kp, Ki, Kd, DIRECT);

// 编码器
Encoder leftEncoder(LEFT_ENCODER_A, LEFT_ENCODER_B);
Encoder rightEncoder(RIGHT_ENCODER_A, RIGHT_ENCODER_B);

// 变量定义
double leftInput = 0, leftOutput = 0, leftSetpoint = 0;
double rightInput = 0, rightOutput = 0, rightSetpoint = 0;

// 电机参数
int ticks_per_revolution = 20;  // 编码器线数
double wheel_radius = 0.0325;   // 轮子半径 (m)
double wheel_base = 0.2;        // 轮距 (m)

// 串口命令解析
String inputCommand = "";
boolean commandComplete = false;

void setup() {
  Serial.begin(115200);

  // 电机引脚设置
  pinMode(LEFT_MOTOR_PWM, OUTPUT);
  pinMode(LEFT_MOTOR_DIR1, OUTPUT);
  pinMode(LEFT_MOTOR_DIR2, OUTPUT);
  pinMode(RIGHT_MOTOR_PWM, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR1, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR2, OUTPUT);

  // PID初始化
  leftPID.SetMode(AUTOMATIC);
  leftPID.SetOutputLimits(-255, 255);
  rightPID.SetMode(AUTOMATIC);
  rightPID.SetOutputLimits(-255, 255);

  Serial.println("Motion Controller Ready");
}

void loop() {
  // 读取编码器
  long leftTicks = leftEncoder.read();
  long rightTicks = rightEncoder.read();

  // 转换为速度 (m/s)
  leftInput = (double)leftTicks / ticks_per_revolution * 2 * PI * wheel_radius * 10; // 10Hz采样
  rightInput = (double)rightTicks / ticks_per_revolution * 2 * PI * wheel_radius * 10;

  // PID控制
  leftPID.Compute();
  rightPID.Compute();

  // 电机控制
  setMotorSpeed(LEFT_MOTOR_PWM, LEFT_MOTOR_DIR1, LEFT_MOTOR_DIR2, leftOutput);
  setMotorSpeed(RIGHT_MOTOR_PWM, RIGHT_MOTOR_DIR1, RIGHT_MOTOR_DIR2, rightOutput);

  // 重置编码器计数
  leftEncoder.write(0);
  rightEncoder.write(0);

  // 处理串口命令
  handleSerialCommands();

  // 发送传感器数据
  sendSensorData();

  delay(100);  // 10Hz控制频率
}

void setMotorSpeed(int pwmPin, int dir1Pin, int dir2Pin, double speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(dir1Pin, HIGH);
    digitalWrite(dir2Pin, LOW);
  } else if (speed < 0) {
    digitalWrite(dir1Pin, LOW);
    digitalWrite(dir2Pin, HIGH);
    speed = -speed;
  } else {
    digitalWrite(dir1Pin, LOW);
    digitalWrite(dir2Pin, LOW);
  }

  analogWrite(pwmPin, speed);
}

void handleSerialCommands() {
  while (Serial.available()) {
    char incomingChar = (char)Serial.read();

    if (incomingChar == '\n') {
      commandComplete = true;
    } else {
      inputCommand += incomingChar;
    }
  }

  if (commandComplete) {
    parseCommand(inputCommand);
    inputCommand = "";
    commandComplete = false;
  }
}

void parseCommand(String command) {
  command.trim();

  if (command.startsWith("MOVE:")) {
    // 解析移动命令 MOVE:linear_speed,angular_speed
    int separator = command.indexOf(',');
    if (separator > 0) {
      double linearSpeed = command.substring(5, separator).toDouble();
      double angularSpeed = command.substring(separator + 1).toDouble();

      // 差速驱动转换
      double leftSpeed = linearSpeed - angularSpeed * wheel_base / 2.0;
      double rightSpeed = linearSpeed + angularSpeed * wheel_base / 2.0;

      leftSetpoint = leftSpeed;
      rightSetpoint = rightSpeed;
    }
  } else if (command.startsWith("STOP")) {
    leftSetpoint = 0;
    rightSetpoint = 0;
  } else if (command.startsWith("COLLECT:")) {
    // 收集机构控制
    String collectState = command.substring(8);
    // 控制收集电机
  }
}

void sendSensorData() {
  // 发送编码器读数
  Serial.print("ENC:");
  Serial.print(leftInput);
  Serial.print(",");
  Serial.println(rightInput);

  // 发送其他传感器数据
  // ...
}
```

#### 2.3.3 Raspberry Pi端通信
```python
import serial
import threading
import time

class MotorController:
    """电机控制器"""

    def __init__(self, port='/dev/ttyUSB0', baudrate=115200):
        self.serial = serial.Serial(port, baudrate, timeout=1)
        self.lock = threading.Lock()
        self.is_running = False

        # 启动接收线程
        self.receive_thread = threading.Thread(target=self.receive_loop)
        self.receive_thread.daemon = True
        self.receive_thread.start()

        self.sensor_data = {}
        self.command_queue = []

    def send_command(self, command):
        """发送命令到Arduino"""
        with self.lock:
            if command.endswith('\n'):
                self.serial.write(command.encode())
            else:
                self.serial.write((command + '\n').encode())

    def move(self, linear_speed, angular_speed):
        """控制机器人移动"""
        command = f"MOVE:{linear_speed:.3f},{angular_speed:.3f}"
        self.send_command(command)

    def stop(self):
        """停止移动"""
        self.send_command("STOP")

    def start_collect(self):
        """开始收集"""
        self.send_command("COLLECT:ON")

    def stop_collect(self):
        """停止收集"""
        self.send_command("COLLECT:OFF")

    def receive_loop(self):
        """接收数据循环"""
        self.is_running = True

        while self.is_running:
            try:
                if self.serial.in_waiting:
                    line = self.serial.readline().decode().strip()
                    self.parse_sensor_data(line)
            except Exception as e:
                print(f"Error receiving data: {e}")

            time.sleep(0.01)

    def parse_sensor_data(self, data):
        """解析传感器数据"""
        if data.startswith("ENC:"):
            # 编码器数据
            values = data[4:].split(',')
            if len(values) == 2:
                self.sensor_data['encoder_left'] = float(values[0])
                self.sensor_data['encoder_right'] = float(values[1])
        # 其他传感器数据解析...

    def get_sensor_data(self):
        """获取传感器数据"""
        return self.sensor_data.copy()

    def close(self):
        """关闭连接"""
        self.is_running = False
        self.serial.close()
```

### 2.4 状态管理模块 (State)

#### 2.4.1 状态机设计
```python
from enum import Enum
import threading
import time

class RobotState(Enum):
    """机器人状态枚举"""
    IDLE = "idle"
    SCANNING = "scanning"
    MOVING_TO_BALL = "moving_to_ball"
    COLLECTING = "collecting"
    RETURNING = "returning"
    AVOIDING_OBSTACLE = "avoiding_obstacle"
    ERROR = "error"

class StateMachine:
    """状态机管理器"""

    def __init__(self):
        self.current_state = RobotState.IDLE
        self.previous_state = None
        self.state_timeout = 30  # 状态超时时间（秒）
        self.state_start_time = time.time()
        self.lock = threading.Lock()

        # 状态转移表
        self.transitions = {
            RobotState.IDLE: [RobotState.SCANNING],
            RobotState.SCANNING: [RobotState.MOVING_TO_BALL, RobotState.AVOIDING_OBSTACLE],
            RobotState.MOVING_TO_BALL: [RobotState.COLLECTING, RobotState.AVOIDING_OBSTACLE, RobotState.SCANNING],
            RobotState.COLLECTING: [RobotState.SCANNING],
            RobotState.AVOIDING_OBSTACLE: [RobotState.SCANNING],
            RobotState.ERROR: [RobotState.IDLE]
        }

    def change_state(self, new_state):
        """改变状态"""
        with self.lock:
            if new_state in self.transitions.get(self.current_state, []):
                self.previous_state = self.current_state
                self.current_state = new_state
                self.state_start_time = time.time()
                print(f"State changed: {self.previous_state} -> {new_state}")
                return True
            else:
                print(f"Invalid transition: {self.current_state} -> {new_state}")
                return False

    def get_current_state(self):
        """获取当前状态"""
        with self.lock:
            return self.current_state

    def is_timeout(self):
        """检查状态是否超时"""
        return (time.time() - self.state_start_time) > self.state_timeout

    def reset_timeout(self):
        """重置状态超时"""
        with self.lock:
            self.state_start_time = time.time()
```

### 2.5 主控制器 (Main Controller)

#### 2.5.1 主控制循环
```python
class BallCollectorRobot:
    """乒乓球收集机器人主控制器"""

    def __init__(self):
        # 初始化各模块
        self.vision = BallDetector()
        self.navigation = NavigationPlanner()
        self.motion = MotorController()
        self.state_machine = StateMachine()

        # 运行参数
        self.running = True
        self.frequency = 10  # 控制频率 (Hz)

        # 统计数据
        self.collected_balls = 0
        self.working_time = 0
        self.start_time = time.time()

    def run(self):
        """主运行循环"""
        try:
            while self.running:
                loop_start = time.time()

                # 获取当前状态
                current_state = self.state_machine.get_current_state()

                # 根据状态执行相应动作
                if current_state == RobotState.IDLE:
                    self.handle_idle_state()
                elif current_state == RobotState.SCANNING:
                    self.handle_scanning_state()
                elif current_state == RobotState.MOVING_TO_BALL:
                    self.handle_moving_to_ball_state()
                elif current_state == RobotState.COLLECTING:
                    self.handle_collecting_state()
                elif current_state == RobotState.AVOIDING_OBSTACLE:
                    self.handle_avoiding_obstacle_state()
                elif current_state == RobotState.ERROR:
                    self.handle_error_state()

                # 检查状态超时
                if self.state_machine.is_timeout():
                    self.handle_timeout()

                # 更新工作时间
                self.working_time = time.time() - self.start_time

                # 控制频率限制
                loop_time = time.time() - loop_start
                sleep_time = max(0, 1.0/self.frequency - loop_time)
                time.sleep(sleep_time)

        except KeyboardInterrupt:
            print("Stopping robot...")
        finally:
            self.shutdown()

    def handle_idle_state(self):
        """处理空闲状态"""
        # 检查是否开始收集
        if self.check_start_conditions():
            self.state_machine.change_state(RobotState.SCANNING)

    def handle_scanning_state(self):
        """处理扫描状态"""
        # 获取摄像头图像
        ret, frame = self.vision.camera.read()
        if not ret:
            return

        # 检测乒乓球
        balls = self.vision.detect_balls(frame)

        if balls:
            # 选择最近的目标
            target = min(balls, key=lambda x: x['distance'])
            self.target_ball = target
            self.state_machine.change_state(RobotState.MOVING_TO_BALL)
        else:
            # 没有发现球，执行覆盖模式
            self.execute_coverage_pattern()

    def handle_moving_to_ball_state(self):
        """处理移动到球状态"""
        if not hasattr(self, 'target_ball') or self.target_ball is None:
            self.state_machine.change_state(RobotState.SCANNING)
            return

        # 计算目标位置
        target_pos = self.convert_image_to_world(self.target_ball)

        # 计算控制指令
        current_pos = self.get_current_position()
        linear_speed, angular_speed = self.navigation.calculate_movement_commands(
            current_pos, target_pos)

        # 发送运动指令
        self.motion.move(linear_speed, angular_speed)

        # 检查是否到达目标
        distance = self.calculate_distance(current_pos, target_pos)
        if distance < 0.1:  # 10cm内
            self.state_machine.change_state(RobotState.COLLECTING)

    def handle_collecting_state(self):
        """处理收集状态"""
        # 启动收集机构
        self.motion.start_collect()

        # 前进一点确保收集
        self.motion.move(0.2, 0)
        time.sleep(1)

        # 停止收集
        self.motion.stop_collect()
        self.motion.stop()

        # 更新统计
        self.collected_balls += 1

        # 返回扫描状态
        self.state_machine.change_state(RobotState.SCANNING)

    def handle_avoiding_obstacle_state(self):
        """处理避障状态"""
        # 简单的避障策略：后退、转向
        self.motion.move(-0.3, 0)  # 后退
        time.sleep(1)

        self.motion.move(0, 0.5)   # 转向
        time.sleep(1)

        self.motion.stop()

        # 返回扫描状态
        self.state_machine.change_state(RobotState.SCANNING)

    def handle_error_state(self):
        """处理错误状态"""
        print("Error occurred, stopping robot")
        self.motion.stop()
        self.running = False

    def handle_timeout(self):
        """处理状态超时"""
        print(f"State {self.state_machine.get_current_state()} timeout")
        self.motion.stop()
        self.state_machine.change_state(RobotState.SCANNING)

    def convert_image_to_world(self, ball_info):
        """将图像坐标转换为世界坐标"""
        # 简单的转换，需要根据实际标定调整
        image_x, image_y = ball_info['center']
        distance = ball_info['distance']

        # 假设摄像头在机器人中心
        world_x = distance
        world_y = (image_y - 240) * distance / 800  # 粗略估算

        return (world_x, world_y)

    def check_start_conditions(self):
        """检查开始条件"""
        # 可以添加各种启动条件
        return True

    def execute_coverage_pattern(self):
        """执行覆盖模式"""
        # 简单的来回移动
        current_pos = self.get_current_position()
        if current_pos[0] < 1.0:
            self.motion.move(0.3, 0)
        else:
            self.motion.move(0, 0.5)

    def get_current_position(self):
        """获取当前位置"""
        # 从导航模块获取位置信息
        return self.navigation.current_pos

    def calculate_distance(self, pos1, pos2):
        """计算两点距离"""
        return np.sqrt((pos1[0]-pos2[0])**2 + (pos1[1]-pos2[1])**2)

    def get_statistics(self):
        """获取统计信息"""
        return {
            'collected_balls': self.collected_balls,
            'working_time': self.working_time,
            'efficiency': self.collected_balls / max(self.working_time/3600, 0.1)  # 个/小时
        }

    def shutdown(self):
        """关闭系统"""
        print("Shutting down robot...")
        self.motion.stop()
        self.motion.close()
        self.vision.camera.release()
        print("Robot shutdown complete")

if __name__ == "__main__":
    robot = BallCollectorRobot()
    robot.run()
```

## 3. 通信协议

### 3.1 串口通信协议

#### 3.1.1 数据格式
```
命令格式: <CMD:参数1,参数2,...>\n
响应格式: <RES:状态,数据>\n
数据格式: <DATA:类型,值1,值2,...>\n
```

#### 3.1.2 命令列表
| 命令 | 参数 | 说明 | 响应 |
|------|------|------|------|
| MOVE | linear_speed,angular_speed | 控制移动 | OK/ERROR |
| STOP | 无 | 停止移动 | OK |
| COLLECT | on/off | 控制收集机构 | OK |
| SENSOR | type | 读取传感器 | 数据值 |
| STATUS | 无 | 获取状态 | 状态信息 |
| RESET | 无 | 系统复位 | OK |

### 3.2 网络接口（可选）

#### 3.2.1 REST API
```python
from flask import Flask, jsonify, request

app = Flask(__name__)

@app.route('/api/status', methods=['GET'])
def get_status():
    """获取机器人状态"""
    return jsonify(robot.get_statistics())

@app.route('/api/control', methods=['POST'])
def control_robot():
    """控制机器人"""
    data = request.json
    command = data.get('command')
    params = data.get('params', {})

    # 执行控制命令
    # ...

    return jsonify({'status': 'success'})

@app.route('/api/camera', methods=['GET'])
def get_camera_image():
    """获取摄像头图像"""
    ret, frame = robot.vision.camera.read()
    if ret:
        # 编码图像
        _, buffer = cv2.imencode('.jpg', frame)
        return buffer.tobytes(), 200, {'Content-Type': 'image/jpeg'}
    return 'Error capturing image', 500
```

## 4. 配置管理

### 4.1 配置文件结构
```python
# config.py
import os

class Config:
    # 摄像头配置
    CAMERA_WIDTH = 640
    CAMERA_HEIGHT = 480
    CAMERA_FPS = 30

    # 颜色检测阈值
    BALL_COLOR_RANGES = {
        'white': {
            'lower': [0, 0, 200],
            'upper': [180, 30, 255]
        },
        'orange': {
            'lower': [5, 100, 100],
            'upper': [15, 255, 255]
        }
    }

    # 导航参数
    MAX_LINEAR_SPEED = 0.5  # m/s
    MAX_ANGULAR_SPEED = 1.0  # rad/s
    GOAL_TOLERANCE = 0.1  # m

    # PID参数
    PID_KP = 0.8
    PID_KI = 0.5
    PID_KD = 0.1

    # 串口配置
    SERIAL_PORT = '/dev/ttyUSB0'
    SERIAL_BAUDRATE = 115200

    # 硬件参数
    WHEEL_RADIUS = 0.0325  # m
    WHEEL_BASE = 0.2  # m
    TICKS_PER_REVOLUTION = 20

class DevelopmentConfig(Config):
    DEBUG = True
    SERIAL_PORT = '/dev/ttyUSB0'

class ProductionConfig(Config):
    DEBUG = False
    SERIAL_PORT = '/dev/ttyACM0'

config = {
    'development': DevelopmentConfig,
    'production': ProductionConfig,
    'default': DevelopmentConfig
}
```

## 5. 日志和调试

### 5.1 日志系统
```python
import logging
import os
from datetime import datetime

def setup_logger(name, log_file, level=logging.INFO):
    """设置日志记录器"""
    formatter = logging.Formatter(
        '%(asctime)s - %(name)s - %(levelname)s - %(message)s')

    handler = logging.FileHandler(log_file)
    handler.setFormatter(formatter)

    logger = logging.getLogger(name)
    logger.setLevel(level)
    logger.addHandler(handler)

    return logger

# 创建日志目录
log_dir = 'logs'
if not os.path.exists(log_dir):
    os.makedirs(log_dir)

# 设置各模块日志
vision_logger = setup_logger('vision', f'{log_dir}/vision.log')
navigation_logger = setup_logger('navigation', f'{log_dir}/navigation.log')
motion_logger = setup_logger('motion', f'{log_dir}/motion.log')
```

### 5.2 性能监控
```python
class PerformanceMonitor:
    """性能监控器"""

    def __init__(self):
        self.start_time = time.time()
        self.frame_count = 0
        self.loop_times = []

    def update_loop_time(self, loop_time):
        """更新循环时间"""
        self.loop_times.append(loop_time)
        if len(self.loop_times) > 100:
            self.loop_times.pop(0)

    def get_fps(self):
        """获取帧率"""
        elapsed = time.time() - self.start_time
        return self.frame_count / max(elapsed, 0.01)

    def get_average_loop_time(self):
        """获取平均循环时间"""
        return sum(self.loop_times) / len(self.loop_times) if self.loop_times else 0
```

## 6. 测试框架

### 6.1 单元测试
```python
import unittest
import cv2
import numpy as np

class TestBallDetector(unittest.TestCase):
    """球体检测器测试"""

    def setUp(self):
        self.detector = BallDetector()

    def test_white_ball_detection(self):
        """测试白球检测"""
        # 创建测试图像
        test_image = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.circle(test_image, (320, 240), 50, (255, 255, 255), -1)

        balls = self.detector.detect_balls(test_image)

        self.assertGreater(len(balls), 0)
        self.assertEqual(balls[0]['color'], 'white')

    def test_distance_estimation(self):
        """测试距离估算"""
        # 已知半径的距离估算
        pixel_radius = 50
        distance = self.detector.estimate_distance(pixel_radius)

        self.assertGreater(distance, 0)
        self.assertLess(distance, 5)  # 应该在合理范围内

if __name__ == '__main__':
    unittest.main()
```

## 7. 部署和更新

### 7.1 自动启动脚本
```bash
#!/bin/bash
# startup.sh

# 激活虚拟环境
source /home/pi/venv/bin/activate

# 设置工作目录
cd /home/pi/pingpang_collector

# 启动主程序
python main.py >> logs/startup.log 2>&1 &

# 保存PID
echo $! > robot.pid

echo "Robot started with PID: $(cat robot.pid)"
```

### 7.2 系统服务配置
```ini
# /etc/systemd/system/robot-collector.service
[Unit]
Description=Table Tennis Ball Collector
After=network.target

[Service]
User=pi
WorkingDirectory=/home/pi/pingpang_collector
ExecStart=/home/pi/venv/bin/python main.py
Restart=always
RestartSec=10

[Install]
WantedBy=multi-user.target
```

这个软件架构文档提供了完整的软件设计方案，包括各模块的详细实现、通信协议、配置管理和测试框架。您可以根据实际需求调整参数和算法实现。