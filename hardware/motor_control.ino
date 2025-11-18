/*
 * 乒乓球收集机器人 - Arduino电机控制程序
 * Table Tennis Ball Collector - Arduino Motor Control Program
 *
 * 功能:
 * - 控制两个直流驱动电机
 * - 读取编码器反馈
 * - 控制收集机构电机
 * - 读取超声波传感器
 * - 与Raspberry Pi串口通信
 *
 * 作者: [作者名]
 * 日期: 2024-01-15
 * 版本: 1.0.0
 */

#include <PID_v1.h>
#include <Encoder.h>

// ==================== 配置参数 ====================

// 电机引脚定义
#define LEFT_MOTOR_PWM     5
#define LEFT_MOTOR_DIR1    7
#define LEFT_MOTOR_DIR2    8
#define RIGHT_MOTOR_PWM    6
#define RIGHT_MOTOR_DIR1   9
#define RIGHT_MOTOR_DIR2   10

// 编码器引脚定义
#define LEFT_ENCODER_A     2  // 外部中断0
#define LEFT_ENCODER_B     3  // 外部中断1
#define RIGHT_ENCODER_A    4
#define RIGHT_ENCODER_B    11

// 收集机构控制
#define COLLECT_MOTOR_PWM  12
#define COLLECT_MOTOR_DIR1 A0
#define COLLECT_MOTOR_DIR2 A1

// 超声波传感器引脚
#define FRONT_ULTRASONIC_TRIG  A2
#define FRONT_ULTRASONIC_ECHO  A3
#define LEFT_ULTRASONIC_TRIG   A4
#define LEFT_ULTRASONIC_ECHO   A5
#define RIGHT_ULTRASONIC_TRIG  2  // 复用引脚
#define RIGHT_ULTRASONIC_ECHO  3
#define BACK_ULTRASONIC_TRIG   A6
#define BACK_ULTRASONIC_ECHO   A7

// 指示LED
#define STATUS_LED         13

// 硬件参数
const int TICKS_PER_REVOLUTION = 20;     // 编码器线数
const double WHEEL_RADIUS = 0.0325;      // 轮子半径 (m)
const double WHEEL_BASE = 0.2;           // 轮距 (m)
const double MAX_VOLTAGE = 12.0;         // 最大电压 (V)

// PID参数
double KP = 0.8, KI = 0.5, KD = 0.1;

// 控制参数
const int CONTROL_FREQUENCY = 10;        // 控制频率 (Hz)
const int PWM_MAX = 255;                 // 最大PWM值
const double MAX_LINEAR_SPEED = 0.5;     // 最大线速度 (m/s)
const double MAX_ANGULAR_SPEED = 1.0;    // 最大角速度 (rad/s)

// ==================== 全局变量 ====================

// PID控制器
PID leftPID(&leftInput, &leftOutput, &leftSetpoint, KP, KI, KD, DIRECT);
PID rightPID(&rightInput, &rightOutput, &rightSetpoint, KP, KI, KD, DIRECT);

// 编码器对象
Encoder leftEncoder(LEFT_ENCODER_A, LEFT_ENCODER_B);
Encoder rightEncoder(RIGHT_ENCODER_A, RIGHT_ENCODER_B);

// PID变量
double leftInput = 0, leftOutput = 0, leftSetpoint = 0;
double rightInput = 0, rightOutput = 0, rightSetpoint = 0;

// 系统状态
volatile bool collectEnabled = false;
volatile bool systemReady = false;
unsigned long lastUpdateTime = 0;

// 串口通信
String inputCommand = "";
bool commandComplete = false;

// 传感器数据
float frontDistance = 0.0;
float leftDistance = 0.0;
float rightDistance = 0.0;
float backDistance = 0.0;

// 电池电压
float batteryVoltage = 7.4;

// 统计数据
unsigned long totalLeftTicks = 0;
unsigned long totalRightTicks = 0;
unsigned long loopCount = 0;

// ==================== 初始化函数 ====================

void setup() {
  // 初始化串口
  Serial.begin(115200);
  while (!Serial) {
    ; // 等待串口连接
  }

  // 初始化引脚
  initializePins();

  // 初始化PID控制器
  initializePID();

  // 初始化编码器
  initializeEncoders();

  // 系统自检
  performSystemCheck();

  // 输出就绪信息
  Serial.println("READY:Motor controller initialized");
  Serial.println("VERSION:1.0.0");

  systemReady = true;
  blinkStatusLED(3, 200); // 闪烁3次表示就绪
}

void initializePins() {
  // 电机引脚
  pinMode(LEFT_MOTOR_PWM, OUTPUT);
  pinMode(LEFT_MOTOR_DIR1, OUTPUT);
  pinMode(LEFT_MOTOR_DIR2, OUTPUT);
  pinMode(RIGHT_MOTOR_PWM, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR1, OUTPUT);
  pinMode(RIGHT_MOTOR_DIR2, OUTPUT);

  // 收集机构引脚
  pinMode(COLLECT_MOTOR_PWM, OUTPUT);
  pinMode(COLLECT_MOTOR_DIR1, OUTPUT);
  pinMode(COLLECT_MOTOR_DIR2, OUTPUT);

  // 超声波传感器引脚
  pinMode(FRONT_ULTRASONIC_TRIG, OUTPUT);
  pinMode(FRONT_ULTRASONIC_ECHO, INPUT);
  pinMode(LEFT_ULTRASONIC_TRIG, OUTPUT);
  pinMode(LEFT_ULTRASONIC_ECHO, INPUT);
  pinMode(RIGHT_ULTRASONIC_TRIG, OUTPUT);
  pinMode(RIGHT_ULTRASONIC_ECHO, INPUT);
  pinMode(BACK_ULTRASONIC_TRIG, OUTPUT);
  pinMode(BACK_ULTRASONIC_ECHO, INPUT);

  // 状态LED
  pinMode(STATUS_LED, OUTPUT);

  // 初始状态设置
  stopAllMotors();
}

void initializePID() {
  leftPID.SetMode(AUTOMATIC);
  leftPID.SetOutputLimits(-PWM_MAX, PWM_MAX);
  leftPID.SetSampleTime(1000 / CONTROL_FREQUENCY);

  rightPID.SetMode(AUTOMATIC);
  rightPID.SetOutputLimits(-PWM_MAX, PWM_MAX);
  rightPID.SetSampleTime(1000 / CONTROL_FREQUENCY);
}

void initializeEncoders() {
  // 重置编码器计数
  leftEncoder.write(0);
  rightEncoder.write(0);
}

void performSystemCheck() {
  Serial.println("CHECK:Starting system check...");

  // 检查电机
  testMotors();

  // 检查传感器
  testSensors();

  // 检查电池电压
  checkBatteryVoltage();

  Serial.println("CHECK:System check completed");
}

// ==================== 主循环 ====================

void loop() {
  unsigned long currentTime = millis();

  // 控制频率控制
  if (currentTime - lastUpdateTime >= (1000 / CONTROL_FREQUENCY)) {
    lastUpdateTime = currentTime;

    // 主要控制循环
    mainControlLoop();
    loopCount++;
  }

  // 处理串口命令
  handleSerialCommands();

  // 读取传感器数据
  if (loopCount % 5 == 0) { // 每5个控制周期读取一次
    readSensors();
  }

  // 发送状态信息
  if (loopCount % 20 == 0) { // 每20个控制周期发送一次
    sendStatusData();
  }
}

void mainControlLoop() {
  // 读取编码器
  long leftTicks = leftEncoder.read();
  long rightTicks = rightEncoder.read();

  // 计算速度 (m/s)
  leftInput = calculateLinearSpeed(leftTicks);
  rightInput = calculateLinearSpeed(rightTicks);

  // PID控制
  leftPID.Compute();
  rightPID.Compute();

  // 电机控制
  setMotorSpeed(LEFT_MOTOR_PWM, LEFT_MOTOR_DIR1, LEFT_MOTOR_DIR2, leftOutput);
  setMotorSpeed(RIGHT_MOTOR_PWM, RIGHT_MOTOR_DIR1, RIGHT_MOTOR_DIR2, rightOutput);

  // 收集机构控制
  if (collectEnabled) {
    runCollectMotor();
  } else {
    stopCollectMotor();
  }

  // 累计编码器计数
  totalLeftTicks += abs(leftTicks);
  totalRightTicks += abs(rightTicks);

  // 重置编码器计数
  leftEncoder.write(0);
  rightEncoder.write(0);

  // 更新状态LED
  digitalWrite(STATUS_LED, (loopCount / 10) % 2);
}

// ==================== 电机控制函数 ====================

void setMotorSpeed(int pwmPin, int dir1Pin, int dir2Pin, double speed) {
  // 限制速度范围
  speed = constrain(speed, -PWM_MAX, PWM_MAX);

  // 设置方向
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

  // 设置PWM
  analogWrite(pwmPin, (int)speed);
}

void stopAllMotors() {
  leftSetpoint = 0;
  rightSetpoint = 0;
  setMotorSpeed(LEFT_MOTOR_PWM, LEFT_MOTOR_DIR1, LEFT_MOTOR_DIR2, 0);
  setMotorSpeed(RIGHT_MOTOR_PWM, RIGHT_MOTOR_DIR1, RIGHT_MOTOR_DIR2, 0);
  stopCollectMotor();
}

void runCollectMotor() {
  digitalWrite(COLLECT_MOTOR_DIR1, HIGH);
  digitalWrite(COLLECT_MOTOR_DIR2, LOW);
  analogWrite(COLLECT_MOTOR_PWM, 180); // 70% 功率
}

void stopCollectMotor() {
  digitalWrite(COLLECT_MOTOR_DIR1, LOW);
  digitalWrite(COLLECT_MOTOR_DIR2, LOW);
  analogWrite(COLLECT_MOTOR_PWM, 0);
}

// ==================== 传感器读取函数 ====================

void readSensors() {
  // 读取超声波传感器
  frontDistance = readUltrasonic(FRONT_ULTRASONIC_TRIG, FRONT_ULTRASONIC_ECHO);
  leftDistance = readUltrasonic(LEFT_ULTRASONIC_TRIG, LEFT_ULTRASONIC_ECHO);
  rightDistance = readUltrasonic(RIGHT_ULTRASONIC_TRIG, RIGHT_ULTRASONIC_ECHO);
  backDistance = readUltrasonic(BACK_ULTRASONIC_TRIG, BACK_ULTRASONIC_ECHO);

  // 读取电池电压
  batteryVoltage = readBatteryVoltage();
}

float readUltrasonic(int trigPin, int echoPin) {
  // 发送脉冲
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // 读取回波时间
  long duration = pulseIn(echoPin, HIGH, 30000); // 30ms超时

  // 计算距离 (cm)
  float distance = duration * 0.034 / 2;

  // 限制范围
  if (distance <= 0 || distance > 400) {
    return 400.0; // 无效值
  }

  return distance;
}

float readBatteryVoltage() {
  int adcValue = analogRead(A6); // 假设A6用于电池电压检测
  float voltage = adcValue * (10.0 / 1023.0); // 分压系数需要根据实际电路调整
  return voltage;
}

// ==================== 串口通信函数 ====================

void handleSerialCommands() {
  while (Serial.available()) {
    char incomingChar = (char)Serial.read();

    if (incomingChar == '\n' || incomingChar == '\r') {
      if (inputCommand.length() > 0) {
        commandComplete = true;
      }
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
  command.toUpperCase();

  if (command.startsWith("MOVE:")) {
    parseMoveCommand(command);
  } else if (command.equals("STOP")) {
    stopAllMotors();
    Serial.println("OK:Motors stopped");
  } else if (command.startsWith("COLLECT:")) {
    parseCollectCommand(command);
  } else if (command.equals("SENSOR:READ")) {
    sendSensorData();
  } else if (command.equals("STATUS:GET")) {
    sendStatusData();
  } else if (command.startsWith("PID:SET")) {
    parsePIDCommand(command);
  } else if (command.equals("RESET")) {
    systemReset();
  } else {
    Serial.println("ERROR:Unknown command");
  }
}

void parseMoveCommand(String command) {
  // 解析移动命令 MOVE:linear_speed,angular_speed
  int separator = command.indexOf(',');
  if (separator > 0) {
    String linearStr = command.substring(5, separator);
    String angularStr = command.substring(separator + 1);

    float linearSpeed = linearStr.toFloat();
    float angularSpeed = angularStr.toFloat();

    // 差速驱动转换
    float leftSpeed = linearSpeed - angularSpeed * WHEEL_BASE / 2.0;
    float rightSpeed = linearSpeed + angularSpeed * WHEEL_BASE / 2.0;

    // 设置目标速度
    leftSetpoint = constrain(leftSpeed, -MAX_LINEAR_SPEED, MAX_LINEAR_SPEED);
    rightSetpoint = constrain(rightSpeed, -MAX_LINEAR_SPEED, MAX_LINEAR_SPEED);

    Serial.print("OK:MOVE ");
    Serial.print(leftSetpoint);
    Serial.print(",");
    Serial.println(rightSetpoint);
  } else {
    Serial.println("ERROR:Invalid MOVE command format");
  }
}

void parseCollectCommand(String command) {
  // 解析收集命令 COLLECT:ON/OFF
  String state = command.substring(8);
  state.trim();

  if (state.equals("ON")) {
    collectEnabled = true;
    Serial.println("OK:Collect enabled");
  } else if (state.equals("OFF")) {
    collectEnabled = false;
    Serial.println("OK:Collect disabled");
  } else {
    Serial.println("ERROR:Invalid COLLECT command");
  }
}

void parsePIDCommand(String command) {
  // 解析PID设置命令 PID:SET:KP,KI,KD
  if (command.startsWith("PID:SET:")) {
    String params = command.substring(8);
    int firstComma = params.indexOf(',');
    int secondComma = params.indexOf(',', firstComma + 1);

    if (firstComma > 0 && secondComma > 0) {
      KP = params.substring(0, firstComma).toFloat();
      KI = params.substring(firstComma + 1, secondComma).toFloat();
      KD = params.substring(secondComma + 1).toFloat();

      // 更新PID参数
      leftPID.SetTunings(KP, KI, KD);
      rightPID.SetTunings(KP, KI, KD);

      Serial.println("OK:PID parameters updated");
    } else {
      Serial.println("ERROR:Invalid PID command format");
    }
  }
}

void sendSensorData() {
  Serial.print("SENSOR:");
  Serial.print(frontDistance);
  Serial.print(",");
  Serial.print(leftDistance);
  Serial.print(",");
  Serial.print(rightDistance);
  Serial.print(",");
  Serial.print(backDistance);
  Serial.print(",");
  Serial.println(batteryVoltage);
}

void sendStatusData() {
  Serial.print("STATUS:");
  Serial.print(leftInput);
  Serial.print(",");
  Serial.print(rightInput);
  Serial.print(",");
  Serial.print(totalLeftTicks);
  Serial.print(",");
  Serial.print(totalRightTicks);
  Serial.print(",");
  Serial.print(loopCount);
  Serial.print(",");
  Serial.println(collectEnabled ? "1" : "0");
}

// ==================== 辅助函数 ====================

double calculateLinearSpeed(long ticks) {
  // 将编码器计数转换为线速度 (m/s)
  double revolutions = (double)ticks / TICKS_PER_REVOLUTION;
  double linearDistance = revolutions * 2 * PI * WHEEL_RADIUS;
  double speed = linearDistance * CONTROL_FREQUENCY; // m/s

  return speed;
}

void testMotors() {
  Serial.println("CHECK:Testing motors...");

  // 测试左电机
  Serial.println("CHECK:Left motor forward");
  setMotorSpeed(LEFT_MOTOR_PWM, LEFT_MOTOR_DIR1, LEFT_MOTOR_DIR2, 100);
  delay(500);
  setMotorSpeed(LEFT_MOTOR_PWM, LEFT_MOTOR_DIR1, LEFT_MOTOR_DIR2, 0);

  // 测试右电机
  Serial.println("CHECK:Right motor forward");
  setMotorSpeed(RIGHT_MOTOR_PWM, RIGHT_MOTOR_DIR1, RIGHT_MOTOR_DIR2, 100);
  delay(500);
  setMotorSpeed(RIGHT_MOTOR_PWM, RIGHT_MOTOR_DIR1, RIGHT_MOTOR_DIR2, 0);

  Serial.println("CHECK:Motor test completed");
}

void testSensors() {
  Serial.println("CHECK:Testing sensors...");

  readSensors();

  Serial.print("CHECK:Ultrasonic sensors - F:");
  Serial.print(frontDistance);
  Serial.print(" L:");
  Serial.print(leftDistance);
  Serial.print(" R:");
  Serial.print(rightDistance);
  Serial.print(" B:");
  Serial.println(backDistance);

  Serial.print("CHECK:Battery voltage: ");
  Serial.println(batteryVoltage);
}

void checkBatteryVoltage() {
  if (batteryVoltage < 6.5) {
    Serial.println("WARNING:Low battery voltage");
    blinkStatusLED(5, 100);
  }
}

void blinkStatusLED(int times, int duration) {
  for (int i = 0; i < times; i++) {
    digitalWrite(STATUS_LED, HIGH);
    delay(duration);
    digitalWrite(STATUS_LED, LOW);
    delay(duration);
  }
}

void systemReset() {
  Serial.println("RESET:System resetting...");

  // 重置所有变量
  leftSetpoint = 0;
  rightSetpoint = 0;
  collectEnabled = false;
  totalLeftTicks = 0;
  totalRightTicks = 0;
  loopCount = 0;

  // 重置编码器
  leftEncoder.write(0);
  rightEncoder.write(0);

  // 停止所有电机
  stopAllMotors();

  // 闪烁LED表示重置
  blinkStatusLED(10, 50);

  Serial.println("RESET:System reset completed");
  Serial.println("READY:System ready");
}