# 软件开发指南

## 目录结构

```
software/
├── main.py                 # 主程序入口
├── config/
│   ├── default.ini         # 默认配置文件
│   ├── development.ini     # 开发环境配置
│   └── production.ini      # 生产环境配置
├── src/                    # 源代码目录
│   ├── __init__.py
│   ├── config.py           # 配置管理
│   ├── vision/             # 计算机视觉模块
│   ├── navigation/         # 导航规划模块
│   ├── motion/             # 运动控制模块
│   ├── state/              # 状态管理模块
│   └── utils/              # 工具函数
├── tests/                  # 测试代码
│   ├── test_vision.py
│   ├── test_navigation.py
│   └── test_motion.py
├── data/                   # 数据文件目录
├── logs/                   # 日志文件目录
└── web/                    # Web界面文件
```

## 快速开始

### 1. 环境准备

```bash
# 安装Python依赖
pip install -r requirements.txt

# 创建必要目录
mkdir -p data logs
```

### 2. 配置文件设置

复制并修改配置文件：

```bash
cp config/default.ini config/local.ini
# 根据实际硬件修改config/local.ini
```

### 3. 运行程序

```bash
# 使用默认配置运行
python3 main.py

# 使用自定义配置
python3 main.py --config config/local.ini

# 详细输出模式
python3 main.py --verbose

# 测试模式
python3 main.py --test
```

## 模块说明

### 计算机视觉模块 (src/vision/)

负责图像采集和乒乓球检测：

- `ball_detector.py` - 球体检测器
- `camera_manager.py` - 摄像头管理
- `image_processor.py` - 图像处理工具

### 导航模块 (src/navigation/)

负责路径规划和运动控制：

- `navigation_planner.py` - 路径规划器
- `path_planner.py` - A*算法实现
- `occupancy_map.py` - 占用地图管理

### 运动控制模块 (src/motion/)

负责与Arduino通信和电机控制：

- `motor_controller.py` - 电机控制器
- `serial_communicator.py` - 串口通信
- `sensor_reader.py` - 传感器数据读取

### 状态管理模块 (src/state/)

负责系统状态管理：

- `state_machine.py` - 状态机实现
- `robot_states.py` - 状态定义

### 工具模块 (src/utils/)

提供通用工具函数：

- `logger.py` - 日志管理
- `performance_monitor.py` - 性能监控
- `config_manager.py` - 配置管理

## 开发指南

### 添加新功能

1. 在相应模块目录下创建新文件
2. 实现功能类或函数
3. 在tests目录下添加单元测试
4. 更新文档

### 调试技巧

```python
# 启用详细日志
import logging
logging.getLogger().setLevel(logging.DEBUG)

# 使用断点调试
import pdb; pdb.set_trace()

# 性能分析
import cProfile
cProfile.run('your_function()')
```

### 测试

```bash
# 运行所有测试
python3 -m pytest tests/

# 运行特定测试
python3 -m pytest tests/test_vision.py

# 生成覆盖率报告
python3 -m pytest --cov=src tests/
```

## 部署

### 系统服务配置

```bash
# 复制服务文件
sudo cp robot-collector.service /etc/systemd/system/

# 启用服务
sudo systemctl enable robot-collector.service

# 启动服务
sudo systemctl start robot-collector

# 查看状态
sudo systemctl status robot-collector
```

### 自动启动脚本

```bash
#!/bin/bash
# startup.sh

# 激活虚拟环境
source /home/pi/venv/bin/activate

# 设置工作目录
cd /home/pi/pingpang_collector

# 启动程序
python3 main.py --config config/production.ini

echo "Robot started"
```

## API文档

### REST API接口

- `GET /api/status` - 获取系统状态
- `POST /api/control` - 控制机器人
- `GET /api/camera` - 获取摄像头图像
- `GET /api/statistics` - 获取统计信息

### 串口通信协议

#### 命令格式
```
<CMD:参数1,参数2,...>\n
```

#### 响应格式
```
<RES:状态,数据>\n
```

## 故障排除

### 常见问题

1. **摄像头无法打开**
   - 检查摄像头连接
   - 确认摄像头权限设置
   - 检查CSI排线是否松动

2. **Arduino连接失败**
   - 检查串口权限：`sudo usermod -a -G dialout $USER`
   - 确认串口号：`ls /dev/tty*`
   - 检查USB线连接

3. **电机不转动**
   - 检查Arduino程序是否正常运行
   - 测量电机驱动器电源
   - 检查电机连接线

### 日志分析

查看详细日志：
```bash
tail -f logs/robot_main.log
tail -f logs/robot_vision.log
```

## 性能优化

### 图像处理优化
- 降低图像分辨率
- 减少处理频率
- 使用ROI（感兴趣区域）
- 启用GPU加速（可选）

### 系统优化
- 增加交换空间
- 超频树莓派CPU
- 优化PID参数
- 减少不必要的日志输出

## 版本控制

### Git工作流

```bash
# 创建功能分支
git checkout -b feature/new-feature

# 提交更改
git add .
git commit -m "Add new feature"

# 推送分支
git push origin feature/new-feature

# 合并到主分支
git checkout main
git merge feature/new-feature
```

### 代码规范

- 使用PEP 8代码风格
- 添加类型注解
- 编写文档字符串
- 保持代码简洁

## 贡献指南

1. Fork项目仓库
2. 创建功能分支
3. 提交更改
4. 创建Pull Request
5. 等待代码审查

## 许可证

本项目采用MIT许可证，详见LICENSE文件。