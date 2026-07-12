# CRAIC 智能循迹搬运车

这是一个基于 Arduino Uno 和 PlatformIO 的智能小车项目。小车通过三路灰度传感器循迹，接收 MaixCam 发送的目标识别结果，并在目标进入指定位置后驱动机械臂完成抓取动作。

## 主要功能

- 三路灰度传感器自动循迹
- 四路连续旋转舵机驱动车轮
- MaixCam 串口数据解析与目标位置判断
- 双舵机机械臂和夹爪控制
- 非阻塞抓取动作状态机
- 灰度传感器调试模式

## 硬件与开发环境

- Arduino Uno
- MaixCam 视觉模块
- 3 路灰度传感器
- 4 个车轮驱动舵机
- 机械臂舵机与夹爪舵机
- PlatformIO
- Arduino Framework
- `ServoTimer2` 库

## 项目结构

```text
.
├── platformio.ini
├── src/
│   └── main.cpp
└── lib/
    ├── MaixCamProtocol/       # MaixCam 串口协议解析
    ├── ManipulatorControl/    # 机械臂与夹爪控制
    └── RobotControl/          # 电机、灰度传感器与循迹控制
```

## 编译与烧录

安装 PlatformIO 后，在项目根目录执行：

```bash
pio run
pio run --target upload
```

串口监视器波特率为 `9600`：

```bash
pio device monitor --baud 9600
```

## MaixCam 通信格式

MaixCam 通过软件串口向 Arduino 发送一行一帧的数据：

```text
class_id,center_x\n
```

程序会检查目标类别和横向中心坐标。当目标进入设定容差范围并且冷却时间结束后，启动一次抓取动作。

主要识别参数位于 `src/main.cpp`：

- `X_TARGET`：目标横向中心位置
- `X_TOLERANCE`：允许的位置误差
- `ACTION_COOLDOWN_MS`：两次抓取之间的冷却时间
- `TARGET_CLASS_ID`：目标类别

## 调试灰度传感器

将 `src/main.cpp` 中的 `GRAY_DEBUG_ONLY` 改为 `true` 后重新烧录。此模式会停止小车，并通过串口周期性输出左、中、右三路灰度传感器的原始值，便于标定循迹阈值。

## 注意事项

- 烧录前请核对各舵机、传感器和 MaixCam 的接线及引脚定义。
- 首次运行建议架空车轮，确认电机方向和机械臂动作范围后再落地测试。
- 不同舵机的脉宽和机械限位可能不同，请逐步调整角度参数，避免堵转或碰撞。
