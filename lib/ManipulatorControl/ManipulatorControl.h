#ifndef MANIPULATOR_CONTROL_H
#define MANIPULATOR_CONTROL_H

#include <Arduino.h>
#include <ServoTimer2.h>

const int ARM_SERVO_PIN = 4;
const int CLAW_SERVO_PIN = 3;

// 机械臂+爪子动作控制：初始化、回零、抓取动作序列
class ManipulatorControl {
public:
  ManipulatorControl(int armPin, int clawPin);
  // 绑定舵机引脚并进入初始姿态
  void begin();
  // 手动回到初始姿态（爪子闭合，机械臂回中位）
  void ArmresetPose();
  void ArmresetPose1();
  void ArmresetPose2();
  void ClawresetPose();
  // 旧接口：阻塞式执行一次完整动作（建议优先使用 start/update）
  void runGrabSequence();
  // 新接口：非阻塞启动动作，返回 false 表示当前忙碌无法重入
  bool startGrabSequence(unsigned long nowMs);
  // 在 loop 中持续调用，驱动动作状态机前进
  void update(unsigned long nowMs);
  // true 表示动作执行中，此时可屏蔽视觉触发
  bool isBusy() const;
  // 重新发送爪子当前位置到舵机（定期刷新防止丢位）
  void refreshClaw();
  // 串口打印内部状态（调试用）
  void printDebug();

private:
  ServoTimer2 armServo;
  ServoTimer2 clawServo;

  int armPin;
  int clawPin;

  // 角度参数统一放在类内，后续只需改这里即可调动作
  static const int ARM_REST_ANGLE = 50;
  static const int ARM_WORK_ANGLE = 137;
  static const int CLAW_CLOSE_ANGLE = 225; 
  static const int CLAW_OPEN_ANGLE = 270;

  static const int ARM_STEP_DEG = 3;
  static const int CLAW_STEP_DEG = 3;
  static const unsigned long ARM_STEP_MS = 25;
  static const unsigned long CLAW_STEP_MS = 20;
  static const unsigned long ARM_WORK_HOLD_MS = 200;
  static const unsigned long CLAW_OPEN_HOLD_MS = 400;

  enum SequenceState {
    SEQ_IDLE = 0,
    SEQ_ARM_FORWARD,
    SEQ_ARM_HOLD,
    SEQ_CLAW_OPEN,
    SEQ_CLAW_HOLD,
    SEQ_CLAW_CLOSE,
    SEQ_ARM_BACK
  };

  SequenceState state;
  int currentArmAngle;
  int currentClawAngle;
  unsigned long lastStepMs;

  // ServoTimer2 需要脉宽(us)，这里负责角度到脉宽映射
  int angleToPulse1(int angle) const;
  int angleToPulse2(int angle) const;
  void setServoAngle1(ServoTimer2 &servo, int angle);
  void setServoAngle2(ServoTimer2 &servo, int angle);
};

#endif
