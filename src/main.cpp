#include <Arduino.h>
#include <SoftwareSerial.h>
#include "RobotControl.h"
#include "ManipulatorControl.h"
#include "MaixCamProtocol.h"

// --- 视觉触发参数 ---
const int X_TARGET = 100;               // 中心点坐标
const int X_TOLERANCE = 15;             // 坐标容差
const unsigned long ACTION_COOLDOWN_MS = 3000; // 动作冷却(ms)

ManipulatorControl manipulator(ARM_SERVO_PIN, CLAW_SERVO_PIN);
MaixCamProtocol maixcam;
SoftwareSerial maixSerial(MAIXCAM_RX_PIN, MAIXCAM_TX_PIN);

unsigned long last_action_ms = 0;
int last_centerX = 0;

void begin(){
  manipulator.ArmresetPose();
  delay(1000);
  Car_Move(Back, 200, 200);
  delay(250);
  Car_Move(Stop, 0, 0);
  manipulator.ClawresetPose();
  delay(1000);
  manipulator.ArmresetPose1();
  delay(1000);
  Car_Move(Forward, 160, 200);
  delay(1000);
  manipulator.ArmresetPose2();
  delay(1000);
  Car_Move(Forward, 160, 200);
  delay(7000);
  Car_Move(Stop, 0, 0);
}

void setup()
{
  delay(1500);
  Serial.begin(9600);
  maixSerial.begin(9600);
  Motor_Sensor_Init();
  manipulator.begin();
  begin();
  Serial.println("<READY>");
}

void loop()
{
  unsigned long now = millis();
  manipulator.update(now);

  // 读取 MaixCam 报文
  if (!manipulator.isBusy()) {
    MaixCamPacket packet;
    MaixCamParseResult result = maixcam.readPacket(maixSerial, packet);
      if (result == MAIXCAM_VALID_PACKET) {
      last_centerX = packet.centerX;
      // 收到有效数据包时立即打印 x 坐标
      Serial.print("[CAM] classId=");
      Serial.print(packet.classId);
      Serial.print(" centerX=");
      Serial.println(packet.centerX);
      // 三角形在正中央（容差范围内）→ 立即触发
      if (abs(packet.centerX - X_TARGET) <= X_TOLERANCE && (now - last_action_ms) >= ACTION_COOLDOWN_MS) {
        if (manipulator.startGrabSequence(now)) {
          last_action_ms = now;
        }
      }
    }
  } else {
    // 机械臂动作中，丢弃视觉数据（打印被丢弃的数据）
    MaixCamPacket dump;
    while (maixcam.readPacket(maixSerial, dump) != MAIXCAM_NO_DATA) {
      Serial.print("[DROP] centerX=");
      Serial.println(dump.centerX);
    }
  }

  // 循迹（每次 loop 必须调用）
  Automatic_Tracking();

  // 每50ms刷新一次爪子位置（约每秒20次），防止供电波动导致舵机丢位
  static unsigned long last_claw_refresh = 0;
  if (now - last_claw_refresh >= 50) {
    last_claw_refresh = now;
    manipulator.refreshClaw();
  }

  // // 每秒打印一次完整诊断信息
  // static unsigned long last_debug_ms = 0;
  // if (now - last_debug_ms >= 1000) {
  //   last_debug_ms = now;
  //   Serial.print("t=");
  //   Serial.print(now / 1000);
  //   Serial.print("s");
  //   Serial.print(" X=");
  //   Serial.print(last_centerX);
  //   // manipulator.printDebug();
  //   Serial.println();
  // }

  delay(2);
}
