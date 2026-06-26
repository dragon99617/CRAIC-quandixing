#include <Arduino.h>
#include <SoftwareSerial.h>
#include "RobotControl.h"
#include "ManipulatorControl.h"
#include "MaixCamProtocol.h"

// Vision trigger parameters.
const int X_TARGET = 100;
const int X_TOLERANCE = 15;
const unsigned long ACTION_COOLDOWN_MS = 2700;
const int TARGET_CLASS_ID = 1;

// Gray sensor debug mode: print three analog values and keep the car stopped.
const bool GRAY_DEBUG_ONLY = false;
const unsigned long GRAY_DEBUG_INTERVAL_MS = 200;

ManipulatorControl manipulator(ARM_SERVO_PIN, CLAW_SERVO_PIN);
MaixCamProtocol maixcam;
SoftwareSerial maixSerial(MAIXCAM_RX_PIN, MAIXCAM_TX_PIN);

unsigned long last_action_ms = 0;
int last_centerX = 0;

void printGraySensorDebug()
{
  const int left_raw = analogRead(Gray_SensorPin[0]);
  const int mid_raw = analogRead(Gray_SensorPin[1]);
  const int right_raw = analogRead(Gray_SensorPin[2]);

  Serial.print("L=");
  Serial.print(left_raw);
  Serial.print("\tM=");
  Serial.print(mid_raw);
  Serial.print("\tR=");
  Serial.println(right_raw);
}

void begin()
{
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
  delay(9000);
  Car_Move(Stop, 0, 0);
}

void setup()
{
  delay(1500);
  Serial.begin(9600);
  Motor_Sensor_Init();

  if (GRAY_DEBUG_ONLY) {
    Car_Move(Stop, 0, 0);
    Serial.println("<GRAY_DEBUG_READY>");
    Serial.println("L\tM\tR");
    return;
  }

  maixSerial.begin(9600);
  manipulator.begin();
  begin();
  Serial.println("<READY>");
}

void loop()
{
  unsigned long now = millis();

  if (GRAY_DEBUG_ONLY) {
    static unsigned long last_gray_debug_ms = 0;
    Car_Move(Stop, 0, 0);
    if (now - last_gray_debug_ms >= GRAY_DEBUG_INTERVAL_MS) {
      last_gray_debug_ms = now;
      printGraySensorDebug();
    }
    delay(2);
    return;
  }

  manipulator.update(now);

  if (!manipulator.isBusy()) {
    MaixCamPacket packet;
    MaixCamParseResult result = maixcam.readPacket(maixSerial, packet);
    if (result == MAIXCAM_VALID_PACKET) {
      last_centerX = packet.centerX;
      if (packet.classId == (TARGET_CLASS_ID == 1 ? 0 : 1) &&
          abs(packet.centerX - X_TARGET) <= X_TOLERANCE &&
          (now - last_action_ms) >= ACTION_COOLDOWN_MS) {
        if (manipulator.startGrabSequence(now)) {
          last_action_ms = now;
          // Serial.print("[CAM] classId=");
          // Serial.print(packet.classId);
          // Serial.print(" centerX=");
          // Serial.println(packet.centerX);
        }
      }
    }
  } else {
    MaixCamPacket dump;
    while (maixcam.readPacket(maixSerial, dump) != MAIXCAM_NO_DATA) {
    }
  }

  Automatic_Tracking();

  static unsigned long last_claw_refresh = 0;
  if (now - last_claw_refresh >= 50) {
    last_claw_refresh = now;
    manipulator.refreshClaw();
  }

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