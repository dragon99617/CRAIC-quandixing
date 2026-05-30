#include "ManipulatorControl.h"

ManipulatorControl::ManipulatorControl(int armPin, int clawPin)
    : armPin(armPin),
      clawPin(clawPin),
      state(SEQ_IDLE),
      currentArmAngle(ARM_REST_ANGLE),
      currentClawAngle(CLAW_CLOSE_ANGLE),
      lastStepMs(0) {}

void ManipulatorControl::begin() {
  armServo.attach(armPin);
  clawServo.attach(clawPin);
  state = SEQ_IDLE;
}

void ManipulatorControl::ArmresetPose() {
  currentArmAngle = ARM_REST_ANGLE;
  setServoAngle2(armServo, currentArmAngle);
  currentClawAngle = CLAW_OPEN_ANGLE;
  setServoAngle1(clawServo, currentClawAngle);
}

void ManipulatorControl::ArmresetPose1() {
  currentArmAngle = ARM_WORK_ANGLE;
  setServoAngle2(armServo, currentArmAngle);
}

void ManipulatorControl::ArmresetPose2() {
  currentArmAngle = ARM_REST_ANGLE;
  setServoAngle2(armServo, currentArmAngle);
}

void ManipulatorControl::ClawresetPose() {
  currentClawAngle = CLAW_CLOSE_ANGLE;
  setServoAngle1(clawServo, currentClawAngle);
  state = SEQ_IDLE;
}

int ManipulatorControl::angleToPulse1(int angle) const {
  angle = constrain(angle, 0, 270);
  return map(angle, 0, 270, 750, 2250);
}

int ManipulatorControl::angleToPulse2(int angle) const {
  angle = constrain(angle, 0, 270);
  return map(angle, 0, 270, 500, 2500);
}

void ManipulatorControl::setServoAngle1(ServoTimer2 &servo, int angle) {
  servo.write(angleToPulse1(angle));
}

void ManipulatorControl::setServoAngle2(ServoTimer2 &servo, int angle) {
  servo.write(angleToPulse2(angle));
}

bool ManipulatorControl::startGrabSequence(unsigned long nowMs) {
  if (state != SEQ_IDLE) {
    return false;
  }

  currentClawAngle = CLAW_CLOSE_ANGLE;
  setServoAngle1(clawServo, currentClawAngle);
  state = SEQ_ARM_FORWARD;
  lastStepMs = nowMs;
  return true;
}

void ManipulatorControl::update(unsigned long nowMs) {
  switch (state) {
    case SEQ_IDLE:
      setServoAngle1(clawServo, CLAW_CLOSE_ANGLE);
      return;

    case SEQ_ARM_FORWARD:
      if (nowMs - lastStepMs >= ARM_STEP_MS) {
        lastStepMs = nowMs;
        currentArmAngle += ARM_STEP_DEG;
        if (currentArmAngle >= ARM_WORK_ANGLE) {
          currentArmAngle = ARM_WORK_ANGLE;
          state = SEQ_ARM_HOLD;
        }
        setServoAngle2(armServo, currentArmAngle);
      }
      break;

    case SEQ_ARM_HOLD:
      if (nowMs - lastStepMs >= ARM_WORK_HOLD_MS) {
        lastStepMs = nowMs;
        state = SEQ_CLAW_OPEN;
      }
      break;

    case SEQ_CLAW_OPEN:
      if (nowMs - lastStepMs >= CLAW_STEP_MS) {
        lastStepMs = nowMs;
        currentClawAngle += CLAW_STEP_DEG;
        if (currentClawAngle >= CLAW_OPEN_ANGLE) {
          currentClawAngle = CLAW_OPEN_ANGLE;
          state = SEQ_CLAW_HOLD;
        }
        setServoAngle1(clawServo, currentClawAngle);
      }
      break;

    case SEQ_CLAW_HOLD:
      if (nowMs - lastStepMs >= CLAW_OPEN_HOLD_MS) {
        lastStepMs = nowMs;
        state = SEQ_CLAW_CLOSE;
      }
      break;

    case SEQ_CLAW_CLOSE:
      if (nowMs - lastStepMs >= CLAW_STEP_MS) {
        lastStepMs = nowMs;
        currentClawAngle -= CLAW_STEP_DEG;
        if (currentClawAngle <= CLAW_CLOSE_ANGLE) {
          currentClawAngle = CLAW_CLOSE_ANGLE;
          state = SEQ_ARM_BACK;
        }
        setServoAngle1(clawServo, currentClawAngle);
      }
      break;

    case SEQ_ARM_BACK:
      if (nowMs - lastStepMs >= ARM_STEP_MS) {
        lastStepMs = nowMs;
        currentArmAngle -= ARM_STEP_DEG;
        if (currentArmAngle <= ARM_REST_ANGLE) {
          currentArmAngle = ARM_REST_ANGLE;
          state = SEQ_IDLE;
        }
        setServoAngle2(armServo, currentArmAngle);
      }
      break;
  }
}

bool ManipulatorControl::isBusy() const {
  return state != SEQ_IDLE;
}

void ManipulatorControl::refreshClaw() {
  // 只在空闲状态且爪子应该夹紧时刷新
  if (state == SEQ_IDLE) {
    setServoAngle1(clawServo, CLAW_CLOSE_ANGLE);
  }
}

void ManipulatorControl::printDebug() {
  static const char* stateNames[] = {"IDLE", "ARM_FWD", "ARM_HOLD", "CLAW_OPEN", "CLAW_HOLD", "CLAW_CLOSE", "ARM_BACK"};
  Serial.print(" state=");
  Serial.print(stateNames[state]);
  Serial.print(" arm=");
  Serial.print(currentArmAngle);
  Serial.print(" claw=");
  Serial.print(currentClawAngle);
}

void ManipulatorControl::runGrabSequence() {
  // 兼容旧调用方式：内部通过状态机阻塞执行完整动作
  if (!startGrabSequence(millis())) {
    return;
  }
}
