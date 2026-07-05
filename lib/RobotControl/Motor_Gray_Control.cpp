#include "RobotControl.h"

ServoTimer2 m05_servo[4];
int Car_DC_Motor_Pin[4] = {7, 11, 8, 12}; // {LF, LB, RF, RB}
int Gray_SensorPin[4] = {A0, A2, A4, A3}; // left, middle, right, A3 trigger
int motor_num = 4;
int Car_Head_Gray_SensorPin_Num = 4;

// Tracking PID parameters. Keep KI at 0 while tuning line following.
static const float TRK_KP = 0.15f;
static const float TRK_KI = 0.0f;
static const float TRK_KD = 0.0015f;

static const int TRK_BASE_SPEED = 135;
static const int TRK_MIN_SPEED = 0;
static const int TRK_MAX_SPEED = 230;
static const int TRK_LINE_THRESHOLD = 500;
static const float TRK_D_LIMIT = 45.0f;
static const float TRK_CORRECTION_LIMIT = 120.0f;
static const unsigned long TRK_FORCE_LEFT_AFTER_MS = 400;


static float g_trk_last_error = 0.0f;
static float g_trk_integral = 0.0f;
static float g_trk_derivative = 0.0f;
static unsigned long g_trk_last_ms = 0;
static int g_trk_last_turn_dir = -1;
static bool g_trk_has_seen_line = false;
static unsigned long g_trk_all_white_start_ms = 0;
static unsigned long g_trk_all_white_time_ms = 0;

static int g_sensor_min[4] = {150, 150, 100, 80};
static int g_sensor_max[4] = {600, 600, 370, 270};

void Motor_Sensor_Init()
{
  for (int i = 0; i < Car_Head_Gray_SensorPin_Num; i++) {
    pinMode(Gray_SensorPin[i], INPUT);
    delay(20);
  }

  for (int i = 0; i < motor_num; i++) {
    m05_servo[i].attach(Car_DC_Motor_Pin[i]);
    m05_servo[i].write(1500);
    delay(20);
  }

  g_trk_last_error = 0.0f;
  g_trk_integral = 0.0f;
  g_trk_derivative = 0.0f;
  g_trk_last_ms = 0;
  g_trk_last_turn_dir = -1;
  g_trk_has_seen_line = false;
  g_trk_all_white_start_ms = 0;
  g_trk_all_white_time_ms = 0;
}

static int normalize_sensor(int raw, int sensor_idx)
{
  int constrained = constrain(raw, g_sensor_min[sensor_idx], g_sensor_max[sensor_idx]);
  return map(constrained, g_sensor_min[sensor_idx], g_sensor_max[sensor_idx], 1000, 0);
}

static float calculate_error(int left_norm, int mid_norm, int right_norm, unsigned long all_white_time_ms)
{
  const int strongest = max(left_norm, max(mid_norm, right_norm));
  const int total = left_norm + mid_norm + right_norm;

  // Weighted position: left=-1000, middle=0, right=1000.
  if (strongest > TRK_LINE_THRESHOLD && total > 0) {
    return ((float)(right_norm - left_norm) * 1000.0f) / (float)total;
  }

  if (all_white_time_ms < TRK_FORCE_LEFT_AFTER_MS) {
    return (g_trk_last_turn_dir == 1) ? 900.0f : -900.0f;
  }

  return 900.0f;
}

void Automatic_Tracking()
{
  const int a3_raw = analogRead(Gray_SensorPin[3]);
  const int a3_norm = normalize_sensor(a3_raw, 3);
  if (a3_norm > 500) {
    unsigned long turn_start = millis();
    while (millis() - turn_start < 1000) {
      Car_Move(Back, 180, 180);
      delay(700);
      Car_Move(Left, 150, 180);
      delay(700);
      Car_Move(Forward, 180, 180);
      delay(500);
    }
    return;
  }

  const int left_raw = analogRead(Gray_SensorPin[0]);
  const int mid_raw = analogRead(Gray_SensorPin[1]);
  const int right_raw = analogRead(Gray_SensorPin[2]);

  const int left_norm = normalize_sensor(left_raw, 0);
  const int mid_norm = normalize_sensor(mid_raw, 1);
  const int right_norm = normalize_sensor(right_raw, 2);
  const bool line_seen = (left_norm > TRK_LINE_THRESHOLD) ||
                         (mid_norm > TRK_LINE_THRESHOLD) ||
                         (right_norm > TRK_LINE_THRESHOLD);
  const unsigned long now_ms = millis();


  if (line_seen && !g_trk_has_seen_line) {
    g_trk_last_error = 0.0f;
    g_trk_integral = 0.0f;
    g_trk_derivative = 0.0f;
    g_trk_has_seen_line = true;
  }

  if (line_seen) {
    g_trk_all_white_start_ms = 0;
    g_trk_all_white_time_ms = 0;
  } else if (g_trk_has_seen_line) {
    if (g_trk_all_white_start_ms == 0) {
      g_trk_all_white_start_ms = now_ms;
    }
    g_trk_all_white_time_ms = now_ms - g_trk_all_white_start_ms;
  } else {
    g_trk_all_white_start_ms = 0;
    g_trk_all_white_time_ms = 0;
  }

  float error = calculate_error(left_norm, mid_norm, right_norm, g_trk_all_white_time_ms);

  if (line_seen && abs((int)error) > 50) {
    g_trk_last_turn_dir = (error > 0) ? 1 : -1;
  }

  float dt = 0.02f;
  if (g_trk_last_ms != 0) {
    dt = (float)(now_ms - g_trk_last_ms) / 1000.0f;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.05f) dt = 0.05f;
  }
  g_trk_last_ms = now_ms;

  float p_term = TRK_KP * error;

  g_trk_integral += error * dt;
  if (g_trk_integral > 200.0f) g_trk_integral = 200.0f;
  if (g_trk_integral < -200.0f) g_trk_integral = -200.0f;
  float i_term = TRK_KI * g_trk_integral;

  float d_term = 0.0f;
  if (dt > 0.001f) {
    float derivative = (error - g_trk_last_error) / dt;
    g_trk_derivative = 0.65f * g_trk_derivative + 0.35f * derivative;
    d_term = TRK_KD * g_trk_derivative;
    if (d_term > TRK_D_LIMIT) d_term = TRK_D_LIMIT;
    if (d_term < -TRK_D_LIMIT) d_term = -TRK_D_LIMIT;
  }
  g_trk_last_error = error;

  float correction = p_term + i_term + d_term;
  if (correction > TRK_CORRECTION_LIMIT) correction = TRK_CORRECTION_LIMIT;
  if (correction < -TRK_CORRECTION_LIMIT) correction = -TRK_CORRECTION_LIMIT;

  int left_speed = (int)(TRK_BASE_SPEED + correction);
  int right_speed = (int)(TRK_BASE_SPEED - correction);
  left_speed = constrain(left_speed, TRK_MIN_SPEED, TRK_MAX_SPEED);
  right_speed = constrain(right_speed, TRK_MIN_SPEED, TRK_MAX_SPEED);


  Car_Move(Forward, left_speed, right_speed);
}

void Car_Move(int Mode, int LeftSpeed, int RightSpeed)
{
  int Left_F = map(LeftSpeed, 0, 255, 1500, 500);
  int Right_F = map(RightSpeed, 0, 255, 1500, 2500);
  int Left_B = map(LeftSpeed, 0, 255, 1500, 2500);
  int Right_B = map(RightSpeed, 0, 255, 1500, 500);

  switch (Mode) {
    case Forward:
      m05_servo[0].write(Left_F);
      m05_servo[1].write(Left_F);
      m05_servo[2].write(Right_F);
      m05_servo[3].write(Right_F);
      break;
    case Back:
      m05_servo[0].write(Left_B);
      m05_servo[1].write(Left_B);
      m05_servo[2].write(Right_B);
      m05_servo[3].write(Right_B);
      break;
    case Left:
      m05_servo[0].write(Left_B);
      m05_servo[1].write(Left_B);
      m05_servo[2].write(Right_F);
      m05_servo[3].write(Right_F);
      break;
    case Right:
      m05_servo[0].write(Left_F);
      m05_servo[1].write(Left_F);
      m05_servo[2].write(Right_B);
      m05_servo[3].write(Right_B);
      break;
    case Stop:
      m05_servo[0].write(1500);
      m05_servo[1].write(1500);
      m05_servo[2].write(1500);
      m05_servo[3].write(1500);
      break;
    default:
      break;
  }
}
