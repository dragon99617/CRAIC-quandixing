#include "RobotControl.h"

ServoTimer2 m05_servo[4];
int Car_DC_Motor_Pin[4] = {7, 11, 8, 12}; // 舵机引脚 {LF, LB, RF, RB}
int Gray_SensorPin[3] = {A0, A2, A4};     //左中右
int motor_num = 4;
int Car_Head_Gray_SensorPin_Num = 3;

// ========== PID 循迹参数 ==========
static const float TRK_KP = 0.16f;
static const float TRK_KI = 0.0f;
static const float TRK_KD = 0.0f;

static const int   TRK_BASE_SPEED = 170;
static const int   TRK_START_STRAIGHT_SPEED = 150;
static const unsigned long TRK_START_STRAIGHT_MS = 1200;
static const int   TRK_MIN_SPEED = 0;
static const int   TRK_MAX_SPEED = 255;

// ========== 循迹内部状态 ==========
static float g_trk_last_error = 0.0f;
static float g_trk_integral = 0.0f;
static unsigned long g_trk_last_ms = 0;
static int g_trk_last_turn_dir = -1;  // 默认右转（1=右, -1=左）
static bool g_trk_has_seen_line = false;
static unsigned long g_trk_start_ms = 0;

// 传感器归一化参数
static int g_sensor_min[3] = {80, 80, 80};
static int g_sensor_max[3] = {270, 270, 270};

// ========== 初始化 ==========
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
  g_trk_last_ms = 0;
  g_trk_last_turn_dir = 1;
  g_trk_has_seen_line = false;
  g_trk_start_ms = 0;
}


// ========== 归一化传感器值 ==========
static int normalize_sensor(int raw, int sensor_idx)
{
  int constrained = constrain(raw, g_sensor_min[sensor_idx], g_sensor_max[sensor_idx]);
  return map(constrained, g_sensor_min[sensor_idx], g_sensor_max[sensor_idx], 1000, 0);
}

// ========== 计算循迹误差 ==========
static float calculate_error(int left_norm, int mid_norm, int right_norm)
{
  bool mid_on_black = (mid_norm > 500);
  bool left_on_black = (left_norm > 500);
  bool right_on_black = (right_norm > 500);
  
  // 中间传感器在黑线上
  if (mid_on_black) {
    float side_diff = (float)(right_norm - left_norm);
    if (!left_on_black && !right_on_black) {
      return 0.0f;
    }
    return side_diff * 0.3f;
  }
  
  // 中间丢线，左右还能看到
  if (left_on_black || right_on_black) {
    if (left_on_black && !right_on_black) {
      return -500.0f + (float)(right_norm - left_norm);
    }
    if (!left_on_black && right_on_black) {
      return 500.0f + (float)(right_norm - left_norm);
    }
    return (float)(right_norm - left_norm) * 2.0f;
  }
  
    return (g_trk_last_turn_dir >= 0) ? 800.0f : -800.0f;
}

// ========== 循迹主函数 ==========
void Automatic_Tracking()
{
  // 1. 读取传感器
  const int left_raw  = analogRead(Gray_SensorPin[0]);
  const int mid_raw   = analogRead(Gray_SensorPin[1]);
  const int right_raw = analogRead(Gray_SensorPin[2]);
  
  // 2. 归一化
  const int left_norm  = normalize_sensor(left_raw, 0);
  const int mid_norm   = normalize_sensor(mid_raw, 1);
  const int right_norm = normalize_sensor(right_raw, 2);
  const bool line_seen = (left_norm > 500) || (mid_norm > 500) || (right_norm > 500);
  const unsigned long now_ms = millis();

  if (g_trk_start_ms == 0) {
    g_trk_start_ms = now_ms;
  }

  // Drive straight over the white start pad before the line is visible.
  if (!g_trk_has_seen_line && !line_seen &&
      (now_ms - g_trk_start_ms) < TRK_START_STRAIGHT_MS) {
    g_trk_last_error = 0.0f;
    g_trk_integral = 0.0f;
    g_trk_last_ms = now_ms;
    Car_Move(Forward, TRK_START_STRAIGHT_SPEED, TRK_START_STRAIGHT_SPEED);
    return;
  }

  // if (left_norm > 500 && mid_norm > 500 && right_norm < 500) {
  // Car_Move(Left, 180, 180);
  // delay(300);
  // return;
  // }//加入，左转

  if (line_seen && !g_trk_has_seen_line) {
    g_trk_last_error = 0.0f;
    g_trk_integral = 0.0f;
    g_trk_has_seen_line = true;
  }
  
  // 3. 计算误差
  float error = calculate_error(left_norm, mid_norm, right_norm);
  
  // 4. 更新转向记录
  if (abs((int)error) > 50) {
    g_trk_last_turn_dir = (error > 0) ? 1 : -1;
  }
  
  // 5. 计算dt
  float dt = 0.02f;
  if (g_trk_last_ms != 0) {
    dt = (float)(now_ms - g_trk_last_ms) / 1000.0f;
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.05f) dt = 0.05f;
  }
  g_trk_last_ms = now_ms;
  
  // 6. PID计算
  float p_term = TRK_KP * error;
  
  g_trk_integral += error * dt;
  if (g_trk_integral > 200.0f) g_trk_integral = 200.0f;
  if (g_trk_integral < -200.0f) g_trk_integral = -200.0f;
  float i_term = TRK_KI * g_trk_integral;
  
  float d_term = 0.0f;
  if (dt > 0.001f) {
    float derivative = (error - g_trk_last_error) / dt;
    d_term = TRK_KD * derivative;
  }
  g_trk_last_error = error;

  // float d_term = 0.0f;
  // if (dt > 0.001f) {
  // float derivative = (error - g_trk_last_error) / dt;
  // d_term = TRK_KD * derivative;

  // if (d_term > 45.0f) d_term = 45.0f;
  // if (d_term < -45.0f) d_term = -45.0f;
  // }
  // g_trk_last_error = error;//替换上面的部分
  
  float correction = p_term + i_term + d_term;
  if (correction > 255.0f) correction = 255.0f;
  if (correction < -255.0f) correction = -255.0f;
  
  // 7. 差速合成
  int left_speed  = (int)(TRK_BASE_SPEED + correction);
  int right_speed = (int)(TRK_BASE_SPEED - correction);
  left_speed  = constrain(left_speed,  TRK_MIN_SPEED, TRK_MAX_SPEED);
  right_speed = constrain(right_speed, TRK_MIN_SPEED, TRK_MAX_SPEED);
  
  Car_Move(Forward, left_speed, right_speed);
}

void Car_Move(int Mode, int LeftSpeed, int RightSpeed)
{
  int Left_F  = map(LeftSpeed,  0, 255, 1500, 500);
  int Right_F = map(RightSpeed, 0, 255, 1500, 2500);
  int Left_B  = map(LeftSpeed,  0, 255, 1500, 2500);
  int Right_B = map(RightSpeed, 0, 255, 1500, 500);

  switch (Mode) {
    case Forward:
      m05_servo[0].write(Left_F);  m05_servo[1].write(Left_F);
      m05_servo[2].write(Right_F); m05_servo[3].write(Right_F);
      break;
    case Back:
      m05_servo[0].write(Left_B);  m05_servo[1].write(Left_B);
      m05_servo[2].write(Right_B); m05_servo[3].write(Right_B);
      break;
    case Left:
      m05_servo[0].write(Left_B);  m05_servo[1].write(Left_B);
      m05_servo[2].write(Right_F); m05_servo[3].write(Right_F);
      break;
    case Right:
      m05_servo[0].write(Left_F);  m05_servo[1].write(Left_F);
      m05_servo[2].write(Right_B); m05_servo[3].write(Right_B);
      break;
    case Stop:
      m05_servo[0].write(1500); m05_servo[1].write(1500);
      m05_servo[2].write(1500); m05_servo[3].write(1500);
      break;
    default: break;
  }
}
