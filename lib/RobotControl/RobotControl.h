#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include <Arduino.h>
#include <ServoTimer2.h>

// --- 引脚与传感器 ---
extern ServoTimer2 m05_servo[4];   // M05 舵机驱动四轮 (LF, LB, RF, RB)
extern int Car_DC_Motor_Pin[4];    // 舵机引脚 {7,11,8,12}
extern int Gray_SensorPin[4];      // 灰度传感器 {A0, A4, A2}
extern int motor_num;              // 电机数量 = 4
extern int Car_Head_Gray_SensorPin_Num; // 灰度传感器数量 = 3

// --- 运动方向枚举 ---
enum { Forward = 1, Back, Left, Right, Stop };

// --- 核心函数 ---
void Motor_Sensor_Init();
void Motor_begin();
void Automatic_Tracking();
void Car_Move(int Mode, int LeftSpeed, int RightSpeed);

#endif // ROBOT_CONTROL_H
