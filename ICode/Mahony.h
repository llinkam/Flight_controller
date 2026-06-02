//
// Created by 飞行雪绒 on 2026/6/2.
//
#ifndef FLIGHT_CONTROLLER_MAHONY_H
#define FLIGHT_CONTROLLER_MAHONY_H
#include "main.h"
#include "MPU6050.h"
#include <math.h>

#define DEG_TO_RAD  0.0174533f  // 角度转弧度
#define RAD_TO_DEG  57.2958f    // 弧度转角度
#define DT          0.001f      // 采样周期 1ms
#define Kp          2.0f        // 比例增益
#define Ki          0.005f      // 积分增益

// 欧拉角结构体
typedef struct
{
    float roll;
    float pitch;
    float yaw;
} Euler_TypeDef;

extern float q1, q2, q3, q4;
extern Euler_TypeDef Euler;

void Mahony_Init(void);
void Mahony_DealData(MPU6050_Data_TypeDef *MPU6050_Data);
void Mahony_GetEuler(Euler_TypeDef *euler);

#endif //FLIGHT_CONTROLLER_MAHONY_H
