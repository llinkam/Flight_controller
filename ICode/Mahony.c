//
// Created by 飞行雪绒 on 2026/6/2.
//
#include "Mahony.h"

float q1, q2, q3, q4;
float exInt, eyInt, ezInt;
Euler_TypeDef Euler;

void Mahony_Init(void)
{
    q1 = 1.0f; q2 = 0.0f; q3 = 0.0f; q4 = 0.0f;
    exInt = 0.0f; eyInt = 0.0f; ezInt = 0.0f;
}

void Mahony_DealData(MPU6050_Data_TypeDef *MPU6050_Data)
{

    float accel_x = (float)MPU6050_Data->Accelx;
    float accel_y = (float)MPU6050_Data->Accely;
    float accel_z = (float)MPU6050_Data->Accelz;

    float norm = sqrtf(accel_x*accel_x + accel_y*accel_y + accel_z*accel_z);
    if (norm < 1e-6f) return;
    accel_x /= norm;
    accel_y /= norm;
    accel_z /= norm;


    float vx = 2.0f * (q2*q4 - q1*q3);
    float vy = 2.0f * (q1*q2 + q3*q4);
    float vz = q1*q1 - q2*q2 - q3*q3 + q4*q4;


    float ex = accel_y*vz - accel_z*vy;
    float ey = accel_z*vx - accel_x*vz;
    float ez = accel_x*vy - accel_y*vx;

    float gx = (float)MPU6050_Data->Gyrox / 65.5f * DEG_TO_RAD + Kp*ex + exInt;
    float gy = (float)MPU6050_Data->Gyroy / 65.5f * DEG_TO_RAD + Kp*ey + eyInt;
    float gz = (float)MPU6050_Data->Gyroz / 65.5f * DEG_TO_RAD + Kp*ez + ezInt;


    exInt += Ki * ex * DT;
    eyInt += Ki * ey * DT;
    ezInt += Ki * ez * DT;

    float q1_old = q1, q2_old = q2, q3_old = q3, q4_old = q4;
    q1 += (-q2_old*gx - q3_old*gy - q4_old*gz) * 0.5f * DT;
    q2 += ( q1_old*gx + q3_old*gz - q4_old*gy) * 0.5f * DT;
    q3 += ( q1_old*gy - q2_old*gz + q4_old*gx) * 0.5f * DT;
    q4 += ( q1_old*gz + q2_old*gy - q3_old*gx) * 0.5f * DT;


    norm = sqrtf(q1*q1 + q2*q2 + q3*q3 + q4*q4);
    q1 /= norm;
    q2 /= norm;
    q3 /= norm;
    q4 /= norm;

    Mahony_GetEuler(&Euler);
}

void Mahony_GetEuler(Euler_TypeDef *euler)
{

    euler->roll  = atan2f(2.0f*(q1*q2 + q3*q4), 1.0f - 2.0f*(q2*q2 + q3*q3)) * RAD_TO_DEG;
    euler->pitch = asinf(2.0f*(q1*q3 - q4*q2)) * RAD_TO_DEG;
    euler->yaw   = atan2f(2.0f*(q1*q4 + q2*q3), 1.0f - 2.0f*(q3*q3 + q4*q4)) * RAD_TO_DEG;
}