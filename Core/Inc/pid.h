/**
  ******************************************************************************
  * @file    pid.h
  * @brief   PID 控制器模块（位置式 PID + 抗积分饱和 + 输出限幅）
  * @note    用于 Buck 闭环控制（方案 A）
  ******************************************************************************
  */
#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef struct
{
  float Kp;          /* 比例系数（输出量纲 = Kp × 误差） */
  float Ki;          /* 积分系数（输出量纲 = Ki × ∫误差·dt） */
  float Kd;          /* 微分系数（输出量纲 = Kd × de/dt） */
  float dt;          /* 采样周期（秒） */
  float target;      /* 目标值（如 VOUT 目标 5.0V） */
  float integral;    /* 积分累计值 */
  float prev_error;  /* 上次误差 */
  float out_min;     /* 输出下限（如 0.10 = 10% 占空比） */
  float out_max;     /* 输出上限（如 0.90 = 90% 占空比） */
  float out;         /* 当前输出 */
} PID_t;

/* Exported functions --------------------------------------------------------*/
void  PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float dt,
               float out_min, float out_max);
void  PID_SetTarget(PID_t *pid, float target);
float PID_Update(PID_t *pid, float feedback);
void  PID_Reset(PID_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
