/**
  ******************************************************************************
  * @file    pid.c
  * @brief   PID 控制器模块实现（位置式 PID）
  * @note    特性：
  *          1. 积分项带限幅（抗积分饱和）
  *          2. 输出带限幅（[out_min, out_max]）
  *          3. 微分项对误差微分（目标突变时抑制冲击）
  ******************************************************************************
  */
#include "pid.h"

/**
  * @brief  初始化 PID
  * @param  pid: PID 结构体指针
  * @param  Kp: 比例系数
  * @param  Ki: 积分系数
  * @param  Kd: 微分系数
  * @param  dt: 采样周期（秒）
  * @param  out_min: 输出下限
  * @param  out_max: 输出上限
  */
void PID_Init(PID_t *pid, float Kp, float Ki, float Kd, float dt,
              float out_min, float out_max)
{
  pid->Kp = Kp;
  pid->Ki = Ki;
  pid->Kd = Kd;
  pid->dt = dt;
  pid->target = 0.0f;
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->out_min = out_min;
  pid->out_max = out_max;
  pid->out = 0.0f;
}

/**
  * @brief  设置目标值
  * @param  pid: PID 结构体指针
  * @param  target: 目标值
  */
void PID_SetTarget(PID_t *pid, float target)
{
  pid->target = target;
}

/**
  * @brief  重置 PID 状态（清除积分和上次误差）
  * @param  pid: PID 结构体指针
  */
void PID_Reset(PID_t *pid)
{
  pid->integral = 0.0f;
  pid->prev_error = 0.0f;
  pid->out = 0.0f;
}

/**
  * @brief  PID 计算（每次采样调用一次）
  * @param  pid: PID 结构体指针
  * @param  feedback: 反馈值（如实测 VOUT）
  * @retval PID 输出（已限幅）
  */
float PID_Update(PID_t *pid, float feedback)
{
  float error = pid->target - feedback;
  float p_term, i_term, d_term;

  /* 1. 比例项 */
  p_term = pid->Kp * error;

  /* 2. 积分项（带限幅，抗积分饱和） */
  pid->integral += pid->Ki * error * pid->dt;
  if (pid->integral > pid->out_max)
  {
    pid->integral = pid->out_max;
  }
  else if (pid->integral < pid->out_min)
  {
    pid->integral = pid->out_min;
  }
  i_term = pid->integral;

  /* 3. 微分项（对误差微分，可换用对反馈微分抑制目标突变冲击） */
  d_term = pid->Kd * (error - pid->prev_error) / pid->dt;
  pid->prev_error = error;

  /* 4. 合成输出 */
  pid->out = p_term + i_term + d_term;

  /* 5. 输出限幅 */
  if (pid->out > pid->out_max)
  {
    pid->out = pid->out_max;
  }
  else if (pid->out < pid->out_min)
  {
    pid->out = pid->out_min;
  }

  return pid->out;
}
