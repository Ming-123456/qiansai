#ifndef __PID_H
#define __PID_H




#include <stdint.h>
#include "main.h"
#include "math.h"

// PID参数结构体
typedef struct {
	
    float Kp;               // 比例系数
    float Ki;               // 积分系数
    float Kd;               // 微分系数
    float integral_limit;   // 积分限幅
    float output_limit;     // 输出限幅
    float prev_error;       // 上一次误差
    float integral;         // 积分累加值
    float min_error;        //调节误差阈值
	
} PID_Controller;


void PID_Init(PID_Controller* pid,float kp,float ki,float kd,float integral_lim,float output_lim,float min_err);

float PID_Update(PID_Controller* pid, float setpoint, float measurement, float dt);



#endif
