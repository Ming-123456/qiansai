#include "PID.h"
#include <stdint.h>
#include "main.h"
#include "math.h"



void PID_Init(PID_Controller* pid,float kp,float ki,float kd,float integral_lim,float output_lim,float min_err) {
	
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral_limit = integral_lim;
    pid->output_limit = output_lim;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
	  pid->min_error = min_err;
	
}



float PID_Update(PID_Controller* pid, float setpoint, float measurement,float dt) {
    // 计算误差
    float error = setpoint - measurement;  
    if(error>pid->min_error||error<-pid->min_error){
      // 比例项
      float P = pid->Kp * error;
    
      // 积分项(带限幅,积分抗饱和)
      if (pid->integral > pid->integral_limit){
				if(error<0) pid->integral += error * (dt/1000.0f);
				//pid->integral=pid->integral_limit;
			}
      else if (pid->integral < -pid->integral_limit){
			  if(error>0) pid->integral += error * (dt/1000.0f);
				//pid->integral=-pid->integral_limit;
			}
			else{
			  pid->integral += error * (dt/1000.0f);
			}
      float I = pid->Ki * pid->integral;
    
      // 微分项
      float derivative = (error - pid->prev_error) / (dt/1000.0f);
      float D = pid->Kd * derivative;
      pid->prev_error = error;
   
      // 计算总和
      float output = P + I + D;
    
      // 输出限幅
      if (output > pid->output_limit) output = pid->output_limit;
      else if (output < -pid->output_limit) output = -pid->output_limit;
    
      return output;
	}

  return 0.0f;
}
