#ifndef __HMC5883_H
#define __HMC5883_H	 		  

#include <stdint.h>

extern uint8_t AngleData[6];
extern float GaX;
extern float GaY;
extern float GaX_raw;
extern float GaY_raw;
extern float Yaw;
extern uint8_t AngleData[6];
extern uint8_t fix_lab;
extern float fix_x_max;
extern float fix_y_max;
extern float fix_x_min;
extern float fix_y_min;
extern uint8_t last_fix_lab;
extern float offset_x ;  // 示例偏移值，需实测校准
extern float offset_y ;  // 示例偏移值，需实测校准
extern float Kx ;  // 示例偏移值，需实测校准
extern float Ky ;  // 示例偏移值，需实测校准
void Angle_Convertion(void);
void Read_HMC5883(void);
void Init_HMC5883(void);


#endif











