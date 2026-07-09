#include  <math.h>     
#include  "i2c.h"
#include  "HMC5883.h"


#define	SlaveAddress   0x3C	  


#define DECLINATION_DEG -4.7

#define M_PI 3.14

float GaX_raw=0.0;
float GaY_raw=0.0;
float GaX=0.0;
float GaY=0.0;
float Yaw=0.0;
uint8_t AngleData[6];

float fix_x_max=0;
float fix_y_max=0;
float fix_x_min=0;
float fix_y_min=0;

uint8_t fix_lab=0;
uint8_t last_fix_lab=0;

float Kx=3.831;
float Ky=3.866;

float offset_x = 0.118;  // 示例偏移值，需实测校准
float offset_y = -0.384;  // 示例偏移值，需实测校准


void Angle_Convertion(){

  
	
  float heading = atan2f(GaY, GaX);

    // 2) 加上磁偏角
    float decl_rad = DECLINATION_DEG * (M_PI/ 180.0f);
    heading += decl_rad;

    // 3) 归一化到 [0, 2π)
    if (heading < 0) {
        heading += 2.0f * M_PI;
    } else if (heading >= 2.0f * M_PI) {
        heading -= 2.0f * M_PI;
    }

    // 4) 转换为度
    Yaw = heading * (180.0f / M_PI);
}

void Read_HMC5883(){   
	
	HAL_I2C_Mem_Read(&hi2c1,SlaveAddress, 0x03,1,AngleData,6, 1000); //连续读取
	int16_t dxra,dyra;
	dxra = (AngleData[0] << 8) | AngleData[1]; 
	GaX_raw = (float)dxra /1090.0f;
	dyra = (AngleData[4] << 8) | AngleData[5]; 
	GaY_raw = (float)dyra /1090.0f;
  
	
	
	if(fix_lab==1){
		if(last_fix_lab==0){
			
		  fix_x_max=GaX_raw;
			fix_x_min=GaX_raw;
			fix_y_max=GaY_raw;
			fix_y_min=GaY_raw;
			
		}
		
	  fix_x_max=GaX_raw>fix_x_max?GaX_raw:fix_x_max;
		fix_y_max=GaY_raw>fix_y_max?GaY_raw:fix_y_max;
	  fix_x_min=GaX_raw<fix_x_min?GaX_raw:fix_x_min;
		fix_y_min=GaY_raw<fix_y_min?GaY_raw:fix_y_min;
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
		
		offset_x = (fix_x_max + fix_x_min) / 2.0f;
    offset_y = (fix_y_max + fix_y_min) / 2.0f;
		Kx=2.0f/(fix_x_max - fix_x_min);
		Ky=2.0f/(fix_y_max - fix_y_min);
	}
	
	GaX = (GaX_raw - offset_x) * Kx;
  GaY = (GaY_raw - offset_y) * Ky;
	Angle_Convertion();
	last_fix_lab=fix_lab;
	
}




void Init_HMC5883(){
	
    uint8_t data = 0x78;
		HAL_I2C_Mem_Write(&hi2c1,SlaveAddress,0x00, 1, &data, 1,1000); //配置寄存器A
		data = 0x20;
		HAL_I2C_Mem_Write(&hi2c1,SlaveAddress,0x01, 1, &data, 1,1000); //配置寄存器B
		data = 0x00;
		HAL_I2C_Mem_Write(&hi2c1,SlaveAddress,0x02, 1, &data, 1,1000); ////配置模式寄存器，连续模式
  
}




