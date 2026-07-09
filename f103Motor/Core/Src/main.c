/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "OLED_HW.h"
#include "math.h"
#include "PID.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


/* 云台控制状态机 */
typedef enum {
    STATE_SOUND_TRACKING = 0,  /* 声源定位控制云台，等待人脸出现 */
    STATE_FACE_TRACKING  = 1   /* 人脸识别控制云台，声源定位不起作用 */
} GimbalState_t;

/* 时间戳去抖阈值 (单位: ms, 基于 uwTick) */
#define VISION_VALID_MS   400   /* 视觉数据有效期：400ms内有过有效数据即认为视觉在线 */
#define SOUND_VALID_MS    400   /* 声源数据有效期：400ms内有过有效数据即认为有人在说话 */
#define SILENCE_EXIT_MS  4000   /* 静默退出阈值：FACE_TRACKING状态下持续无声音超此时间→发言结束 */

/* 数据有效性判断宏 (无符号减法自动处理uwTick翻转) */
#define IS_VISION_VALID()     (last_vision_valid_tick > 0 && \
                               (uwTick - last_vision_valid_tick) < VISION_VALID_MS)
#define IS_SOUND_ACTIVE()     (last_sound_valid_tick > 0 && \
                               (uwTick - last_sound_valid_tick) < SOUND_VALID_MS)
#define IS_SILENCE_TIMEOUT()  (last_sound_valid_tick > 0 && \
                               (uwTick - last_sound_valid_tick) > SILENCE_EXIT_MS)

char rxdata[64]="";
char rxdata_rec[64]="";
char rxdata2[64]="";
char rxdata_rec2[64]="";
uint8_t rx_proc_lab1=0;
uint8_t rx_proc_lab2=0;
uint8_t can_rx_proc_lab=0;

/* 状态机当前状态 */
GimbalState_t gimbal_state = STATE_SOUND_TRACKING;

/* 时间戳去抖：记录各数据源最后一次收到有效数据的 uwTick */
uint32_t last_vision_valid_tick = 0;
uint32_t last_sound_valid_tick  = 0;

float Motor_Posit_A=0;
float Motor_Posit_B=0;
uint16_t curID=0;

float vision_err_x=0;
float vision_err_y=0;
float err_x=0;
float err_y=0;
float mic_angle=0;
float last_mic_angle=0;         /* 上一次滤波后角度 */
float prev_raw_mic_angle=0;     /* 上一次原始角度(用于稳定性判断) */
uint8_t mic_stable_cnt=0;       /* 角度稳定计数 */
uint8_t face_confirm_cnt=0;     /* 人脸锁定确认计数 */



CAN_RxHeaderTypeDef Header_copy;

uint32_t ms20_cnt=0;
uint8_t pid_ctrl_lab_0=0;
uint8_t pid_ctrl_lab_A=0;
uint8_t pid_ctrl_lab_B=0;

uint8_t first_into_ang_lim_lab_A=0;
uint8_t first_into_ang_lim_lab_B=0;



uint8_t CAN_Tx_Data[8];
uint8_t CAN_Rx_Data[8];
uint8_t CAN_Rx_Data_A[8];
uint8_t CAN_Rx_Data_B[8];


uint32_t test_cnt=0;


 void CAN_Tx_Send(uint16_t msgID,uint8_t* TxData){

	  CAN_TxHeaderTypeDef TxHeader;
		TxHeader.StdId=msgID;

		TxHeader.RTR=0;
		TxHeader.IDE=0;
	  TxHeader.DLC=8;
		TxHeader.TransmitGlobalTime=DISABLE;

		uint32_t TxMailbox=0;
		uint32_t retry=0;
		while(HAL_CAN_GetTxMailboxesFreeLevel(&hcan)==0){
		  if(++retry>1000) return;
		}
		HAL_CAN_AddTxMessage(&hcan,&TxHeader,TxData,&TxMailbox);
		if (HAL_CAN_IsTxMessagePending(&hcan, TxMailbox)!=HAL_OK) {
      return;
    }

}

void Motor_Enable(uint16_t ID) {

	CAN_Tx_Data[0]=0xff;
	CAN_Tx_Data[1]=0xff;
	CAN_Tx_Data[2]=0xff;
	CAN_Tx_Data[3]=0xff;
	CAN_Tx_Data[4]=0xff;
	CAN_Tx_Data[5]=0xff;
	CAN_Tx_Data[6]=0xff;
	CAN_Tx_Data[7]=0xfc;
  CAN_Tx_Send(ID,CAN_Tx_Data);

}

void Motor_Disable(uint16_t ID) {

	CAN_Tx_Data[0]=0xff;
	CAN_Tx_Data[1]=0xff;
	CAN_Tx_Data[2]=0xff;
	CAN_Tx_Data[3]=0xff;
	CAN_Tx_Data[4]=0xff;
	CAN_Tx_Data[5]=0xff;
	CAN_Tx_Data[6]=0xff;
	CAN_Tx_Data[7]=0xfd;
  CAN_Tx_Send(ID,CAN_Tx_Data);

}


//电机的速度模式控制
void Motor_SetSpeed(float speed,uint16_t ID) {

    if (speed > 30.0) speed = 30.0;
    else if (speed < -30.0) speed = -30.0;

    uint32_t val = *((uint32_t*)&speed);
    for (uint8_t i = 0; i < 4; i++) {
      CAN_Tx_Data[i] = (val >> (i * 8)) & 0xFF;
    }
	  CAN_Tx_Data[4]=0;
	  CAN_Tx_Data[5]=0;
		CAN_Tx_Data[6]=0;
		CAN_Tx_Data[7]=0;
		CAN_Tx_Send(0x200+ID,CAN_Tx_Data);

}


//电机的速度位置模式控制
void Motor_SetPositionSpeed(float posit,float speed,uint16_t ID) {

    if (speed > 30.0) speed = 30.0;
    else if (speed < -30.0) speed = -30.0;

    uint32_t val = *((uint32_t*)&speed);
    for (uint8_t i = 0; i < 4; i++) {
      CAN_Tx_Data[i] = (val >> (i * 8)) & 0xFF;
    }
		uint8_t *Postion_Tmp;
    Postion_Tmp = (uint8_t *)&posit;
    CAN_Tx_Data[0] = *(Postion_Tmp);
    CAN_Tx_Data[1] = *(Postion_Tmp + 1);
    CAN_Tx_Data[2] = *(Postion_Tmp + 2);
    CAN_Tx_Data[3] = *(Postion_Tmp + 3);
	  uint8_t *Velocity_Tmp;
    Velocity_Tmp = (uint8_t *)&speed;
    CAN_Tx_Data[4] = *(Velocity_Tmp);
    CAN_Tx_Data[5] = *(Velocity_Tmp + 1);
    CAN_Tx_Data[6] = *(Velocity_Tmp + 2);
    CAN_Tx_Data[7] = *(Velocity_Tmp + 3);

		CAN_Tx_Send(0x100+ID,CAN_Tx_Data);

}





PID_Controller roll_pid;


void Filter_Init(){

  CAN_FilterTypeDef sFilterCfg;
  sFilterCfg.FilterActivation= CAN_FILTER_ENABLE;
  sFilterCfg.FilterBank= 0;
  sFilterCfg.FilterMode= CAN_FILTERMODE_IDMASK;
  sFilterCfg.FilterScale= CAN_FILTERSCALE_32BIT;
  sFilterCfg.FilterFIFOAssignment=CAN_FilterFIFO0;
  sFilterCfg.FilterMaskIdHigh=0x0000;
  sFilterCfg.FilterMaskIdLow =0x0000;
  sFilterCfg.FilterIdHigh= 0x0000;
  sFilterCfg.FilterIdLow=0x0000;
  HAL_CAN_ConfigFilter(&hcan,&sFilterCfg);
}

static float uint_To_float(int X_int, float X_min, float X_max, int Bits){
  float span = X_max - X_min;
  float offset = X_min;
  return ((float)X_int)*span/((float)((1<<Bits)-1)) + offset;
}



/* 串口接收处理：时间戳去抖策略
 * - null数据不改变上次有效值，仅由主循环检查超时判断数据源是否在线
 * - 有效数据立即更新对应误差量并刷新时间戳
 * - 状态切换由主循环的 gimbal_state 状态机统一管理，此处不直接切换模式
 */
void UART_Proc(){

  if(rx_proc_lab1==1){
		if(strcmp(rxdata_rec,"null\n")==0){
			/* 视觉null：保持上次 err_x/err_y，不做清零
			 * 数据是否过期由主循环 IS_VISION_VALID() 宏判断
			 */
		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
		}
		else{
			/* 有效视觉数据：解析并刷新时间戳 */
		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
			sscanf(rxdata_rec, "(%f,%f)\n", &vision_err_x, &vision_err_y);
		  vision_err_x=-(vision_err_x/500.0f);  //如果摄像头倒置安装，负号不要删，反之删掉
		  vision_err_y=-(vision_err_y/500.0f);  //如果摄像头倒置安装，负号不要删，反之删掉
      err_x=vision_err_x;
		  err_y=vision_err_y;
			last_vision_valid_tick = uwTick;
		}

	  rx_proc_lab1=0;
	}
	else if(rx_proc_lab2==1){
		if(strcmp(rxdata_rec2,"[null]\n")==0){
			/* 声源null：保持上次 mic_angle，不做改变
			 * 静默超时由主循环 IS_SILENCE_TIMEOUT() 宏判断
			 */
		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
		}
		else{
			/* 有效声源数据：解析并刷新时间戳 */
		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
		  sscanf(rxdata_rec2, "[%f]\n",&mic_angle);
      mic_angle=(-mic_angle)*(3.14159f/180.0f);
	  	if(mic_angle>2.09f) mic_angle=2.09f;
	  	else if(mic_angle<-2.09f) mic_angle=-2.09f;
			/* 声源滤波：固定alpha低通 + 稳定性开关 */
			{
			  float raw_angle = mic_angle;
			  mic_angle = last_mic_angle*0.35f + raw_angle*0.65f;
			  last_mic_angle = mic_angle;
			  /* 基于原始角度判断稳定性 */
			  float angle_jump = fabsf(raw_angle - prev_raw_mic_angle);
			  prev_raw_mic_angle = raw_angle;
			  if(angle_jump < 0.4f) {
			    if(mic_stable_cnt < 5) mic_stable_cnt++;
			  } else {
			    if(mic_stable_cnt > 0) mic_stable_cnt--;
			  }
			}
			last_sound_valid_tick = uwTick;
		}

	  rx_proc_lab2=0;
	}

}

void Dislay(){

  OLED_Clear();
	OLED_ShowString(10,0,"QIAN RU SHI DA SAI",OLED_6X8);
	OLED_ShowFloatNum(10,10,Motor_Posit_A,2,2,OLED_6X8);
	OLED_ShowFloatNum(10,20,Motor_Posit_B,2,2,OLED_6X8);
	OLED_ShowFloatNum(10,30,err_x,3,4,OLED_6X8);
	OLED_ShowFloatNum(10,40,err_y,3,4,OLED_6X8);
  OLED_ShowFloatNum(10,50,mic_angle,3,4,OLED_6X8);
	OLED_Update();

}

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_rx;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr){


	CAN_RxHeaderTypeDef Header;
	HAL_CAN_GetRxMessage(&hcan,CAN_FilterFIFO0,&Header,CAN_Rx_Data);
  //Header_copy=Header;
	if(Header.StdId==0x00){
	  uint16_t tempPosit_A = (uint16_t)(((CAN_Rx_Data[1]) <<8) | (CAN_Rx_Data[2]));
    Motor_Posit_A = uint_To_float(tempPosit_A,-12.5,12.5,16);

	}
	else 	if(Header.StdId==0x01){
	  uint16_t tempPosit_B = (uint16_t)(((CAN_Rx_Data[1]) <<8) | (CAN_Rx_Data[2]));
		Motor_Posit_B = uint_To_float(tempPosit_B,-12.5,12.5,16);

	}
	can_rx_proc_lab=1;

}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){

  if(huart==&huart1){

	  memset(rxdata_rec,0,sizeof(rxdata_rec));
		memcpy(rxdata_rec,rxdata,Size);
		rxdata_rec[Size+1]='\0';
		//HAL_UART_Transmit(&huart1,(uint8_t*)rxdata_rec,strlen(rxdata_rec),50);
		HAL_UARTEx_ReceiveToIdle_DMA(huart,(uint8_t*)rxdata,64);
	  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
	  rx_proc_lab1=1;

	}
	else if(huart==&huart2){

	  memset(rxdata_rec2,0,sizeof(rxdata_rec2));
		memcpy(rxdata_rec2,rxdata2,Size);
		rxdata_rec2[Size+1]='\0';
		//HAL_UART_Transmit(&huart1,(uint8_t*)rxdata_rec2,strlen(rxdata_rec2),50);
		HAL_UARTEx_ReceiveToIdle_DMA(huart,(uint8_t*)rxdata2,64);
	  __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
	  rx_proc_lab2=1;

	}
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){

  if(htim==&htim1){
		ms20_cnt++;
	  if(ms20_cnt>=20){
		  ms20_cnt=0;
			pid_ctrl_lab_0=1;
			pid_ctrl_lab_A=1;
			pid_ctrl_lab_B=1;

		}
	}

}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1,(uint8_t*)rxdata,64);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2,(uint8_t*)rxdata2,64);
  __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
	HAL_TIM_Base_Start_IT(&htim1);
  HAL_I2C_Init(&hi2c2);
	OLED_Init();





	HAL_CAN_Start(&hcan);


//	Motor_Enable(0x01);
//	//HAL_Delay(100);
//	Motor_SetSpeed(5.0,0x01);
//	HAL_Delay(1000);
//	Motor_SetSpeed(0.0,0x01);
//	Motor_Disable(0x01);


  Filter_Init();
  HAL_CAN_ActivateNotification(&hcan,CAN_IT_RX_FIFO0_MSG_PENDING);


	//PID控制初始化

	PID_Controller PID_angleZero_A;
	PID_Controller PID_angleZero_B;
	PID_Controller PID_MotorCtrl_A;
	PID_Controller PID_MotorCtrl_B;
	PID_Controller PID_Mic_MotorCtrl_A;
	PID_Controller PID_Mic_MotorCtrl_B;
	PID_Init(&PID_angleZero_A,3,0,0.01,1000,25,0.01);
	PID_Init(&PID_angleZero_B,3,0,0.01,1000,25,0.01);
	PID_Init(&PID_MotorCtrl_A,0.5,0.0,0.01,500,3,0.002);
	PID_Init(&PID_MotorCtrl_B,0.5,0.0,0.01,500,3,0.002);
	PID_Init(&PID_Mic_MotorCtrl_A,3,0.0,0.03,500,4,0.05);
	PID_Init(&PID_Mic_MotorCtrl_B,3,0.0,0.03,500,4,0.05);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

		UART_Proc();

	  Motor_Enable(0x01);
		Motor_Enable(0x02);

		if(uwTick<5000){
		  if(pid_ctrl_lab_0==1){

		    float ctrlSpeedZeroA=PID_Update(&PID_angleZero_A,0.0,Motor_Posit_A,20);
			  float ctrlSpeedZeroB=PID_Update(&PID_angleZero_B,0.0,Motor_Posit_B,20);
		  	Motor_SetSpeed(ctrlSpeedZeroA,0x01);
			  Motor_SetSpeed(ctrlSpeedZeroB,0x02);
			  pid_ctrl_lab_0=0;
		  }
		}
		else{

		  /* 状态机转换：每20ms评估一次 */
		  if(pid_ctrl_lab_A==1 || pid_ctrl_lab_B==1){
		    switch(gimbal_state){
		      case STATE_SOUND_TRACKING:
		        /* 声源追踪态：需要连续稳定的人脸才切换 */
		        if(IS_VISION_VALID() && IS_SOUND_ACTIVE()){
		          if(++face_confirm_cnt >= 2){  /* 2*20ms=40ms确认 */
		            gimbal_state = STATE_FACE_TRACKING;
		            face_confirm_cnt = 0;
		          }
		        } else {
		          face_confirm_cnt = 0;
		        }
		        break;

		      case STATE_FACE_TRACKING:
		        /* 人脸追踪态：仅静默超时退出 */
		        if(IS_SILENCE_TIMEOUT()){
		          gimbal_state = STATE_SOUND_TRACKING;
		        }
		        break;
		    }
		  }

		  if(pid_ctrl_lab_A==1){
				pid_ctrl_lab_A=0;
				/* 视觉无效时设定点归零，避免人脸撤走后电机不停 */
				float setpoint_y = IS_VISION_VALID() ? err_y : 0.0f;
				float ctrlSpeedCtrlA=PID_Update(&PID_MotorCtrl_A,setpoint_y,0.0,20);
				if(Motor_Posit_A>=1.5){
			    if(ctrlSpeedCtrlA>0.0){
				    Motor_Disable(0x01);
			      ctrlSpeedCtrlA=0.0;
				  }
	      }
				else if(Motor_Posit_A<=-1.5){
					 if(ctrlSpeedCtrlA<0.0){
				    Motor_Disable(0x01);
			      ctrlSpeedCtrlA=0.0;
				  }
				}

				Motor_SetSpeed(ctrlSpeedCtrlA,0x01);

			}

			if(pid_ctrl_lab_B==1){

				pid_ctrl_lab_B=0;

				float ctrlSpeedB;
				if(IS_VISION_VALID()){
				  /* 视觉有效立即接管，不等状态确认 */
				  ctrlSpeedB=PID_Update(&PID_MotorCtrl_B,err_x,0.0,20);
				}
				else if(IS_SOUND_ACTIVE()){
				  /* 声源有效：稳定度平滑缩放PID输出，避免骤停骤启 */
				  float raw_pid = PID_Update(&PID_Mic_MotorCtrl_B,mic_angle,Motor_Posit_B,20);
				  float confidence = (float)mic_stable_cnt / 5.0f;
				  if(confidence < 0.1f) confidence = 0.0f;
				  ctrlSpeedB = raw_pid * confidence;
				}
				else{
				  /* 视觉和声源均无效：保持当前位置不动 */
				  ctrlSpeedB=0.0f;
				}

				if(Motor_Posit_B>=1.5){

          if(ctrlSpeedB>0.0){
				    Motor_Disable(0x02);
			      ctrlSpeedB=0.0;
			    }
		  	}
				else if(Motor_Posit_B<=-1.5){
				  if(ctrlSpeedB<0.0){
				    Motor_Disable(0x02);
			      ctrlSpeedB=0.0;
			    }
				}
				Motor_SetSpeed(ctrlSpeedB,0x02);
			}


		}

		Dislay();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
