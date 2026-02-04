#include "stm32f1xx_hal.h"
#include "can.h"
#include "my_driver.h"
#include "main.h"
#include <stdio.h>

float Kp = 0.14, Ki = 0.02, Kd = 0.001;
float errorInt = 0;
float	error0 = 0;
float error1 = 0;
float Actual_Speed;
float Target_Speed;
float LASTOUT;

	motor_t dm4310_motor;
	uint8_t rx_data[8];
extern uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
extern void Motor_Send_Data(float _pos, float _vel, float _kp, float _kd, float _torq);

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}


//反馈解码
void dm4310_fbdata(motor_t *motor, uint8_t *rx_data)
{
	motor->para.id = (rx_data[0])&0x0F;
	motor->para.state = (rx_data[0])>>4;
	motor->para.p_int=(rx_data[1]<<8)|rx_data[2];
	motor->para.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
	motor->para.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
	motor->para.pos = uint_to_float(motor->para.p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
	motor->para.vel = uint_to_float(motor->para.v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
	motor->para.tor = uint_to_float(motor->para.t_int, T_MIN, T_MAX, 12);  // (-18.0,18.0)
	motor->para.Tmos = (float)(rx_data[6]);
	motor->para.Tcoil = (float)(rx_data[7]);
}

/* 2. CAN 接收中断回调函数 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    CAN_RxHeaderTypeDef RxHeader;
   uint8_t rx_date[8];
    
    
    // 获取数据
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, rx_data) == HAL_OK) {
//        // 过滤 ID：确认是来自你的电机 (ID 默认为 0x00 + 电机ID)
//        printf("Received can id\r\n");
//			
//			 printf("Data: ");
//        for(int i = 0; i < RxHeader.DLC; i++) {
//            printf("%02X ", rx_data[i]);
//        }
//        printf("\r\n");
//			
        if (RxHeader.StdId == 0x12 || RxHeader.StdId == 0x02) { 
            dm4310_fbdata(&dm4310_motor, rx_data);
						
       Actual_Speed = dm4310_motor.para.vel;
        }
    }
}
/* tim interupe*/


void pid_control()
{
error1 = error0;
		error0 = Target_Speed - Actual_Speed;
		if(error0 < 5.0f)
		{			
		errorInt += error0;
		}
	if(errorInt > 10) errorInt = 10;
	if(errorInt < -10) errorInt = -10;
	
	if(error0 >30)error0 = 30;
	if(error0 <-30)error0 = -30;
		
		
	float OUT = Kp *error0 + Ki * errorInt + Kd *(error0 - error1);
	
	if(OUT > 1.0f) OUT = 1.0f;
	if(OUT < -1.0f) OUT = -1.0f;
	Motor_Send_Data(0, 0, 0, 0.0f,OUT); 
	
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        //pid  
pid_control();
	
		}
}