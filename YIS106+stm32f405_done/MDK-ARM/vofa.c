#include "vofa.h"
#include <math.h>
#include "YIS106.h"
#include "odometry.h"

union Transfer
{
	float Float;
	uint8_t Data[4];
}Convert_float,*convert_float = &Convert_float;


char End_Frame[4]={0x00,0x00,0x80,0x7f};
void data(UART_HandleTypeDef huart, float data)
{
	
	/*将float的数据分别按字节存放在地址内*/
	
	convert_float->Data[0]=((uint8_t *)&data)[0];
	convert_float->Data[1]=((uint8_t *)&data)[1];
	convert_float->Data[2]=((uint8_t *)&data)[2];
	convert_float->Data[3]=((uint8_t *)&data)[3];
	
	HAL_UART_Transmit(&huart, (uint8_t*)&Convert_float, sizeof(data),HAL_MAX_DELAY);
}

extern IMU_Odometry_Output output;
void vofa_data(UART_HandleTypeDef huart)
{

//	data(huart, output.is_stationary & 0x01);//跟踪信号
////	
//	data(huart, output.acc_lpf[0]);
//	data(huart, odo.odometry.acc_lpf[1]);
//	data(huart, odo.odometry.acc_lpf[2]);
//	
	data(huart, output.position[0]);
	data(huart, output.position[1]);
	data(huart, output.position[2]);
//	
//	data(huart, yis_data.accel_x);
//	data(huart, yis_data.accel_y);
//	data(huart, yis_data.accel_z);
//	
	data(huart, output.is_stationary & 0x01);//跟踪信号
	data(huart, (output.is_stationary & 0x02) >> 1);//跟踪信号
	data(huart, (output.is_stationary & 0x04) >> 2);//跟踪信号
	
//	data(huart, yis_data.roll);
//	data(huart, yis_data.pitch);
//	data(huart, yis_data.yaw);
	
	HAL_UART_Transmit(&huart, (uint8_t*)End_Frame, sizeof(End_Frame), HAL_MAX_DELAY);
	
}

