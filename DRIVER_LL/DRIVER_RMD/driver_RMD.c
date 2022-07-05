#include "bsp_can.h"
#include "driver_RMD.h"
#include "stm32f4xx.h"
#include "sys.h"

RMD_Motor_Struct Motor_YAW_RMD;

//单纯读取PID参数
void Motor_ReadPID(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x30; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);
}

//把PID参数写入RAM中，断电后无效
void Motor_WritePIDtoRAM(u16 StdId, u8 anglePidKp, u8 anglePidKi, u8 speedPidKp, u8 speedPidKi, u8 iqPidKp, u8 iqPidKi)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x31; // 第一帧信息  
  Data[1] = 0x00;		
	Data[2] = anglePidKp;
	Data[3] = anglePidKi;
	Data[4] = speedPidKp;
	Data[5] = speedPidKi;
	Data[6] = iqPidKp;
	Data[7] = iqPidKi;
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//把PID参数写入ROM中，断电后有效
void Motor_WritePIDtoROM(u16 StdId, u8 anglePidKp, u8 anglePidKi, u8 speedPidKp, u8 speedPidKi, u8 iqPidKp, u8 iqPidKi)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x32; // 第一帧信息  
  Data[1] = 0x00;		
	Data[2] = anglePidKp;
	Data[3] = anglePidKi;
	Data[4] = speedPidKp;
	Data[5] = speedPidKi;
	Data[6] = iqPidKp;
	Data[7] = iqPidKi;
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//单纯读取加速度
void Motor_ReadAccel(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x33; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//将加速度写入RAM中
void Motor_WriteAcceltoRAM(u16 StdId, int32_t Accel)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x34; // 第一帧信息  
  Data[1] = 0x00;		
	Data[2] = 0x00;
	Data[3] = 0x00;
	Data[4] = *(uint8_t *)(&Accel);
	Data[5] = *((uint8_t *)(&Accel)+1);
	Data[6] = *((uint8_t *)(&Accel)+2);
	Data[7] = *((uint8_t *)(&Accel)+3);
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);   
}

//单纯读取编码器数据
void Motor_ReadEncoder(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x90; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);  
}

//写入编码器值到 ROM 作为电机零点命令
void Motor_WriteEncoderOffsettoROM(u16 StdId, u16 encoderOffset)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x91; // 第一帧信息  
  for(i = 1; i < 6; i++)
  Data[i] = 0;	
	Data[6] = *(uint8_t *)(&encoderOffset);
	Data[7] = *((uint8_t *)(&encoderOffset)+1);
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);   
}

//写入当前位置到 ROM 作为电机零点命令
void Motor_WriteCurrentPositionAsEncoderOffsettoROM(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x19; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);  
}

//单纯读取当前电机的多圈绝对角度值
void Motor_ReadmotorAngle(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x92; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);   
}

//单纯读取当前电机的单圈绝对角度值
void Motor_ReadcircleAngle(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x94; // 第一帧信息  
  for(i = 1; i < 8; i++)
  Data[i] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);   
}

//读取电机温度、电压、和错误标志（错误标志，详见RMD电机CAN协议说明）
void Motor_ReadCondition1AnderrorState(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x9A; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);  
}

//清除电机错误标志命令
void Motor_ClearerrorState(u16 StdId)
{
	
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x9B; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//读取电机温度、电压、转速、编码器位置
void Motor_ReadCondition2(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x9C; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);   
}

//读取电机温度和相电流数据
void Motor_ReadCondition3(u16 StdId)
{
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x9D; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);  
}

//电机关闭命令
void Motor_Off(u16 StdId)
{
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x80; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//电机停止命令
void Motor_Stop(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x81; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//电机运行命令
void Motor_Run(u16 StdId)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0x88; // 第一帧信息  
  Data[1] = 0;				        
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//转矩闭环控制命令
void Motor_iqControl(u16 StdId, int32_t iqControl)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA1; // 第一帧信息  
	Data[1] = 0x00;
	Data[2] = 0x00;
	Data[3] = 0x00;
  Data[4] = *(uint8_t *)(&iqControl);
	Data[5] = *((uint8_t *)(&iqControl)+1);
	Data[6] = 0x00;
	Data[7] = 0x00;
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0);  
}

//速度闭环控制命令，主机发送该命令以控制电机的速度，控制值speedControl为int32_t类型，对应实际转速为0.01dps/LSB
void Motor_speedControl(u16 StdId, int32_t speedControl)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA2; // 第一帧信息  
  for(i = 1; i < 4; i++)
  Data[i] = 0;		
  Data[4] = *(uint8_t *)(&speedControl);
	Data[5] = *((uint8_t *)(&speedControl)+1);
	Data[6] = *((uint8_t *)(&speedControl)+2);
	Data[7] = *((uint8_t *)(&speedControl)+3);
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//位置闭环控制命令1，主机发送该命令以控制电机的位置（多圈角度），控制值 angleControl 为 int32_t 类型，对应实际位置
//为 0.01degree/LSB，即 36000 代表 360°，电机转动方向由目标位置和当前位置的差值决定
void Motor_angleControl_1(u16 StdId, int32_t angleControl)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA3; // 第一帧信息  
  for(i = 1; i < 4; i++)
  Data[i] = 0;		
  Data[4] = *(uint8_t *)(&angleControl);
	Data[5] = *((uint8_t *)(&angleControl)+1);
	Data[6] = *((uint8_t *)(&angleControl)+2);
	Data[7] = *((uint8_t *)(&angleControl)+3);
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//位置闭环控制命令2，主机发送该命令以控制电机的位置（多圈角度），控制值 angleControl 为 int32_t 类型，对应实际位置
//为 0.01degree/LSB，即 36000 代表 360°，电机转动方向由目标位置和当前位置的差值决定
//控制值 maxSpeed 限制了电机转动的最大速度，为 uint16_t 类型，对应实际转速 1dps/LSB
void Motor_angleControl_2(u16 StdId, int32_t angleControl, u16 maxSpeed)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA4; // 第一帧信息  
  Data[1] = 0x00;		
	Data[2] = *(uint8_t *)(&maxSpeed);
	Data[3] = *((uint8_t *)(&maxSpeed)+1);
  Data[4] = *(uint8_t *)(&angleControl);
	Data[5] = *((uint8_t *)(&angleControl)+1);
	Data[6] = *((uint8_t *)(&angleControl)+2);
	Data[7] = *((uint8_t *)(&angleControl)+3);
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//位置闭环控制命令3，主机发送该命令以控制电机的位置（单圈角度），控制值 angleControl 为 uint16_t 类型，数值范围
//0~35999，对应实际位置为 0.01degree/LSB，即实际角度范围 0°~359.99°
//控制值 spinDirection 设置电机转动的方向，为 uint8_t 类型，0x00 代表顺时针，0x01 代表逆时针。
void Motor_angleControl_3(u16 StdId, u16 angleControl, u8 spinDirection)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA5; // 第一帧信息  
  Data[1] = spinDirection;		
	Data[2] = 0x00;
	Data[3] = 0x00;
  Data[4] = *(uint8_t *)(&angleControl);
	Data[5] = *((uint8_t *)(&angleControl)+1);
	Data[6] = 0x00;
	Data[7] = 0x00;
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}

//位置闭环控制命令4,主机发送该命令以控制电机的位置（单圈角度）。
//1. 角度控制值 angleControl 为 uint16_t 类型，数值范围 0~35999，对应实际位置为 0.01degree/LSB，
//即实际角度范围 0°~359.99°。
//2. spinDirection 设置电机转动的方向，为 uint8_t 类型，0x00 代表顺时针，0x01 代表逆时针。
//3. maxSpeed 限制了电机转动的最大速度，为 uint16_t 类型，对应实际转速 1dps/LSB。
void Motor_angleControl_4(u16 StdId, u16 angleControl, u8 spinDirection, u16 maxSpeed)
{
  u16 i = 0;
	uint8_t Data[8];
  CAN_TxHeaderTypeDef TxMessage;
  TxMessage.StdId = StdId;	 
  TxMessage.ExtId = 0;	 
  TxMessage.IDE = 0;		  
  TxMessage.RTR = 0;		  
  TxMessage.DLC = 8;							 // 数据长度
	Data[0] = 0xA6; // 第一帧信息  
  Data[1] = spinDirection;		
	Data[2] = *(uint8_t *)(&maxSpeed);
	Data[3] = *((uint8_t *)(&maxSpeed)+1);
  Data[4] = *(uint8_t *)(&angleControl);
	Data[5] = *((uint8_t *)(&angleControl)+1);
	Data[6] = 0x00;
	Data[7] = 0x00;
  HAL_CAN_AddTxMessage(&hcan2,&TxMessage,Data,(uint32_t *)CAN_TX_MAILBOX0); 
}



//关于CAN反馈信息的处理函数定义在bsp_can.c中

