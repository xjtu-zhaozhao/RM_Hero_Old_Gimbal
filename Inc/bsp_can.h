#ifndef _CAN_BSP_H
#define _CAN_BSP_H
#include "sys.h"
#include "driver_RMD.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

void LL_CAN_Receive(CAN_HandleTypeDef* hcan);

u8 RMD_MotorData_Process(CAN_RxHeaderTypeDef MotorMessage,RMD_Motor_Struct* Motor);

void CanInit(void);
unsigned char UserCan1FilterConfig(void);
unsigned char UserCan2FilterConfig(void);
u8 CAN1_Send_Msg(u8* msg,u8 len);
u8 CAN2_Send_Msg(u8* msg,u8 len);
u8 CAN2_Send_Remote_Msg(u8* msg,u8 len);
u8 CAN2_Send_Yaw_MotorAngle_Msg(u8* msg,u8 len);
u8 CAN2_Receive_Shoot_And_Heat(void);
u8 CAN2_Send_Remote_Key_Msg(u8* msg,u8 len);
u8 CAN2_Receive_Chassis_Speed(void);
u8 CAN2_Send_UI_Msg(u8* msg,u8 len);

#endif
