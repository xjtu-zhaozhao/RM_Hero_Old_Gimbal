#include "bsp_can.h"
#include "driver_chassis.h"
#include "BSPConfig.h"
#include "task_lostcounter.h"
#include "driver_gimbal.h"
#include "driver_feedmotor.h"
#include "driver_friction.h"
#include "driver_RMD.h"

static CAN_TxHeaderTypeDef Tx1Message;
static CAN_TxHeaderTypeDef Tx2Message;

void CanInit(void)
{
  UserCan1FilterConfig();													//CAN1:底盘电机*4，拨弹电机*1
  UserCan2FilterConfig();													//CAN2:云台电机*2
	HAL_CAN_Start(&hcan1);
	HAL_CAN_Start(&hcan2);
}

unsigned char UserCan1FilterConfig()
{
	CAN_FilterTypeDef  CAN1_FilerConf;

	CAN1_FilerConf.FilterIdHigh=CAN1_FILTER_ID_FMI2<<5;     //32位ID
  CAN1_FilerConf.FilterIdLow=CAN1_FILTER_ID_FMI0<<5;
  CAN1_FilerConf.FilterMaskIdHigh=CAN1_FILTER_ID_FMI3<<5; //32位MASK
  CAN1_FilerConf.FilterMaskIdLow=CAN1_FILTER_ID_FMI1<<5;
  CAN1_FilerConf.FilterFIFOAssignment=CAN_FILTER_FIFO0;//过滤器0关联到FIFO0
  CAN1_FilerConf.FilterBank=0;          //过滤器0
  CAN1_FilerConf.FilterMode=CAN_FILTERMODE_IDLIST;
  CAN1_FilerConf.FilterScale=CAN_FILTERSCALE_16BIT;
  CAN1_FilerConf.FilterActivation=ENABLE; //激活滤波器0
  CAN1_FilerConf.SlaveStartFilterBank=14;
	
	if(HAL_CAN_ConfigFilter(&hcan1,&CAN1_FilerConf)!=HAL_OK) return 1;//滤波器初始化

	__HAL_CAN_ENABLE_IT(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);//FIFO0消息挂起中断允许.	  

	return 0;
}

unsigned char UserCan2FilterConfig()
{
	CAN_FilterTypeDef  CAN2_FilerConf;
	
	CAN2_FilerConf.FilterIdHigh=CAN2_FILTER_ID_FMI2<<5;     //32位ID
  CAN2_FilerConf.FilterIdLow=CAN2_FILTER_ID_FMI0<<5;
  CAN2_FilerConf.FilterMaskIdHigh=CAN2_FILTER_ID_FMI3<<5; //32位MASK
  CAN2_FilerConf.FilterMaskIdLow=CAN2_FILTER_ID_FMI1<<5;
  CAN2_FilerConf.FilterFIFOAssignment=CAN_FILTER_FIFO0<<5;//过滤器0关联到FIFO0
  CAN2_FilerConf.FilterBank=14;          //过滤器0
  CAN2_FilerConf.FilterMode=CAN_FILTERMODE_IDLIST;
  CAN2_FilerConf.FilterScale=CAN_FILTERSCALE_16BIT;
  CAN2_FilerConf.FilterActivation=ENABLE; //激活滤波器0
  CAN2_FilerConf.SlaveStartFilterBank=14;
	
	if(HAL_CAN_ConfigFilter(&hcan2,&CAN2_FilerConf)!=HAL_OK) return 1;//滤波器初始化

	__HAL_CAN_ENABLE_IT(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING);//FIFO0消息挂起中断允许.	  
	return 0;	
}


#define CAN_RFxR_RFOMx_RELEASE (0x0020U)
#define CAN_RFxR_FULL_FLAG (0x0008U)
#define CAN_RFxR_OVERRUN_FLAG (0x0010U)
#define CAN_RFxR_FMPx_MASK (0x0003U)
#define CAN_IER_FMP0 (0x0002U)

uint8_t Data[8];
CAN_RxHeaderTypeDef RxMessage;
extern RMD_Motor_Struct Motor_YAW_RMD;
void LL_CAN_Receive(CAN_HandleTypeDef* hcan)
{
	uint32_t tmp1 = 0U, tmp2 = 0U;
	tmp1 = ((hcan->Instance->RF0R & CAN_RFxR_FULL_FLAG) == CAN_RFxR_FULL_FLAG);
	tmp2 = ((hcan->Instance->RF0R & CAN_RFxR_OVERRUN_FLAG) == CAN_RFxR_OVERRUN_FLAG);
  if(tmp1 || tmp2)
		hcan->Instance->RF0R = CAN_RFxR_FULL_FLAG | CAN_RFxR_OVERRUN_FLAG;
	
	tmp1 = ((hcan->Instance->RF0R & CAN_RFxR_FMPx_MASK) != 0U);
  tmp2 = ((hcan->Instance->IER & CAN_IER_FMP0) == CAN_IER_FMP0);
  
  if(tmp1 && tmp2)
  {	
		RxMessage.IDE = (uint8_t)0x04 & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RIR;
		if (RxMessage.IDE == CAN_ID_STD)
		{
			RxMessage.StdId = 0x000007FFU & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RIR >> 21U);
		}
		else
		{
			RxMessage.ExtId = 0x1FFFFFFFU & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RIR >> 3U);
		}
		RxMessage.RTR = (uint8_t)0x02 & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RIR;
		RxMessage.DLC = (uint8_t)0x0F & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDTR;
		RxMessage.Timestamp = (CAN_RDT0R_TIME & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDTR) >> CAN_RDT0R_TIME_Pos;
		RxMessage.FilterMatchIndex = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDTR >> 8U);
		
		
		Data[0] = (uint8_t)0xFF & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDLR;
		Data[1] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDLR >> 8U);
		Data[2] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDLR >> 16U);
		Data[3] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDLR >> 24U);
		Data[4] = (uint8_t)0xFF & hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDHR;
		Data[5] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDHR >> 8U);
		Data[6] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDHR >> 16U);
		Data[7] = (uint8_t)0xFF & (hcan->Instance->sFIFOMailBox[CAN_RX_FIFO0].RDHR >> 24U);
		
		hcan->Instance->RF0R = CAN_RFxR_RFOMx_RELEASE;
		HAL_CAN_RxFifo0MsgPendingCallback(hcan);
		
	}
}

extern GimbalMotorStruct	YawMotor,PitchMotor;
extern FeedMotorStruct	 	FeedMotor;
extern FrictionStruct FrictionMotorR,FrictionMotorL;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	u8 i;
	if(hcan==&hcan1)
	{
		__HAL_CAN_ENABLE_IT(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
		LostCounterFeed(RxMessage.FilterMatchIndex);
		
		switch(RxMessage.FilterMatchIndex)
		{
			case 0: 
				for(i=0;i<8;i++)
				{
					PitchMotor.CANReceiveMessege[i] = Data[i];
				}
				LostCounterFeed(GIMBAL_MOTOR_PITCH);
				
				break;
			
			case 1: 
				
				break;
				
			case 2:
			  for(i=0;i<8;i++)
				{
					FrictionMotorR.ReceiveMessege[i] = Data[i];
				}				
				break;
				
			case 3:
        for(i=0;i<8;i++)
				{
					FrictionMotorL.ReceiveMessege[i] = Data[i];
				}
				break;
				
			default:
				break;
		}
		
	}else if(hcan==&hcan2)
	{
		__HAL_CAN_ENABLE_IT(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
		
		switch(RxMessage.FilterMatchIndex)
		{
			case 0: 
				for(i=0;i<8;i++)
				{
					FeedMotor.ReceiveMessege[i] = Data[i];
				}
				LostCounterFeed(FEEDMOTOR_LOST_COUNT);
				break;
				
			case 1:
        CAN2_Receive_Chassis_Speed();
				break;
			
			case 2:
				CAN2_Receive_Shoot_And_Heat();
				break;
				
			case 3:
        for(i=0;i<8;i++)
				{
					YawMotor.CANReceiveMessege[i] = Data[i];
				}
				LostCounterFeed(GIMBAL_MOTOR_YAW);
				break;
				
			default:
				break;
		}
	}
}


//RMD电机接受信息处理函数：
//当主机向电机发送读取数据请求后，RMD电机会反馈相关的信息
u8 RMD_MotorData_Process(CAN_RxHeaderTypeDef MotorMessage,RMD_Motor_Struct* Motor)
{
	if(MotorMessage.StdId == 0x141)  //电机地址
	{
		//读参数
		if(Data[0] == 0x30||Data[0] == 0x31||Data[0] == 0x32)
		{
			Motor->anglePidKp = Data[2];
			Motor->anglePidKi = Data[3];
			Motor->speedPidKp = Data[4];
			Motor->speedPidKi = Data[5];
			Motor->iqPidKp = Data[6];
			Motor->iqPidKi = Data[7];
			return 1;
		}
		
		//读加速度
		if((Data[0] == 0x33)||(Data[0] == 0x34))
		{
			*(uint8_t *)(&(Motor->Accel)) = Data[4];
			*((uint8_t *)(&(Motor->Accel))+1) = Data[5];
			*((uint8_t *)(&(Motor->Accel))+2) = Data[6];
			*((uint8_t *)(&(Motor->Accel))+3) = Data[7];
			return 1;
		}
		
		//读编码器
		if(Data[0] == 0x90)
		{
			*(uint8_t *)(&(Motor->encoder)) = Data[2];
			*((uint8_t *)(&(Motor->encoder))+1) = Data[3];
			*(uint8_t *)(&(Motor->encoderRaw)) = Data[4];
			*((uint8_t *)(&(Motor->encoderRaw))+1) = Data[5];
			*(uint8_t *)(&(Motor->encoderOffset)) = Data[6];
			*((uint8_t *)(&(Motor->encoderOffset))+1) = Data[7];
			return 1;
		}
		//编码器的零偏
		if((Data[0] == 0x91)||(Data[0] == 0x19))
		{
			*(uint8_t *)(&(Motor->encoderOffset)) = Data[6];
			*((uint8_t *)(&(Motor->encoderOffset))+1) = Data[7];
			return 1;
		}
		
		//电机角度
		if(Data[0] == 0x92)
		{
			*(uint8_t *)(&(Motor->motorAngle)) = Data[1];
			*((uint8_t *)(&(Motor->motorAngle))+1) = Data[2];
			*((uint8_t *)(&(Motor->motorAngle))+2) = Data[3];
			*((uint8_t *)(&(Motor->motorAngle))+3) = Data[4];
			*((uint8_t *)(&(Motor->motorAngle))+4) = Data[5];
			*((uint8_t *)(&(Motor->motorAngle))+5) = Data[6];
			*((uint8_t *)(&(Motor->motorAngle))+6) = Data[7];
			return 1;
		}
		//单圈角度
		if(Data[0] == 0x94)
		{
			*(uint8_t *)(&(Motor->circleAngle)) = Data[6];
			*((uint8_t *)(&(Motor->circleAngle))+1) = Data[7];
			return 1;
		}
		
		//电机状态1和错误标志命令
		if((Data[0] == 0x9A)||(Data[0] == 0x9B))
		{
			*(uint8_t *)(&(Motor->temperature)) = Data[1];
			
			*(uint8_t *)(&(Motor->voltage)) = Data[3];
			*((uint8_t *)(&(Motor->voltage))+1) = Data[4];
			
			*(uint8_t *)(&(Motor->errorState)) = Data[7];
			return 1;
		}
		
		//电机状态2
		if(Data[0] == 0x9C)
		{
			*(uint8_t *)(&(Motor->temperature)) = Data[1];
			*(uint8_t *)(&(Motor->iq)) = Data[2];
			*((uint8_t *)(&(Motor->iq))+1) = Data[3];
			*(uint8_t *)(&(Motor->speed)) = Data[4];
			*((uint8_t *)(&(Motor->speed))+1) = Data[5];
			*(uint8_t *)(&(Motor->encoder)) = Data[6];
			*((uint8_t *)(&(Motor->encoder))+1) = Data[7];
			return 1;
		}
		
		//电机状态3
		if(Data[0] == 0x9D)
		{
			*(uint8_t *)(&(Motor->temperature)) = Data[1];
			*(uint8_t *)(&(Motor->iA)) = Data[2];
			*((uint8_t *)(&(Motor->iA))+1) = Data[3];
			*(uint8_t *)(&(Motor->iB)) = Data[4];
			*((uint8_t *)(&(Motor->iB))+1) = Data[5];
			*(uint8_t *)(&(Motor->iC)) = Data[6];
			*((uint8_t *)(&(Motor->iC))+1) = Data[7];
			return 1;
		}
	}
	return 0;
}



u8 CAN1_Send_Msg(u8* msg,u8 len)
{
    u16 i=0;
	  uint8_t Data[8];
    Tx1Message.StdId=0x1FF;        //标准标识符
    Tx1Message.ExtId=0x12;        //扩展标识符(29位)
    Tx1Message.IDE=CAN_ID_STD;    //使用标准帧
    Tx1Message.RTR=CAN_RTR_DATA;  //数据帧
    Tx1Message.DLC=len;
    for(i=0;i<len;i++)
			Data[i]=msg[i];
		if(HAL_CAN_AddTxMessage(&hcan1,&Tx1Message,Data,(uint32_t *)CAN_TX_MAILBOX0)!=HAL_OK) return 1;     //发送
    return 0;		
}

u8 CAN2_Send_Msg(u8* msg,u8 len)
{
    u16 i=0;
		uint8_t Data[8];
    Tx2Message.StdId=0x1FF;        //标准标识符
    Tx2Message.ExtId=0x12;        //扩展标识符(29位)
    Tx2Message.IDE=CAN_ID_STD;    //使用标准帧
    Tx2Message.RTR=CAN_RTR_DATA;  //数据帧
    Tx2Message.DLC=len;
    for(i=0;i<len;i++)
			Data[i]=msg[i];
		if(HAL_CAN_AddTxMessage(&hcan2,&Tx2Message,Data,(uint32_t *)CAN_TX_MAILBOX0)!=HAL_OK) return 1;     //发送
    return 0;		
}

u8 CAN2_Send_Remote_Msg(u8* msg,u8 len)
{
    u16 i=0;
		uint8_t Data[8];
    Tx2Message.StdId=0x161;        //标准标识符
    Tx2Message.ExtId=0x12;        //扩展标识符(29位)
    Tx2Message.IDE=CAN_ID_STD;    //使用标准帧
    Tx2Message.RTR=CAN_RTR_DATA;  //数据帧
    Tx2Message.DLC=len;
    for(i=0;i<len;i++)
			Data[i]=msg[i];
		if(HAL_CAN_AddTxMessage(&hcan2,&Tx2Message,Data,(uint32_t *)CAN_TX_MAILBOX0)!=HAL_OK) return 1;     //发送
    return 0;		
}

u8 CAN2_Send_Remote_Key_Msg(u8* msg,u8 len)
{
    u16 i=0;
		uint8_t Data[8];
    Tx2Message.StdId=0x200;        //标准标识符
    Tx2Message.ExtId=0x12;        //扩展标识符(29位)
    Tx2Message.IDE=CAN_ID_STD;    //使用标准帧
    Tx2Message.RTR=CAN_RTR_DATA;  //数据帧
    Tx2Message.DLC=len;
    for(i=0;i<len;i++)
			Data[i]=msg[i];
		if(HAL_CAN_AddTxMessage(&hcan2,&Tx2Message,Data,(uint32_t *)CAN_TX_MAILBOX0)!=HAL_OK) return 1;     //发送
    return 0;		
}

int32_t ID;

u8 CAN2_Send_UI_Msg(u8* msg,u8 len)
{
    u16 i=0;
		uint8_t Data[8];
    Tx2Message.StdId=ID;        //标准标识符
    Tx2Message.ExtId=0x12;        //扩展标识符(29位)
    Tx2Message.IDE=CAN_ID_STD;    //使用标准帧
    Tx2Message.RTR=CAN_RTR_DATA;  //数据帧
    Tx2Message.DLC=len;
    for(i=0;i<len;i++)
			Data[i]=msg[i];
		if(HAL_CAN_AddTxMessage(&hcan2,&Tx2Message,Data,(uint32_t *)CAN_TX_MAILBOX0)!=HAL_OK) return 1;     //发送
    return 0;		
}


extern float Communicate_Can_Big_Bullet_Actual_Speed;
extern float Communicate_Can_Big_Bullet_Limit_Speed;
extern int16_t Communicate_Can_Heat_Limit;
extern int16_t Communicate_Can_Heat_Now;
extern int16_t Communicate_Can_Heat_Now_Last;
extern float BigBulletActualSpeed;
u8 Heat_Update_Count = 0;
extern u8  BigBulletIncreFlag_2;//当发射子弹时该标志位被置1，用于摩擦轮转速调节
u8 CAN2_Receive_Shoot_And_Heat(void)
{
		if(RxMessage.StdId == 0x163)
		{
//			 if(Heat_Update_Count ==0)
//			 {
//			   Communicate_Can_Heat_Now_Last = Communicate_Can_Heat_Now;
//				 Heat_Update_Count++;
//			 }
//			 else if(Heat_Update_Count < 125)
//			 {
//				 Heat_Update_Count++;
//			 }
//			 else
//			 {
//				 Heat_Update_Count = 0;
//				 if( Communicate_Can_Heat_Now > Communicate_Can_Heat_Now_Last)
//				 BigBulletIncreFlag_2 = 1;
//			 }
			 Communicate_Can_Heat_Limit = (int16_t)( Data[0]<<8 | Data[1] );
			 Communicate_Can_Heat_Now = (int16_t)( Data[2]<<8 | Data[3] );
			 Communicate_Can_Big_Bullet_Actual_Speed = (float)( Data[4]<<8 | Data[5] )/1000.0f;
			 Communicate_Can_Big_Bullet_Limit_Speed = (float)( Data[6]<<8 | Data[7]);
			 BigBulletActualSpeed = Communicate_Can_Big_Bullet_Actual_Speed;
		}
		return 1;
}

u8 ChassicCANReceiveMessage[8] = {0};
float Speed_Motor1,Speed_Motor2,Speed_Motor3,Speed_Motor4;
float Speed_x,Speed_y,W_z;
u8 CAN2_Receive_Chassis_Speed(void)
{
			if(RxMessage.StdId == 0x165)
		{
			 for(int i = 0; i < 8; i++)
			 {
				  ChassicCANReceiveMessage[i] = Data[i];
			 }
			 Speed_Motor1 = ((int16_t)((ChassicCANReceiveMessage[0]<<8)|ChassicCANReceiveMessage[1]))*154.0f/60.0f/19.0f/1000.0f;
			 Speed_Motor2 = ((int16_t)((ChassicCANReceiveMessage[2]<<8)|ChassicCANReceiveMessage[3]))*154.0f/60.0f/19.0f/1000.0f;
			 Speed_Motor3 = ((int16_t)((ChassicCANReceiveMessage[4]<<8)|ChassicCANReceiveMessage[5]))*154.0f/60.0f/19.0f/1000.0f;
			 Speed_Motor4 = ((int16_t)((ChassicCANReceiveMessage[6]<<8)|ChassicCANReceiveMessage[7]))*154.0f/60.0f/19.0f/1000.0f;
			 Speed_x = (-Speed_Motor1+Speed_Motor2+Speed_Motor3-Speed_Motor4)/4;
			 Speed_y = (Speed_Motor4 - Speed_Motor1)/2;
			 W_z = (Speed_Motor1+Speed_Motor2+Speed_Motor3+Speed_Motor4)/4;
		}
		return 1;
}
