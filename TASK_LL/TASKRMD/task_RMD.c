#include "task_RMD.h"
#include "driver_RMD.h"
#include "driver_gimbal.h"
#include "math.h"

extern GimbalMotorStruct	YawMotor;
extern GimbalSetLocationStruct	GimbalSetLocationDataTemp;
extern RMD_Motor_Struct Motor_YAW_RMD;
extern float Relative_Angle;
//仅陀螺仪位置环的参数
float RMD_Yaw_Gyro_Location_Kp1 = 0;
float RMD_Yaw_Gyro_Location_Ap1 = -2800000;
float RMD_Yaw_Gyro_Location_Bp1 = -150000000;
float RMD_Yaw_Gyro_Location_Cp1 = 0.9;

float RMD_Yaw_Gyro_Location_Err = 0;

//陀螺仪位置环和速度环的参数
float RMD_Yaw_Gyro_Location_Kp2 = 0;
float RMD_Yaw_Gyro_Location_Ap2 = -3;
float RMD_Yaw_Gyro_Location_Bp2 = -7;
float RMD_Yaw_Gyro_Location_Cp2 = 1;
float RMD_Yaw_Gyro_Speed_Kp = 0;
float RMD_Yaw_Gyro_Speed_Ap = 22000;
float RMD_Yaw_Gyro_Speed_Bp = 65000;
float RMD_Yaw_Gyro_Speed_Cp = 1;
float RMD_Yaw_Gyro_Speed_Err = 0;
float RMD_Yaw_Gyro_iq_Set = 0;

u8 RMD_Send_Flag = 0;
extern u8 Remote_Lost_Flag;

void RMDControlTask()
{

		 //不能直接让两个CAN发送函数并列，这样会导致第二个CAN发送函数出问题
		 //所以每5ms发一次度角度信息的请求，其余时间一直发控制信息
		 if(RMD_Send_Flag <= 5)
		 {
			 if(Remote_Lost_Flag ==0)
			 {
				 if(GimbalSetLocationDataTemp.FlagYawUseEncoder)//电机自带的编码器位置环
				 {
						Motor_angleControl_1(0x141,(int32_t)(YawMotor.Location.SetLocation*36000));
				 }
				 else//使用陀螺仪时使用自己写的变结构位置环与速度环
				 {
						RMD_Yaw_Gyro_Location_Err = YawMotor.Location.SetLocation - YawMotor.Location.Location;
						#if 0 //仅陀螺仪位置环
							RMD_Yaw_Gyro_Location_Kp1 = RMD_Yaw_Gyro_Location_Ap1 + RMD_Yaw_Gyro_Location_Bp1 * (1 - exp( - RMD_Yaw_Gyro_Location_Cp1 * fabs(RMD_Yaw_Gyro_Location_Err) ) );
							Motor_speedControl(0x141,RMD_Yaw_Gyro_Location_Kp1 * RMD_Yaw_Gyro_Location_Err);
						#else //陀螺仪位置环和速度环
							RMD_Yaw_Gyro_Location_Kp2 = RMD_Yaw_Gyro_Location_Ap2 + RMD_Yaw_Gyro_Location_Bp2 * (1 - exp( - RMD_Yaw_Gyro_Location_Cp2 * fabs(RMD_Yaw_Gyro_Location_Err) ) );
							RMD_Yaw_Gyro_Speed_Err = RMD_Yaw_Gyro_Location_Kp2 * RMD_Yaw_Gyro_Location_Err - YawMotor.Speed.Speed;
							RMD_Yaw_Gyro_Speed_Kp = RMD_Yaw_Gyro_Speed_Ap + RMD_Yaw_Gyro_Speed_Bp * (1 - exp( - RMD_Yaw_Gyro_Speed_Cp * fabs(RMD_Yaw_Gyro_Speed_Err) ) );
							RMD_Yaw_Gyro_iq_Set = RMD_Yaw_Gyro_Speed_Kp * RMD_Yaw_Gyro_Speed_Err;
							if(RMD_Yaw_Gyro_iq_Set > 2000) RMD_Yaw_Gyro_iq_Set = 2000;
							else if(RMD_Yaw_Gyro_iq_Set < -2000) RMD_Yaw_Gyro_iq_Set = -2000;
							Motor_iqControl(0x141,(int32_t)RMD_Yaw_Gyro_iq_Set);
						#endif
				 }
			 }
			 else if(Remote_Lost_Flag ==1)
			 {
	//			  Motor_speedControl(0x141,0);
					Motor_iqControl(0x141,0);
			 }
			 
			 Relative_Angle = (float)(Motor_YAW_RMD.circleAngle - 24317)/36000.0f/3.0f;
			 
			 RMD_Send_Flag ++;
		 }
		 else if(RMD_Send_Flag == 6)
		 {
				Motor_ReadcircleAngle(0x141);//读角度命令
				RMD_Send_Flag++;
		 }
		 else 
		 {
				Motor_ClearerrorState(0x141);//随时清错误标志位，防止电机启动保护机制后无响应
				RMD_Send_Flag = 0;
		 }
}

