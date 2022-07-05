#include "task_gimbal.h"
#include "driver_gimbal.h"
#include "driver_feedmotor.h"
#include "driver_friction.h"
#include "kalman_filter.h"
#include "ramp.h"
#include "task_vision.h"
#include "bsp_can.h"
#include "task_remote.h"
#include "kalman_filter.h"
#include "task_feedmotor.h"
#include "driver_heat.h"
#include "driver_remote.h"

u8 GimbalInitFlag = 1;//云台初始化标识位
u8 Gimbal_Follow_Flag = 0;//云台跟随模式标志位

float yaw_OFFSET;
extern GyroDataStruct	GyroDataSave;
extern int8_t VisionMoodFlag;
extern RemoteDataUnion RemoteData; 
extern int AutomaticAiming;

kalman_filter_init_t reset_kalman_filter_para = {0};
kalman_filter_init_t yaw_kalman_filter_para = {
	.xhat_data = {0, 0},
  .P_data = {2, 0, 0, 2},
  .A_data = {1, 0, 0, 1},
  .H_data = {1, 0, 0, 1},
  .Q_data = {1, 0, 0, 1},
  .R_data = {20, 0, 0, 2000}
};
kalman_filter_init_t pitch_kalman_filter_para = 
{
	.xhat_data = {PITCH_INIT_VALUE, 0},
  .P_data = {2, 0, 0, 2},
  .A_data = {1, 0, 0, 1},
  .H_data = {1, 0, 0, 1},
  .Q_data = {1, 0, 0, 1},
  .R_data = {100, 0, 0, 0}// 5000越小越贴近测量值
};

kalman_filter_t yaw_kalman_filter={0};
kalman_filter_t pitch_kalman_filter={0};

extern EncoderDataStruct	EncoderDataSave;
extern GimbalMotorStruct	YawMotor,PitchMotor,FeedMotor;

//用于初始化时的位置斜坡
ramp_t Pitch_Ramp = RAMP_GEN_DAFAULT;
ramp_t Yaw_Ramp	=	RAMP_GEN_DAFAULT;
float PitchInitError=0.0f;
float YawInitError=0.0f;

GimbalSetLocationStruct	GimbalSetLocationDataTemp;
extern RemoteDataPortStruct	RemoteDataPort;
extern u8 Remote_Lost_Flag;
extern u8 Is_Friction_Work;
extern int16_t Communicate_Can_Heat_Limit;
extern u8 High_Accuracy_Shoot_Flag;

int flag = 0;
extern float Yaw_Vision_change;
int Control = 0;
void GimbalControlTask()
{
	
	  //Get gyro and encoder value
		GyroAndEncoderDataGet();  //陀螺仪和Yaw\Pitch编码器位置值定时更新，1ms
	
		if(GimbalInitFlag)  //初始化云台位置	
		{
			GimbalSetLocationDataTemp.FlagPitchUseEncoder	=	1; //使用编码器则置1
			GimbalSetLocationDataTemp.FlagYawUseEncoder	=	0;   //使用陀螺仪则置0
			GimbalSetLocationDataTemp.YawSetLocation	=	GyroDataSave.Yaw;
			GimbalSetLocationDataTemp.PitchSetLocation = PITCH_INIT_VALUE;
			GimbalInitFlag=0;		 
		}
		
		
		//Frition
		FrictionSpeedControlLogic(); //摩擦轮数据更新及速度环PID计算
			if(Remote_Lost_Flag ==0)
			{
					FrictionControl(RemoteDataPort.Friction);
			}
			else
			{
				 FrictionControl(0);//关控关摩擦轮
			}
			FrictionRunRamp();
		//	Friction_Adjust();
			if(Is_Friction_Work == 0)//摩擦轮没有正常工作，可能是因为子弹卡在摩擦轮里了
			{
				//GimbalSetLocationDataTemp.PitchSetLocation = PITCH_LIMIT_MAX_ENCODER - 0.02; //Pitch最大仰角
				Friction_Not_Work_To_Return_Bullet();//运行退弹代码(拨弹盘回转一格，摩擦轮反转)
			}
		
//		else
//		{
//			 FrictionControl(0);
//		}
			
		//Gimbal
			
			
		GimbalDataInput(GimbalSetLocationDataTemp);   //云台Pitch、Yaw位置设定值更新
		GimbalSpeedDataUpdate();									    //云台Pitch、Yaw速度更新
		GimbalControlCalculateAndSend();              //Pitch、Yaw的PID计算及所有CAN信息发送
		
			
			
		//Vision
			USBData(); //和视觉通信
		
			
			
			
			
			
			
			
			
		if(Remote_Lost_Flag == 1)
		{
			GimbalSetLocationDataTemp.YawSetLocation = GyroDataSave.Yaw;//关控保护清位置
			GimbalSetLocationDataTemp.PitchSetLocation = PITCH_INIT_VALUE;//关控保护清位置
			//若不清位置，则重新开控后还是会疯转
		}

}

void YawSetLocationValueChange(float Yaw) 
{
	  GimbalSetLocationDataTemp.YawSetLocation  +=	Yaw  ;
}

void PitchSetLocationValueChange(float Pitch)
{
	  GimbalSetLocationDataTemp.PitchSetLocation	+=	Pitch  ; 
	
	//软件限位：
	if( GimbalSetLocationDataTemp.PitchSetLocation > PITCH_LIMIT_MAX_ENCODER )
		GimbalSetLocationDataTemp.PitchSetLocation = PITCH_LIMIT_MAX_ENCODER;
	else if( GimbalSetLocationDataTemp.PitchSetLocation < PITCH_LIMIT_MIN_ENCODER )
		GimbalSetLocationDataTemp.PitchSetLocation = PITCH_LIMIT_MIN_ENCODER;
}

