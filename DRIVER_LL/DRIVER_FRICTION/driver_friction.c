#include "driver_friction.h"
#include "pid.h"
#include "ramp.h"
#include "math.h"
#include "bsp_can.h"
#include "task_feedmotor.h"
#include "driver_feedmotor.h"
#include "task_remote.h"

#define FRICTION_L_SPEED_KP	     (12.0f)
#define FRICTION_L_SPEED_KI    	 (0.001f)
#define FRICTION_L_SPEED_KD    	 (0.001f)
#define FRICTION_R_SPEED_KP	     (12.0f)
#define FRICTION_R_SPEED_KI	     (0.001f)
#define FRICTION_R_SPEED_KD	     (0.001f)
#define FRICTION_SPEED_RANK1_Ref (0.59f)
#define FRICTION_SPEED_RANK2_Ref (0.59f)//上限10，实际9
#define FRICTION_SPEED_RANK3_Ref (0.59f)//上限16，实际15

#define Bullet_Real_Target_High_Speed    (10.0f)
#define Bullet_Real_Target_Mid_Speed     (8.0f)
#define Bullet_Real_Target_Low_Speed     (6.0f)
#define Bullet_Real_Target_Initial_Speed (5.0f)

float TargetBigBulletSpeed     = (14.4f);//暂定初速度上限
float ActualBigBulletSpeed=0;						 //实际初速度

float FRICTION_SPEED_RANK1;
float FRICTION_SPEED_RANK2;
float FRICTION_SPEED_RANK3;

FrictionStruct FrictionMotorR={0};
FrictionStruct FrictionMotorL={0};

u8 Is_Friction_Work = 0;
u8 Is_Friction_Speed = 0;

//斜坡中使用的变量
float FrictionSpeed=0; 
float FrictionSpeedLast=0;
u8 FrictionChangeFlag=0;
ramp_t  fric_ramp = RAMP_GEN_DAFAULT;
float FrictionStartSpeedR=0;
float FrictionStartSpeedL=0;

u8 FlagFrictionSpeed = 3;//射速控制变量，根据等级以及视觉提供的距离等信息或个人意愿改变射速，123对应低中高速

// 白子弹 体育馆
// 0.47 12.0
// 0.48 12.5
// 0.5  13.5左右 打了一轮后的结果
// 0.516 14 
// 0.532 14.5
// 0.55 15
// 0.565 15.5
// 白色弹 场地
// 0.53 14左右	打了15发后的测试结果
// 0.58 15.5左右
// 白色弹 民宿	打了20发后的测试结果
// 0.532 14.2
// 0.58  效果与场地差不多 15.5 忽高忽低 0.575 为优 间接性出现15.9
// 发光弹 民宿
// 0.58 15.5
// 0.561 15 极差分布都不太稳定
// 0.536 14.5 
// 0.52 14
// 0.501 13.5
// 0.486 13
// 0.473 12.5
// 0.46 12

void FrictionInit(void)
{
	FrictionMotorR.PIDSpeed.OutMax=1;
	FrictionMotorR.PIDSpeed.OutMin=-1;
	FrictionMotorR.PIDSpeed.calc=&PidCalc;
	FrictionMotorR.PIDSpeed.clear=&PidClear;
	FrictionMotorR.PIDSpeed.clear(&FrictionMotorR.PIDSpeed);
	FrictionMotorR.PIDSpeed.Kp=FRICTION_R_SPEED_KP	;
	FrictionMotorR.PIDSpeed.Ki=FRICTION_R_SPEED_KI	;
	FrictionMotorR.PIDSpeed.Kd=FRICTION_R_SPEED_KD	;
	
	FrictionMotorL.PIDSpeed.OutMax=1;
	FrictionMotorL.PIDSpeed.OutMin=-1;
	FrictionMotorL.PIDSpeed.calc=&PidCalc;
	FrictionMotorL.PIDSpeed.clear=&PidClear;
	FrictionMotorL.PIDSpeed.clear(&FrictionMotorL.PIDSpeed);
	FrictionMotorL.PIDSpeed.Kp=FRICTION_L_SPEED_KP	;
	FrictionMotorL.PIDSpeed.Ki=FRICTION_L_SPEED_KI	;
	FrictionMotorL.PIDSpeed.Kd=FRICTION_L_SPEED_KD	;
	
	FRICTION_SPEED_RANK1 = FRICTION_SPEED_RANK1_Ref;
	FRICTION_SPEED_RANK2 = FRICTION_SPEED_RANK2_Ref;
	FRICTION_SPEED_RANK3 = FRICTION_SPEED_RANK3_Ref;

}

extern RemoteDataPortStruct	RemoteDataPort;
extern int8_t ChangeFrictionSpeed;
int FrictionMotorRSpeed, FrictionMotorLSpeed;
int Jscope_FrictionRSpeed,Jscope_FrictionLSpeed;//Jscope看摩擦轮速度曲线
int16_t Count_Friction_Not_Work = 0;
void FrictionSpeedDataUpdate(void)							
{
	FrictionMotorR.Speed.Speed=((int16_t)((FrictionMotorR.ReceiveMessege[2]<<8)|FrictionMotorR.ReceiveMessege[3]));
	FrictionMotorRSpeed = FrictionMotorR.Speed.Speed;
	Jscope_FrictionRSpeed = FrictionMotorR.Speed.Speed;
	FrictionMotorR.Speed.Speed = FrictionMotorR.Speed.Speed/9600;
	
	FrictionMotorL.Speed.Speed=((int16_t)((FrictionMotorL.ReceiveMessege[2]<<8)|FrictionMotorL.ReceiveMessege[3]));
	FrictionMotorLSpeed = FrictionMotorL.Speed.Speed;
	Jscope_FrictionLSpeed = -FrictionMotorL.Speed.Speed;
	FrictionMotorL.Speed.Speed = FrictionMotorL.Speed.Speed/9600;
	
	if(RemoteDataPort.Friction == 1 && FrictionMotorL.Speed.Speed > -0.3 && FrictionMotorR.Speed.Speed < 0.3)
    Is_Friction_Work = 0;
	else
	{
		Is_Friction_Work = 1;
	}
	
	if(FrictionMotorL.Speed.Speed < -0.3 && FrictionMotorR.Speed.Speed > 0.3)
	{
		Is_Friction_Speed = 1;
	}
	else 
	{
		Is_Friction_Speed = 0;
	}
}

void FrictionCurrentDataUpdate(void)		
{
	FrictionMotorR.Current = ((int16_t)((FrictionMotorR.ReceiveMessege[4]<<8)|FrictionMotorR.ReceiveMessege[5]));
	
	FrictionMotorL.Current = ((int16_t)((FrictionMotorL.ReceiveMessege[4]<<8)|FrictionMotorL.ReceiveMessege[5]));
}

void FrictionTemperatureDataUpdate(void)
{
	FrictionMotorR.Temperature = FrictionMotorR.ReceiveMessege[6];
	FrictionMotorL.Temperature = FrictionMotorL.ReceiveMessege[6];
}

void FrictionDataUpdate(void)
{
	FrictionSpeedDataUpdate();
  FrictionCurrentDataUpdate();
  FrictionTemperatureDataUpdate();
}

void FrictionSpeedControlLogic(void) //摩擦轮数据更新及速度环PID计算
{
	FrictionDataUpdate();
	
	FrictionMotorR.PIDSpeed.Ref	=	FrictionMotorR.Speed.SetSpeed;
	FrictionMotorR.PIDSpeed.Fdb	=	FrictionMotorR.Speed.Speed;
	FrictionMotorR.PIDSpeed.calc(&FrictionMotorR.PIDSpeed);
	
	FrictionMotorL.PIDSpeed.Ref	=	FrictionMotorL.Speed.SetSpeed;
	FrictionMotorL.PIDSpeed.Fdb	=	FrictionMotorL.Speed.Speed;
	FrictionMotorL.PIDSpeed.calc(&FrictionMotorL.PIDSpeed);

}

void SetFrictionSetSpeed(float SetSpeed)
{
	FrictionSpeed = SetSpeed;
	FrictionMotorR.Speed.SetSpeed = SetSpeed;
	FrictionMotorL.Speed.SetSpeed = - SetSpeed;
}

void FrictionPIDClear(void)
{
	FrictionMotorR.PIDSpeed.clear(&FrictionMotorR.PIDSpeed);
	
	FrictionMotorL.PIDSpeed.clear(&FrictionMotorL.PIDSpeed);
}

float GetFrictionRSpeed(void)
{
	return FrictionMotorR.Speed.Speed;
}
float GetFrictionLSpeed(void)
{
	return FrictionMotorL.Speed.Speed;
}
float GetFrictionRCurrent(void)
{
		return FrictionMotorR.Current;
}
float GetFrictionLCurrent(void)
{
		return FrictionMotorL.Current;
}

void FrictionStop()
{
	 SetFrictionSetSpeed(0);
}

float Communicate_Can_Big_Bullet_Actual_Speed;
float Communicate_Can_Big_Bullet_Limit_Speed;
extern int16_t Communicate_Can_Heat_Limit;
extern int16_t Communicate_Can_Heat_Now;
extern u8 High_Accuracy_Shoot_Flag;
int first_flag = 1;
int16_t Last_Communicate_Can_Big_Bullet_Limit_Speed;
void FrictionStart()
{
	
			
			if(Last_Communicate_Can_Big_Bullet_Limit_Speed != Communicate_Can_Big_Bullet_Limit_Speed)
				first_flag = 1;


			if(Communicate_Can_Big_Bullet_Limit_Speed == 16 && first_flag == 1)//根据裁判系统改变转速设定值
			{
				 FlagFrictionSpeed = 3;
				 first_flag = 0;
			}
			else if(Communicate_Can_Big_Bullet_Limit_Speed == 10)
			{
				 FlagFrictionSpeed = 2;
				first_flag = 0;
			}
			
			Last_Communicate_Can_Big_Bullet_Limit_Speed = Communicate_Can_Big_Bullet_Limit_Speed;

			if(ChangeFrictionSpeed == 1 && Communicate_Can_Big_Bullet_Limit_Speed == 16)
			{
				ChangeFrictionSpeed = 0;
				if(FlagFrictionSpeed == 1)
					FlagFrictionSpeed = 3;
				else if(FlagFrictionSpeed == 3)
					FlagFrictionSpeed = 1;
			}
			
			
			switch (FlagFrictionSpeed)
			{
				case 1:
					SetFrictionSetSpeed(FRICTION_SPEED_RANK1);
					break;
				case 2:
					SetFrictionSetSpeed(FRICTION_SPEED_RANK2);
					break;
				case 3:
					SetFrictionSetSpeed(FRICTION_SPEED_RANK3);
					break;
				default:
					SetFrictionSetSpeed(0);
					break;
			}

}


void FrictionRunRamp() //摩擦轮斜坡函数
{
	if(FrictionSpeed != FrictionSpeedLast)
	{
		if(fabs(FrictionSpeed - FrictionSpeedLast)>0.1f)
		{
			ramp_init(&fric_ramp,Fric_Ramp);		
			FrictionChangeFlag = 1;
		}
		FrictionSpeedLast = FrictionSpeed;
	}
	if(FrictionChangeFlag)
	{
		FrictionStartSpeedR = fabs(FrictionMotorR.Speed.Speed);
		FrictionStartSpeedL = fabs(FrictionMotorL.Speed.Speed);
		FrictionChangeFlag=0;
	}

		FrictionMotorR.Speed.SetSpeed =    ramp_calc(&fric_ramp)*(FrictionSpeed-FrictionStartSpeedR)+FrictionStartSpeedR;
		FrictionMotorL.Speed.SetSpeed  =	-(ramp_calc(&fric_ramp)*(FrictionSpeed-FrictionStartSpeedL)+FrictionStartSpeedL);

}

void FrictionControl(u8 Judge)
{
	if(Judge)
		FrictionStart();
	else
		FrictionStop();
}

extern int16_t Communicate_Can_Heat_Limit;
extern int16_t Communicate_Can_Heat_Now;
extern int16_t Communicate_Can_Heat_Now_Last;
float SlowAdjustValue = 0.003f;//子弹射速微调量
extern u8  BigBulletIncreFlag;//当发射子弹时该标志位被置1
extern u8  BigBulletIncreFlag_2;//当发射子弹时该标志位被置1，用于摩擦轮转速调节

//void FrictionSpeedAdjust(void)
//{
//		if(BigBulletIncreFlag_2 == 1)//只有当检测到子弹发射后才根据射速情况改变转速
//		{
//			   BigBulletIncreFlag_2 = 0;
//				if(FlagFrictionSpeed == 3)//处于射速最高档时才根据反馈调整射速
//				{
//						if(Communicate_Can_Big_Bullet_Actual_Speed> (Communicate_Can_Big_Bullet_Limit_Speed + 0.4f))
//							{
//								 FRICTION_SPEED_RANK3 -= SlowAdjustValue;
//							}
//							else if(Communicate_Can_Big_Bullet_Actual_Speed < (Communicate_Can_Big_Bullet_Limit_Speed - 0.4f))
//							{
//								 FRICTION_SPEED_RANK3 += SlowAdjustValue;
//							}
//							else
//							{
//								 FRICTION_SPEED_RANK3  = FRICTION_SPEED_RANK3;
//							}
//				}
//		}
//}

float Bullet_Speed_Last = 0;
float Bullet_Speed_Now = 0;
float Bullet_Speed_Err = 0;

float FrictionSpeedAdjust()
{
	float BigBullet_Adjustment = 0;
	if(Bullet_Speed_Now != 0 )  
	{
		
		Bullet_Speed_Err = TargetBigBulletSpeed - Bullet_Speed_Now;
		if(fabs(Bullet_Speed_Err)<0.2)
			BigBullet_Adjustment = 0;
		else if(fabs(Bullet_Speed_Err)>=0.2 && fabs(Bullet_Speed_Err)<1)
			BigBullet_Adjustment = Bullet_Speed_Err * 0.004;
		else if(fabs(Bullet_Speed_Err) >=1)
			BigBullet_Adjustment = Bullet_Speed_Err * 0.006;
		
	}
	return BigBullet_Adjustment;
}


void Friction_Adjust()
{
	if(Communicate_Can_Big_Bullet_Limit_Speed == 16)
		Bullet_Speed_Now = Communicate_Can_Big_Bullet_Actual_Speed;
	if(Bullet_Speed_Now != Bullet_Speed_Last && Communicate_Can_Big_Bullet_Limit_Speed == 16)
	{
		FRICTION_SPEED_RANK3 += FrictionSpeedAdjust();
		Bullet_Speed_Last = Bullet_Speed_Now;
	}
}




extern FeedMotorStruct FeedMotor;
void Friction_Not_Work_To_Return_Bullet()//若摩擦轮中卡入子弹导致开不了摩擦轮，则运行此退弹程序
{
	    static int16_t Count_Friction = 0;
	    static int16_t Count_Reverse = 0;
	    static u8 Is_Reverse = 0;
	
			SetFeedMotorSetLocation(FeedMotor.Location.Location + 19.20320855615f/6.0f );//拨弹盘反转一格
			MotorLocationControlLogic(); 
	
	    SetFrictionSetSpeed(-0.35);//设定摩擦轮反转
	    if(FrictionMotorL.Speed.Speed>0.2&&FrictionMotorR.Speed.Speed<-0.2)
			{
				 Is_Reverse = 1;//反转成功
			}
			if(Is_Reverse)
			{
				if(Count_Friction < 1000)
				{
				  SetFrictionSetSpeed(0.58);//反转成功之后需要持续设定让摩擦轮正转，否则会被误判为没有重新开启摩擦轮
					Count_Friction++;
				}
				else
					Count_Friction = 0;
			}    
}