#include "task_chassis.h"
#include "task_remote.h"
#include "driver_remote.h"
#include "math.h"
#include "driver_gimbal.h"
#include "driver_chassis.h"
#include "driver_friction.h"

extern RemoteDataUnion RemoteData;

//遥控器灵敏度
#define YAW_REMOTE_SENSITIVE (0.006f)
#define PITCH_REMOTE_SENSITIVE (0.002f)

enum
{
	REMOTE_MODE=3,
	KEYBOARD_MODE=2,
	AUTO_MODE=1,
}RemoteControlMode;  //控制模式(遥控器、键盘、自动)

u8 FlagGimbalLock=0;
u8 SomeThing[1];
RemoteDataPortStruct RemoteModeProcessData(RemoteDataProcessedStruct	RemoteDataReceive) //由遥控器数据得到车运动的各项数据
{                    //遥控器模式
	RemoteDataPortStruct	RemoteDataPortTemp={0};
	RemoteDataPortTemp.ChassisSpeedX	=	-	RemoteDataReceive.Channel_2;
	RemoteDataPortTemp.ChassisSpeedY	=	-	RemoteDataReceive.Channel_3;

	RemoteDataPortTemp.PitchIncrement	=		RemoteDataReceive.Channel_1;
	RemoteDataPortTemp.YawIncrement		=	-	RemoteDataReceive.Channel_0;
	
	RockerDataConvert(&(RemoteDataPortTemp.ChassisSpeedX),&(RemoteDataPortTemp.ChassisSpeedY));
	
	switch(RemoteDataReceive.RightSwitch) //右摇杆控制摩擦轮和拨弹轮状态
	{
		case 1:RemoteDataPortTemp.Friction=DISABLE;
					RemoteDataPortTemp.FeedMotor=DISABLE;
			break;
		case 2:RemoteDataPortTemp.Friction=ENABLE;
					RemoteDataPortTemp.FeedMotor=ENABLE;
			break;
		case 3:RemoteDataPortTemp.Friction=ENABLE;
					RemoteDataPortTemp.FeedMotor=DISABLE;
			break;
		default:
			break;
	}
	RemoteDataPortTemp.Laser=RemoteDataPortTemp.Friction;
	
	return RemoteDataPortTemp;
}


#define KEY_MIN_SPEED (0.2f)
#define KEY_MAX_SPEED (1.0f)
#define KEY_MID_SPEED	(0.7f)

#define MOUSE_Y_SENTIVIVE (-500)
#define MOUSE_X_SENTIVIVE (-600)
#define MOUSE_Y_SENTIVIVE_SLOW (-200)
#define MOUSE_X_SENTIVIVE_SLOW (-250)
#define AUTO_TIME_BEGINNING (850)
#define AUTO_TIME_MOVE (815)
#define AUTO_TIME_SHOOT (690)
#define AUTO_TIME_BACK (590)

void LaserSpark(u8 *Laser)
{
	static u16 times=0;
	times++;
	if(times>100)
	{
		*Laser=!(*Laser);
		times=0;
	}
}


extern int AutomaticAiming;
extern u8 NoBigBulletFlag;
extern u8 GimbalInitFlag ;
u8 AutoAimingFlag;
extern u8 FeedDogFlag;//看门狗复位变量
extern u8	AimingSequenceSwitch;//瞄准顺序开关
extern u8 BigBulletIncreFlag;
u8 NoHeatLimitFlag = 0;//自杀模式Flag
u8 Key_Mode_Friction_Flag = 0;//键盘模式用于摩擦轮开关的flag
u8 High_Accuracy_Shoot_Flag = 0;//键盘模式用于开启狙击模式的flag
u8 High_Change = 0;

extern u8 FlagFrictionSpeed;
int FlagFrictionSpeedCount = 0;
int UseChangeFriction = 0;


int8_t VisionMoodFlag = 0; // Mood改变 0基本 1打小符 2预测 3大符 4旋转
int8_t VisionColorFlag = 0; // Color改变 0为red 1为blue


int8_t ChangeFrictionSpeed = 0; // 弹速切换
int8_t change_speed = 0;
int8_t ChangeFrictionSpeed_Count = 0;



RemoteDataPortStruct KeyboardModeProcessData(RemoteDataProcessedStruct	RemoteDataReceive) //由遥控器数据得到车运动的各项数据
{                    //键盘模式	
	RemoteDataPortStruct	RemoteDataPortTemp={0};
//	static u8 mouse_r_judge;
//	static u8 mouse_r_t;
	
//	static u16 MouseLCount=0;
	static u8 FlagMagazineOpenAndClose=0;
	static u16 MouseRCount=0,MouseLCount,MouseLCountDelay,MagazineCount=0;
	
	static s16 MouseXSentitiveValue=0;
	static s16 MouseYSentitiveValue=0;
	static u8 FlagCarzyMode=0;
	static u8 MagazineState=0;
	
	static float TurnARoundRef;
	static u8 FlagTurning180=0,FlagTurningRight90=0,FlagTurningLeft90=0;
	u8 FlagTurningTemp;
	
	static u16 ShiftCount=0;
	static u16 CountKeyB=0;
	static u16 CountKeyC=0;
//-----------------------------按键切换状态结构模型---------------------------	
//	static u8 RemoteDataReceive.KeyQ_judge;
//	static u8 RemoteDataReceive.KeyQ_t;
//	if(RemoteDataReceive.KeyQ==0)
//	{
//		RemoteDataReceive.KeyQ_judge=1;
//	}
//	
//	if((RemoteDataReceive.KeyQ==1)&&(RemoteDataReceive.KeyQ_judge==1))
//	{
//		RemoteDataReceive.KeyQ_t++;
//		if(RemoteDataReceive.KeyQ_t>100)
//			RemoteDataReceive.KeyQ_t=0;
//		RemoteDataReceive.KeyQ_judge=0;
//	}
//	
//	if(RemoteDataReceive.KeyQ_t%2==1)
//		RemoteDataPortTemp.Friction=1;					//事件改这里
//	else
//		RemoteDataPortTemp.Friction=0;					//事件改这里
//--------------------------------------------------------------------------

//--------------------WIFI____CALL_ENGINEER---------------------------------
//	if(key_c)
//	{
//		CAN1_Send_Msg_CallEngineer(SomeThing,1);
//	}
//--------------------------------------------------------------------------

//*****************狙击模式******************************
// CountKey++;
	if(RemoteDataReceive.KeyC)
		CountKeyC++;	
	else 
		CountKeyC=0;
	
    if(CountKeyC>10)//长按C键开启或关闭狙击模式
			High_Change = 1;
		
		if(High_Change == 1 && RemoteDataReceive.KeyC == 0)
		{
			if(High_Accuracy_Shoot_Flag == 0)
				High_Accuracy_Shoot_Flag = 1;
			else if(High_Accuracy_Shoot_Flag == 1)
				High_Accuracy_Shoot_Flag = 0;
			High_Change = 0;
		}
		


//---------------------------底盘按键控制逻辑-------------------------------	
	
	if( High_Accuracy_Shoot_Flag == 0)
	{
//		if(RemoteDataReceive.KeyShift)
//		{
//			RemoteDataPortTemp.ChassisSpeedY=(float)(RemoteDataReceive.KeyS-RemoteDataReceive.KeyW)*(KEY_MIN_SPEED);
//			RemoteDataPortTemp.ChassisSpeedX=(float)(RemoteDataReceive.KeyA-RemoteDataReceive.KeyD)*(KEY_MIN_SPEED);
//		}
//		else
//		{
//			RemoteDataPortTemp.ChassisSpeedY=(float)(RemoteDataReceive.KeyS-RemoteDataReceive.KeyW)*(KEY_MAX_SPEED);
//			RemoteDataPortTemp.ChassisSpeedX=(float)(RemoteDataReceive.KeyA-RemoteDataReceive.KeyD)*(KEY_MAX_SPEED);
//		}
  }
	else if(High_Accuracy_Shoot_Flag ==1)
	{
		 if(RemoteDataReceive.KeyW)
		 {
			  PitchSetLocationValueChange(1.0f/8191.0f);
		 }
		 if(RemoteDataReceive.KeyS)
		 {
			  PitchSetLocationValueChange(-1.0f/8191.0f);
		 }
		 if(RemoteDataReceive.KeyA)
		 {
			  YawSetLocationValueChange(1.0f/8191.0f);
		 }
		 if(RemoteDataReceive.KeyD)
		 {
			  YawSetLocationValueChange(-1.0f/8191.0f);
		 }
	}
	
	
	
	
	
/*  改变摩擦轮转速逻辑   */
	if(RemoteDataReceive.KeyX)
		ChangeFrictionSpeed_Count ++;
	else
		ChangeFrictionSpeed_Count = 0;
	
	if(ChangeFrictionSpeed_Count > 30)
		change_speed = 1;
	
	if(change_speed == 1 && RemoteDataReceive.KeyX != 1)
	{
		ChangeFrictionSpeed = 1;
		change_speed = 0;
	}
	
/*   */
	
	
	
//-------------------------鼠标精度控制--------------------------------
	if(RemoteDataReceive.KeyShift)
	{
		MouseYSentitiveValue = MOUSE_Y_SENTIVIVE_SLOW;
		MouseXSentitiveValue = MOUSE_X_SENTIVIVE_SLOW;
	}
	else
	{
		MouseYSentitiveValue = MOUSE_Y_SENTIVIVE;
		MouseXSentitiveValue = MOUSE_X_SENTIVIVE;
	}
//---------------------------------------------------------------------
	
//---------------------云台鼠标控制逻辑--------------------------------	
	
	if(High_Accuracy_Shoot_Flag ==0)
	{
	  RemoteDataPortTemp.PitchIncrement = MouseYSentitiveValue*RemoteDataReceive.MouseY;
	  RemoteDataPortTemp.YawIncrement = MouseXSentitiveValue*RemoteDataReceive.MouseX;
	}
	
//---------------鼠标按键切换模型----------------------------
//	if(RemoteDataReceive.RightMousePress==0)
//	{
//		mouse_r_judge=1;
//	}
//	
//	if((RemoteDataReceive.RightMousePress==1)&&(mouse_r_judge==1))
//	{
//		mouse_r_t++;
//		if(mouse_r_t>100)
//			mouse_r_t=0;
//		mouse_r_judge=0;
//	}
//	
//	if(mouse_r_t%2==1)
//		RemoteDataPortTemp.Friction = ENABLE;
//	else
//		RemoteDataPortTemp.Friction = DISABLE;
//-----------------------------------------------------------

//*****************鼠标射击模型******************************

  if(Key_Mode_Friction_Flag == 1)
		RemoteDataPortTemp.Friction=1;
	else
		RemoteDataPortTemp.Friction=0;

	if(RemoteDataReceive.RightMousePress)
	{
		AutomaticAiming=1;
//		MouseRCount++;
//		if(MouseRCount>200)
//		{
//			if (AutoAimingFlag==0)
//			{
//				AutomaticAiming=1;
//				AutoAimingFlag=1;
//			}
//		}
	}
	else
	{
		AutomaticAiming=0;
//		if (MouseRCount>0&&MouseRCount<200)
//		{
//			#if 0  //调试模式
//			RemoteDataPortTemp.Friction=!RemoteDataPortTemp.Friction;
//			RemoteDataPortTemp.Laser=!RemoteDataPortTemp.Laser;
//			#else //比赛模式，摩擦轮开启就不关闭
//			RemoteDataPortTemp.Friction=1;
//			RemoteDataPortTemp.Laser=1;
//			#endif 
//		}		
//		MouseRCount=0;//AutoAimingFlag=0;
	}

	if(RemoteDataPortTemp.Friction)
	{
			if(RemoteDataReceive.LeftMousePress)
			{
				RemoteDataPortTemp.FeedMotor = RemoteDataReceive.LeftMousePress;
				MouseLCount++;
			}
			else
			{
				MouseLCount=0;
				BigBulletIncreFlag=0;
			}
			
			if(MouseLCount>40)
			{
//					MouseLCountDelay++;
//					if(MouseLCountDelay>1)
//					{
//							if (BigBulletIncreFlag)
//							{
//								NoBigBulletFlag=0;
//				//			RemoteDataPortTemp.FeedMotor =0;//如果需要成单发模式，则去掉注释
//							}
//							else 
//								NoBigBulletFlag=1;
//							
//							MouseLCountDelay=0;
//					}
		   }
		   else
		   {
			    RemoteDataPortTemp.FeedMotor = RemoteDataReceive.LeftMousePress;
		   }	
	}
	else
	{
		MouseLCount=0;
		RemoteDataPortTemp.FeedMotor = DISABLE;
	}
//---------------------------------------------------------------------
	
//*****************自杀模式******************************

if(RemoteDataReceive.KeyV)
	NoHeatLimitFlag = 1;
else
	NoHeatLimitFlag = 0;

	
//----------------------------Turning control logic----------------------
//	FlagTurningTemp = FlagTurningRight90 + FlagTurningLeft90 + FlagTurning180;
//	if(RemoteDataReceive.KeyG)
//	{
//		if(FlagTurningTemp==0)
//		{
//			FlagTurning180=1;
//			TurnARoundRef=GetYawGyroValue()+0.5f;
//		}
//	}
//	
//	FlagTurningTemp = FlagTurningRight90 + FlagTurningLeft90 + FlagTurning180;
//	if(RemoteDataReceive.KeyQ)
//	{
//		if(FlagTurningTemp==0)
//		{
//			FlagTurningRight90=1;
//			TurnARoundRef=GetYawGyroValue()+0.25f;
//		}
//	}

//	FlagTurningTemp = FlagTurningRight90 + FlagTurningLeft90 + FlagTurning180;
//	if(RemoteDataReceive.KeyE)
//	{
//		if(FlagTurningTemp==0)
//		{
//			FlagTurningLeft90=1;
//			TurnARoundRef=GetYawGyroValue()-0.25f;
//		}
//	}
//---------------------------------------------------------------------
//	if(RemoteDataReceive.KeyCtrl)
//	{
//		ShiftCount++;
//		if(ShiftCount>30)
//		{
//			if(RemoteDataReceive.KeyShift)
//			{
//					SetChassisFollowRefTargetValue();
//			}else
//			{
//				RemoteDataPortTemp.FlagChangeFollow = ENABLE;
//				SetChassisFollowRef(GetYawEncoderValue());				
//			}
//		}
//	}
//	else
//	{
//		if(ShiftCount>0&&ShiftCount<20)
//		{
//			RemoteDataPortTemp.FlagChangeFollow = DISABLE;
//			ChassisFollowInit();
//		}
//		ShiftCount=0;
//	}
	
	
	
//----------------------------crazy control logic----------------------
	if(RemoteDataReceive.KeyB)
	{
		CountKeyB++;	
	}
	else 
	{
		if (CountKeyB>10&&CountKeyB<50)
		{
			GimbalInit();
			GimbalInitFlag=1;//B=云台PID和疯转复位初始化
		}
		else if(CountKeyB>50)
		{
				GimbalPIDClear();
				FeedDogFlag=0;//长按B软件复位
		}
		CountKeyB=0;
	}
//----------------------------shake control logic---------------------
	
//--------------------------------------------------------------------
//	if(RemoteDataReceive.KeyZ)
//	{
//		RemoteDataPortTemp.ShakeEnable=ENABLE;
//	}
//	
//	if(RemoteDataReceive.KeyX)
//	{
//		RemoteDataPortTemp.ShakeEnable=DISABLE;
//	}
	
//----------------------------弹仓控制逻辑-------------------------	
	if(RemoteDataReceive.KeyF)
	{
		 Key_Mode_Friction_Flag=1;
//		FlagTurning180=0;
//		FlagTurningLeft90=0;
//		FlagTurningRight90=0;
//		RemoteDataPortTemp.Magazine=DISABLE;
//		FlagGimbalLock=0;
//		if(FlagMagazineOpenAndClose)
//		{
////			CAN1_Send_Msg_shoot_clear(SomeThing,1);
//			RemoteDataPortTemp.Laser=DISABLE;
//			FlagMagazineOpenAndClose=0;
//			RemoteDataPortTemp.Friction=MagazineState;
		}
//	}
//	
	if(RemoteDataReceive.KeyR)
	{
		 Key_Mode_Friction_Flag=0;
//		FlagMagazineOpenAndClose=1;
//		FlagGimbalLock=1;
//		MagazineCount=0;
//		MagazineState=RemoteDataPortTemp.Friction;
	}
//	
//	if(FlagGimbalLock)					//开弹仓补充逻辑
//	{
//		ChassisFollowInit();
//		FlagTurning180=0;
//		FlagTurningLeft90=0;
//		FlagTurningRight90=0;
//		RemoteDataPortTemp.PitchIncrement=0;
//		RemoteDataPortTemp.Friction=DISABLE;
//		RemoteDataPortTemp.ShakeEnable=DISABLE;
//		RemoteDataPortTemp.FeedMotor=DISABLE;
//		LaserSpark(&RemoteDataPortTemp.Laser);
//		PitchDataInit();
//		MagazineCount++;
//	}
//	
//	if(MagazineCount > 30)
//	{
//		RemoteDataPortTemp.Magazine=ENABLE;
//		MagazineCount=0;
//	}
//	
//	if(FlagTurningLeft90)
//	{
//		RemoteDataPortTemp.YawIncrement = 5*(TurnARoundRef-GetYawGyroValue());
//		if(RemoteDataPortTemp.YawIncrement>-0.4f)
//		{
//			RemoteDataPortTemp.YawIncrement=-0.4f;
//		}
//		else if(RemoteDataPortTemp.YawIncrement<-1)
//		{
//			RemoteDataPortTemp.YawIncrement=-1;
//		}
//		if(TurnARoundRef+0.02f>GetYawGyroValue())
//		{
//			FlagTurningLeft90=0;
//		}
//	}
//	if(FlagTurningRight90)
//	{
//		RemoteDataPortTemp.YawIncrement = 5*(TurnARoundRef-GetYawGyroValue());
//		if(RemoteDataPortTemp.YawIncrement<0.4f)
//		{
//			RemoteDataPortTemp.YawIncrement=0.4f;
//		}
//		else if(RemoteDataPortTemp.YawIncrement>1)
//		{
//			RemoteDataPortTemp.YawIncrement=1;
//		}
//		if(TurnARoundRef-0.02f<GetYawGyroValue())
//		{
//			FlagTurningRight90=0;
//		}
//	}
//	if(FlagTurning180)
//	{
//		RemoteDataPortTemp.YawIncrement = 3*(TurnARoundRef-GetYawGyroValue());
//		if(RemoteDataPortTemp.YawIncrement<0.4f)
//		{
//			RemoteDataPortTemp.YawIncrement=0.4f;
//		}
//		else if(RemoteDataPortTemp.YawIncrement>1)
//		{
//			RemoteDataPortTemp.YawIncrement=1;
//		}
//		if(TurnARoundRef-0.04f<GetYawGyroValue())
//		{
//			FlagTurning180=0;
//		}
//	}


//	if(RemoteDataReceive.KeyCtrl && RemoteDataReceive.KeyX) // 开启预测
//		VisionMoodFlag = 4;
//	else if(RemoteDataReceive.KeyCtrl && RemoteDataReceive.KeyE)
//		VisionMoodFlag = 0;
	
//	VisionMoodFlag += VisionColorFlag*5;
	
	return RemoteDataPortTemp;
}

RemoteDataPortStruct AutoModeProcessData(RemoteDataProcessedStruct	RemoteDataReceive)
{
	RemoteDataPortStruct	RemoteDataPortTemp={0};
	return RemoteDataPortTemp;
}

RemoteDataPortStruct RemoteDataCalculate(RemoteDataProcessedStruct	RemoteDataReceive)//由遥控器数据得到车运动的各项数据
{
	RemoteDataPortStruct	RemoteDataPortTemp;
	
	RemoteControlMode	=	RemoteDataReceive.LeftSwitch; //左键选择控制模式
	
	switch(RemoteControlMode)
	{
		case	REMOTE_MODE:
			RemoteDataPortTemp	=	RemoteModeProcessData(RemoteDataReceive);
		  AutomaticAiming = 0;
			break;
		case	KEYBOARD_MODE:
			RemoteDataPortTemp	=	KeyboardModeProcessData(RemoteDataReceive);
			break;
		case	AUTO_MODE:
			RemoteDataPortTemp	=	RemoteModeProcessData(RemoteDataReceive);
		  AutomaticAiming = 1;
			break;
	}
	
	return RemoteDataPortTemp;
}

#define CHASSISSPEEDACCELERATE_X (0.04f)
#define CHASSISSPEEDACCELERATE_Y (0.1f)

void ChassisRampProcessed(RemoteDataPortStruct	*RemoteDataPortTemp)
{
	static float ChassisSpeedXSave=0;
	static float ChassisSpeedYSave=0;
	if(fabs(RemoteDataPortTemp->ChassisSpeedX -	ChassisSpeedXSave)>CHASSISSPEEDACCELERATE_X)
	{
		if(RemoteDataPortTemp->ChassisSpeedX>ChassisSpeedXSave)
		{
			RemoteDataPortTemp->ChassisSpeedX = ChassisSpeedXSave + CHASSISSPEEDACCELERATE_X;
		}else
		{
			RemoteDataPortTemp->ChassisSpeedX = ChassisSpeedXSave - CHASSISSPEEDACCELERATE_X;
		}
	}
	
	if(fabs(RemoteDataPortTemp->ChassisSpeedY -	ChassisSpeedYSave)>CHASSISSPEEDACCELERATE_Y)
	{
		if(RemoteDataPortTemp->ChassisSpeedY>ChassisSpeedYSave)
		{
			RemoteDataPortTemp->ChassisSpeedY = ChassisSpeedYSave + CHASSISSPEEDACCELERATE_Y;
		}else
		{
			RemoteDataPortTemp->ChassisSpeedY = ChassisSpeedYSave - CHASSISSPEEDACCELERATE_Y;
		}
	}
	
	ChassisSpeedXSave = RemoteDataPortTemp->ChassisSpeedX;
	ChassisSpeedYSave = RemoteDataPortTemp->ChassisSpeedY;
}

extern u8 Gimbal_Follow_Flag;
void RemoteDataPortProcessed(RemoteDataPortStruct	RemoteDataPort) //使用遥控器数据设定云台Yaw和Pitch运动
{
	  if(Gimbal_Follow_Flag == 0)
		{
	    YawSetLocationValueChange(RemoteDataPort.YawIncrement * YAW_REMOTE_SENSITIVE);
		}
	  PitchSetLocationValueChange(  RemoteDataPort.PitchIncrement * PITCH_REMOTE_SENSITIVE);//负号是为了让遥控器和电机运动匹配
}


RemoteDataPortStruct	RemoteDataPort; //存放由遥控器得到的车的运动学量
u8 RemoteTaskControl()
{
	//Step	1	:	Receive remote raw data from buffer
	RemoteDataProcessedStruct	RemoteDataReceive;
	RemoteDataReceive=RemoteDataProcess(RemoteData); //将联合体原始数据第一步加工
	
	//Step	2	:	Judge Validity
	if(RemoteDataReceive.FlagValidity) //数据合法
	{
		//Step	3	：Process	remote data	and	Save into RemoteDataPort
		RemoteDataPort	=	RemoteDataCalculate(RemoteDataReceive); //由遥控器数据得到车运动的各项数据
		RemoteDataPortProcessed(RemoteDataPort); //使用遥控器数据设定云台Yaw和Pitch运动
		return 0;
	}
	return 1;
}
