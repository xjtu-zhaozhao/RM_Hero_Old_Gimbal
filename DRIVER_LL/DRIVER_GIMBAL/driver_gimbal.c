/****************************************************
*			Title:		云台控制
*			Version:	6.1.2
*			Data:			2017.09.24
*												LD.
*****************************************************/
#include "driver_gimbal.h"
#include "bsp_can.h"
#include "math.h"
#include "driver_feedmotor.h"
#include "driver_hi229um.h"
#include "driver_friction.h"
#include "kalman_filter.h"
#include "driver_remote.h"
#include "task_remote.h"
#include "task_feedmotor.h"


#define RMD_YAW_STDID 0x141
#define USING_RMD 0

#define ENCODER_LINE (8191)
#define GYROY_OFFSET (0)
#define GYROZ_OFFSET (0)

#define PITCH (1)

#define PITCH_LOCATION_KP (5.5f)				
#define PITCH_LOCATION_KI (0)
#define PITCH_LOCATION_KD (0)
#define PITCH_SPEED_KP (5.5f)							
#define PITCH_SPEED_KI (0)
#define PITCH_SPEED_KD (0)

#define PITCH_LOCATION_AP (5.0f)
#define PITCH_LOCATION_BP (25.0f)
#define PITCH_LOCATION_CP (1.0f)
#define PITCH_SPEED_AP    (15.0f)
#define PITCH_SPEED_BP    (60.0f)
#define PITCH_SPEED_CP    (1.0f)

#define YAW (0)

#define YAW_LOCATION_KP (-3.0f)					
#define YAW_LOCATION_KI (0)
#define YAW_LOCATION_KD (0)
#define YAW_LOCATION_KC (0)
#define YAW_SPEED_KP (25.0f)						
#define YAW_SPEED_KI (0.0005f)
#define YAW_SPEED_KD (0.5f)

#define YAW_LOCATION_AP (0.0f)//(-3.0f)
#define YAW_LOCATION_BP (0.0f)//(-9.0f)
#define YAW_LOCATION_CP (0.0f)//(1.0f)
#define YAW_SPEED_AP    (0.0f)//(40.0f)
#define YAW_SPEED_BP    (0.0f)//(100.0f)
#define YAW_SPEED_CP    (0.0f)//(1.0f)

#define YAWLQR_K_TOTAL (1.0)
#define	YAWLQR_K_SPEED (15)
#define	YAWLQR_K_LOCATION (-50.0)

#define PITCHLQR_K_TOTAL (1.0)
#define	PITCHLQR_K_SPEED (-15.0)
#define	PITCHLQR_K_LOCATION (50.0)

extern uint32_t time3 ;
extern uint32_t time4 ;
extern uint32_t time_cnt;
extern u8 High_Accuracy_Shoot_Flag;
extern int VisionMoodFlag;

LQR_struct YawLQR;
LQR_struct PitchLQR;

GimbalMotorStruct	YawMotor,PitchMotor;

extern kalman_filter_init_t yaw_kalman_filter_para ;
extern kalman_filter_init_t pitch_kalman_filter_para ;
extern kalman_filter_init_t reset_kalman_filter_para ;

extern kalman_filter_t yaw_kalman_filter;
extern kalman_filter_t pitch_kalman_filter;


extern int shoot_over;

void GimbalInit(void)  //Yaw轴和Pitch轴位置及PID的初始化
{
	//Yaw轴和Pitch轴位置初始化
	YawMotor.Location.SetLocation=YAW_INIT_VALUE;
	PitchMotor.Location.SetLocation=PITCH_INIT_VALUE;	
	
	//Yaw轴PID初始化
	YawMotor.PIDLocation.OutMax=1;
	YawMotor.PIDLocation.OutMin=-1;
	YawMotor.PIDLocation.calc=&PidCalc;
	YawMotor.PIDLocation.clear=&PidClear;
	YawMotor.PIDLocation.clear(&YawMotor.PIDLocation);
	
	YawMotor.PIDSpeed.OutMax=1;
	YawMotor.PIDSpeed.OutMin=-1;
	YawMotor.PIDSpeed.calc=&PidCalc;
	YawMotor.PIDSpeed.clear=&PidClear;
	YawMotor.PIDSpeed.clear(&YawMotor.PIDSpeed);
	
	YawMotor.PIDLocation.Kp	= YAW_LOCATION_KP;
	YawMotor.PIDLocation.Ki	= YAW_LOCATION_KI;
	YawMotor.PIDLocation.Kd	= YAW_LOCATION_KD;
	YawMotor.PIDLocation.Kc	= YAW_LOCATION_KC;
	YawMotor.PIDLocation.Ap	=	YAW_LOCATION_AP;
	YawMotor.PIDLocation.Bp	=	YAW_LOCATION_BP;
	YawMotor.PIDLocation.Cp	=	YAW_LOCATION_CP;
	
	YawMotor.PIDSpeed.Kp	=	YAW_SPEED_KP;
	YawMotor.PIDSpeed.Ki	=	YAW_SPEED_KI;
	YawMotor.PIDSpeed.Kd	=	YAW_SPEED_KD;
	YawMotor.PIDSpeed.Ap	=	YAW_SPEED_AP;
	YawMotor.PIDSpeed.Bp	=	YAW_SPEED_BP;
	YawMotor.PIDSpeed.Cp	=	YAW_SPEED_CP;
	
	//Pitch轴PID初始化
	PitchMotor.PIDLocation.OutMax=1;
	PitchMotor.PIDLocation.OutMin=-1;
	PitchMotor.PIDLocation.calc=&PidCalc;
	PitchMotor.PIDLocation.clear=&PidClear;
	PitchMotor.PIDLocation.clear(&PitchMotor.PIDLocation);
	
	PitchMotor.PIDSpeed.OutMax=1;
	PitchMotor.PIDSpeed.OutMin=-1;
	PitchMotor.PIDSpeed.calc=&PidCalc;
	PitchMotor.PIDSpeed.clear=&PidClear;
	PitchMotor.PIDSpeed.clear(&PitchMotor.PIDSpeed);
	
	PitchMotor.PIDLocation.Kp	= PITCH_LOCATION_KP;
	PitchMotor.PIDLocation.Ki	= PITCH_LOCATION_KI;
	PitchMotor.PIDLocation.Kd	= PITCH_LOCATION_KD;
	PitchMotor.PIDLocation.Ap	=	PITCH_LOCATION_AP;
	PitchMotor.PIDLocation.Bp	=	PITCH_LOCATION_BP;
	PitchMotor.PIDLocation.Cp	=	PITCH_LOCATION_CP;
	
	PitchMotor.PIDSpeed.Kp	=	PITCH_SPEED_KP;
	PitchMotor.PIDSpeed.Ki	=	PITCH_SPEED_KI;
	PitchMotor.PIDSpeed.Kd	=	PITCH_SPEED_KD;
	PitchMotor.PIDSpeed.Ap	=	PITCH_SPEED_AP;
	PitchMotor.PIDSpeed.Bp	=	PITCH_SPEED_BP;
	PitchMotor.PIDSpeed.Cp	=	PITCH_SPEED_CP;
	
	YawLQR.K_total = YAWLQR_K_TOTAL;
	YawLQR.K_speed = YAWLQR_K_SPEED;
	YawLQR.K_location = YAWLQR_K_LOCATION;
	
	PitchLQR.K_total = PITCHLQR_K_TOTAL;
	PitchLQR.K_speed = PITCHLQR_K_SPEED;
	PitchLQR.K_location = PITCHLQR_K_LOCATION;
	
	//卡尔曼滤波初始化
	kalman_filter_init(&yaw_kalman_filter, &yaw_kalman_filter_para);
  kalman_filter_init(&pitch_kalman_filter, &pitch_kalman_filter_para);
}

void GimbalReturnToInitLocation(u8 IfPitch,u8 IfYaw) //返回初始位置
{
	if(IfYaw)
		YawMotor.Location.SetLocation=YAW_INIT_VALUE;
	if(IfPitch)
		PitchMotor.Location.SetLocation=PITCH_INIT_VALUE;	
}

void GimbalPIDLocationClear(u8 IfPitch,u8 IfYaw) //清PID数据
{
	if(IfYaw)
		YawMotor.PIDLocation.clear(&YawMotor.PIDLocation);
	if(IfPitch)
		PitchMotor.PIDLocation.clear(&PitchMotor.PIDLocation);
}

float gyro_speed_x,gyro_speed_y,gyro_speed_z; 
float YawEncoderSpeed, PitchEncoderSpeed;
float YawEncoderSpeedLast, PitchEncoderSpeedLast;
float YawGyroSpeed, PitchGyroSpeed;
float YawGryoSpeedLast;
int Jscope_Yaw_Speed_Encoder,Jscope_Yaw_Speed_Gyro;//Jscope看曲线,Yaw速度
int Jscope_Pitch_Speed_Encoder,Jscope_Pitch_Speed_Gyro;//Jscope看曲线,Pitch速度
int Jscope_Kalman_Yaw_Speed_Encoder,Jscope_Kalman_Pitch_Speed_Encoder;//Jscope看曲线,Kalman滤波后速度
int Jscope_MF_Yaw_Speed_Encoder,Jscope_MF_Pitch_Speed_Encoder;//Jscope看曲线,均值滤波后速度
float Mean_Fliter_K = 0.05;//均值滤波系数


void GimbalSpeedDataUpdate()								//云台速度更新
{
	
	YawEncoderSpeed   = ((short int)((YawMotor.CANReceiveMessege[2]<<8)|YawMotor.CANReceiveMessege[3]))/320.0f;
	PitchEncoderSpeed = ((short int)((PitchMotor.CANReceiveMessege[2]<<8)|PitchMotor.CANReceiveMessege[3]))/320.0f;
	Jscope_Yaw_Speed_Encoder = (int)(YawEncoderSpeed*10000);
	Jscope_Pitch_Speed_Encoder = (int)(PitchEncoderSpeed*10000);
		
	HI229_Get_Gyroscope_Speed(&gyro_speed_x,&gyro_speed_y,&gyro_speed_z);
	
	#if 0 //使用编码器反馈pitch的速度(编码器返回的值在某个角度会有较大抖动，需要做卡尔曼滤波或者均值滤波)
	  PitchMotor.Speed.Speed = PitchEncoderSpeed;
	  	#if 0 //卡尔曼滤波
				yaw_kalman_filter_para.xhat_data[0] = YawEncoderSpeed;
				yaw_kalman_filter_para.xhat_data[1] = 0;
				pitch_kalman_filter_para.xhat_data[0] = PitchEncoderSpeed;
				pitch_kalman_filter_para.xhat_data[1] = 0;
				kalman_filter_init(&yaw_kalman_filter, &yaw_kalman_filter_para);
				kalman_filter_init(&pitch_kalman_filter, &pitch_kalman_filter_para);
				float *pitch_kf_result = kalman_filter_calc(&pitch_kalman_filter, PitchEncoderSpeed,0);
				float *yaw_kf_result = kalman_filter_calc(&yaw_kalman_filter, YawEncoderSpeed, 0);
				//YawMotor.Speed.Speed	=	yaw_kf_result[0];
				//PitchMotor.Speed.Speed=  pitch_kf_result[0];
				Jscope_Kalman_Yaw_Speed_Encoder   = (int)(yaw_kf_result[0] * 10000);
				Jscope_Kalman_Pitch_Speed_Encoder = (int)(pitch_kf_result[0] * 10000);
			#endif		
			#if 1 //均值滤波
				//经测试，似乎均值滤波的系数小一点对于抑制特定位置的振动比较有用。相应的，增大速度环的Kp需要减小均值滤波系数
				PitchMotor.Speed.Speed = PitchEncoderSpeed * Mean_Fliter_K + PitchEncoderSpeedLast * (1 - Mean_Fliter_K);
				Jscope_MF_Pitch_Speed_Encoder = (int)(PitchMotor.Speed.Speed * 10000);
				PitchEncoderSpeedLast = PitchMotor.Speed.Speed;
			#endif
	#else //使用陀螺仪反馈pitch的速度
	  PitchGyroSpeed = gyro_speed_y / 30.0 ; //除以30是为了归一化
	  PitchMotor.Speed.Speed = PitchGyroSpeed;
		if(PitchGyroSpeed!=YawGryoSpeedLast)
		{
			 time4 = time_cnt - time3;
			 time3 = time_cnt;
		}
			YawGryoSpeedLast = PitchGyroSpeed;
	#endif
	
	#if 0 //使用编码器反馈Yaw的速度
	  YawMotor.Speed.Speed = YawEncoderSpeed;
	#else
	  YawGyroSpeed = gyro_speed_z / 30.0 ; //除以30是为了归一化
	  YawMotor.Speed.Speed = YawGyroSpeed;
	#endif
}


GyroDataStruct YawPitchGyroDataUpdate(float YawData,float PitchData)	//陀螺仪更新
{                                                                     //主要解决了过零点且只有位置信息
	GyroDataStruct GyroData;
	float YawGyroDataTemp;
	static float YawGyroDataLast=0;
	static int YawGyroCount=0;
	
	YawGyroDataTemp	=	YawData;
	YawGyroDataTemp	=	YawGyroDataTemp	/	360.0f;
	
	if			(YawGyroDataTemp	-	YawGyroDataLast	>	0.8f)
		YawGyroCount--;
	else if	(YawGyroDataTemp	-	YawGyroDataLast	<	-0.8f)
		YawGyroCount++;
	
	YawGyroDataLast 	= YawGyroDataTemp ;
	GyroData.Yaw	=	YawGyroDataTemp + YawGyroCount;
	
	GyroData.Pitch	=	PitchData;
	GyroData.Pitch	=	GyroData.Pitch / 180.0f;
	return GyroData;
}

extern RMD_Motor_Struct Motor_YAW_RMD;
int Jscope_Pitch_Location_Encoder,Jscope_Yaw_Location_Encoder;
float EncoderYawLocation = 0;
EncoderDataStruct YawPitchEncoderDataUpdate()								//编码器数据更新
{                                                           //主要在解决过零点且只有位置信息
	EncoderDataStruct EncoderData;
	static float YawEncoderDataTemp=YAW_TEMPSET,YawEncoderDataLast=YAW_TEMPSET;
	static int YawEncoderCount=0;
	
	static float PitchEncoderDataTemp=PITCH_TEMPSET,PitchEncoderDataLast=PITCH_TEMPSET;
	static int PitchEncoderCount=0;
	
	#if USING_RMD //云台电机中间使用过一段时间的RMD电机
//	Motor_ReadcircleAngle(RMD_YAW_STDID);
	Jscope_Yaw_Location_Encoder = (int)YawEncoderDataTemp;
	YawEncoderDataTemp = Motor_YAW_RMD.circleAngle / 36000.0f ;
	#else //正常的6020作为Yaw电机
	YawEncoderDataTemp	=	(short int)((YawMotor.CANReceiveMessege[0]<<8)|YawMotor.CANReceiveMessege[1]);
	Jscope_Yaw_Location_Encoder = (int)YawEncoderDataTemp;
	YawEncoderDataTemp	=	YawEncoderDataTemp	/	ENCODER_LINE;
	EncoderYawLocation = YawEncoderDataTemp;
	#endif
	
	if	(YawEncoderDataTemp	-	YawEncoderDataLast	>	0.8f)
		YawEncoderCount--;
	else if	(YawEncoderDataTemp	-	YawEncoderDataLast	<	-0.8f)
		YawEncoderCount++;
	
	EncoderData.Yaw	=	YawEncoderCount	+	YawEncoderDataTemp;
	YawEncoderDataLast	=	YawEncoderDataTemp;
	
	PitchEncoderDataTemp	=	(short int)((PitchMotor.CANReceiveMessege[0]<<8)|PitchMotor.CANReceiveMessege[1]);
	Jscope_Pitch_Location_Encoder = (int)PitchEncoderDataTemp;
	PitchEncoderDataTemp	=	PitchEncoderDataTemp	/	ENCODER_LINE;
//	
//	if			(PitchEncoderDataTemp	-	PitchEncoderDataLast	>	0.8f)
//		PitchEncoderCount--;
//	else if	(PitchEncoderDataTemp	-	PitchEncoderDataLast	<	-0.8f)
//		PitchEncoderCount++;

//	EncoderData.Pitch	=	PitchEncoderCount	+	PitchEncoderDataTemp;
//	PitchEncoderDataLast	=	PitchEncoderDataTemp;
	
	EncoderData.Pitch	= PitchEncoderDataTemp;
	
	return EncoderData;
}


GyroDataStruct	GyroDataSave;
EncoderDataStruct	EncoderDataSave;
float HI229Yaw;
float HI229Pitch;
float HI229Roll;
float GetYawEncoderValue()
{
	return	EncoderDataSave.Yaw;
}
float GetYawGyroValue()
{
	return	GyroDataSave.Yaw;
}
void GyroAndEncoderDataGet(void)			//陀螺仪和Yaw\Pitch编码器位置值定时更新，1ms
{
	//陀螺仪数据解码
	get_HI229UMGyroData();
	
	if(HI229_Get_Gyroscope_Location(&HI229Yaw,&HI229Pitch,&HI229Roll)==0)
	{
		 GyroDataSave = YawPitchGyroDataUpdate(HI229Yaw,HI229Pitch);
	}
		
	//编码器数据更新
	EncoderDataSave	=	YawPitchEncoderDataUpdate();
	
}


GimbalSetLocationStruct GimbalSetLocationData;
void GimbalDataInput(GimbalSetLocationStruct GimbalData) //主要负责位置设定值的更新
{
	static u8 FlagPitchUseEncoderTemp=1,FlagYawUseEncoderTemp=0;
	
	GimbalSetLocationData.YawSetLocation	=	GimbalData.YawSetLocation;
	GimbalSetLocationData.PitchSetLocation=	GimbalData.PitchSetLocation;
	
  //云台电机设定值给定
	PitchMotor.Location.SetLocation	=	GimbalData.PitchSetLocation;
	YawMotor.Location.SetLocation	=	GimbalData.YawSetLocation;
	
	if(GimbalData.FlagPitchUseEncoder)
		PitchMotor.Location.Location	=	EncoderDataSave.Pitch;
	else
		PitchMotor.Location.Location	=	GyroDataSave.Pitch;
 	if(GimbalData.FlagYawUseEncoder)
		YawMotor.Location.Location	=	EncoderDataSave.Yaw;
	else
		YawMotor.Location.Location	=	GyroDataSave.Yaw;
	
	//陀螺仪——编码器变换
	//切换模式的时候保存当前数据，防止突变：
	if(FlagPitchUseEncoderTemp!=GimbalData.FlagPitchUseEncoder)
	{
		PitchMotor.Location.SetLocation	=	PitchMotor.Location.Location;
		PitchMotor.PIDLocation.clear();
//		PitchSetLocationValueChange(PitchMotor.Location.SetLocation);
	}	
	if(FlagYawUseEncoderTemp!=GimbalData.FlagYawUseEncoder)
	{
		YawMotor.Location.SetLocation	=	YawMotor.Location.Location;
		YawMotor.PIDLocation.clear();
//  	YawSetLocationValueChange(YawMotor.Location.SetLocation);
	}
	FlagPitchUseEncoderTemp=GimbalData.FlagPitchUseEncoder;
	FlagYawUseEncoderTemp = GimbalData.FlagYawUseEncoder;
	
}

extern u8 Remote_Lost_Flag;
extern u8 High_Accuracy_Shoot_Flag ;
extern u8 Is_Friction_Speed;
extern u8 NoHeatLimitFlag ;
float RMD_test=0;
extern FeedMotorStruct FeedMotor;
extern FrictionStruct FrictionMotorR,FrictionMotorL;
extern RemoteDataUnion RemoteData; 
extern RMD_Motor_Struct Motor_YAW_RMD;
u8 Send_Remote_Count = 0;
u8 Send_Remote_Count1 = 0;
extern u8 FeedDogFlag;
int Jscope_Pitch_Location,Jscope_Yaw_Location;
int Jscope_Pitch_Speed,Jscope_Yaw_Speed;
int Jscope_Pitch_Current,Jscope_Yaw_Current;
int Jscope_Yaw_Setlocation,Jscope_Pitch_Setlocation;

uint32_t Vision_Distance = 0;
uint32_t Vision_Distance_Last = 0;

uint8_t YawUsePID = 0;
float DebugYawChange = 0;
uint8_t PitchUsePID = 0;
float DebugPitchChange = 0;

u8 Mood_flag = 0x00;
u8 Key = 0x00;
int Normal_Mood_flag_count = 0;
int Spin_Mood_flag_count = 0;
int Fixed_Mood_flag_count = 0;

extern u8 FlagFrictionSpeed;
float UI_Pitch = 0;
u8 UI_Friction = 0;


void GimbalControlCalculateAndSend(void) //PID计算及CAN信息发送
{
	u8 Can2GimbalSendMessege[8]={0};
	u8 Can1GimbalSendMessege[8]={0};
	u8 CanGimbalSendZeroMessege[8]={0};
	u8 Can2GimbalSendRemoteMessege[8]={0};
	u8 Can2GimbalSendRemoteKeyMessege[8]={0};
	u8 Can2UIMessege[8] = {0};
	
	if(PitchUsePID)
	{
		PitchMotor.PIDLocation.Ref	=	PitchMotor.Location.SetLocation;
		PitchMotor.PIDLocation.Fdb	=	PitchMotor.Location.Location;
		PitchMotor.PIDLocation.calc(&PitchMotor.PIDLocation);
		PitchMotor.Speed.SetSpeed	=	PitchMotor.PIDLocation.Out;	
		PitchMotor.PIDSpeed.Ref	=	PitchMotor.Speed.SetSpeed;
		PitchMotor.PIDSpeed.Fdb	=	PitchMotor.Speed.Speed;	
		PitchMotor.PIDSpeed.calc(&PitchMotor.PIDSpeed);
	}
	else
	{
		 PitchMotor.PIDSpeed.Out = PitchLQR.K_total * (
		                         - PitchLQR.K_location * PitchMotor.Location.Location
		                         - PitchLQR.K_speed * PitchMotor.Speed.Speed
		                         + PitchLQR.K_location * PitchMotor.Location.SetLocation );
		 if(PitchMotor.PIDSpeed.Out > 1) PitchMotor.PIDSpeed.Out = 1;
		 else if(PitchMotor.PIDSpeed.Out < -1) PitchMotor.PIDSpeed.Out = -1;
	}
	
	if(DebugPitchChange != 0)
	 PitchSetLocationValueChange(DebugPitchChange);
	DebugPitchChange = 0 ;
	
	if(YawUsePID)
	{
		YawMotor.PIDLocation.Ref	=	YawMotor.Location.SetLocation;
		YawMotor.PIDLocation.Fdb	=	YawMotor.Location.Location;
		YawMotor.PIDLocation.calc(&YawMotor.PIDLocation);	
		YawMotor.Speed.SetSpeed	=	YawMotor.PIDLocation.Out;	
		YawMotor.PIDSpeed.Ref	=	YawMotor.Speed.SetSpeed;
		YawMotor.PIDSpeed.Fdb	=	YawMotor.Speed.Speed;
		YawMotor.PIDSpeed.calc(&YawMotor.PIDSpeed);
	}
	else
	{
		 YawMotor.PIDSpeed.Out = YawLQR.K_total * (
		                         - YawLQR.K_location * YawMotor.Location.Location
		                         - YawLQR.K_speed * YawMotor.Speed.Speed
		                         + YawLQR.K_location * YawMotor.Location.SetLocation );
		 if(YawMotor.PIDSpeed.Out > 1) YawMotor.PIDSpeed.Out = 1;
		 else if(YawMotor.PIDSpeed.Out < -1) YawMotor.PIDSpeed.Out = -1;
	}
	
	if(DebugYawChange != 0)
	 YawSetLocationValueChange(DebugYawChange);
	DebugYawChange = 0 ;
	
	Jscope_Pitch_Location = (int)(10000*PitchMotor.Location.Location);
	Jscope_Yaw_Location = (int)(10000*YawMotor.Location.Location);
	Jscope_Pitch_Speed = (int)(10000*PitchMotor.Speed.Speed);
	Jscope_Yaw_Speed = (int)(10000*YawMotor.Speed.Speed);
	Jscope_Yaw_Setlocation = (int)(10000*YawMotor.Location.SetLocation);
	Jscope_Pitch_Setlocation = (int)(10000*PitchMotor.Location.SetLocation);
	Jscope_Pitch_Current = (int)(10000*PitchMotor.PIDSpeed.Out);
	Jscope_Yaw_Current = (int)(10000*YawMotor.PIDSpeed.Out);
	

//CAN2电机
	Can2GimbalSendMessege[0]	=	((s16)(YawMotor.PIDSpeed.Out*30000))>>8;
	Can2GimbalSendMessege[1]	=	((s16)(YawMotor.PIDSpeed.Out*30000))&0x00ff;	
	Can2GimbalSendMessege[2]  = ((int16_t)(FeedMotor.PIDSpeed.Out*10000))>>8;
	Can2GimbalSendMessege[3]  = ((int16_t)(FeedMotor.PIDSpeed.Out*10000))&0x00ff;	
	
//CAN1电机
	Can1GimbalSendMessege[0]	=	((s16)(PitchMotor.PIDSpeed.Out*30000))>>8;
	Can1GimbalSendMessege[1]	=	((s16)(PitchMotor.PIDSpeed.Out*30000))&0x00ff;	
	Can1GimbalSendMessege[6]	=	((s16)(FrictionMotorR.PIDSpeed.Out*30000))>>8;
	Can1GimbalSendMessege[7]	=	((s16)(FrictionMotorR.PIDSpeed.Out*30000))&0x00ff;	
	Can1GimbalSendMessege[2]	=	((s16)(FrictionMotorL.PIDSpeed.Out*30000))>>8;
	Can1GimbalSendMessege[3]	= ((s16)(FrictionMotorL.PIDSpeed.Out*30000))&0x00ff;

//云台底盘通信-遥控器和Yaw单圈角度
  for(u8 i=0;i<6;i++)
	{
		 Can2GimbalSendRemoteMessege[i] = RemoteData.RemoteDataRaw[i];
	}
//云台底盘通信-遥控器键鼠八个键位
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyW ;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyA << 1;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyS << 2;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyD << 3;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyShift << 4;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyCtrl << 5;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyQ << 6;
//	Can2GimbalSendRemoteKeyMessege[0] |= RemoteData.RemoteDataProcessed.Key.KeyE <<7;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyB ;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyC << 1;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyF << 2;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyG << 3;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyR << 4;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyV << 5;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyX << 6;
//	Can2GimbalSendRemoteKeyMessege[3] |= RemoteData.RemoteDataProcessed.Key.KeyZ <<7;
//	Can2GimbalSendRemoteKeyMessege[1]  = Remote_Lost_Flag;
//	Can2GimbalSendRemoteKeyMessege[2] |= High_Accuracy_Shoot_Flag ;
//	Can2GimbalSendRemoteKeyMessege[2] |= Is_Friction_Speed << 1;
//	Can2GimbalSendRemoteKeyMessege[2] |= NoHeatLimitFlag << 2;
//	
//	Can2GimbalSendRemoteKeyMessege[4] |= Vision_Distance;
//	Can2GimbalSendRemoteKeyMessege[5] |= Vision_Distance>>8;
//	Can2GimbalSendRemoteKeyMessege[6] |= Vision_Distance>>16;
//	Can2GimbalSendRemoteKeyMessege[7] |= Vision_Distance>>24;





/* 个人方案 */

if(RemoteData.RemoteDataProcessed.Key.KeyQ)
	Spin_Mood_flag_count++;
else
	Spin_Mood_flag_count = 0;

if(RemoteData.RemoteDataProcessed.Key.KeyZ)
	Fixed_Mood_flag_count++;
else
	Fixed_Mood_flag_count=0;



if(RemoteData.RemoteDataProcessed.Key.KeyE)
	Normal_Mood_flag_count++;
else
	Normal_Mood_flag_count = 0;



if(Spin_Mood_flag_count > 10)
	Mood_flag = 0x40;
else if(Fixed_Mood_flag_count > 10)
	Mood_flag = 0x80;
else if(Normal_Mood_flag_count > 10)
	{
		Mood_flag = 0x00;
		High_Accuracy_Shoot_Flag = 0;
	}
	
if(High_Accuracy_Shoot_Flag == 1 || VisionMoodFlag % 5 == 4)
{
	Mood_flag = 0x80;
}



if(RemoteData.RemoteDataProcessed.Key.KeyShift && (Mood_flag & 0x80) != 0x80)
	Mood_flag = Mood_flag | 0x20;
else
	Mood_flag = Mood_flag & 0xD0;

if(RemoteData.RemoteDataProcessed.Key.KeyB)
	Mood_flag = Mood_flag | 0x10;
else
	Mood_flag = Mood_flag & 0xE0;


//if(RemoteData.RemoteDataProcessed.Key.KeyG)
//	shoot_over = 0;


if(RemoteData.RemoteDataProcessed.Key.KeyW)
	Key = Key|0x08;
else
	Key = Key&0x07;

if(RemoteData.RemoteDataProcessed.Key.KeyA)
	Key = Key|0x04;
else
	Key = Key&0x0B;

if(RemoteData.RemoteDataProcessed.Key.KeyS)
	Key = Key|0x02;
else
	Key = Key&0x0D;

if(RemoteData.RemoteDataProcessed.Key.KeyD)
	Key = Key|0x01;
else
	Key = Key&0x0E;



	// UI信息发送
	UI_Pitch = HI229Roll + 90.0;
	Can2UIMessege[0] = (u8)((int)(UI_Pitch));
	Can2UIMessege[1] = (u8)((int)((UI_Pitch-Can2UIMessege[0])*100.0f));
	if(fabs(FrictionMotorR.Speed.Speed) > 0.1 && fabs(FrictionMotorL.Speed.Speed) > 0.1)
		UI_Friction = 0x01;
	else
		UI_Friction = 0x00;
	 
	if(High_Accuracy_Shoot_Flag == 1)
		UI_Friction |= 0x02;
	else
		UI_Friction &= 0xFD;

	
	if(FlagFrictionSpeed == 3)
		UI_Friction &= 0xFB;
	else if(FlagFrictionSpeed == 1)
		UI_Friction |= 0x04;
	
	
	
	Can2UIMessege[2] = (UI_Friction);
	
	
	//


	Can2GimbalSendRemoteKeyMessege[0] = Mood_flag|Key ;
	Can2GimbalSendRemoteKeyMessege[1] = (u8)(UI_Pitch);
	Can2GimbalSendRemoteKeyMessege[2] = (u8)((UI_Pitch-Can2UIMessege[0])*100.0f);
	Can2GimbalSendRemoteKeyMessege[3] = UI_Friction;
    Can2GimbalSendRemoteKeyMessege[4] = 0;
    Can2GimbalSendRemoteKeyMessege[5] = 0;
	Can2GimbalSendRemoteKeyMessege[6] = 0;
	Can2GimbalSendRemoteKeyMessege[7] = 0;

	
	
	//CAN2_Send_UI_Msg(Can2UIMessege,8);
	
	if(Remote_Lost_Flag ==0)
	{
	  CAN1_Send_Msg(Can1GimbalSendMessege,8);
	  CAN2_Send_Msg(Can2GimbalSendMessege,8);
		if(Send_Remote_Count < 3)//间隔轮流发送，为了防止CAN上同时发送太多信息出问题
		{
		   CAN2_Send_Remote_Msg(Can2GimbalSendRemoteMessege,8);
			 Send_Remote_Count ++;
		}
		else 
		{
		   CAN2_Send_Remote_Key_Msg(Can2GimbalSendRemoteKeyMessege,8);
			 Send_Remote_Count = 0;
		}
			 
	}
	else if(Remote_Lost_Flag ==1)//关控保护，云台给底盘全部发0
	{
		CAN1_Send_Msg(CanGimbalSendZeroMessege,8);
		CAN2_Send_Msg(CanGimbalSendZeroMessege,8);
		Can2GimbalSendRemoteMessege[7] = 1; // 关控保护 最后一位发1
		Can2GimbalSendRemoteKeyMessege[7] = 1; // 
		if(Send_Remote_Count1 < 5)
		{
		   CAN2_Send_Remote_Msg(Can2GimbalSendRemoteMessege,8);
			 Send_Remote_Count1 ++;
		}
		else 
		{
		   CAN2_Send_Remote_Key_Msg(Can2GimbalSendRemoteKeyMessege,8);
			 Send_Remote_Count1 = 0;
		}
	}
	
#if DEBUG_USE_GIMBALMOTOR_CANSEND
	CAN2_Send_Msg(Can2GimbalSendMessege,8);
#endif
}

float GetGimbalError()
{
	return fabs(YawMotor.PIDLocation.Err)	+	fabs(PitchMotor.PIDLocation.Err);
}

void GimbalPIDClear()
{
	PitchMotor.PIDLocation.clear(&PitchMotor.PIDLocation);
	YawMotor.PIDLocation.clear(&YawMotor.PIDLocation);
}

void GimbalDataInit()
{
	PitchMotor.Location.SetLocation = PITCH_INIT_VALUE;
	YawMotor.Location.SetLocation = YAW_INIT_VALUE;
}
void PitchDataInit()
{
	PitchMotor.Location.SetLocation = PITCH_INIT_VALUE;
}


