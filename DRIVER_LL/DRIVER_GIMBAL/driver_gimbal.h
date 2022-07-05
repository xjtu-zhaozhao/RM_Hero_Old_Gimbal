/****************************************************
*			Title:		云台控制
*			Version:	6.1.2
*			Data:			2017.09.24
*												LD.
*****************************************************/
#ifndef __DRIVER_GIMBAL_H__
#define __DRIVER_GIMBAL_H__
#include "sys.h"
#include "pid.h"
#include "BSPconfig.h"
#include "task_RMD.h"

#define PitchRamp_Scale (4000)
#define YawRamp_Scale		(2000)

#define PITCH_INIT_VALUE PITCH_INIT_VALUE_SET		//0.19
#define PITCH_TEMPSET (PITCH_INIT_VALUE>0.5f ? 1.0f:0.0f)
#define YAW_INIT_VALUE YAW_INIT_VALUE_SET 		//0.0
#define YAW_TEMPSET	(YAW_INIT_VALUE>0.5f ? 1.0f:0.0f)

#define PITCH_MAX_VALUE (PITCH_INIT_VALUE+0.04f)
#define PITCH_MIN_VALUE (PITCH_INIT_VALUE-0.06f)

#define YAW_MAX_VALUE (YAW_INIT_VALUE+0.16f)
#define YAW_MIN_VALUE (YAW_INIT_VALUE-0.16f)

//PITCH轴软件限位_使用编码器
#define PITCH_LIMIT_MAX_ENCODER (0.735f)     //  -0.015
#define PITCH_LIMIT_MIN_ENCODER (0.6f)     //  -0.165

//PITCH轴软件限位_使用陀螺仪
#define PITCH_LIMIT_MAX_GYRO (0.0f)
#define PITCH_LIMIT_MIN_GYRO (0.0f)

typedef struct					//电机速度相关值
{
	float	SetSpeed;
	float Speed;
}SpeedStruct;						

typedef struct					//电机位置相关值
{
	float	SetLocation;
	float Location;
}LocationStruct;				

typedef struct          //云台速度、位置、PID、CAN原始数组
{
	LocationStruct	Location;
	PID	PIDLocation;
	SpeedStruct	Speed;
	PID	PIDSpeed;
	u8 CANReceiveMessege[8];
}GimbalMotorStruct;


typedef struct           //陀螺仪
{
	float Yaw;
	float Pitch;
}GyroDataStruct;
 
typedef struct            //编码器
{
	float Yaw;
	float Pitch;
}EncoderDataStruct;

typedef struct
{
	 float K_total;
	 float K_speed;
	 float K_location;
}LQR_struct;

typedef struct
{
	float PitchSetLocation;
	float YawSetLocation;
	u8 FlagPitchUseEncoder;
	u8 FlagYawUseEncoder;
}GimbalSetLocationStruct;

void GimbalInit(void);
void GimbalReturnToInitLocation(u8 IfPitch,u8 IfYaw);
void GimbalPIDLocationClear(u8 IfPitch,u8 IfYaw);

float GetYawEncoderValue(void);
float GetYawGyroValue(void);

void GimbalPIDClear(void);

void GimbalDataInit(void);
void PitchDataInit(void);

void GimbalControlTask(void);

void GyroAndEncoderDataGet(void);
EncoderDataStruct YawPitchEncoderDataUpdate(void);
GyroDataStruct YawPitchGyroDataUpdate(float YawData,float PitchData);

void GimbalDataInput(GimbalSetLocationStruct GimbalData);
void GimbalControlCalculateAndSend(void);

void GyroAndEncoderDataGet(void);					//陀螺仪值定时更新，1ms
void GimbalSpeedDataUpdate(void);					//云台速度更新

void YawSetLocationValueChange(float Yaw);
void PitchSetLocationValueChange(float Pitch);

#endif
