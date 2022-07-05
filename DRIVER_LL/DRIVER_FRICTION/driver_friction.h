/****************************************************
*			Title:		Ä¦²ÁÂÖ
*			Version:	1.0.0
*			Data:			2016.12.06
*												LD.
*****************************************************/
#ifndef __DRIVERFRICTION_H__
#define __DRIVERFRICTION_H__
#include "sys.h"
#include "pid.h"

#define Fric_Ramp 1000

typedef struct
{
	struct{
		float	SetSpeed;
		float	Speed;
	}Speed;
	u8 ReceiveMessege[8];
	PID PIDSpeed;
	float Current;
	u8 Temperature;
}FrictionStruct;

void FrictionInit(void);
void FrictionSpeedDataUpdate(void);
void FrictionCurrentDataUpdate(void);
void FrictionTemperatureDataUpdate(void);
void FrictionDataUpdate(void);
void FrictionSpeedControlLogic(void);
void SetFrictionSetSpeed(float SetSpeed);
void FrictionPIDClear(void);
float GetFrictionRSpeed(void);
float GetFrictionLSpeed(void);
float GetFrictionRCurrent(void);
float GetFrictionLCurrent(void);

void FrictionStop(void);
void FrictionStart(void);
void FrictionRunRamp(void);
void FrictionControl(u8 Judge);
float FrictionSpeedAdjust(void);
void Friction_Adjust();
void Friction_Not_Work_To_Return_Bullet();

#endif
