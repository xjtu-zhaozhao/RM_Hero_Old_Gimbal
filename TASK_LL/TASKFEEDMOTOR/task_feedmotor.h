/****************************************************
*			Title:		TaskFeedMotor
*			ChipType:	STM32F405RGT6
*			Version:	1.2.3
*			Date:			2017.09.23
*												LD.
*****************************************************/

#ifndef __TASKFEEDMOTOR_H
#define __TASKFEEDMOTOR_H	 
#include "sys.h"

void FeedMotorControlLogic(void);
void LockedMotorDetectionAndProcessed(void);

void FeedMotorSingleShootSet(u8 FeedMotorJudge);
void Shoot_With_Frequency(u8 FeedMotorJudge,int16_t Shoot_Frequency);
void Shoot_With_MicroSwitch(u8 FeedMotorJudge);
void Shoot_Single(u8 FeedMotorJudge);

#endif
