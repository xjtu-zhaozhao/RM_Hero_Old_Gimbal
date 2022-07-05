#ifndef __DRIVER_RMD_H__
#define __DRIVER_RMD_H__

#include "sys.h"
#include "stm32f4xx.h"


typedef struct
{
	u8 anglePidKp;        //位置环
	u8 anglePidKi;
	u8 speedPidKp;        //速度环
	u8 speedPidKi;
	u8 iqPidKp;           //电流环
	u8 iqPidKi;
	
	int32_t Accel;        //加速度
	
	uint16_t encoder;     //14bit 编码器的数值范围 0~16383，为编码器原始位置减去编码器零偏后的值
	uint16_t encoderRaw;  //14bit 编码器的数值范围 0~16383
	uint16_t encoderOffset;//14bit 编码器的数值范围 0~16383,该点作为电机角度的 0 点
	
	int64_t motorAngle;    //电机角度，正值表示顺时针累计角度，负值表示逆时针累计角度，单位 0.01°/LSB
	uint16_t circleAngle;  //电机单圈角度，以编码器零点为起始点，顺时针增加，再次到达零点时数值回 0，单位 0.01°/LSB，数值范围 0~35999
	
	int8_t temperature;    //电机温度，单位1℃/LSB
	uint16_t voltage;      //电压，单位0.1V/LSB
	uint8_t errorState;    //错误标志，各个代表不同的电机状态
	
	int16_t iq;            //电机的转矩电流值，范围-2048~2048，对应实际转矩电流范围-33A~33A
	int16_t speed;         //电机转速，单位1dps/LSB
	
	int16_t iA;            //A相电流数据，对应实际相电流为 1A/64LSB
	int16_t iB;            //B相电流数据，对应实际相电流为 1A/64LSB
	int16_t iC;            //C相电流数据，对应实际相电流为 1A/64LSB
}RMD_Motor_Struct;
 

//单纯读取PID参数
void Motor_ReadPID(u16 StdId);

//把PID参数写入RAM中，断电后无效
void Motor_WritePIDtoRAM(u16 StdId, u8 anglePidKp, u8 anglePidKi, u8 speedPidKp, u8 speedPidKi, u8 iqPidKp, u8 iqPidKi);

//把PID参数写入ROM中，断电后有效
void Motor_WritePIDtoROM(u16 StdId, u8 anglePidKp, u8 anglePidKi, u8 speedPidKp, u8 speedPidKi, u8 iqPidKp, u8 iqPidKi);

//单纯读取加速度
void Motor_ReadAccel(u16 StdId);

//将加速度写入RAM中
void Motor_WriteAcceltoRAM(u16 StdId, int32_t Accel);

//单纯读取编码器数据
void Motor_ReadEncoder(u16 StdId);

//写入编码器值到 ROM 作为电机零点命令
void Motor_WriteEncoderOffsettoROM(u16 StdId, u16 encoderOffset);

//写入当前位置到 ROM 作为电机零点命令
void Motor_WriteCurrentPositionAsEncoderOffsettoROM(u16 StdId);

//单纯读取当前电机的多圈绝对角度值
void Motor_ReadmotorAngle(u16 StdId);

//单纯读取当前电机的单圈绝对角度值
void Motor_ReadcircleAngle(u16 StdId);

//读取电机温度、电压、和错误标志（错误标志，详见RMD电机CAN协议说明）
void Motor_ReadCondition1AnderrorState(u16 StdId);

//清除电机错误标志命令
void Motor_ClearerrorState(u16 StdId);
	
//读取电机温度、电压、转速、编码器位置
void Motor_ReadCondition2(u16 StdId);

//读取电机温度和相电流数据
void Motor_ReadCondition3(u16 StdId);

//电机关闭命令
void Motor_Off(u16 StdId);

//电机停止命令
void Motor_Stop(u16 StdId);
	
//电机运行命令
void Motor_Run(u16 StdId);

//转矩闭环控制命令
void Motor_iqControl(u16 StdId, int32_t iqControl);

//速度闭环控制命令，主机发送该命令以控制电机的速度，控制值speedControl为int32_t类型，对应实际转速为0.01dps/LSB
void Motor_speedControl(u16 StdId, int32_t speedControl);

//位置闭环控制命令1，主机发送该命令以控制电机的位置（多圈角度），控制值 angleControl 为 int32_t 类型，对应实际位置
//为 0.01degree/LSB，即 36000 代表 360°，电机转动方向由目标位置和当前位置的差值决定
void Motor_angleControl_1(u16 StdId, int32_t angleControl);

//位置闭环控制命令2，主机发送该命令以控制电机的位置（多圈角度），控制值 angleControl 为 int32_t 类型，对应实际位置
//为 0.01degree/LSB，即 36000 代表 360°，电机转动方向由目标位置和当前位置的差值决定
//控制值 maxSpeed 限制了电机转动的最大速度，为 uint16_t 类型，对应实际转速 1dps/LSB
void Motor_angleControl_2(u16 StdId, int32_t angleControl, u16 maxSpeed);

//位置闭环控制命令3，主机发送该命令以控制电机的位置（单圈角度），控制值 angleControl 为 uint16_t 类型，数值范围
//0~35999，对应实际位置为 0.01degree/LSB，即实际角度范围 0°~359.99°
//控制值 spinDirection 设置电机转动的方向，为 uint8_t 类型，0x00 代表顺时针，0x01 代表逆时针。
void Motor_angleControl_3(u16 StdId, u16 angleControl, u8 spinDirection);



//位置闭环控制命令4,主机发送该命令以控制电机的位置（单圈角度）。
//1. 角度控制值 angleControl 为 uint16_t 类型，数值范围 0~35999，对应实际位置为 0.01degree/LSB，
//即实际角度范围 0°~359.99°。
//2. spinDirection 设置电机转动的方向，为 uint8_t 类型，0x00 代表顺时针，0x01 代表逆时针。
//3. maxSpeed 限制了电机转动的最大速度，为 uint16_t 类型，对应实际转速 1dps/LSB。
void Motor_angleControl_4(u16 StdId, u16 angleControl, u8 spinDirection, u16 maxSpeed);

#endif

