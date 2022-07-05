#include "driver_heat.h"
#include "task_communicate.h"
#include "task_remote.h"
#include "BSPconfig.h"

#define Big_Heat_Increment 			(100.0f)
#define Smal_Heat_Increment			(30.0f)
#define SmallGim_Fric_HighSped	(22.0f)
#define SmallGim_Fric_MidSped		(16.0f)
#define SmallGim_Fric_LowSped		(16.0f)

extern receive_judge_t  		judge_rece_mesg;
				u8     							SmallGim_FricSped_Flag=2;//用于小云台不同射速的设置0/1/2对应高中低速
extern int16_t							BigBulletShotNum;
extern int16_t 							SmallBulletShotNum;
extern int16_t  						BigBulletShotNumLast;
extern RemoteDataPortStruct	RemoteDataPort;

int16_t Communicate_Can_Rank;
int16_t Communicate_Can_Buff;
int16_t Communicate_Can_Heat_Limit;
int16_t Communicate_Can_Heat_Now = 0;
int16_t Communicate_Can_Heat_Now_Last = 0;

float 	BigGim_Heat_max[3]			  = {200.0f,300.0f,400.0f};//150
float 	SmallGim_Heat_max[3]			= {240.0f,360.0f,480.0f};
float 	BigGim_Heat_recover[3]    = {20.0f,40.0f,60.0f};
float 	SmallGim_Heat_recover[3]  = {40.0f,60.0f,80.0f};
float 	BigGim_Heat 							= 0.0f;
float 	BigGim_Heat_Last					= 0.0f;
int16_t BigGim_HeatTemp					  = 0;
float 	BigGimHeat_User						= 0.0f;
int16_t BigGimHeat_UserTemp       = 0;
float 	SmallGim_Heat 						= 0.0f;
float 	SmallGim_Heat_User				= 0.0f;
float 	SmallGim_Heat_Last        = 0.0f;
int16_t SmallGim_Heat_Temp        = 0;
int16_t SmallGim_UaserHeat_Temp   = 0;
int16_t	SmallBulletShotNumLast    = 0;
int16_t SmallUaserHeatAddNum      = 0;
u8    	rank  										= 1;
u8      rank_temp                 = 1;
u8			Cooling_up_Flag						= 0;
u8    	Do_heat_calibration				= 0;//确认收到裁判系统指定热量相关信息时才会更新
u8			BigHeatRaisingFlag				= 0;
u8			SmallHeatRaisingFlag			= 0;
u8    	SmallBulletIncreFlag		  = 0;

void heat_max_init(void)//未使用
{
	judge_rece_mesg.game_robot_state_data.shooter_id1_42mm_cooling_limit = BigGim_Heat_max[0];
	judge_rece_mesg.game_robot_state_data.shooter_id1_17mm_cooling_limit = SmallGim_Heat_max[0];
}

void user_heat_rank_updated(void)     //等级更新 、 热量冷却--始终在进行
{
	//calculate by my self
	rank 									= judge_rece_mesg.game_robot_state_data.robot_level;
	Cooling_up_Flag				= (judge_rece_mesg.buff_musk_data.power_rune_buff & 0X02)>>1;//取机器人增益的BIT1，为1则冷却加速
	
	if(rank==0)
		rank=1;
	
	if(!Cooling_up_Flag)
	{
		if(rank==1)
		{ 
			rank_temp = rank;
			BigGimHeat_User    -= 0.4f;//每隔0.02s
			SmallGim_Heat_User -= 0.8f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
		else if(rank==2)
		{
			rank_temp = rank;
			BigGimHeat_User    -= 0.8f;//每隔0.02s
			SmallGim_Heat_User -= 1.2f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
		else if(rank==3)
		{
			rank_temp = rank;
			BigGimHeat_User    -= 1.2f;//每隔0.02s
			SmallGim_Heat_User -= 1.6f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
	}
	else
	{
		if(rank==1)
		{ 
			rank_temp = rank;
			BigGimHeat_User    -= 0.4f * 5.0f;//每隔0.02s
			SmallGim_Heat_User -= 0.8f * 5.0f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
		else if(rank==2)
		{
			rank_temp = rank;
			BigGimHeat_User    -= 0.8f * 5.0f;//每隔0.02s
			SmallGim_Heat_User -= 1.2f * 5.0f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
		else if(rank==3)
		{
			rank_temp = rank;
			BigGimHeat_User    -= 1.2f * 5.0f;//每隔0.02s
			SmallGim_Heat_User -= 1.6f * 5.0f;
			if(BigGimHeat_User<0)
			{BigGimHeat_User=0;}
			if(SmallGim_Heat_User<0)
			{SmallGim_Heat_User=0;}
		}
				
	}
	
//	SmallGim_UaserHeat_Temp 	= (int16_t)SmallGim_Heat_User;
//	BigGimHeat_UserTemp			  = (int16_t)BigGimHeat_User;
	
	#if USE_USER_UPDATE
	BigGim_Heat  	   = BigGimHeat_User;
	SmallGim_Heat 	 = SmallGim_Heat_User;
	#endif
	#if Do_heat_calibration
	BigGim_Heat 		=BigGimHeat_User				= judge_rece_mesg.power_heat_data.shooter_id1_17mm_cooling_heat;
	SmallGim_Heat 	=SmallGim_Heat_User			= judge_rece_mesg.power_heat_data.shooter_id1_42mm_cooling_heat;
	#endif 
}


void BigGim_Heat_User_add(void)
{
	BigGimHeat_User += Big_Heat_Increment;
}



//查询大子弹残存热量
float BigGim_Heat_Remain(void)
{
	float heat_remain = 0.0f;
	rank = rank_temp;
	heat_remain = BigGim_Heat_max[rank-1] - BigGim_Heat;
	return heat_remain;
}


//大子弹热量判断
u8 BigGim_Heat_User_Judge(void)
{
	if (Communicate_Can_Heat_Limit==0)return 1;
	int16_t heat = Communicate_Can_Heat_Limit - Communicate_Can_Heat_Now;
	if(heat >= Big_Heat_Increment)
	{
		return 1;
	}
	else
	{
		return 0;
	}	
}

//大子弹单发
u8 BigGim_Heat_Judge_1(void)
{
	rank = rank_temp;
	if(BigGim_Heat_max[rank-1] - BigGim_Heat >= Big_Heat_Increment)
	{
		return 1;
	}
	else
	{
		return 0;
	}
}
//大子弹二连发
u8 BigGim_Heat_Judge_2(void)
{
	rank = rank_temp;
	if(BigGim_Heat_max[rank-1] - BigGim_Heat >= Big_Heat_Increment * 2.0f)
	{
		return 1;
	}
	else
	{
		return 0;
	}
}

u8 BigGim_Heat_Judge_3(void)
{
	rank = rank_temp;
	if(BigGim_Heat_max[rank-1] - BigGim_Heat >= Big_Heat_Increment *3.0f)
	{
		return 1;
	}
	else
	{
		return 0;
	}
}

