#include "driver_feedmotor.h"
#include "task_feedmotor.h"
#include "math.h"
#include "driver_remote.h"
#include "task_remote.h"
#include "task_gimbal.h"
#include "driver_heat.h"
#include "stm32f4xx_hal.h"
#include "task_vision.h"

//热量控制参数
#define HEAT_UPPER_LIMIT  (480.0f)
#define COOLlNG_RATIO   	(160.0f)
#define SHOOT_SPEED     	(23.0f)
#define SPARE_HEAT        (20.0f)

//拨弹参数
#define ENCODER_LINE (19.20320855615f)
#define SHOOT_NUMBER (6.0f) 
#define SHOOT_ONCE_LOCATION ( ENCODER_LINE/SHOOT_NUMBER )

//堵转回转拨盘格数
#define MOTOR_RETURN_RATE (1.0f)

float SetLocation;

extern FeedMotorStruct FeedMotor;
extern RemoteDataUnion RemoteData;
extern RemoteDataPortStruct	RemoteDataPort;
extern u8 NoHeatLimitFlag;
extern u8 Remote_Lost_Flag;

int IsDeverseLocked=0;

// 延迟用
int time_count = 0;
int shoot_over = 0;


u8 Shoot_With_MicroSwitch_FLag = 0;//微动开关发射模式，高精度，狙击模式可用
extern float EncoderYawLocation ;//UWB杆位置干涉，小陀螺时为防止打到做发弹保护

// 自动打前哨战
extern int8_t VisionMoodFlag;		// 模式检测
extern float Yaw_Vision_change;
float vision_shoot_value = 10;
extern int Aim_flag;
extern uint32_t vision_zero_flag;
//----------------------------------------------拨弹周期任务----------------------------------------------------------

void FeedMotorControlLogic(void)  //在freertos.c中FeedMotorTask调用
{	
		FeedMotorDataUpdate(); 					// 拨弹轮电机位置、速度、电流值更新
	

	  LockedMotorDetectionAndProcessed(); // 堵转检测
	
		time_count++;
		if(time_count > 500 &&NoHeatLimitFlag == 0 )		// 延时发射
			shoot_over = 0;
		else if(time_count > 200 && NoHeatLimitFlag == 1)
			shoot_over = 0;
		
	if(VisionMoodFlag % 5 == 4)		// 自动打前哨战
	{
		MotorLocationControlLogic();
		if(RemoteDataPort.FeedMotor && BigGim_Heat_User_Judge())
		{
			if(fabs(Yaw_Vision_change)<vision_shoot_value && Aim_flag)
			{
				if(shoot_over == 0)
				{
					FeedMotorSingleShootSet(1);
					shoot_over = 1;
					FeedMotorSingleShootSet(0);
				}
			}
		}
	}
	else
	{
	 if(Shoot_With_MicroSwitch_FLag == 0)//不使用微动开关模式
	 {
			 MotorLocationControlLogic();    //拨弹轮位置环和速度环PID的计算
			 if(NoHeatLimitFlag == 0)//正常模式，热量保护
			 {
				 //if(EncoderYawLocation < 0.72 || EncoderYawLocation > 0.83)  // 
				 if(shoot_over == 0)
					 Shoot_Single(RemoteDataPort.FeedMotor && BigGim_Heat_User_Judge());
				 //Shoot_With_Frequency(RemoteDataPort.FeedMotor&&BigGim_Heat_User_Judge(),500 );
			 }
			 else//自杀模式，取消热量保护
			 {
				 //if(EncoderYawLocation < 0.72 || EncoderYawLocation > 0.83)
				 if(shoot_over == 0)
				 {
					 if(RemoteDataPort.FeedMotor)
					 {
						FeedMotorSingleShootSet(1);
						shoot_over = 1;
						FeedMotorSingleShootSet(0);
					 }
				 }
				
			 }
	 }
	 else//使用微动开关模式
	 {
		   Shoot_With_MicroSwitch(RemoteDataPort.FeedMotor);
	 }
 }
	
	if(Remote_Lost_Flag == 1)//关控保护清位置
		FeedMotor.Location.SetLocation = FeedMotor.Location.Location;




}
//PID控制和can信号发送放在云台任务中了


void LockedMotorDetectionAndProcessed(void)		//堵转检测算法
{
	static int 		TimeCount=0;								//用来产生0.1s时段供堵转使用
	static float 	Current[10]={0,0,0,0,0,0,0,0,0,0};
	static float  CurrentMean;
	static int    MotorLockedCount = 0;//堵转次数计算

	//更新电流
	for(int i=0;i<9;i++)                      // 姑且用用
	{
			Current[i]=Current[i+1];
	}
	Current[9]=GetFeedMotorCurrent();
	
	//堵转检测
	if(IsDeverseLocked==1)    
	{
			if(TimeCount<25)			//0.1s一个周期
			  TimeCount++; 
			else
			{
				TimeCount = 0;
				IsDeverseLocked = 0;
				SetLocation -= MOTOR_RETURN_RATE * SHOOT_ONCE_LOCATION;	//正转
				SetFeedMotorSetLocation(SetLocation);
			}
	}
	else
	{	
			CurrentMean=(Current[0]+Current[1]+Current[2]+Current[3]+Current[4]+Current[5]+Current[6]+Current[7]+Current[8]+Current[9])/10.0f; 
			
			if( fabs(CurrentMean) > 6000.0f)
			{
				MotorLockedCount++;
				if(MotorLockedCount>250&&!IsDeverseLocked)
				{
				  SetLocation = GetFeedMotorLocation() + MOTOR_RETURN_RATE * SHOOT_ONCE_LOCATION;	//反转
				  SetFeedMotorSetLocation(SetLocation);
				  IsDeverseLocked = 1;		
          MotorLockedCount = 0;
				}					
			}
			else
				MotorLockedCount = 0;
	}
	
}


void FeedMotorLocationUpdate(unsigned char ShootNumber)	//设定子弹发射个数接口
{
		if(IsDeverseLocked == 0)	//不堵转
		{
			if( fabs(GetFeedMotorLocationError()) < fabs(0.5*SHOOT_ONCE_LOCATION) )	
			{
							SetLocation -= SHOOT_ONCE_LOCATION * ShootNumber;
							SetFeedMotorSetLocation(SetLocation);

			}
		}
}

void FeedMotorSingleShootSet(u8 FeedMotorJudge)		//单发函数
{
	static int SingleShootEnable=1;
	if(FeedMotorJudge&&SingleShootEnable)
	{
			SingleShootEnable = 0;			
			FeedMotorLocationUpdate(1);  //发射一发
	}
	else if(FeedMotorJudge==0)
	{
			SingleShootEnable = 1;
	}
}

int16_t Shoot_Frequency_Count = 0;//用于长按鼠标时实现以固定射频发射
void Shoot_With_Frequency(u8 FeedMotorJudge,int16_t Shoot_Frequency)//实现固定射频发射
{
	 if (FeedMotorJudge)
	 {		
		 Shoot_Frequency_Count ++;
		 if (Shoot_Frequency_Count  > 0 && Shoot_Frequency_Count < Shoot_Frequency)//这个数字控制发射频率，是多少就是多少毫秒发射一次，可以调节射频
			 FeedMotorSingleShootSet(1);	
		 else if(Shoot_Frequency_Count  >= Shoot_Frequency && Shoot_Frequency_Count < 2*Shoot_Frequency )    
			 FeedMotorSingleShootSet(0);//单发函数必须在置1之后清0才能重新开始拨弹
		 else
			 Shoot_Frequency_Count = 0;
	 }
}

void Shoot_Single(u8 FeedMotorJudge)
{
	if(FeedMotorJudge)
		Shoot_Frequency_Count++;
	else
		Shoot_Frequency_Count = 0;
	
	if(Shoot_Frequency_Count > 5)
	{
		FeedMotorSingleShootSet(FeedMotorJudge);
		shoot_over = 1;
		time_count =0;
	}
	else
		FeedMotorSingleShootSet(0);
	
}

u8 test_flag = 0;
float test_speed1 = -0.02;
float test_speed2 = -0.005;
float test_return_scale = 0.3;
float test_return_time = 200;
u8 MicroSwitch_Trigger_Flag1 = 0;//初始状态认为微动开关没有被第一次触发
u8 MicroSwitch_Trigger_Flag2 = 1;//初始状态认为微动开关已被第二次触发，可以开始新一轮循环
u8 Return_Small_Angle_Flag = 1;
u8 MicroSwich_State = 0;
u8 MicroSwich_State_Last = 0;
void Shoot_With_MicroSwitch(u8 FeedMotorJudge)//配合微动开关的射击模式，高精度射击如狙击模式可用
{
		
    MicroSwich_State = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
	  if(MicroSwich_State==0&&MicroSwich_State_Last==1&&MicroSwitch_Trigger_Flag2==1&&MicroSwitch_Trigger_Flag1==0)
		{
			 //当微动开关已被第二次触发但还没有第一次触发，此时微动开关触发
			 MicroSwitch_Trigger_Flag1 = 1;//第一次触发被标记
			 MicroSwitch_Trigger_Flag2 = 0;//第二次触发被清零
		}
		else if(MicroSwich_State==0&&MicroSwich_State_Last==1&&MicroSwitch_Trigger_Flag1==1)
		{
			 //当微动开关已被第一次触发但还没有第二次触发，此时微动开关触发
			 MicroSwitch_Trigger_Flag2 = 1;//第二次触发被标记
			 MicroSwitch_Trigger_Flag1 = 0;//第一次触发被清零
		}
		
		MicroSwich_State_Last = MicroSwich_State;
		
		if(FeedMotorJudge)//鼠标允许拨弹
		{
			 if(MicroSwitch_Trigger_Flag2==1&&MicroSwitch_Trigger_Flag1==0)
			 {
				   SetFeedMotorSetSpeed(test_speed1);//一开始较快速度正转
				   MotorSpeedControlLogic();
				   Return_Small_Angle_Flag=0;
			 }
			 else if(MicroSwitch_Trigger_Flag2==0&&MicroSwitch_Trigger_Flag1==1&&Return_Small_Angle_Flag<=test_return_time)
			 {
				  if(Return_Small_Angle_Flag==0)
					{
				    SetLocation = FeedMotor.Location.Location + SHOOT_ONCE_LOCATION * test_return_scale;//第一次触发微动后回转一个小角度
					  SetFeedMotorSetLocation(SetLocation);
					}
				  MotorLocationControlLogic(); 
				  Return_Small_Angle_Flag++;
			 }
			 else if(MicroSwitch_Trigger_Flag2==0&&MicroSwitch_Trigger_Flag1==1&&Return_Small_Angle_Flag>test_return_time)
			 {
				 SetFeedMotorSetSpeed(test_speed2);//慢速转直到第二次触发微动即发射弹丸
				 MotorSpeedControlLogic();
			 } 
		}
		else 
		{
			 FeedMotor.Location.SetLocation = FeedMotor.Location.Location;
			 MotorLocationControlLogic(); 
		}
}


