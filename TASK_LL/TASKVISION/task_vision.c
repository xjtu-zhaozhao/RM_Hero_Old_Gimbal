#include "task_vision.h"
#include "math.h"
#include "driver_vision.h"
#include "kalman_filter.h"
#include "driver_hi229um.h"
#include "pid.h"
#include "task_remote.h"

u8 VisionRXFlag=0;

extern GimbalCtrl VisionGimbalCtrl;

extern kalman_filter_init_t vision_yaw_change_kalman_filter_para;
extern kalman_filter_init_t vision_pitch_change_kalman_filter_para;
extern kalman_filter_t vision_yaw_kalman_filter;
extern kalman_filter_t vision_pitch_kalman_filter;

extern kalman_filter_init_t vision_z_kalman_filter_para;
extern kalman_filter_t vision_z_kalman_filter;


VisionReceiveDataStruct VisionReceiveData={0},VisionTransmitData={0};
int ColorFlag =1;
extern float BigBulletActualSpeed;
extern u8 AimingSequence[8];
int32_t AimingTransmit=0;
extern float yaw_OFFSET;
extern GimbalMotorStruct	YawMotor,PitchMotor;
int Jscope_Vision_Send_Pitch;

extern int8_t VisionMoodFlag;
float Yaw_Vision_change;

void TransmitData(uint8_t *UsbTxBuf)
{
	//视觉数据发送/////
		for (int i = 0; i < 8; i++)//数组打包到int32
		{
			AimingTransmit += AimingSequence[i];
			AimingSequence[i]=0;//数组清零
			if (i != 7)
				AimingTransmit =AimingTransmit<< 4;
		}
//		for (int i = 7; i >=0; i--)
//		{解包函数（视觉使用）
//			AimingSequence[i] = AimingTransmit & 0x0f;
//			if (i != 0)
//				AimingTransmit = AimingTransmit >> 4;
//		}

		VisionTransmitData.vertical_y=(PitchMotor.Location.Location-PITCH_INIT_VALUE_SET)*-360;
		Jscope_Vision_Send_Pitch = (int)(PitchMotor.Location.Location-PITCH_INIT_VALUE_SET)*-360*100;
		VisionTransmitData.horizonal_x=(YawMotor.Location.Location-YAW_INIT_VALUE_SET)*360;
		VisionTransmitData.ser_z=AimingTransmit;
		//子弹速度的计算方式
		if (BigBulletActualSpeed!=0)
			VisionTransmitData.ser_z=BigBulletActualSpeed;
		else 
			VisionTransmitData.ser_z=15.25;
		//VisionTransmitData.status=0;//rank;
/*子弹速度的计算方式
		if (BigBulletActualSpeed!=0)
			VisionTransmitData.bullet_v=BigBulletActualSpeed;
		else 
			VisionTransmitData.bullet_v=13000;
*/
//		if (我是蓝色&&ColorFlag==0)
//					VisionTransmitData.n=blue;
//		else if (我是红色&&ColorFlag==0)
//					VisionTransmitData.n=red;
//		else 
//					VisionTransmitData.n=4;
		//VisionTransmitData.n=4;

		
		VisionTransmitData.status = VisionMoodFlag;
		
		
		
		
		float*vertical=(float*)&(VisionTransmitData.vertical_y);    // Pitch
		float*horizonal=(float*)&VisionTransmitData.horizonal_x;    // Yaw
		float*serv=&VisionTransmitData.ser_z;												// Speed
		uint8_t*n=(uint8_t*)&VisionTransmitData.status;
		
	unsigned int hor=*((unsigned int*)&(*horizonal));   // 
	unsigned int ver=*((unsigned int*)&(*vertical));
	unsigned int ser=*((unsigned int*)&(*serv));
	unsigned int m=*((unsigned int*)&(*n));
	// 移位，并且位与操作取后 8 位
	for(int i=0;i<4;i++)
	{
		uint8_t tmp=(hor>>(8*i))&0xff;
		UsbTxBuf[i]=tmp;
	}//0123
	for(int i=0;i<4;i++)
	{
		uint8_t tmp=(ver>>(8*i))&0xff;
		UsbTxBuf[i+4]=tmp;
	}//4567
	for(int i=0;i<4;i++)
	{
		uint8_t tmp=(ser>>(8*i))&0xff;
		UsbTxBuf[i+8]=tmp;
	}//8901
	for(int i=0;i<1;i++)
	{
		uint8_t tmp=(m>>(8*i))&0xff;
		UsbTxBuf[i+12]=tmp;
	}//12
}
float VisionReceiveK=1.5;
extern PID VisionPitchIncreasement , VisionYawIncreasement;
#if 0  //旧视觉通信协议
void ReceiveData(uint8_t *Buffer)
{
	float *horizonal, *vertical,*ser;int16_t *bv,*xv,*yv;uint8_t *n;
	unsigned int hor=0,ver=0,bul_v=0,u1=0,u2=0,serv=0,m=0;
	//每将?个uint8_t加进去，就将其左移，使得最低的?位为0000，然后就可以继续把uint8_t加进去
	for(int i=3;i>=0;i--)
	{
		hor+=Buffer[i];
		if (i!=0)hor=hor<<8;
	}
	//同上
	for(int i=7;i>=4;i--)
	{
		ver+=Buffer[i];
		if (i!=4)ver=ver<<8;
	}
	for(int i=9;i>=8;i--)
	{
		bul_v+=Buffer[i];
		if (i!=8)bul_v=bul_v<<8;
	}
	for(int i=11;i>=10;i--)
	{
		u1+=Buffer[i];
		if (i!=10)u1=u1<<8;
	}
	for(int i=13;i>=12;i--)
	{
		u2+=Buffer[i];
		if (i!=12)u2=u2<<8;
	}
	for(int i=17;i>=14;i--)
	{
		serv+=Buffer[i];
		if (i!=14)serv=serv<<8;
	}
	for(int i=18;i>=18;i--)
	{
		m+=Buffer[i];
		if (i!=18)m=m<<8;
	}
	//强制转换
	vertical=((float*)&hor);
	horizonal=((float*)&ver);
	bv=((int16_t*)&bul_v);
	xv=((int16_t*)&u1);
	yv=((int16_t*)&u2);
	ser=((float*)&serv);
	n=((uint8_t*)&m);
		//////////视觉数据接收////////////////
	
	#if 1 //视觉处的变结构PID
	VisionPitchIncreasement.Ref=*vertical;
	VisionPitchIncreasement.calc(&VisionPitchIncreasement);
	*vertical=VisionPitchIncreasement.Out;
	//计算有问题
	
	VisionYawIncreasement.Ref=*horizonal;
	VisionYawIncreasement.calc(&VisionYawIncreasement);
	*horizonal=VisionYawIncreasement.Out;
	#endif 
	
	
	VisionReceiveData.vertical=*vertical/360*0.3*VisionReceiveK;
	VisionReceiveData.horizonal=*horizonal/360*0.1*VisionReceiveK;
	VisionReceiveData.bullet_v=*bv/0.375;
	VisionReceiveData.x_v=*xv;
	VisionReceiveData.y_v=*yv;
	VisionReceiveData.ser=*ser;
	VisionReceiveData.status=*n;

}
#else //新视觉的通信协议
/*
								float           float                float					uint8
视觉给电控：			x								y										z								状态码
电控给视觉			yaw hor					pitch ver             ser							状态码
*/
Point3fStruct Point3f;
extern float Speed_x,Speed_y,W_z;
void ReceiveData(uint8_t *Buffer)
{
	float *_x, *_y,*_z;int16_t *bv,*xv,*yv;uint8_t *n;
	unsigned int hor=0,ver=0,z=0,m=0;
	//每将?个uint8_t加进去，就将其左移，使得最低的?位为0000，然后就可以继续把uint8_t加进去
	for(int i=3;i>=0;i--)//yaw
	{
		hor+=Buffer[i];
		if (i!=0)hor=hor<<8;
	}
	//同上
	for(int i=7;i>=4;i--)//pitch
	{
		ver+=Buffer[i];
		if (i!=4)ver=ver<<8;
	}
	for(int i=11;i>=8;i--)//ser
	{
		z+=Buffer[i];
		if (i!=8)z=z<<8;
	}
	for(int i=13;i>=12;i--)
	{

		m+=Buffer[i];
		if (i!=12)m=m<<8;
	}
	//强制转换
	_x=((float*)&hor);
	_y=((float*)&ver);
	_z=((float*)&z);
	n=((uint8_t*)&m);
		//////////视觉数据接收////////////////
	
	
		Point3f.y=VisionReceiveData.vertical_y=*_y;
		Point3f.x=VisionReceiveData.horizonal_x=*_x;
		Point3f.z=VisionReceiveData.ser_z=*_z;
		VisionReceiveData.status=*n;
		VisionReceiveData.speed_x=Speed_x;
		VisionReceiveData.speed_y=Speed_y;
	
	
}

//时间/0.375

#endif 
void VisionReceiveDataClear(VisionReceiveDataStruct *VisionReceiveData)
{
		VisionReceiveData->hor_x_last=VisionReceiveData->horizonal_x;
		VisionReceiveData->ver_y_last=VisionReceiveData->vertical_y;
		VisionReceiveData->ser_z_last=VisionReceiveData->ser_z;
		VisionReceiveData->ser_z=0;
		VisionReceiveData->horizonal_x=0;
		VisionReceiveData->vertical_y=0;
		VisionReceiveData->status=0;
		VisionReceiveData->change_pitch_last=VisionReceiveData->change_pitch;
		VisionReceiveData->change_yaw_last=VisionReceiveData->change_yaw;
		VisionReceiveData->change_pitch=0;
		VisionReceiveData->change_yaw=0;
}

extern uint8_t UsbRxBuf[20];
extern uint8_t UsbTxBuf[20];
uint8_t UsbRxBufLast[20];

u8 ShootTimeInitFlag=0;
u16     ShootDeltaTime[2]  				  = {0};//本次得到的预测时间和上次得到的预测时间
u16			SpinningShootCount					= 0;//发射计数
u8      SpinningShootFlag						= 0;//电控部分发弹提醒（置1发弹）
u16			ShootDelayCount							= 0;//置1发弹延时100次
float   PridictedPitchValue[6000]		={0};//预测后1000ms的位置
float   PridictedYawValue[6000]			={0};
float 	NowPitchValue								=0;//先当今的位置
float 	NowYawValue									=0;
int  		PridictFlag 								=0;//从1到1000递增
int AutomaticAiming=0;
int PreventOverflow(int flag,int a)
{
	flag+=a;
	if (flag>=6000)return flag-6000;
	else if (flag<0)return flag+6000;
	else return flag;
}
void ShootTimeCalculate(void)
{
		float verpredict = VisionReceiveData.change_pitch-VisionReceiveData.change_pitch_last;
		float horpridict =VisionReceiveData.change_yaw-VisionReceiveData.change_yaw_last;
		float nowver = PitchMotor.Location.Location-NowPitchValue;
		float nowhor = YawMotor.Location.Location-NowYawValue;
		float time = VisionReceiveData.delaytime-VisionReceiveData.delaytime_last+VisionReceiveData.DeltaTime;
		if (time!=0){
			float pitch = (verpredict-nowver)/time;
			float yaw		= (horpridict-nowhor)/time;
			for(int i=1;i<=time;i++){
				if (ShootDeltaTime[1]!=0){
					PridictedPitchValue[PreventOverflow(PridictFlag,VisionReceiveData.delaytime_last+i)]=pitch;//把预测值平均分配
					PridictedYawValue	 [PreventOverflow(PridictFlag,VisionReceiveData.delaytime_last+i)]=yaw;//到一段长度的数组里
				}
			}
		}
}

int16_t Jscope_Vision_Change_Pitch = 0;
int16_t Jscope_Vision_Change_Yaw = 0;
int16_t Jscope_Kalman_Vision_Yaw_Speed_Encoder   = 0;
int16_t Jscope_Kalman_Vision_Pitch_Speed_Encoder = 0;
int16_t Vision_Change_Pitch_Last = 0;
int16_t Vision_Change_Yaw_Last = 0;
int16_t Vision_KF_Change_Yaw	=	0;

extern uint32_t Vision_Distance;
extern uint32_t Vision_Distance_Last;
uint32_t vision_zero_flag = 0;

float x_predict = 0;
float xspeed_predict = 1;
float x_measure = 0;
float x_measure_last = 0;
float xspeed_measure = 0;


float z_measure = 0;
float z_predict = 0;

float y_predict = 0;
float yspeed_predict = 1;
float y_measure = 0;
float y_measure_last = 0;
float yspeed_measure = 0;

extern volatile uint32_t time_cnt;
int32_t time_vision_dt = 0;
int32_t time_vision_temp = 0;
int32_t JS_vision_xpredict = 0;
int32_t JS_vision_xmeasure = 0;
int32_t JS_vision_ypredict = 0;
int32_t JS_vision_ymeasure = 0;
int32_t JS_vision_xspeed = 0;
float t_predict = 0;
int32_t JS_vision_zmeasure = 0;
int32_t JS_vision_zpredict = 0;
int32_t JS_vision_yawsetlocatin = 0;
int32_t JS_vision_yawlocatin = 0;
int32_t JS_vision_pitchsetlocatin = 0;
int32_t JS_vision_pitchlocatin = 0;
int32_t JS_vision_pitchchange = 0;
int32_t JS_vision_yawchange = 0;

float xc_last,yc_last,zc_last;

extern GyroDataPacketStruct GyroDataPacket;

float GyroPitchLastData[40] = {0};
float GyroYawLastData[40] = {0};
float MotorPitchLastData[40] = {0};
float MotorYawLastData[40] = {0};
uint8_t t_temp = 7;
float temp_kd = 1;
float limit_change_yaw = 10;

int Aim_flag = 0;

float y_predict_last = 0;
float x_predict_last = 0;
float z_predict_last = 0;

float Pitch_K = 0.435;   //  自瞄问题的暴力解决方案 问题还是需要继续找的 这只是暂缓之计 
float Yaw_K = 0.80;



void USBData(void)//自瞄模式
{
	
	//接收视觉发来的数据
	ReceiveData(UsbRxBuf);
	
	if(fabs(Point3f.x)>0.01||fabs(Point3f.y)>0.01 ||fabs(Point3f.z)>0.01)
		Aim_flag = 1;
	
	//零阶保持
	if(fabs(Point3f.x) <= 0.01 && fabs(Point3f.y) <= 0.01 && fabs(Point3f.z) <= 0.01) 
	{
		 Point3f.y = yc_last;
		 Point3f.x = xc_last;
		 Point3f.z = zc_last;
		 vision_zero_flag ++ ;
	}
	else
		vision_zero_flag = 0;
	
	yc_last = Point3f.y;
	xc_last = Point3f.x;
	zc_last = Point3f.z;
	
	if(vision_zero_flag > 100)//连续收到120个0，认为视觉发的真的是0
	{
		 Point3f.y = 0;
		 Point3f.x = 0; 
		 Point3f.z = 0;
		
		 Aim_flag=0;
	}
	
	
	//对相机坐标做卡尔曼滤波
	// OK 了 终于tmd可以滤波了
	x_measure = Point3f.x;
	float *vision_yaw_kf_result = kalman_filter_calc(&vision_yaw_kalman_filter, x_measure , 0);
	x_predict = vision_yaw_kf_result[0];
	Point3f.x = x_predict;	
	
	y_measure = Point3f.y;
	float *vision_pitch_kf_result = kalman_filter_calc(&vision_pitch_kalman_filter, y_measure , 0 );
	y_predict = vision_pitch_kf_result[0];
	Point3f.y = y_predict;
	
	z_measure = Point3f.z;
	float *vision_z_result = kalman_filter_calc(&vision_z_kalman_filter, z_measure , 0 );
	z_predict = vision_z_result[0];
	Point3f.z = z_predict;
	
//	二次滤波使它更加流畅
//	x_measure = Point3f.x;
//	vision_yaw_kf_result = kalman_filter_calc(&vision_yaw_kalman_filter, x_measure , 0);
//	x_predict = vision_yaw_kf_result[0];
//	Point3f.x = x_predict;	
//	
//	y_measure = Point3f.y;
//	vision_pitch_kf_result = kalman_filter_calc(&vision_pitch_kalman_filter, y_measure , 0 );
//	y_predict = vision_pitch_kf_result[0];
//	Point3f.y = y_predict;
//	
//	z_measure = Point3f.z;
//	vision_z_result = kalman_filter_calc(&vision_z_kalman_filter, z_measure , 0 );
//	z_predict = vision_z_result[0];
//	Point3f.z = z_predict;
	
	
	//J-scope查看数据
	JS_vision_xpredict = (int32_t)(100*x_predict);	
  JS_vision_xmeasure = (int32_t)(100*VisionReceiveData.horizonal_x);	
  JS_vision_yawsetlocatin = (int32_t)(10000*YawMotor.Location.SetLocation);
  JS_vision_yawlocatin = (int32_t)(10000*YawMotor.Location.Location);
	JS_vision_ypredict = (int32_t)(100*y_predict);	
  JS_vision_ymeasure = (int32_t)(100*VisionReceiveData.vertical_y);	
  JS_vision_pitchsetlocatin = (int32_t)(10000*PitchMotor.Location.SetLocation);
  JS_vision_pitchlocatin = (int32_t)(10000*PitchMotor.Location.Location);
	JS_vision_zmeasure = (int32_t)(100*VisionReceiveData.ser_z);
	JS_vision_zpredict = (int32_t)(100*z_predict);
	
//	for(int i = 100; i >= 1; i--)
//	{
////		 GyroPitchLastData[i] = GyroPitchLastData[i-1];
////		 GyroYawLastData[i] = GyroYawLastData[i-1];
////		 MotorPitchLastData[i] = MotorPitchLastData[i-1];
//		 MotorYawLastData[i] = MotorYawLastData[i-1];
//	}
  GyroPitchLastData[0] = (GyroDataPacket.roll+90);
//	GyroYawLastData[0] = YawMotor.Location.Location;
//	MotorPitchLastData[0] = PitchMotor.Location.Location;
//	MotorYawLastData[0] = YawMotor.Location.Location;
	
	
	if (Point3f.z>200)
		Transform(Point3f, (float)(-GyroDataPacket.pitch), YawMotor.Location.Location, &VisionReceiveData.change_pitch, &VisionReceiveData.change_yaw,
				&VisionReceiveData.delaytime, 0, BigBulletActualSpeed);

		
		JS_vision_pitchchange = (int32_t)(VisionReceiveData.change_pitch*100);
		JS_vision_yawchange = (int32_t)(VisionReceiveData.change_yaw * 100);
	
	Yaw_Vision_change = VisionReceiveData.change_yaw;
		
	if(Aim_flag)
			{
	#if 1 //变结构体的PID，逻辑是让Ref趋近于零得一个再输出，我觉得在逻辑上存有大得问题
	VisionPitchIncreasement.Ref=VisionReceiveData.change_pitch/360.0f;
	VisionPitchIncreasement.calc(&VisionPitchIncreasement);
	VisionReceiveData.change_pitch=VisionPitchIncreasement.Out;

	VisionYawIncreasement.Ref=VisionReceiveData.change_yaw/360.0f;
	VisionYawIncreasement.calc(&VisionYawIncreasement);
	VisionReceiveData.change_yaw=VisionYawIncreasement.Out;
  #endif 
			}
	else
	{
			VisionReceiveData.change_pitch = 0;
			VisionReceiveData.change_yaw = 0;
	}
	
	
//		if(Aim_flag)
//			{
//			VisionReceiveData.change_pitch = Pitch_K*(VisionReceiveData.change_pitch/360.0f)-(PitchMotor.Location.SetLocation-PitchMotor.Location.Location);
//		  VisionReceiveData.change_yaw = (Yaw_K*(VisionReceiveData.change_yaw/360.0f)-(YawMotor.Location.SetLocation-YawMotor.Location.Location));
//			}
//		else
//		{
//			VisionReceiveData.change_pitch = 0;
//			VisionReceiveData.change_yaw = 0;
//		}
		
	
	
	x_measure_last = x_measure;
	VisionReceiveData.change_yaw_last = VisionReceiveData.change_yaw;
	
			
	
	if(AutomaticAiming&&ColorFlag==1&&(NowYawValue!=0||NowPitchValue!=0))
	{
			if(fabs(PitchMotor.Location.SetLocation-PitchMotor.Location.Location)<0.2)
			{
				PitchSetLocationValueChange(VisionReceiveData.change_pitch);
				Jscope_Vision_Change_Pitch = (int16_t)(VisionReceiveData.change_pitch * 1000000);
			}
			if(fabs(YawMotor.Location.SetLocation-YawMotor.Location.Location)<limit_change_yaw)
			{
				if(VisionMoodFlag %5 == 4)
					YawSetLocationValueChange(0);
				else
					YawSetLocationValueChange(VisionReceiveData.change_yaw);
					Jscope_Vision_Change_Yaw = (int16_t)(VisionReceiveData.change_yaw * 100000);
		  }
			
	}
	
		x_measure_last = x_measure;
	
	 float y_predict_last = y_predict;
   float x_predict_last = x_predict;
   float z_predict_last = z_predict;
	


	NowPitchValue=PitchMotor.Location.Location;//位置更新
	NowYawValue=YawMotor.Location.Location;
	

	TransmitData(UsbTxBuf);
	

}

