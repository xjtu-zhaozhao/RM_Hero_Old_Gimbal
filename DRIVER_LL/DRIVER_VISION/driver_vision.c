#include "driver_vision.h"
#include "pid.h"
#include "kalman_filter.h"
/***********
			该程序从视觉处拷来，具体源代码参照视觉组
			*********************************////
#define OFFSET_X 			(0.0)
#define OFFSET_Y 			(75.0f)
#define OFFSET_Z 			(150.0f)
#define VISION_K 			(0.001f)    // 不知道该怎么调整
#define VISION_V 			(15.0)
#define VISION_YAW 		(0)
#define VISION_PITCH 	(1.75)

#define VISION_PITCH_KP (0.002) // 
#define VISION_PITCH_KI (0.0)
#define VISION_PITCH_KD (0)   // 60
#define VISION_PITCH_AP (0)   // 0.008
#define VISION_PITCH_BP (0)		// 0.0025
#define VISION_PITCH_CP (0)   // 1

#define VISION_YAW_KP (0.0)    //  0.006
#define VISION_YAW_KI (0.0)
#define VISION_YAW_KD (60.0)   // 60
#define VISION_YAW_AP (0.006f) // 0
#define VISION_YAW_BP (-0.003f) // 0
#define VISION_YAW_CP (1.0) // 0

PID VisionPitchIncreasement={0} , VisionYawIncreasement={0};

PNP_Get_Pitch_Struct PNP_Get_Pitch_Data;

GimbalCtrl VisionGimbalCtrl;

kalman_filter_init_t vision_yaw_change_kalman_filter_para = {
	.xhat_data = {0, 0},
  .P_data = {2, 0, 0, 0},
  .A_data = {1, 0, 0, 0},
  .H_data = {1, 0, 0, 0},
  .Q_data = {1, 0, 0, 0},
  .R_data = {600, 0, 0, 0}
};
kalman_filter_init_t vision_pitch_change_kalman_filter_para = 
{
	.xhat_data = {0, 0},
  .P_data = {2, 0, 0, 0},
  .A_data = {1, 0, 0, 0},
  .H_data = {1, 0, 0, 0},
  .Q_data = {1, 0, 0, 0},
  .R_data = {1000, 0, 0, 0}// 5000越小越贴近测量值
};

kalman_filter_init_t vision_z_kalman_filter_para = {
	.xhat_data = {0, 0},
  .P_data = {2, 0, 0, 0},
  .A_data = {1, 0, 0, 0},
  .H_data = {1, 0, 0, 0},
  .Q_data = {1, 0, 0, 0},
  .R_data = {1500, 0, 0, 0}
};

kalman_filter_t vision_yaw_kalman_filter={0};
kalman_filter_t vision_pitch_kalman_filter={0};
kalman_filter_t vision_z_kalman_filter={0};

/**
 * @brief Init the Transformation matrix from camera to ballistic //TODO: write in ros tf
 * @param x Translate x, 单位mm
 * @param y Translate y, 单位mm
 * @param z Translate z, 单位mm
 * @param pitch 摄像头与枪管的pitch角度差, 单位角度（deg）
 * @param yaw 摄像头与枪管的yaw角度差, 单位角度（deg）
 * @param init_v 初速度，单位m/s
 * @param init_k 空气摩擦因数，默认为0.1
 */
void VisionInit(void)
{
    VisionGimbalCtrl.offset_x = OFFSET_X;
    VisionGimbalCtrl.offset_y = OFFSET_Y;
    VisionGimbalCtrl.offset_z = OFFSET_Z;
    VisionGimbalCtrl.init_k = VISION_K;
    VisionGimbalCtrl.init_v = VISION_V;
    VisionGimbalCtrl.offset_yaw = VISION_YAW;
    VisionGimbalCtrl.offset_pitch = VISION_PITCH;
	
	  VisionPitchIncreasement.Kp=VISION_PITCH_KP;
		VisionPitchIncreasement.Ki=VISION_PITCH_KI;
		VisionPitchIncreasement.Kd=VISION_PITCH_KD;
		VisionPitchIncreasement.Ap=VISION_PITCH_AP;
		VisionPitchIncreasement.Bp=VISION_PITCH_BP;
		VisionPitchIncreasement.Cp=VISION_PITCH_CP;
		VisionPitchIncreasement.OutMax=1;
		VisionPitchIncreasement.OutMin=-1;
		VisionPitchIncreasement.calc=&PidCalc;
		VisionPitchIncreasement.clear=&PidClear;
		VisionPitchIncreasement.clear(&VisionPitchIncreasement);
		
		VisionYawIncreasement.Kp=VISION_YAW_KP;
		VisionYawIncreasement.Ki=VISION_YAW_KI;
		VisionYawIncreasement.Kd=VISION_YAW_KD;
		VisionYawIncreasement.Ap=VISION_YAW_AP;
		VisionYawIncreasement.Bp=VISION_YAW_BP;
		VisionYawIncreasement.Cp=VISION_YAW_CP;
		VisionYawIncreasement.OutMax=1;
		VisionYawIncreasement.OutMin=-1;
		VisionYawIncreasement.calc=&PidCalc;
		VisionYawIncreasement.clear=&PidClear;
		VisionYawIncreasement.clear(&VisionPitchIncreasement);
		
		kalman_filter_init(&vision_yaw_kalman_filter, &vision_yaw_change_kalman_filter_para);
    kalman_filter_init(&vision_pitch_kalman_filter, &vision_pitch_change_kalman_filter_para);
		kalman_filter_init(&vision_z_kalman_filter, &vision_z_kalman_filter_para);
}


/**
 * @fn BulletModel:定义了SIGNGLE_DIRECTION是，定义是单向空气阻力模型，否则为双向空气阻力模型
 * @brief 完全的弹道模型（考虑x与y方向上的空气阻力）
 * @param x x方向上的位移（敌方装甲板到枪口的距离，tVec的[0]位置）
 * @param v 子弹出射初速度
 * @param angle 迭代当前pitch角度
 * @return 本次迭代所计算的pitch实际值（位置）
 */
float k2 = 0.08;
double bulletModel_dt = 0.01;
double vx = 0,vy = 0,xx = 0, yy = 0;
int useBulletModel1 = 1;
float BulletModel(float x, float v, float angle) 
{

			 return x * GRAVITY/(VisionGimbalCtrl.init_k * v * cos(angle)) + tan(angle) * x +
					1/(VisionGimbalCtrl.init_k * VisionGimbalCtrl.init_k) * GRAVITY * log(1-VisionGimbalCtrl.init_k * x/ (v * cos(angle)));
}


/** @brief 以上弹道模型应该是有错误的 @ref GetPitch, 由于PnP求出的(x, y, z)定义引起
 * @param pit 云台当前pitch， 水平时为0, 向上为正
 * @param xyz 最佳装甲板PnP解算结果（按照相机坐标系的定义）
 * @param v 子弹速度（摩擦轮 + 底盘平移运动在平行于枪管上的分量）
 * @param t 输出 子弹击中目标延迟
 * @return pitch增量
 */
float ypos;
double dist1;
float pitch_temp;
int JS_CV_Dist_H = 0;
int JS_CV_Height_H = 0;
double ang;
float pnpGetPit(float pit, float x, float y, float z, float v, float *t)
{
    pitch_temp = pit / RAD2DEG;//pitch角转弧度
	
  //  double d = sqrt(pow((double)x, 2) + pow((double)z, 2)); // 过渡量
  //   dist1 = fabs(y * sin(pitch_temp) + d * cos(pitch_temp));

	  PNP_Get_Pitch_Data.dist = sqrt(pow((double)(y*sin(pitch_temp)+z*cos(pitch_temp)),2)+pow((double)x,2));

    double dy ;
		ang = pitch_temp;
    PNP_Get_Pitch_Data.y_temp = PNP_Get_Pitch_Data.dist * tan(pitch_temp);
	  PNP_Get_Pitch_Data.y_pos = -y*cos(pitch_temp) + z*sin(pitch_temp);  // 我认为这个才是正确的数学表达
   	//PNP_Get_Pitch_Data.y_pos = y/cos(pitch_temp) - z*sin(pitch_temp);    之前是这个
	  //PNP_Get_Pitch_Data.y_pos = y*cos(pitch_temp);
		
	//	ypos = d * sin(pitch_temp) - y * cos(pitch_temp);
	
    for (int i = 0; i < 25; ++i)
		{
        ang = atan2(PNP_Get_Pitch_Data.y_temp, PNP_Get_Pitch_Data.dist);
        PNP_Get_Pitch_Data.y_actual =  BulletModel(PNP_Get_Pitch_Data.dist, v, ang);
        dy = PNP_Get_Pitch_Data.y_pos - PNP_Get_Pitch_Data.y_actual;
        PNP_Get_Pitch_Data.y_temp += dy;
        if (fabs(dy) < 0.001) 
				{
            break;
        }
    }
		
		JS_CV_Dist_H = (int)(100*PNP_Get_Pitch_Data.dist);
		JS_CV_Height_H = (int)(100*PNP_Get_Pitch_Data.y_pos);
		
    *t =(-1/(VisionGimbalCtrl.init_k) * log(1-VisionGimbalCtrl.init_k * PNP_Get_Pitch_Data.dist/(v*cos(ang))));
		
		PNP_Get_Pitch_Data.pitch_target = ang * RAD2DEG;
		PNP_Get_Pitch_Data.pitch_change = PNP_Get_Pitch_Data.pitch_target - pit;
    return PNP_Get_Pitch_Data.pitch_change;
}


/**
 * @brief Get the ballistic control info.
 * @param postion Enemy position(actually it should be the target armor).
 * @param pitch Input and output actual pitch angle
 * @param yaw Input and output actual yaw angle
 * @param delay shoot delay while the ball is in the air towards the target
 * 所有的输入参数中，position的单位是mm,pitch，yaw的单位是角度（deg）
 */
void Transform(Point3fStruct position,float inPitch,float inYaw, float *pitch, float *yaw,
    float *delay, float trans_vel, float forward_vel)//FOWARD是子弹速度+前进分量
	{
    //y取负数是因为，图像中tVec为正时，装甲板在摄像头正对处下方
    //如果车在z轴方向存在运动，则加上运动速度forward_vel
    *pitch = pnpGetPit(inPitch, position.x / 1000, (position.y - VisionGimbalCtrl.offset_y) / 1000, (position.z + VisionGimbalCtrl.offset_z) / 1000, 
        VisionGimbalCtrl.init_v, delay) + VisionGimbalCtrl.offset_pitch;
    //yaw轴是逆时针为正
    //使用横向速度trans_vel时注意，向右为正（与相机坐标系一致）,则在角度解算时，子弹飞行时间车本身会位移，x需要- 速度 × 时间
    *yaw = -atan2(position.x + VisionGimbalCtrl.offset_x - trans_vel * (*delay), position.z + VisionGimbalCtrl.offset_z) * RAD2DEG
            + VisionGimbalCtrl.offset_yaw;
		*delay=*delay/0.375;//同系统时钟保持一致
		if (fabs(*yaw)>50)
		{
			*yaw=0;
		}
}

