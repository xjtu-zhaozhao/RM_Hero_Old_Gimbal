#include "pid.h"
#include "math.h"

//将PID函数放在RAM中
#pragma arm section code = "RAMCODE" 

void PidCalc(PID *v)
{	
	  if(v->Ap!=0||v->Bp!=0||v->Cp!=0)    //变结构
		v->Kp = v->Ap + v->Bp * (1 - exp( -v->Cp * fabs(v->Err) ) );
	
    // Compute the error
    v->Err = v->Ref - v->Fdb;
    // Compute the proportional output
    v->Up = v->Kp*v->Err;
    // Compute the integral output
    v->Ui = v->Ui + v->Ki*v->Up + v->Kc*v->SatErr;
		if(v->Ui > 0.1)
			v->Ui = 0.1;
		else if(v->Ui < -0.1)
			v->Ui = -0.1;
    // Compute the derivative output
    v->Ud = v->Kd*(v->Up - v->Up1);
    // Compute the pre-saturated output
    v->OutPreSat = v->Up + v->Ui + v->Ud;     
    
    // Saturate the output
    if (v->OutPreSat > v->OutMax)                   
      v->Out =  v->OutMax;
    else if (v->OutPreSat < v->OutMin)
      v->Out =  v->OutMin;  
    else
      v->Out = v->OutPreSat;
		
    // Compute the saturate difference
    v->SatErr = v->Out - v->OutPreSat;
    // Update the previous proportional output
    v->Up1 = v->Up;
}

void PidClear(PID *v)
{
		v->Ui = 0;
		v->Ud = 0;
}

#pragma arm section

