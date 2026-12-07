#include "control.h"
#include "tim.h"
#include "judgement.h"
#include "HTmotor.h"
#include "label.h"       // para
#include <cmath>         // sinf / cosf / fabsf
#include <algorithm>	// std::min / std::max（Ramp 在用）
#include "rc.h"
#include "xuc.h"




void CONTROL::Init(std::vector<Motor*> motor)
{
	int num1{}, num2{}, num3{}, num4{}, num5{};
	for (int i = 0; i < motor.size(); i++)
	{
		switch (motor[i]->function)
		{
		case(function_type::chassis):
			chassis_motor[num1++] = motor[i];
			break;
		/*case(function_type::pantile):
			pantile_motor[num2++] = motor[i];*/
			break;
		case(function_type::shooter):
			shooter_motor[num3++] = motor[i];
			break;
		case(function_type::supply):
			supply_motor[num4] = motor[i];
			supply_motor[num4]->spinning = false;
			supply_motor[num4]->need_curcircle = false;
			num4++;
			break;
        case function_type::swerve:
            swerve_motor[num5++].motor = motor[i];
            break;
		default:
			break;
		}
	}
	DMmotor[PITCH01].SetPos(-0.84f);
	DMmotor[PITCH01].setSpeed = 0.3f;

	
	DMmotor[PITCH02].SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 2.0f);

	DMmotor[YAW].SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

	DMmotor[YAW].pid[DMMOTOR::POSITION_PID].Adjust(5.0f, 0.0f, 0.0f, 0.0f);
}


void CONTROL::Control_Pantile(int32_t ch_yaw, int32_t ch_pitch)
{
	
}

void CONTROL::PANTILE::Keep_Pantile(float angleKeep, PANTILE::TYPE type,IMU frameOfReference)
{
	
}



void CONTROL::CHASSIS::Keep_Direction()
{
	
}

void CONTROL::CHASSIS::Update()
{



}

void CONTROL::PANTILE::Update()
{
	
}

void CONTROL::SHOOTER::Update()
{
	
}

float CONTROL::CHASSIS::Ramp(float setval, float curval, uint32_t RampSlope)
{

	if ((setval - curval) >= 0)
	{
		curval += RampSlope;
		curval = std::min(curval, setval);
	}
	else
	{
		curval -= RampSlope;
		curval = std::max(curval, setval);
	}

	return curval;
}

float CONTROL::GetDelta(float delta)
{
	if (delta <= -180.f)
	{
		delta += 360.f;
	}

	if (delta > 180.f)
	{
		delta -= 360.f;
	}
	return delta;
}

int16_t CONTROL::Setrange(const int16_t original, const int16_t range)
{
	return fmaxf(fminf(range, original), -range);
}

