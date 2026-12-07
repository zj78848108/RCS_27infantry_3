#include "motor.h"
#include "gpio.h"
#include "HTmotor.h"
#include "imu.h"
#include "control.h"

void swerve_init()
{
	for(int i = 0;i<4;i++)
	{
		ctrl.swerve_motor[i].motor->setangle =
			ctrl.swerve_motor[i].zero_ecd;
		ctrl.chassis_motor[i]->setspeed = 0;
	}
}

float SWERVE::CalculateSpeed() const
{
	return sqrtf(vx * vx + vy * vy);
}

float SWERVE::CalculateTargetEcd() const
{
		
	const float angle = atan2f(vy , vx);
	float target_ecd = zero_ecd + angle * 8192.0f / (2.0f * PI);

	if (target_ecd >= 8192.0f)
	{
		target_ecd -= 8192.0f;

	}
	else if (target_ecd < 0.0f)
	{
		target_ecd += 8192.0f;
	}
	

	return target_ecd;
}

float OptimizeSteering(float current_ecd,
	float& target_ecd,
	float& target_speed)
{
	float error = target_ecd - current_ecd;

	// 把误差折到半圈以内
	if (error > 4096.0f)
		error -= 8192.0f;
	else if (error < -4096.0f)
		error += 8192.0f;

	// 超过 90° 时，翻转舵向并反转驱动轮
	if (error > 2048.0f)
	{
		error -= 4096.0f;
		target_speed = -target_speed;
	}
	else if (error < -2048.0f)
	{
		error += 4096.0f;
		target_speed = -target_speed;
	}

	// 用优化后的误差重建目标，并折回一圈
	target_ecd = current_ecd + error;

	if (target_ecd >= 8192.0f)
		target_ecd -= 8192.0f;
	else if (target_ecd < 0.0f)
		target_ecd += 8192.0f;

	return error;
}

static float SpeedControl(float target_speed, float error_ecd)
{
	const float error_rad = error_ecd * (2.0f * PI / 8192.0f);
	return target_speed * fmaxf(0.0f, cosf(error_rad));
}

void swerve_update()
{
	ctrl.swerve_motor[0].vx = ctrl.chassis.speedx - ctrl.chassis.speedz;
	ctrl.swerve_motor[0].vy = ctrl.chassis.speedy - ctrl.chassis.speedz;

	ctrl.swerve_motor[1].vx = ctrl.chassis.speedx + ctrl.chassis.speedz;
	ctrl.swerve_motor[1].vy = ctrl.chassis.speedy - ctrl.chassis.speedz;

	ctrl.swerve_motor[2].vx = ctrl.chassis.speedx + ctrl.chassis.speedz;
	ctrl.swerve_motor[2].vy = ctrl.chassis.speedy + ctrl.chassis.speedz;

	ctrl.swerve_motor[3].vx = ctrl.chassis.speedx - ctrl.chassis.speedz;
	ctrl.swerve_motor[3].vy = ctrl.chassis.speedy + ctrl.chassis.speedz;

	 for (int i = 0;i < 4;i++)
	 {
		 
		 float target_speed = ctrl.swerve_motor[i].CalculateSpeed();

		 if (target_speed <= 0.1f)
		 {
			 ctrl.chassis_motor[i]->setspeed = 0;
			 continue;
		 }

		 float target_ecd = ctrl.swerve_motor[i].CalculateTargetEcd();

		 const float error_ecd = OptimizeSteering(
			 ctrl.swerve_motor[i].motor->angle[now],
			 target_ecd,
			 target_speed);

		 target_speed = SpeedControl(target_speed, error_ecd);

		 ctrl.swerve_motor[i].motor->setangle = target_ecd;
		 ctrl.chassis_motor[i]->setspeed = static_cast<int32_t>(target_speed);
	 }
}
