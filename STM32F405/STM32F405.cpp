  /*
   *__/\\\_______/\\\__/\\\\____________/\\\\__/\\\________/\\\______________/\\\\\\\\\____________/\\\\\\\\\_____/\\\\\\\\\\\___
   * _\///\\\___/\\\/__\/\\\\\\________/\\\\\\_\/\\\_______\/\\\____________/\\\///////\\\_______/\\\////////____/\\\/////////\\\_
   *  ___\///\\\\\\/____\/\\\//\\\____/\\\//\\\_\/\\\_______\/\\\___________\/\\\_____\/\\\_____/\\\/____________\//\\\______\///__
   *   _____\//\\\\______\/\\\\///\\\/\\\/_\/\\\_\/\\\_______\/\\\___________\/\\\\\\\\\\\/_____/\\\_______________\////\\\_________
   *    ______\/\\\\______\/\\\__\///\\\/___\/\\\_\/\\\_______\/\\\___________\/\\\//////\\\____\/\\\__________________\////\\\______
   *     ______/\\\\\\_____\/\\\____\///_____\/\\\_\/\\\_______\/\\\___________\/\\\____\//\\\___\//\\\____________________\////\\\___
   *      ____/\\\////\\\___\/\\\_____________\/\\\_\//\\\______/\\\____________\/\\\_____\//\\\___\///\\\___________/\\\______\//\\\__
   *       __/\\\/___\///\\\_\/\\\_____________\/\\\__\///\\\\\\\\\/_____________\/\\\______\//\\\____\////\\\\\\\\\_\///\\\\\\\\\\\/___
   *        _\///_______\///__\///_____________\///_____\/////////_______________\///________\///________\/////////____\///////////_____
  */

#include <stm32f4xx_hal.h>
#include <../CMSIS_RTOS/cmsis_os.h>
#include "can.h"
#include "usart.h"
#include "taskslist.h"
#include "tim.h"
#include "sysclk.h"
#include "delay.h"
#include "imu.h"
#include "imu_watch.h"
#include "motor.h"
#include "RC.h"
#include "control.h"
#include "judgement.h"
#include "led.h"
#include "HTmotor.h"
#include "Power_read.h"
#include "xuc.h"

Motor can1_motor[CAN1_MOTOR_NUM] = {
	
	Motor(M3508,SPD,chassis, ID1, PID(1.5f, 0.0f, 0.5f,0.f)),//左前
	Motor(M3508,SPD,chassis, ID2, PID(1.5f, 0.0f, 0.5f,0.f)),//右前
	Motor(M6020,POS,swerve, ID5, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.0f,0.f)),
	Motor(M6020,POS,swerve, ID6, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.0f,0.f))
};
Motor can2_motor[CAN2_MOTOR_NUM] = {
	Motor(M3508,SPD,shooter, ID1, PID(10.0f, 0.1f, 0.5f,0.f)),
	Motor(M3508,SPD,shooter, ID2, PID(10.0f, 0.1f, 0.5f,0.f)),
	Motor(M3508,SPD,chassis, ID3, PID(1.5f, 0.0f, 0.5f,0.f)),//右后
	Motor(M3508,SPD,chassis, ID4, PID(1.5f, 0.0f, 0.5f,0.f)),//左后
	Motor(M6020,POS,swerve, ID7, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.f,0.f)),
	Motor(M6020,POS,swerve, ID8, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.f,0.f))
	
};

//Motor can1_motor[CAN1_MOTOR_NUM] = {
//
//	Motor(M3508,SPD,chassis, ID1, PID(1.5f, 0.0f, 0.5f,0.f)),//左前
//	Motor(M3508,SPD,chassis, ID2, PID(1.5f, 0.0f, 0.5f,0.f)),//右前
//	Motor(M3508,SPD,chassis, ID3, PID(1.5f, 0.0f, 0.5f,0.f)),//右后
//	Motor(M3508,SPD,chassis, ID4, PID(1.5f, 0.0f, 0.5f,0.f)),//左后
//	/*Motor(M3508,SPD,shooter, ID3, PID(10.0f, 0.1f, 0.5f,0.f)),
//	Motor(M3508,SPD,shooter, ID4, PID(10.0f, 0.1f, 0.5f,0.f)),*/
//	Motor(M6020,POS,swerve, ID5, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.0f,0.f)),
//	Motor(M6020,POS,swerve, ID6, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.0f,0.f)),
//	Motor(M6020,POS,swerve, ID7, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.f,0.f)),
//	Motor(M6020,POS,swerve, ID8, PID(40.f, 0.0f, 1.5f,0.f),PID(20.0f, 0.f, 0.f,0.f))
//};
//Motor can2_motor[CAN2_MOTOR_NUM] = {
//	Motor(M3508,SPD,shooter, ID3, PID(10.0f, 0.1f, 0.5f,0.f))
//	
//
//};
DMMOTOR DMmotor[DMMOTOR_NUM] = {
	      //CANID MASTERID
	DMMOTOR(0X09,0X09,SPEED, SUPPLY, 0.0f, 0.0f,can1),//供弹电机
	DMMOTOR(0x05,0x05, P_S, PITCH01, -1.9f, 0.0f,can2),//小PITCH,-1.9是抬头
	DMMOTOR(0x06,0x01, MIT, PITCH02, 0.0f, 1.4f,can2),//大PITCH,0.0是趴着
	DMMOTOR(0X08,0X03, MIT, YAW, P_MIN, P_MAX,can1)

};


CAN can1, can2;
UART uart1, uart2, uart3, uart4, uart5, uart6;
TIM  timer;
IMU imu_pantile;
DELAY delay;
RC rc;
POWER power;
LED led1, led2, led3, led4;
TASK task;
CONTROL ctrl;
Judgement judgement;
PARAMETER para;
XUC xuc;
int main(void)
{
	SystemClockConfig();
	delay.Init(168);
	HAL_Init();

	can1.Init(CAN1);
	can2.Init(CAN2);
	timer.Init(BASE, TIM3, 1000).BaseInit();

	imu_pantile.Init(&uart3, USART3, 115200, CH010);
	rc.Init(&uart4, UART4, 100000);
	power.Init(&uart5,UART5,9600);
	xuc.Init(&uart6, USART6, 460800);
	

	para.Init();

	ctrl.Init(std::vector<Motor*>{
			&can1_motor[0], 
			&can1_motor[1],//两个摩擦轮3508
			&can1_motor[2],
			&can1_motor[3],
			
			&can2_motor[0],
			&can2_motor[1],
			&can2_motor[2],
			&can2_motor[3],
			&can2_motor[4],
			&can2_motor[5],

			                                                    
	});

	ctrl.swerve_motor[0].zero_ecd = 6975.0f;//左前
	ctrl.swerve_motor[1].zero_ecd = 5653.0f;//右前
	ctrl.swerve_motor[2].zero_ecd = 5628.0f;//右后
	ctrl.swerve_motor[3].zero_ecd = 2921.0f;//左后

	swerve_init();

	task.Init();
	for (;;)
		;
}





