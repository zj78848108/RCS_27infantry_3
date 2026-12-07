#include "label.h"
#include "RC.h"
#include "control.h"
#include "HTmotor.h"
#include "imu.h"
#include "xuc.h"

void RC::Init(UART* huart, USART_TypeDef* Instance, const uint32_t BaudRate)
{
	huart->Init(Instance, BaudRate).DMARxInit(nullptr);
	m_uart = huart;
	queueHandler = &huart->UartQueueHandler;
}

void RC::OnRC()
{
	RC_CheckState();
	RC_Control();

	if (Shift_mode())
	{

	}

}

void RC::OnPC()
{
	;
}

void RC::Update()
{
	OnRC();
	OnPC();
}

void RC::RC_CheckState() {

	switch (RC_STATE(rc.s[0], rc.s[1]))
	{
	/*case RC_STATE(UP, UP):
		ctrl.mode = CONTROL::PASS_HOLE;
		break;*/

	case RC_STATE(UP, MID):
		ctrl.mode = CONTROL::CHASSIS_MOVE;
		break;

	case RC_STATE(UP, DOWN):
		ctrl.mode = CONTROL::DOWN_STAIRS;
		break;

	case RC_STATE(MID, UP):
		ctrl.mode = CONTROL::FOLLOW;
		break;

	case RC_STATE(MID, MID):
		ctrl.mode = CONTROL::RESET;
		break;

	case RC_STATE(MID, DOWN):
		ctrl.mode = CONTROL::SPINNING;
		break;

	case RC_STATE(DOWN, UP):
		ctrl.mode = CONTROL::FIRE;
		break;

	case RC_STATE(DOWN, MID):
		ctrl.mode = CONTROL::UP_STAIRS;
		break;

	case RC_STATE(DOWN, DOWN):
		ctrl.mode = CONTROL::AUTOAIM;
		break;

	default:
		break;
	}

}

void RC::RC_Control() {

	if (ctrl.mode != CONTROL::RESET)
	{
		switch (ctrl.mode)
		{
		case CONTROL::ROTATION:

			break;

		case CONTROL::FOLLOW:
		{
			break;
		}
		case CONTROL::CHASSIS_MOVE:
		{
			if (Shift_mode())
			{
				swerve_init();
			}

			if (rc.ch[1] > 50 || rc.ch[1] < -50)
			{
				ctrl.chassis.speedx = rc.ch[1] * 4500.0f / 660.0f;
			}
			else
			{
				ctrl.chassis.speedx = 0;
			}

			if (rc.ch[0] > 50 || rc.ch[0] < -50)
			{
				ctrl.chassis.speedy = rc.ch[0] * 4500.0f / 660.0f;
			}
			else
			{
				ctrl.chassis.speedy = 0;
			}

			if (rc.ch[3] > 50 || rc.ch[3] < -50)
			{
				ctrl.chassis.speedz = rc.ch[3] * 4500.0f / 660.0f;
			}
			else
			{
				ctrl.chassis.speedz = 0;
			}

			swerve_update();
			
			break;
		}

		case CONTROL::DOWN_STAIRS:
		{
			break;
		}

		case CONTROL::SEPARATE:
		{
			break;
		}

		case CONTROL::AUTOAIM:
		{
			
			break;
		}
		case CONTROL::FIRE:
		{

			if (Shift_mode())
			{
				DMmotor[PITCH01].setPos = DMmotor[PITCH01].pos;

				DMmotor[YAW].targetyaw = DMmotor[YAW].pos;
				
			}//只在切入模式时执行一次，防止电机突转

			DMmotor[SUPPLY].setSpeed = -10.0f * rc.ch[3] / 660.0f;

			DMmotor[PITCH01].setSpeed = 0.3f;

			DMmotor[PITCH01].SetPos(DMmotor[PITCH01].setPos - rc.ch[1] / 660.0f * 0.01f);


			/*DMmotor[YAW].SetMIT(DMmotor[YAW].setPos - rc.ch[0] / 6600.0f * 0.01f, 0.0f, 5.0f, 0.8f, 0.0f);*/

			DMmotor[YAW].targetyaw = DMmotor[YAW].TANSFER2PI(DMmotor[YAW].targetyaw - rc.ch[0] / 660.0f * 0.01f);

			float target_speed = DMmotor[YAW].YAW_SPINNING(DMmotor[YAW].targetyaw);
			
			DMmotor[YAW].SetMIT(0.0f, target_speed, 0.0f, 3.0f, 0.0f);


			ctrl.shooter_motor[0]->setspeed = 6700.0f;
			ctrl.shooter_motor[1]->setspeed = -6700.0f;

			if (DMmotor[PITCH02].pos > 1.32f)
				DMmotor[PITCH02].SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 2.0f);
			else
				DMmotor[PITCH02].SetMIT(1.35f, 0.0f, 10.0f, 0.8f, 0.5f);

			break;

			

		}

		case CONTROL::STOP:


			break;

		case CONTROL::SPINNING:
		{
			break;
		}

		

		case CONTROL::AUTO_UP:
		{
		

			break;
		}
		case CONTROL::PASS_HOLE:
		{
			/*ctrl.shooter_motor[0]->setspeed = 0.0f;
			ctrl.shooter_motor[1]->setspeed = 0.0f;
			
			DMmotor[PITCH01].SetPos( - 1.9f);
			DMmotor[PITCH01].setSpeed = 1.0f;*/


			
			break;

		}
		default:
		
			

			

			break;
		
		}
	}
	else 
	{

		ctrl.shooter_motor[0]->setspeed = 0.0f;
		ctrl.shooter_motor[1]->setspeed = 0.0f;
		ctrl.chassis_motor[0]->setspeed = 0.0f;
		ctrl.chassis_motor[1]->setspeed = 0.0f;
		ctrl.chassis_motor[2]->setspeed = 0.0f;
		ctrl.chassis_motor[3]->setspeed = 0.0f;

		DMmotor[YAW].SetMIT(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

		/*ctrl.swerve_motor[0].motor->setangle = ctrl.swerve_motor[0].zero_ecd;
		ctrl.swerve_motor[1].motor->setangle = ctrl.swerve_motor[1].zero_ecd;
		ctrl.swerve_motor[2].motor->setangle = ctrl.swerve_motor[2].zero_ecd;
		ctrl.swerve_motor[3].motor->setangle = ctrl.swerve_motor[3].zero_ecd;*/



	}
}

void RC::Decode()
{
	if (queueHandler == NULL || *queueHandler == NULL) {
		return;  // 或者报错
	}
	else {
		pd_Rx = xQueueReceive(*queueHandler, m_frame, NULL);
	}

	if (sizeof(m_frame) < 18) return;
	if ((m_frame[0] | m_frame[1] | m_frame[2] | m_frame[3] | m_frame[4] | m_frame[5]) == 0)return;

	rc.ch[0] = ((m_frame[0] | m_frame[1] << 8) & 0x07FF) - 1024;
	rc.ch[1] = ((m_frame[1] >> 3 | m_frame[2] << 5) & 0x07FF) - 1024;
	rc.ch[2] = ((m_frame[2] >> 6 | m_frame[3] << 2 | m_frame[4] << 10) & 0x07FF) - 1024;
	rc.ch[3] = ((m_frame[4] >> 1 | m_frame[5] << 7) & 0x07FF) - 1024;
	if (rc.ch[0] <= 50 && rc.ch[0] >= -50)rc.ch[0] = 0;
	if (rc.ch[1] <= 50 && rc.ch[1] >= -50)rc.ch[1] = 0;
	if (rc.ch[2] <= 50 && rc.ch[2] >= -50)rc.ch[2] = 0;
	if (rc.ch[3] <= 50 && rc.ch[3] >= -50)rc.ch[3] = 0;

	pre_rc.s[0] = rc.s[0];
	pre_rc.s[1] = rc.s[1];

	rc.s[0] = ((m_frame[5] >> 4) & 0x0C) >> 2;
	rc.s[1] = ((m_frame[5] >> 4) & 0x03);

	pc.x = m_frame[6] | (m_frame[7] << 8);
	pc.y = m_frame[8] | (m_frame[9] << 8);
	pc.z = m_frame[10] | (m_frame[11] << 8);
	pc.press_l = m_frame[12];
	pc.press_r = m_frame[13];

	pc.key_h = m_frame[15];//按键的高位部分R F G Z X C 
	pc.key_l = m_frame[14];//按键的低8位 W S A D SHIFT CTRL Q E

}

bool RC::Shift_mode()
{
	if (rc.s[0] != pre_rc.s[0] || rc.s[1] != pre_rc.s[1])
	{
		return true;
	}
	return false;
}