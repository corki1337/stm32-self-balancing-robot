#pragma once
#include <stdint.h>

#include "pid.h"
#include "lqr.h"

typedef struct{
	float angle;
	float angle_rate;
	float wheel_speed;
	float wheel_pos;
}Balance_State_t;

typedef struct{
	uint8_t mode; //0 : PID, 1 : LQR
	PID_Controller_t *pid_angle;
	PID_Controller_t *pid_speed;
	float angle_sp;
	uint8_t speed_loop_cnt;
	LQR_Controller_t *lqr;
	float speed_sp;
	float pose_sp;
}Balance_Controller_t;


float balance_update(Balance_State_t *state, Balance_Controller_t *controler, float dt);

