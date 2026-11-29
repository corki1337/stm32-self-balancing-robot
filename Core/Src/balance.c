#include "balance.h"

#define DEG_TO_RAD 0.017453f
#define TWO_PI_R 0.2041975f
#define TICKS_PER_REV  412.5f
#define M_PER_TICK (TWO_PI_R / TICKS_PER_REV)
#define SPEED_WINDOW_S  0.010f
#define V_BAT 12.f



static float pid_controller(Balance_State_t *state, Balance_Controller_t *controller){

	if(++controller->speed_loop_cnt >= 10){
		controller->speed_loop_cnt = 0;
        controller->angle_sp = + pid_regulator(controller->pid_speed, controller->speed_sp, state->wheel_speed, 0.f);
	}

	float u = pid_regulator(controller->pid_angle, controller->angle_sp, state->angle, state->angle_rate);

	return u;

}

static float lqr_controller(Balance_State_t *state, Balance_Controller_t *controller, float dt){



	float theta = state->angle * DEG_TO_RAD;
	float angle_rate = state ->angle_rate * DEG_TO_RAD;
	float x = state->wheel_pos * M_PER_TICK + 0.0325f * theta;
	float xprim = state->wheel_speed * M_PER_TICK / SPEED_WINDOW_S + 0.0325f * angle_rate;

	float v_sp = controller->speed_sp * M_PER_TICK / SPEED_WINDOW_S;
	controller->pose_sp += v_sp * dt;

	float pv[4] = {x, xprim, theta, angle_rate};

	float sp[4] ={controller->pose_sp, v_sp, 0, 0};

	return -lqr_compute(controller->lqr, pv, sp) / V_BAT * 100.f;
}


float balance_update(Balance_State_t *state, Balance_Controller_t *controller, float dt){

	switch(controller->mode){
	case 0:
		return pid_controller(state, controller);
	case 1:
		return lqr_controller(state, controller, dt);
	}
	return 0.f;
}

