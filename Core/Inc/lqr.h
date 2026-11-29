#pragma once

typedef struct{
	float k[4];
	float saturation;

}LQR_Controller_t;


float lqr_compute(const LQR_Controller_t* lqr_controller, const float x[4], const float x_set[4]);
