#include "lqr.h"



float lqr_compute(const LQR_Controller_t* lqr_controller, const float x[4], const float x_set[4]){
	float u = 0;

	for(int i = 0; i <4; i++){
		u += -lqr_controller->k[i] * (x[i] - x_set[i]);
	}
	return (u > lqr_controller->saturation) ? lqr_controller->saturation : (u < -lqr_controller->saturation) ? -lqr_controller->saturation : u;
}
