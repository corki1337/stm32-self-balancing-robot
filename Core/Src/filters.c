#include "filters.h"
#include <math.h>


#define ALPHA 0.998f
#define RAD_TO_DEG 57.2957795f
#define KALMAN_P0_ANGLE  1.f
#define KALMAN_P0_BIAS 0.1f

float accel_angle(const IMU_t *data){
	return atan2f(data->accel_x, sqrtf((data->accel_y * data->accel_y) + (data->accel_z * data->accel_z))) * RAD_TO_DEG;
}


float ComplementaryFilter(const IMU_t *data, float dt){

	static float prev_angle = 0;

	float current_angle = ALPHA * (prev_angle - (data->gyro_y * dt)) + (1-ALPHA) * accel_angle(data);

	prev_angle = current_angle;

	return current_angle;

}

void KalmanInit(KalmanFilter_t *kalman, float init_angle){
	kalman->angle = init_angle;
	kalman->bias = 0;
	kalman->P[0][0] = KALMAN_P0_ANGLE;
	kalman->P[1][0] = 0;
	kalman->P[0][1] = 0;
	kalman->P[1][1] = KALMAN_P0_BIAS;
}


float KalmanUpdate(KalmanFilter_t *kalman, float new_angle, float new_rate, float dt){


	//prediction

	kalman->angle+= dt * (new_rate - kalman->bias);
	kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0]) + kalman->Q_angle * dt;
	kalman->P[0][1] -= dt * kalman->P[1][1];
	kalman->P[1][0] -= dt * kalman->P[1][1];
	kalman->P[1][1] += dt * kalman->Q_bias;


	//innovation

	float y = new_angle - kalman->angle;
	float S = kalman->P[0][0] + kalman->R_measure;

	float K0 = kalman->P[0][0] / S;
	float K1 = kalman->P[1][0] / S;

	kalman->angle += K0 * y;
	kalman->bias += K1 * y;

	float temp_P00 = kalman->P[0][0];
	float temp_P01 = kalman->P[0][1];

	kalman->P[0][0] -= K0 * temp_P00;
	kalman->P[0][1] -= K0 * temp_P01;
	kalman->P[1][0] -= K1 * temp_P00;
	kalman->P[1][1] -= K1 * temp_P01;

	return kalman->angle;
}
