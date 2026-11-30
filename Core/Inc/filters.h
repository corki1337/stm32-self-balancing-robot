#pragma once

#include "imu_data.h"


typedef struct{
	float angle;
	float bias;
	float P[2][2];
	float Q_angle;
	float Q_bias;
	float R_measure;
}KalmanFilter_t;

float accel_angle(const IMU_t *data);

float ComplementaryFilter(const IMU_t *data, float dt);

void KalmanInit(KalmanFilter_t *kalman, float init_angle);

float KalmanUpdate(KalmanFilter_t *kalman, float new_angle, float new_rate, float dt);
