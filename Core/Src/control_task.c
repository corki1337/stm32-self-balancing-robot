#include "control_task.h"
#include <stdint.h>
#include "mpu6050.h"
#include "filters.h"
#include "DRV8874.h"
#include "pid.h"
#include "main.h"
#include "RC_Command.h"
#include "queue.h"
#include <math.h>
#include "imu_data.h"
#include "encoder.h"
#include "Log_Frame.h"
#include "balance.h"

extern QueueHandle_t rcQueue;
extern QueueHandle_t logQueue;

void vControlTask(void *pvParameters){

	TickType_t xLastWakeTime;
	const TickType_t xFrequency = pdMS_TO_TICKS(1);

	PID_Controller_t pid1 = {
			.kp = 10.f,
			.kd = 0.45f,
			.ki = 0.f,
			.dt = 0.001f,
			.error = 0.f,
			.integral = 0.f,
			.saturation = 100.f
	};

	PID_Controller_t pid_speed = {
			.kp = 1.5f,
			.ki = 0.1f,
			.kd = 0.f,
			.dt = 0.010f,
			.saturation = 5.f
	};
	LQR_Controller_t lqr = {
			.k = { -3.162f, -23.120f, -25.932f, -2.902f },
			.saturation = 12.f
	};
	Balance_Controller_t controller = {
			.mode = 1,
			.pid_angle = &pid1,
			.pid_speed = &pid_speed,
			.angle_sp = 0.f,
			.lqr = &lqr };
	Balance_State_t state = {0};

	KalmanFilter_t kalman = {
			.Q_angle = 0.001f,
			.Q_bias = 0.0003f,
			.R_measure = 1.0f
	};


	float wheel_speed_filt = 0.f;

	uint8_t log_cnt = 0;

	float speed_setpoint = 0.f;
	float turn = 0.f;
	float complementary_angle = 0.f;
	float kalman_angle = 0.f;
	IMU_Raw_t raw_mpu_data;
	IMU_t scaled_data = {0};

	RC_Command_t command = {0};

	encoder_start();

	DRV8874_init();

	vTaskDelay(pdMS_TO_TICKS(1000));
	mpu6050_init();
	vTaskDelay(pdMS_TO_TICKS(1000));

	while(!mpu6050_read_all(&raw_mpu_data)){
		vTaskDelay(pdMS_TO_TICKS(5));
	}
	mpu6050_convert(&raw_mpu_data, &scaled_data);
	KalmanInit(&kalman, accel_angle(&scaled_data));


	int16_t buffer_l[10] = {0};
	int16_t buffer_r[10] = {0};

	uint8_t buffer_i = 0;

	int16_t last_l = 0;
	int16_t last_r = 0;

	float wheel_pos = 0.f;


	xLastWakeTime = xTaskGetTickCount();
	for(;;){

		xQueueReceive(rcQueue, &command, 0);

		speed_setpoint = command.speed;
		turn = command.turn;

		if(mpu6050_read_all(&raw_mpu_data)){
			mpu6050_convert(&raw_mpu_data, &scaled_data);
			complementary_angle = ComplementaryFilter(&scaled_data, 0.001);
			kalman_angle = KalmanUpdate(&kalman, accel_angle(&scaled_data), -scaled_data.gyro_y, 0.001f);
			//printf("Current angle: %f\n", current_angle);
		}else{
			//printf("IMU failed\n");
		}


		if(kalman_angle > 50.f || kalman_angle < -50.f){
			stop_motors_fnc();
		}

		int16_t left = encoder_read_left();
		int16_t right = encoder_read_right();

		int16_t speed_l = left - buffer_l[buffer_i];
		int16_t speed_r = right - buffer_r[buffer_i];

		buffer_l[buffer_i] = left;
		buffer_r[buffer_i] = right;

		buffer_i = (buffer_i+1) % 10;

		float wheel_speed = 0.5f * (speed_l + speed_r);
		wheel_speed_filt += 0.035f * (wheel_speed - wheel_speed_filt);
		wheel_pos += 0.5f * ((int16_t)(left - last_l) + (int16_t)(right - last_r));
		last_l = left;
		last_r = right;

		state.angle = kalman_angle;
		state.angle_rate = -scaled_data.gyro_y;
		state.wheel_speed = wheel_speed_filt;
		state.wheel_pos = wheel_pos;
		controller.speed_sp = speed_setpoint;

		float u = balance_update(&state, &controller, 0.001f);

		if(fabsf(u) + fabsf(turn) > 100){
			DRV8874_set_speed(MOTOR_LEFT, u);
			DRV8874_set_speed(MOTOR_RIGHT, u);
		}else{
			DRV8874_set_speed(MOTOR_LEFT, u-turn);
			DRV8874_set_speed(MOTOR_RIGHT, u+turn);
		}



		if(++log_cnt >= 10){

			Log_Frame_t frame = {
					.tick = xTaskGetTickCount(),
					.complementary_angle = complementary_angle,
					.kalman_angle = kalman_angle,
					.angle_sp = controller.angle_sp,
					.u = u,
					.wheel_speed = wheel_speed_filt
			};
			xQueueSend(logQueue, &frame, 0);
			log_cnt = 0;
		}


		vTaskDelayUntil(&xLastWakeTime, xFrequency);

	}
}
