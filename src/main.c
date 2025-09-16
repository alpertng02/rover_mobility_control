/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include <math.h>
#include <stdbool.h>

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/timer.h"
#include "hardware/pio.h"
#include "tusb.h"

#include "encoder_motor.h"
#include "encoder_substep.pio.h"


#define MOTOR0_PWM_L_PIN 	(2)
#define MOTOR1_PWM_L_PIN 	(6)
#define MOTOR2_PWM_L_PIN 	(4)
#define MOTOR3_PWM_L_PIN 	(8)

#define MOTOR0_PWM_R_PIN 	(3)
#define MOTOR1_PWM_R_PIN 	(7)
#define MOTOR2_PWM_R_PIN 	(5)
#define MOTOR3_PWM_R_PIN 	(9)

#define ENCODER_PIO			(pio0)
#define ENCODER0_PIN_A		(10)
#define ENCODER1_PIN_A		(14)
#define ENCODER2_PIN_A		(12)
#define ENCODER3_PIN_A		(20)

#define ENCODER0_SM			(0)
#define ENCODER1_SM			(1)
#define ENCODER2_SM			(2)
#define ENCODER3_SM			(3)

#define MOTOR_COUNT				 	(4)

#define MOTOR_CONTROL_FREQ_HZ  		(1000)
#define MOTOR_FILTER_CUTOFF_HZ 		(100)
#define MOTOR_KP 					(1.0f)
#define MOTOR_KI 					(0.01f)
#define MOTOR_KD 					(0.0001f)
#define MOTOR_P_BOUND 				(100.0f)
#define MOTOR_I_BOUND 				(50.0f)
#define MOTOR_D_BOUND 				(100.0f)
#define MOTOR_MAX_DUTY 			    (80.0f)
#define MOTOR_PID_TOLERANCE			(0.0f)

#define USB_FEEDBACK_RATE_HZ	    (10)

static char usb_tx_buffer[1024] = { 0 };
static char usb_rx_buffer[1024] = { '\0' };
static int rx_index = 0;
static float motor_target_velocities[MOTOR_COUNT] = { 0.0f };
static bool closed_loop_enable[MOTOR_COUNT] = { false, false, false, false };

static encoder_motor mobility_motors[MOTOR_COUNT] =
{

	[0] = {
		.pwml_pin = MOTOR0_PWM_L_PIN,
		.pwmr_pin = MOTOR0_PWM_R_PIN,
		.max_pwm_duty = MOTOR_MAX_DUTY,
		.sm = ENCODER0_SM,
		.pin_a = ENCODER0_PIN_A,
		.swap_dir = false
}, [1] = {
		.pwml_pin = MOTOR1_PWM_L_PIN,
		.pwmr_pin = MOTOR1_PWM_R_PIN,
		.max_pwm_duty = MOTOR_MAX_DUTY,
		.sm = ENCODER1_SM,
		.pin_a = ENCODER1_PIN_A,
		.swap_dir = false
}, [2] = {
		.pwml_pin = MOTOR2_PWM_L_PIN,
		.pwmr_pin = MOTOR2_PWM_R_PIN,
		.max_pwm_duty = MOTOR_MAX_DUTY,
		.sm = ENCODER2_SM,
		.pin_a = ENCODER2_PIN_A,
		.swap_dir = false
}, [3] = {
		.pwml_pin = MOTOR3_PWM_L_PIN,
		.pwmr_pin = MOTOR3_PWM_R_PIN,
		.max_pwm_duty = MOTOR_MAX_DUTY,
		.sm = ENCODER3_SM,
		.pin_a = ENCODER3_PIN_A,
		.swap_dir = false
}
};

void usb_poll_received_data(uint32_t timeout);
bool usb_cdc_rx_handler(char* buf, int len);

static volatile uint64_t loop_count = 0;
static volatile bool print_ready = false;
void encoder_motor_control_loop(int32_t motor_count) {
	bool print_loop = false;
	absolute_time_t start;
	int total_bytes = 0;
	if (loop_count % (uint64_t) (MOTOR_CONTROL_FREQ_HZ / USB_FEEDBACK_RATE_HZ) == 0)
	{
		print_loop = true;
		start = get_absolute_time();
	}
	for (int i = 0; i < motor_count; i++) {
		if (closed_loop_enable[i]) {
			encoder_motor_velocity_pid_control(&(mobility_motors[i]), motor_target_velocities[i], MOTOR_PID_TOLERANCE);
		} else {
			encoder_motor_update(&(mobility_motors[i]), mobility_motors[i].fs);
		}
		if (print_loop) {
			int num_bytes = snprintf(usb_tx_buffer + total_bytes * sizeof(char), sizeof(usb_tx_buffer) - total_bytes * sizeof(char),
				"i:%d,Pos:%d,RefVel:%d,Vel:%d,Duty:%d\r\n",
				i,
				(int) mobility_motors[i].position,
				(int) motor_target_velocities[i],
				(int) mobility_motors[i].velocity,
				(int) mobility_motors[i].prev_pwm_duty);
			total_bytes += num_bytes;
		}
	}

	if (print_loop) {
		absolute_time_t end = get_absolute_time();
		int num_bytes = snprintf(usb_tx_buffer + total_bytes * sizeof(char), sizeof(usb_tx_buffer) - total_bytes * sizeof(char),
			"Total Duration:%d us\r\n",
			(int) absolute_time_diff_us(start, end));
		total_bytes += num_bytes;
		print_ready = true;
	}

	loop_count++;
}

bool encoder_motor_control_timer_interrupt(repeating_timer_t* rt) {

	encoder_motor_control_loop(MOTOR_COUNT);

	return true;
}

int main(void) {

	stdio_init_all();
	while (!tud_cdc_connected()) { sleep_ms(100); }
	printf("TinyUSB Connected!\n");

	pio_add_program(ENCODER_PIO, &quadrature_encoder_substep_program);


	for (int i = 0; i < MOTOR_COUNT; i++) {
		encoder_motor_pid_init(&mobility_motors[i],
			ENCODER_PIO,
			MOTOR_KP, MOTOR_KI, MOTOR_KD,
			MOTOR_P_BOUND, MOTOR_I_BOUND, MOTOR_D_BOUND,
			MOTOR_FILTER_CUTOFF_HZ,
			MOTOR_CONTROL_FREQ_HZ);
	}
	sleep_ms(1000);

	repeating_timer_t stepper_control_timer;
	add_repeating_timer_us(
		-1000000 / MOTOR_CONTROL_FREQ_HZ,
		encoder_motor_control_timer_interrupt,
		NULL,
		&stepper_control_timer
	);

	for (int i = 0; i < MOTOR_COUNT; i++) {
		encoder_motor_pwm_duty_set(&(mobility_motors[i]), 50.0f);
	}

	while (true) {
		if (print_ready) {
			// One atomic print at the end
			printf("%s", usb_tx_buffer);
			print_ready = false;
		}

		usb_poll_received_data(0);
	}
}

void usb_poll_received_data(uint32_t timeout) {
	int c = getchar_timeout_us(timeout);
	if (c != PICO_ERROR_TIMEOUT) {
		if (c == '\n' || c == '\r') {
			usb_rx_buffer[rx_index] = '\0';
			if (rx_index > 0) {

				if (usb_cdc_rx_handler(usb_rx_buffer, rx_index + 1))
				{
					printf(usb_rx_buffer);
				}
			}
			rx_index = 0;
		} else {
			if (rx_index < (int) (sizeof(usb_rx_buffer) - 1)) {
				usb_rx_buffer[rx_index++] = (char) c;
			}
		}
	}
}


bool usb_cdc_rx_handler(char* buf, int len) {
	if (!buf) {
		return false;
	}

	int i;
	float vel_target;

	int parsed = 0;

	parsed = sscanf(usb_rx_buffer, "i:%d,TargetVel:%f", &i, &vel_target);
	if (parsed == 2) {
		motor_target_velocities[i] = vel_target;
		return true;
	}
	float duty = 0.0f;
	parsed = sscanf(usb_rx_buffer, "i:%d,PwmDuty:%f", &i, &duty);
	if (parsed == 2) {
		encoder_motor_pwm_duty_set(&(mobility_motors[i]), duty);
		return true;
	}

	float max_pwm_duty = 0;
	parsed = sscanf(usb_rx_buffer, "i:%d,maxPwmDuty:%f", &i, &max_pwm_duty);
	if (parsed == 2) {
		mobility_motors[i].max_pwm_duty = max_pwm_duty;
		return true;
	}

	float fc;
	parsed = sscanf(usb_rx_buffer, "i:%d,fc:%f", &i, &fc);
	if (parsed == 2) {
		butter2_filter_init(&(mobility_motors[i].filter), fc, mobility_motors[i].fs);
		return true;
	}

	float kp, ki, kd;
	parsed =
		sscanf(usb_rx_buffer, "i:%d,kp:%f,ki:%f,kd:%f", &i, &kp, &ki, &kd);
	if (parsed == 4) {
		mobility_motors[i].pid.kp = kp;
		mobility_motors[i].pid.ki = ki;
		mobility_motors[i].pid.kd = kd;

		mobility_motors[i].pid.i = 0;
		return true;
	}

	float p_bound, i_bound, d_bound;
	parsed = sscanf(usb_rx_buffer, "i:%d,pB:%f,iB:%f,dB:%f", &i, &p_bound,
		&i_bound, &d_bound);
	if (parsed == 4) {
		mobility_motors[i].pid.p_bound = kp;
		mobility_motors[i].pid.i_bound = ki;
		mobility_motors[i].pid.d_bound = kd;
		return true;
	}

	float kv, ka, kj, v_off;
	parsed = sscanf(usb_rx_buffer, "i:%d,kv:%f,ka:%f,kj:%f,voff:%f", &i, &kv,
		&ka, &kj, &v_off);
	if (parsed == 5) {
		feedforward_params_init(&(mobility_motors[i].ff), kv, ka, kj, v_off);
		return true;
	}
	float max_velocity = 0.0f;
	parsed = sscanf(usb_rx_buffer, "i:%d,MaxVel:%f", &i, &max_velocity);
	if (parsed == 2) {
		mobility_motors[i].max_velocity_boundary = max_velocity;
		return true;
	}

	return false;
}
