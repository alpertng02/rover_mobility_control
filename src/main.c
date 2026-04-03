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

#include "mobility_packets.h"
#include "usb_cdc.h"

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

#define MOTOR_COUNT				 	    (4)

#define DEFAULT_MOTOR_MAX_DUTY 			(80.0f)
#define DEFAULT_MOTOR_MAX_VELOCITY 		(20000.0f)

#define DEFAULT_CONTROL_FREQUENCY_HZ 	(1000.0f)
#define DEFAULT_FEEDBACK_FREQUENCY_HZ   (200.0f)
#define DEFAULT_LOWPASS_CUTOFF_HZ    	(100.0f)

#define DEFAULT_P_BOUND 				(100.0f)
#define DEFAULT_I_BOUND 				(50.0f)
#define DEFAULT_D_BOUND 				(50.0f)

#define DEFAULT_KP 						(DEFAULT_P_BOUND / DEFAULT_MOTOR_MAX_VELOCITY)
#define DEFAULT_KI 						(DEFAULT_KP / 100.0f)
#define DEFAULT_KD 						(DEFAULT_KP / 10000.0f)

#define DEFAULT_OPEN_LOOP_ENABLED 		(false)

#define MOTOR_PID_TOLERANCE			    (0.0f)

static volatile bool device_is_running = false;
static volatile bool device_init_mode_enabled = false;
static volatile bool open_loop_enabled = DEFAULT_OPEN_LOOP_ENABLED;

static volatile float motor_control_frequency_hz = DEFAULT_CONTROL_FREQUENCY_HZ;
static volatile float motor_control_feedback_hz = DEFAULT_FEEDBACK_FREQUENCY_HZ;
static volatile float motor_filter_cutoff_hz = DEFAULT_LOWPASS_CUTOFF_HZ;

static volatile float motor_kp = DEFAULT_KP;
static volatile float motor_ki = DEFAULT_KI;
static volatile float motor_kd = DEFAULT_KD;
static volatile float motor_p_bound = DEFAULT_P_BOUND;
static volatile float motor_i_bound = DEFAULT_I_BOUND;
static volatile float motor_d_bound = DEFAULT_D_BOUND;

static MobilityFeedbackPacket feedback = {};
static MobilityFeedbackPacket feedback_to_send = {};

static repeating_timer_t motor_control_timer;

static float motor_target_velocities[MOTOR_COUNT] = { 0.0f };

static volatile uint64_t loop_count = 0;
static volatile bool print_ready = false;

static volatile bool send_state_packet_mode = true;

static MobilityStatePacket state_pkt = {
	.device_id = MOBILITY_DEVICE_ID
};

static MobilityInitPacket init_configuration = {

	.overwrite_pinout = false,

	.lpwm_pins = { MOTOR0_PWM_L_PIN, MOTOR1_PWM_L_PIN, MOTOR2_PWM_L_PIN, MOTOR3_PWM_L_PIN },
	.rpwm_pins = { MOTOR0_PWM_R_PIN, MOTOR1_PWM_R_PIN, MOTOR2_PWM_R_PIN, MOTOR3_PWM_R_PIN },

	.encoder_a_pins = { ENCODER0_PIN_A, ENCODER1_PIN_A, ENCODER2_PIN_A, ENCODER3_PIN_A },

	.motor_swap_dirs = { false, false, false, false },

	.max_dutycycle = DEFAULT_MOTOR_MAX_DUTY,
	.max_velocity = DEFAULT_MOTOR_MAX_VELOCITY,
	.lowpass_fc = DEFAULT_LOWPASS_CUTOFF_HZ,
	.kp = DEFAULT_KP,
	.ki = DEFAULT_KI,
	.kd = DEFAULT_KD,
	.p_bound = DEFAULT_P_BOUND,
	.i_bound = DEFAULT_I_BOUND,
	.d_bound = DEFAULT_D_BOUND,
	.feedback_hz = DEFAULT_FEEDBACK_FREQUENCY_HZ,
	.control_hz = DEFAULT_CONTROL_FREQUENCY_HZ,
	.is_open_loop = DEFAULT_OPEN_LOOP_ENABLED
};

static encoder_motor mobility_motors[MOTOR_COUNT] =
{

	[0] = {
		.pwml_pin = MOTOR0_PWM_L_PIN,
		.pwmr_pin = MOTOR0_PWM_R_PIN,
		.max_pwm_duty = DEFAULT_MOTOR_MAX_DUTY,
		.sm = ENCODER0_SM,
		.pin_a = ENCODER0_PIN_A,
		.swap_dir = false
}, [1] = {
		.pwml_pin = MOTOR1_PWM_L_PIN,
		.pwmr_pin = MOTOR1_PWM_R_PIN,
		.max_pwm_duty = DEFAULT_MOTOR_MAX_DUTY,
		.sm = ENCODER1_SM,
		.pin_a = ENCODER1_PIN_A,
		.swap_dir = false
}, [2] = {
		.pwml_pin = MOTOR2_PWM_L_PIN,
		.pwmr_pin = MOTOR2_PWM_R_PIN,
		.max_pwm_duty = DEFAULT_MOTOR_MAX_DUTY,
		.sm = ENCODER2_SM,
		.pin_a = ENCODER2_PIN_A,
		.swap_dir = false
}, [3] = {
		.pwml_pin = MOTOR3_PWM_L_PIN,
		.pwmr_pin = MOTOR3_PWM_R_PIN,
		.max_pwm_duty = DEFAULT_MOTOR_MAX_DUTY,
		.sm = ENCODER3_SM,
		.pin_a = ENCODER3_PIN_A,
		.swap_dir = false
}
};


static float velocities_accumulated[MOTOR_COUNT] = {};

void encoder_motor_control_loop(int32_t motor_count) {

	for (int i = 0; i < motor_count; i++) {

		if (!device_is_running) {
			encoder_motor_pwm_duty_set(&(mobility_motors[i]), 0.0f);
			encoder_motor_update(&(mobility_motors[i]));
		} else if (!open_loop_enabled) {
			encoder_motor_velocity_pid_control(&(mobility_motors[i]), motor_target_velocities[i], MOTOR_PID_TOLERANCE);
		} else {
			encoder_motor_update(&(mobility_motors[i]));
		}

		velocities_accumulated[i] += (float) mobility_motors[i].velocity;
	}

	if (loop_count % (uint64_t) (motor_control_frequency_hz / motor_control_feedback_hz) == 0)
	{
		for (int i = 0; i < MOTOR_COUNT; i++) {
			feedback.positions[i] = (float) mobility_motors[i].position;
			feedback.pwm_duties[i] = (float) mobility_motors[i].prev_pwm_duty;
			//feedback.velocities[i] = (float) mobility_motors[i].velocity;
			feedback.velocities[i] = velocities_accumulated[i] / (uint64_t) (motor_control_frequency_hz / motor_control_feedback_hz);
			velocities_accumulated[i] = 0.0f;
		}
		memcpy(&feedback_to_send, &feedback, sizeof(MobilityFeedbackPacket));
		print_ready = true;
	}

	loop_count++;
}

bool encoder_motor_control_timer_interrupt(repeating_timer_t* rt) {

	encoder_motor_control_loop(MOTOR_COUNT);

	//rt->delay_us = (int64_t) (-1000000 / motor_control_frequency_hz);
	return true;
}


bool init_packet_handler(MobilityInitPacket* pkt) {
	if (!pkt) {
		return false;
	}

	cancel_repeating_timer(&motor_control_timer);

	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (pkt->overwrite_pinout == 1) {

			mobility_motors[i].pwml_pin = pkt->lpwm_pins[i];
			mobility_motors[i].pwmr_pin = pkt->rpwm_pins[i];
			mobility_motors[i].pin_a = pkt->encoder_a_pins[i];

			init_configuration.lpwm_pins[i] = pkt->lpwm_pins[i];
			init_configuration.rpwm_pins[i] = pkt->rpwm_pins[i];
			init_configuration.rpwm_pins[i] = pkt->rpwm_pins[i];
		}
		mobility_motors[i].swap_dir = pkt->motor_swap_dirs[i];
		mobility_motors[i].max_pwm_duty = pkt->max_dutycycle;
		mobility_motors[i].max_velocity_boundary = pkt->max_velocity;

		init_configuration.motor_swap_dirs[i] = pkt->motor_swap_dirs[i];
		init_configuration.max_dutycycle = pkt->max_dutycycle;
		init_configuration.max_velocity = pkt->max_velocity;
	}

	motor_filter_cutoff_hz = pkt->lowpass_fc;
	init_configuration.lowpass_fc = pkt->lowpass_fc;

	motor_kp = pkt->kp;
	motor_ki = pkt->ki;
	motor_kd = pkt->kd;

	init_configuration.kp = pkt->kp;
	init_configuration.ki = pkt->ki;
	init_configuration.kd = pkt->kd;

	motor_p_bound = pkt->p_bound;
	motor_i_bound = pkt->i_bound;
	motor_d_bound = pkt->d_bound;

	init_configuration.p_bound = pkt->p_bound;
	init_configuration.i_bound = pkt->i_bound;
	init_configuration.d_bound = pkt->d_bound;

	motor_control_feedback_hz = pkt->feedback_hz;
	motor_control_frequency_hz = pkt->control_hz;

	init_configuration.feedback_hz = pkt->feedback_hz;
	init_configuration.control_hz = pkt->control_hz;

	open_loop_enabled = pkt->is_open_loop;
	init_configuration.is_open_loop = pkt->is_open_loop;

	for (int i = 0; i < MOTOR_COUNT; i++) {
		encoder_motor_pid_init(&mobility_motors[i],
			ENCODER_PIO,
			motor_kp, motor_ki, motor_kd,
			motor_p_bound, motor_i_bound, motor_d_bound,
			motor_filter_cutoff_hz,
			motor_control_frequency_hz);
	}

	add_repeating_timer_us(
		(int64_t) (-1000000 / motor_control_frequency_hz),
		encoder_motor_control_timer_interrupt,
		NULL,
		&motor_control_timer
	);

	for (int i = 0; i < MOTOR_COUNT; i++) {
		encoder_motor_pwm_duty_set(&(mobility_motors[i]), 0.0f);
	}

	device_is_running = true;
	device_init_mode_enabled = false;
	send_state_packet_mode = false;

	return true;
}

bool command_packet_handler(MobilityCommandPacket* pkt) {
	if (!pkt) {
		return false;
	}
	switch (pkt->command_id) {
	case set_velocity:
		motor_target_velocities[0] = pkt->values[0];
		motor_target_velocities[1] = pkt->values[1];
		motor_target_velocities[2] = pkt->values[2];
		motor_target_velocities[3] = pkt->values[3];
		break;
	case set_dutycycle:
		encoder_motor_pwm_duty_set(&(mobility_motors[0]), pkt->values[0]);
		encoder_motor_pwm_duty_set(&(mobility_motors[1]), pkt->values[1]);
		encoder_motor_pwm_duty_set(&(mobility_motors[2]), pkt->values[2]);
		encoder_motor_pwm_duty_set(&(mobility_motors[3]), pkt->values[3]);
		break;
	case set_maximum_dutycycle:
		init_configuration.max_dutycycle = pkt->values[0];
		for (int i = 0; i < MOTOR_COUNT; i++) {
			mobility_motors[i].max_pwm_duty = pkt->values[0];
		}
		break;
	case set_lowpass_fc:
		init_configuration.lowpass_fc = pkt->values[0];
		for (int i = 0; i < MOTOR_COUNT; i++) {
			butter2_filter_init(&(mobility_motors[i].filter), pkt->values[0], mobility_motors[i].fs);
		}
		break;
	case set_pid_params:
		init_configuration.kp = pkt->values[0];
		init_configuration.ki = pkt->values[1];
		init_configuration.kd = pkt->values[2];

		for (int i = 0; i < MOTOR_COUNT; i++) {
			mobility_motors[i].pid.kp = pkt->values[0];
			mobility_motors[i].pid.ki = pkt->values[1];
			mobility_motors[i].pid.kd = pkt->values[2];
			mobility_motors[i].pid.i = 0.0f;
		}
		break;
	case set_pid_bounds:
		init_configuration.p_bound = pkt->values[0];
		init_configuration.d_bound = pkt->values[1];
		init_configuration.i_bound = pkt->values[2];

		for (int i = 0; i < MOTOR_COUNT; i++) {

			mobility_motors[i].pid.p_bound = pkt->values[0];
			mobility_motors[i].pid.i_bound = pkt->values[1];
			mobility_motors[i].pid.d_bound = pkt->values[2];
		}
		break;
	case set_ff_params:
		for (int i = 0; i < MOTOR_COUNT; i++) {

			mobility_motors[i].ff.kv = pkt->values[0];
			mobility_motors[i].ff.v_offset = pkt->values[3];
		}
		break;
	case set_max_velocity:
		init_configuration.max_velocity = pkt->values[0];
		for (int i = 0; i < MOTOR_COUNT; i++) {
			mobility_motors[i].max_velocity_boundary = pkt->values[0];
		}
		break;
	case set_feedback_hz:
		init_configuration.feedback_hz = pkt->values[0];
		motor_control_feedback_hz = pkt->values[0];
		break;
	case set_control_hz:
		init_configuration.control_hz = pkt->values[0];
		init_packet_handler(&init_configuration);
		break;

	case open_loop_enable:
		if (pkt->values[0] == 1.0f) {
			open_loop_enabled = true;
			init_configuration.is_open_loop = true;
		} else {
			open_loop_enabled = false;
			init_configuration.is_open_loop = false;
		}
		break;

	case running_mode_enable:
		if (pkt->values[0] == 1.0f) {
			device_is_running = true;
		} else {
			device_is_running = false;
		}
		break;
	case init_mode_enable:
		if (pkt->values[0] == 1.0f) {
			device_init_mode_enabled = true;
		} else {
			device_init_mode_enabled = false;
		}
		break;
	case send_device_state:
		state_pkt.init_mode_enabled = device_init_mode_enabled;
		state_pkt.is_running = device_is_running;
		state_pkt.device_id = MOBILITY_DEVICE_ID;
		send_state_packet_mode = true;

		if (!usb_cdc_send_state_packet(&state_pkt)) {
			return false;
		}
		break;

	default:
		return false;
		break;
	}
	return true;
}


int main(void) {

	stdio_init_all();
	while (!tud_cdc_connected()) { sleep_ms(10); }
	//printf("TinyUSB Connected!\n");

	pio_add_program(ENCODER_PIO, &quadrature_encoder_substep_program);

	absolute_time_t last_command_time = get_absolute_time();
	while (tud_cdc_connected()) {

		absolute_time_t current_time = get_absolute_time();
		if (absolute_time_diff_us(last_command_time, current_time) > 500000) {
			for (int i = 0; i < MOTOR_COUNT; i++) {
				encoder_motor_pwm_duty_set(&(mobility_motors[i]), 0.0f);
			}
		}

		MobilityCommandPacket command_received = {};

		if (device_init_mode_enabled) {
			state_pkt.init_mode_enabled = device_init_mode_enabled;
			state_pkt.is_running = device_is_running;
			state_pkt.device_id = MOBILITY_DEVICE_ID;

			usb_cdc_send_state_packet(&state_pkt);

			MobilityInitPacket init_packet = {};
			if (usb_cdc_receive_init_packet(&init_packet, (uint32_t) (1000 / init_configuration.feedback_hz))) {
				init_packet_handler(&init_packet);
			}

		} else {
			if (usb_cdc_receive_command_packet(&command_received, (uint32_t) (1000 / init_configuration.feedback_hz))) {
				last_command_time = current_time;
				command_packet_handler(&command_received);
			}


			if (print_ready) {
				usb_cdc_send_feedback_packet(&feedback_to_send);
				print_ready = false;
			}
		}


	}

	for (int i = 0; i < MOTOR_COUNT; i++) {
		encoder_motor_pwm_duty_set(&(mobility_motors[i]), 0.0f);
	}
}



