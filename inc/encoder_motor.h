/*
 * encoder_motor.h
 *
 *  Created on: Aug 21, 2025
 *      Author: alper
 */

#ifndef INC_ENCODER_MOTOR_H_
#define INC_ENCODER_MOTOR_H_

#include "encoder_substep.h"
#include "controller_params.h"
#include "lowpass_filters.h"


typedef struct
{

    volatile uint pwml_pin;
    volatile uint pwmr_pin;

    volatile uint sm;
    volatile uint pin_a;

    volatile uint32_t pwml_slice;
    volatile uint32_t pwmr_slice;

    volatile uint16_t pwml_wrap;
    volatile uint16_t pwmr_wrap;

    volatile bool swap_dir;

    volatile int32_t max_velocity_boundary;
	volatile float max_pwm_duty;

    volatile float velocity;
    volatile int32_t position;

	volatile float prev_pwm_duty;

	int32_t fs;

	pid_params pid;
	feedforward_params ff;

    butter2_filter filter;
    substep_state_t encoder;

} encoder_motor;

void encoder_motor_init(encoder_motor *motor, PIO pio);
void encoder_motor_pid_init(encoder_motor* motor,
        PIO pio,
        float kp, float ki, float kd,
		float p_bound, float i_bound, float d_bound,
		float fc, float fs
);

void encoder_motor_pid_ff_init(encoder_motor* motor,
        PIO pio,
        float kp, float ki, float kd,
		float kv, float ka, float v_off,
		float p_bound, float i_bound, float d_bound,
		float fc, float fs
);

void encoder_motor_update(encoder_motor *motor, float control_hz);

void encoder_motor_pwm_duty_set(encoder_motor* motor, float duty);

void encoder_motor_velocity_pid_control(encoder_motor* motor, float ref, float epsilon);



#endif /* INC_ENCODER_MOTOR_H_ */
