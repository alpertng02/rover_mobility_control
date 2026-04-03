#include <hardware/pwm.h>
#include <hardware/clocks.h>

#include "encoder_motor.h"

#include <math.h>
#include <pico/float.h>

#define ENCODER_MOTOR_PWM_HZ (22100)

uint16_t pwm_pin_init(uint pin, uint slice) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    pwm_config config = pwm_get_default_config();

    float clock_div = 1.0f;
    uint32_t sys_clock_hz = clock_get_hz(clk_sys);
    if (sys_clock_hz / UINT16_MAX > ENCODER_MOTOR_PWM_HZ * clock_div) {
        clock_div = sys_clock_hz / UINT16_MAX / ENCODER_MOTOR_PWM_HZ;
        if (clock_div < 1.0f) {
            clock_div = 1.0f;
        } else if (clock_div > 259.0f + 15.0f / 16.0f) {
            clock_div = 259.0f + 15.0f / 16.0f;
        }
    }

    uint32_t wrap = (uint32_t) (sys_clock_hz / (ENCODER_MOTOR_PWM_HZ * clock_div)) - 1;
    if (wrap > UINT16_MAX) {
        wrap = UINT16_MAX;
    }

    pwm_config_set_clkdiv(&config, clock_div);
    pwm_config_set_wrap(&config, (uint16_t) wrap);
    pwm_init(slice, &config, true);

    return (uint16_t) wrap;
}

void pwm_duty_set(uint pin, uint slice, uint16_t wrap, float duty) {
    pwm_set_chan_level(slice, pwm_gpio_to_channel(pin), (duty * wrap) / 100.0f);
}

void encoder_motor_init(encoder_motor* motor, PIO pio) {

    motor->velocity = 0.0f;
    motor->prev_pwm_duty = 0.0f;
    if (motor->max_pwm_duty == 0.0f)
    {
        motor->max_pwm_duty = 100.0f;
    }

    motor->pwml_slice = pwm_gpio_to_slice_num(motor->pwml_pin);
    motor->pwmr_slice = pwm_gpio_to_slice_num(motor->pwmr_pin);

    motor->pwml_wrap = pwm_pin_init(motor->pwml_pin, motor->pwml_slice);
    motor->pwmr_wrap = pwm_pin_init(motor->pwmr_pin, motor->pwmr_slice);

    substep_state_init(&(motor->encoder), pio, motor->sm, motor->pin_a);
}

void encoder_motor_pid_init(encoder_motor* motor,
    PIO pio,
    float kp, float ki, float kd,
    float p_bound, float i_bound, float d_bound,
    float fc, float fs
) {
    encoder_motor_init(motor, pio);

    motor->fs = fs;
    motor->max_velocity_boundary = 30000;

    butter2_filter_init(&(motor->filter), fc, fs);
    pid_params_init(&(motor->pid), kp, ki, kd, p_bound, i_bound, d_bound, fs);
}


void encoder_motor_pid_ff_init(encoder_motor* motor,
    PIO pio,
    float kp, float ki, float kd,
    float kv, float ka, float v_off,
    float p_bound, float i_bound, float d_bound,
    float fc, float fs
) {
    encoder_motor_pid_init(motor,
        pio,
        kp, ki, kd,
        p_bound, i_bound, d_bound,
        fc, fs);

    feedforward_params_init(&(motor->ff), kv, ka, 0.0f, v_off);
}


void encoder_motor_update(encoder_motor* motor) {

    substep_state_update(&(motor->encoder));

    motor->position = motor->encoder.position / 64.0f;
    
    float velocity_steps = motor->encoder.speed / 64.0f;
    //float velocity_steps =(float) motor->encoder.speed;
    motor->velocity = butter2_filter_update(&(motor->filter), velocity_steps);
    //motor->velocity = velocity_steps;

}


void encoder_motor_pwm_duty_set(encoder_motor* motor, float duty) {
    float duty_dir = duty >= 0.0f ? 1.0f : -1.0f;
    float duty_mag = fabsf(duty);

    if (duty_mag > motor->max_pwm_duty)
    {
        duty_mag = motor->max_pwm_duty;
    }

    if (motor->swap_dir) {
        duty_dir *= -1.0f;
    }

    if (duty_dir > 0.0f)
    {
        pwm_duty_set(motor->pwml_pin, motor->pwml_slice, motor->pwml_wrap, duty_mag);
        pwm_duty_set(motor->pwmr_pin, motor->pwmr_slice, motor->pwmr_wrap, 0.0f);
    } else {
        pwm_duty_set(motor->pwml_pin, motor->pwml_slice, motor->pwml_wrap, 0.0f);
        pwm_duty_set(motor->pwmr_pin, motor->pwmr_slice, motor->pwmr_wrap, duty_mag);
    }
    motor->prev_pwm_duty = duty_mag * duty_dir;

}


void encoder_motor_velocity_pid_control(encoder_motor* motor, float ref, float epsilon) {
    encoder_motor_update(motor);
    float error = ref - motor->velocity;
    if (fabsf(error) < epsilon)
    {
        error = 0;
    }
    float duty = pid_params_update(&(motor->pid), error);

    encoder_motor_pwm_duty_set(motor, duty);
}

void encoder_motor_velocity_pid_ff__control(encoder_motor* motor, float ref, float epsilon) {
    encoder_motor_update(motor);
    float error = ref - motor->velocity;
    if (fabsf(error) < epsilon)
    {
        error = 0;
    }
    float pid = pid_params_update(&(motor->pid), error);
    float ff = feedforward_params_update(&(motor->ff), ref, 0.0f, 0.0f);

    float duty = pid + ff;

    encoder_motor_pwm_duty_set(motor, duty);
}