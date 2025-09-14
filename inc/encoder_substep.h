/*
 * encoder_substep.h
 *
 *  Created on: Sep 4, 2025
 *      Author: alper
 */

#ifndef INC_ENCODER_SUBSTEP_H_
#define INC_ENCODER_SUBSTEP_H_

#include "hardware/pio.h"

#include <stdint.h>

typedef struct {
    // configuration data:
    uint calibration_data[4]; // relative phase sizes
    uint clocks_per_us;       // save the clk_sys frequency in clocks per us
    uint idle_stop_samples;   // after these samples without transitions, assume the encoder is stopped
    PIO pio;
    uint sm;

    // internal fields to keep track of the previous state:
    uint prev_trans_pos, prev_trans_us;
    uint prev_step_us;
    uint prev_low, prev_high;
    uint idle_stop_sample_count;
    int speed_2_20;
    int stopped;

    // output of the encoder update function:
    int speed;     // estimated speed in substeps per second
    int position; // estimated position in substeps

    uint raw_step; // raw step count
} substep_state_t;


void substep_state_init(substep_state_t* state, PIO pio, int sm, int pin_a);

void substep_state_update(substep_state_t* state);

bool substep_state_calibrate_phases(PIO pio, uint sm, int* calib_out);
void substep_state_calibration_data_set(substep_state_t* state, int* calib);



#endif