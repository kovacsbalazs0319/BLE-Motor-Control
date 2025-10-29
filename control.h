/*
 * control.h
 *
 *  Created on: 2025. ápr. 3.
 *      Author: Balazs
 */

#ifndef CONTROL_H_
#define CONTROL_H_

#include "em_common.h"
#include "app_assert.h"
#include "app_log.h"
#include "sl_bluetooth.h"
#include "gatt_db.h"

void motor_step(void);
int percentage_to_steps(uint8_t percent);
sl_status_t motor_move_to_percent(int target_percent);
void move_motor_to_closed_state (void);
void init_DIR_and_STEP_pins(void);


#endif /* CONTROL_H_ */
