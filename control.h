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

/*volatile bool managed_stop = false;
volatile bool limit_armed  = true;    // csak ha true, reagálunk a lenyomásra
volatile bool limit_pressed_latched = false;

static sl_sleeptimer_timer_handle_t limit_rearm_tmr;   // a re-arm késleltetéséhez (debounce)
static sl_sleeptimer_timer_handle_t limit_release_poll_tmr; // ha kell, ellenőrizzük a release-t*/

void init_limit_switch_irq(void);
void limit_switch_irq_cb(uint8_t pin); // elődeklaráció
void limit_rearm_timer_cb(sl_sleeptimer_timer_handle_t *handle, void *data);
void limit_release_poll_cb(sl_sleeptimer_timer_handle_t *handle, void *data);

uint8_t shared_get_motor_err(void);
void shared_set_motor_err(uint8_t v);

#endif /* CONTROL_H_ */
