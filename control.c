/*
 * control.c
 *
 *  Created on: 2025-04-03
 *      Author: Balazs
 *
 * Stepper motor control for greenhouse window:
 *  - Homing to mechanical zero using a limit switch.
 *  - Moving to a target position expressed in percent (0–100%).
 *  - Error detection using the limit switch (unexpected hits while moving).
 *  - Error reporting to the BLE stack via external signal.
 */

#include "control.h"

#include "em_common.h"
#include "app_assert.h"
#include "app_log.h"
#include "sl_bluetooth.h"
#include "gatt_db.h"
#include "em_gpio.h"
#include "sl_sleeptimer.h"

#include "app.h"
#include "sl_emlib_gpio_init_pin_switch_config.h"
#include "gpiointerrupt.h"

// -----------------------------------------------------------------------------
// Pin layout
// -----------------------------------------------------------------------------
#define STEP_PORT         gpioPortC
#define STEP_PIN          0
#define DIR_PORT          gpioPortC
#define DIR_PIN           1
#define LIMIT_SWITCH_PORT gpioPortD
#define LIMIT_SWITCH_PIN  3
#define ENABLE_PORT       gpioPortB
#define ENABLE_PIN        3

// Limit switch logic level when the window is fully closed
#define LIMIT_SWITCH_PRESSED_LEVEL   1

// Window (in steps) around 0 where the limit switch is considered "near zero"
#define LIMIT_OK_WINDOW_STEPS       50    // +/- 50 steps ~ +/- 3%

// Debounce time for the limit switch in milliseconds
#define LIMIT_DEBOUNCE_MS           30

// After the motor stopped moving (homing finished), ignore limit switch noise
// for this long while in IDLE (ms).
#define LIMIT_IDLE_GRACE_MS         800

// Homing safety limit: maximum number of steps allowed during homing before
// timing out with an error.
#define MAX_HOMING_STEPS            2500

// Number of full steps corresponding to 100% opening.
// This is specific to the mechanics and stepper configuration.
#define TOTAL_STEPS_FULL_OPEN       1800   // 1800 steps -> 100%

// -----------------------------------------------------------------------------
// Internal state
// -----------------------------------------------------------------------------

static uint32_t s_last_limit_irq_ts  = 0;
static uint32_t s_last_motor_move_ts = 0;

typedef enum {
  MOTOR_STATE_IDLE = 0,      // Motor not moving
  MOTOR_STATE_MOVING,        // Moving to a target percent
  MOTOR_STATE_HOMING,        // Homing towards mechanical zero
  MOTOR_STATE_ERROR,         // Error latched, movement refused
} motor_state_t;

typedef enum {
  MOTOR_ERR_NONE               = 0,
  MOTOR_ERR_LIMIT_UNEXPECTED   = 1,  // Limit switch pressed at unexpected time/position
  MOTOR_ERR_HOMING_TIMEOUT     = 2,  // Homing did not reach limit within max steps
  MOTOR_ERR_LIMIT_RELEASED_IDLE= 3,  // Reserved / not actively used
} motor_error_t;

static volatile motor_state_t s_motor_state = MOTOR_STATE_IDLE;
static volatile motor_error_t s_motor_error = MOTOR_ERR_NONE;

// Step counter relative to "closed" position (0 = fully closed).
// Positive values mean opening (window raised), negative values mean "below" zero.
static int current_motor_steps = 0;

// Exported to app.c for GATT reporting (0..100%).
extern uint8_t current_motor_position;

// Internal flag used by homing logic to signal a valid limit event.
static volatile bool s_limit_event_flag = false;

// Temporary percent value (for step->percent conversion).
static uint8_t new_percent = 0;

// -----------------------------------------------------------------------------
// Shared error value exported via app.c
// -----------------------------------------------------------------------------

volatile uint8_t g_motor_err = 0;

uint8_t shared_get_motor_err(void)
{
  CORE_DECLARE_IRQ_STATE;
  CORE_ENTER_CRITICAL();
  uint8_t v = g_motor_err;
  CORE_EXIT_CRITICAL();
  return v;
}

void shared_set_motor_err(uint8_t v)
{
  CORE_DECLARE_IRQ_STATE;
  CORE_ENTER_CRITICAL();
  g_motor_err = v;
  CORE_EXIT_CRITICAL();
}

// Forward declaration for error reporting helper
static void motor_report_error_if_changed(void);

// -----------------------------------------------------------------------------
// GPIO / IRQ setup
// -----------------------------------------------------------------------------

void init_limit_switch_irq(void)
{
  // Configure limit switch pin with internal pull-down.
  // Pressed (closed) state is assumed to be logic '1'.
  GPIO_PinModeSet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN, gpioModeInputPull, 0);

  // Initialize GPIO interrupt module and register callback.
  GPIOINT_Init();
  GPIOINT_CallbackRegister(LIMIT_SWITCH_PIN, limit_switch_irq_cb);

  // Enable interrupt on both edges (pressed/released).
  // The callback will decide how to interpret the edges.
  GPIO_ExtIntConfig(LIMIT_SWITCH_PORT,
                    LIMIT_SWITCH_PIN,
                    LIMIT_SWITCH_PIN,
                    true,   // rising edge
                    true,   // falling edge
                    true);  // enable
}

void init_DIR_and_STEP_pins(void)
{
  GPIO_PinModeSet(STEP_PORT, STEP_PIN, gpioModePushPull, 0);
  GPIO_PinModeSet(DIR_PORT,  DIR_PIN,  gpioModePushPull, 0);
  // Motor driver enable pin is active low: 0 = enabled, 1 = disabled
  GPIO_PinModeSet(ENABLE_PORT, ENABLE_PIN, gpioModePushPull, 1);
}

// -----------------------------------------------------------------------------
// Motor primitives
// -----------------------------------------------------------------------------

// Single STEP pulse with a short delay. Blocking, but interrupts stay enabled.
void motor_step(void)
{
  GPIO_PinOutSet(STEP_PORT, STEP_PIN);
  sl_sleeptimer_delay_millisecond(1);
  GPIO_PinOutClear(STEP_PORT, STEP_PIN);

  // Remember when the motor last moved (used for idle grace in the IRQ logic).
  s_last_motor_move_ts = sl_sleeptimer_get_tick_count();
}

// Convert logical percent (0..100) to step count based on TOTAL_STEPS_FULL_OPEN.
int percentage_to_steps(uint8_t percent)
{
  return (percent * TOTAL_STEPS_FULL_OPEN) / 100;
}

// -----------------------------------------------------------------------------
// Homing: move towards mechanical zero using the limit switch
// -----------------------------------------------------------------------------

void move_motor_to_closed_state(void)
{
  // Check the limit switch state at the very beginning.
  // If it is already pressed, we assume the window is mechanically closed.
  bool level = GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN);
  if (level == LIMIT_SWITCH_PRESSED_LEVEL) {
    s_motor_error      = MOTOR_ERR_NONE;
    s_motor_state      = MOTOR_STATE_IDLE;
    s_limit_event_flag = false;

    current_motor_steps    = 0;
    current_motor_position = 0;

    update_report_motor_characteristic(current_motor_position);
    send_report_motor_notification();

    GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN); // ensure motor is disabled

    app_log("Motor homing shortcut: limit already pressed, snapping to 0%%\r\n");
    motor_report_error_if_changed();
    return; // No motion needed
  }

  s_motor_state      = MOTOR_STATE_HOMING;
  s_motor_error      = MOTOR_ERR_NONE;
  s_limit_event_flag = false;

  s_last_motor_move_ts = sl_sleeptimer_get_tick_count();

  // Enable motor driver (active low)
  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);

  // Set direction to "closing" (towards the mechanical endstop)
  GPIO_PinOutClear(DIR_PORT, DIR_PIN);

  app_log("Motor homing started\r\n");

  for (int i = 0; i < MAX_HOMING_STEPS; i++) {
    if (s_limit_event_flag) {
      // Either success or error was signaled from the IRQ
      break;
    }

    motor_step();
    sl_sleeptimer_delay_millisecond(10);
  }

  // Evaluate homing result
  if (!s_limit_event_flag) {
    // No limit event within max steps -> homing timeout error
    s_motor_error = MOTOR_ERR_HOMING_TIMEOUT;
    s_motor_state = MOTOR_STATE_ERROR;
    app_log("Motor homing failed: limit did not trigger within %d steps\r\n",
            MAX_HOMING_STEPS);
  } else if (s_motor_error == MOTOR_ERR_NONE) {
    // Successful homing: treat current position as 0%
    current_motor_steps    = 0;
    current_motor_position = 0;
    s_motor_state          = MOTOR_STATE_IDLE;
    app_log("Motor homing successful: position set to 0%%\r\n");
  } else {
    // s_motor_error was set by IRQ (unexpected limit event)
    app_log("Motor homing aborted due to error (code=%d)\r\n",
            (int)s_motor_error);
  }

  // Disable motor driver when finished
  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);

  if (s_motor_error == MOTOR_ERR_NONE) {
    // Report final 0% position over BLE
    update_report_motor_characteristic(current_motor_position);
    send_report_motor_notification();
  }

  motor_report_error_if_changed();
}

// -----------------------------------------------------------------------------
// Move to target percent
// -----------------------------------------------------------------------------

sl_status_t motor_move_to_percent(int target_percent)
{
  if (s_motor_state == MOTOR_STATE_ERROR) {
    app_log("Motor move refused: motor in error state (err=%d)\r\n",
            (int)s_motor_error);
    return SL_STATUS_FAIL;
  }

  int target_steps  = percentage_to_steps(target_percent);
  int current_steps = percentage_to_steps(current_motor_position);
  int steps_needed  = target_steps - current_steps;

  if (steps_needed == 0) {
    app_log("Motor move skipped: already at target %d%%\r\n", target_percent);
    return SL_STATUS_OK;
  }

  s_motor_state      = MOTOR_STATE_MOVING;
  s_motor_error      = MOTOR_ERR_NONE;
  s_limit_event_flag = false;

  app_log("Motor move started: current=%d%% target=%d%%\r\n",
          (int)current_motor_position, target_percent);

  // Enable motor (active low)
  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);

  // Set direction based on sign of steps_needed
  bool dir_is_closing = false;
  if (steps_needed > 0) {
    // Opening (raising): DIR = 1
    GPIO_PinOutSet(DIR_PORT, DIR_PIN);
    dir_is_closing = false;
  } else {
    // Closing (lowering): DIR = 0
    GPIO_PinOutClear(DIR_PORT, DIR_PIN);
    dir_is_closing = true;
    steps_needed = -steps_needed;
  }

  for (int i = 0; i < steps_needed; i++) {
    // Abort if an error was signaled by any logic (IRQ or previous checks)
    if (s_motor_error != MOTOR_ERR_NONE) {
      app_log("Motor movement aborted due to error (err=%d)\r\n",
              (int)s_motor_error);
      break;
    }

    // One motor step
    motor_step();

    // Update logical step counter according to direction
    if (dir_is_closing) {
      current_motor_steps--;
    } else {
      current_motor_steps++;
    }

    // Convert steps to percent (TOTAL_STEPS_FULL_OPEN steps = 100%)
    new_percent = (uint8_t)(current_motor_steps * 100 / TOTAL_STEPS_FULL_OPEN);

    if (new_percent != current_motor_position) {
      current_motor_position = new_percent;

      // Update GATT characteristic and send notification
      update_report_motor_characteristic(current_motor_position);
      send_report_motor_notification();
    }

    // ---- Synchronous limit switch safety check ----
    bool level     = GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN);
    bool near_zero = (current_motor_steps >= -LIMIT_OK_WINDOW_STEPS) &&
                     (current_motor_steps <=  LIMIT_OK_WINDOW_STEPS);

    if (!near_zero && (level == LIMIT_SWITCH_PRESSED_LEVEL)) {
      // We are far from the logical 0% region, but the limit switch is pressed.
      // This indicates a mechanical problem (unexpected collision, slack, etc.).
      s_motor_error      = MOTOR_ERR_LIMIT_UNEXPECTED;
      s_motor_state      = MOTOR_STATE_ERROR;
      s_limit_event_flag = true;

      GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);  // Disable motor immediately

      app_log("Motor synchronous limit error:\r\nLimit switch pressed early at: steps=%d dir_closing=%d\r\n",
              current_motor_steps, dir_is_closing);

      motor_report_error_if_changed();
      break;
    }

    sl_sleeptimer_delay_millisecond(10);
  }

  // Disable motor when done or aborted
  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);

  if (s_motor_error == MOTOR_ERR_NONE) {
    s_motor_state = MOTOR_STATE_IDLE;
    motor_report_error_if_changed();
    app_log("Motor move finished: final position=%d%%\r\n",
            (int)current_motor_position);
    return SL_STATUS_OK;
  } else {
    s_motor_state = MOTOR_STATE_ERROR;
    motor_report_error_if_changed();
    return SL_STATUS_FAIL;
  }
}

// -----------------------------------------------------------------------------
// Limit switch IRQ
// -----------------------------------------------------------------------------

void limit_switch_irq_cb(uint8_t pin)
{
  (void)pin;

  uint32_t now      = sl_sleeptimer_get_tick_count();
  uint32_t dt_ticks = now - s_last_limit_irq_ts;

  // 1) Debounce: ignore events that are too close in time (contact bounce)
  if (dt_ticks < sl_sleeptimer_ms_to_tick(LIMIT_DEBOUNCE_MS)) {
    return;
  }
  s_last_limit_irq_ts = now;

  bool level          = GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN);
  bool motor_enabled  = (GPIO_PinOutGet(ENABLE_PORT, ENABLE_PIN) == 0); // active low
  bool dir_is_closing = (GPIO_PinOutGet(DIR_PORT, DIR_PIN) == 0);       // 0 = closing

  // 2) Idle + motor disabled: ignore bouncing for a short time after last move
  if (s_motor_state == MOTOR_STATE_IDLE && !motor_enabled) {
    uint32_t idle_ticks = now - s_last_motor_move_ts;
    if (idle_ticks < sl_sleeptimer_ms_to_tick(LIMIT_IDLE_GRACE_MS)) {
      // Still in the grace window after a commanded move/homing -> ignore noise
      return;
    }
  }

  // 3) Homing: pressed while closing -> success, everything else ignored
  if (s_motor_state == MOTOR_STATE_HOMING) {
    if (dir_is_closing &&
        motor_enabled &&
        (level == LIMIT_SWITCH_PRESSED_LEVEL)) {

      // Valid homing event: we reached the mechanical zero
      s_limit_event_flag = true;
      s_motor_error      = MOTOR_ERR_NONE;
    }
    return;
  }

  // 4) Other states (MOVING, ERROR, IDLE): during normal movement we mainly rely
  //    on the synchronous check in motor_move_to_percent(), which samples the
  //    limit switch after each step. The IRQ here acts only as a secondary
  //    safety layer and does not change the state by itself.
}

// -----------------------------------------------------------------------------
// Error reporting helper
// -----------------------------------------------------------------------------

static uint8_t s_last_motor_err_reported = 0xFF;

static void motor_report_error_if_changed(void)
{
  uint8_t err = (uint8_t)s_motor_error;

  if (err != s_last_motor_err_reported) {
    s_last_motor_err_reported = err;
    shared_set_motor_err(err);

    app_log("Motor error changed: err=%u\r\n", (unsigned)err);

    // Notify the BLE stack that a motor error update is available.
    sl_bt_external_signal(SIG_MOTOR);
  }
}
