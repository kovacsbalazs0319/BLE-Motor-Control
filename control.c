/*
 * control.c
 *
 *  Created on: 2025. ápr. 3.
 *      Author: Balazs
 */

#include "control.h"

#include "em_common.h"
#include "app_assert.h"
#include "app_log.h"
#include "sl_bluetooth.h"
#include "gatt_db.h"
#include "em_gpio.h"

#include "app.h"

#include "sl_emlib_gpio_init_pin_switch_config.h"

#include "gpiointerrupt.h"

void motor_report_error_if_changed(void);

#define STEP_PORT gpioPortC
#define STEP_PIN 0
#define DIR_PORT gpioPortC
#define DIR_PIN 1
#define LIMIT_SWITCH_PORT gpioPortD
#define LIMIT_SWITCH_PIN 3
#define ENABLE_PORT gpioPortB
#define ENABLE_PIN 3

// Limit switch logic level when the window is fully closed
#define LIMIT_SWITCH_PRESSED_LEVEL   1

// Allowed window (in steps) around 0 where the limit switch is considered valid
#define LIMIT_OK_WINDOW_STEPS       50

// Debounce time for the limit switch in milliseconds
#define LIMIT_DEBOUNCE_MS        30

// After the motor stopped moving (homing finished), ignore limit
// switch noise for this long while in IDLE (ms).
#define LIMIT_IDLE_GRACE_MS      800

static uint32_t s_last_limit_irq_ts  = 0;
static uint32_t s_last_motor_move_ts = 0;

typedef enum {
  MOTOR_STATE_IDLE = 0,
  MOTOR_STATE_MOVING,
  MOTOR_STATE_HOMING,
  MOTOR_STATE_ERROR,
} motor_state_t;

typedef enum {
  MOTOR_ERR_NONE = 0,
  MOTOR_ERR_LIMIT_UNEXPECTED = 1,   // limit switch pressed at unexpected time/position
  MOTOR_ERR_HOMING_TIMEOUT   = 2,    // homing did not reach limit within max steps
  MOTOR_ERR_LIMIT_RELEASED_IDLE =3
} motor_error_t;

static volatile motor_state_t s_motor_state = MOTOR_STATE_IDLE;
static volatile motor_error_t s_motor_error = MOTOR_ERR_NONE;

// Step counter relative to "closed" position (0 = fully closed)
static int current_motor_steps = 0;

// Exported to app.c for GATT reporting
extern uint8_t current_motor_position;

// Internal helper used by homing and move-to-percent loops
static volatile bool s_limit_event_flag = false;

uint8_t new_percent;

volatile uint8_t g_motor_err = 0;

uint8_t shared_get_motor_err(void) {
  CORE_DECLARE_IRQ_STATE;
  CORE_ENTER_CRITICAL();
  uint8_t v = g_motor_err;
  CORE_EXIT_CRITICAL();
  return v;
}

void shared_set_motor_err(uint8_t v) {
  CORE_DECLARE_IRQ_STATE;
  CORE_ENTER_CRITICAL();
  g_motor_err = v;
  CORE_EXIT_CRITICAL();
}

void init_limit_switch_irq(void)
{

  // Configure limit switch pin with internal pull-down.
  // Pressed (closed) state is assumed to be logic '1'.
  GPIO_PinModeSet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN, gpioModeInputPull, 0);

  // Initialize GPIO interrupt module and register callback.
  GPIOINT_Init();
  GPIOINT_CallbackRegister(LIMIT_SWITCH_PIN, limit_switch_irq_cb);

  // Enable interrupt on both edges (pressed/released).
  // The callback will decide which edge is relevant.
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
  GPIO_PinModeSet(DIR_PORT, DIR_PIN, gpioModePushPull, 0);
  GPIO_PinModeSet(ENABLE_PORT, ENABLE_PIN, gpioModePushPull, 1); // enable is active low
}

/*void move_motor_to_closed_state (void)
{
  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);  //enable motor

  GPIO_PinModeSet(SL_EMLIB_GPIO_INIT_PIN_SWITCH_PORT,
                  SL_EMLIB_GPIO_INIT_PIN_SWITCH_PIN,
                    gpioModeInputPull,
                    0);  // belső pull-down aktiválva (logikai 0 lesz, ha nincs jel)


  // Set direction to close
  GPIO_PinOutClear(DIR_PORT, DIR_PIN);

  while(GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN) == 0) // Not yet hit the limit switch, not closed
    {
      motor_step();
    }
  current_motor_position = 0; // Set as reference

  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);  //enable motor
}*/

void move_motor_to_closed_state(void)
{

  bool level = GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN);

    // Already at mechanical zero? (limit pressed & near zero)
    if (level == LIMIT_SWITCH_PRESSED_LEVEL) {

      s_motor_error      = MOTOR_ERR_NONE;
      s_motor_state      = MOTOR_STATE_IDLE;
      s_limit_event_flag = false;

      current_motor_steps    = 0;
      current_motor_position = 0;

      update_report_motor_characteristic(current_motor_position);
      send_report_motor_notification();

      GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN); // make sure motor is disabled

      app_log("Homing shortcut: limit already pressed, snapping to 0%%\r\n");

      return; // no motion needed
    }

  const int max_homing_steps = 2500; // safety limit to avoid endless homing

  s_motor_state      = MOTOR_STATE_HOMING;
  s_motor_error      = MOTOR_ERR_NONE;
  s_limit_event_flag = false;

  s_last_motor_move_ts = sl_sleeptimer_get_tick_count();

  // Enable motor driver (active low)
  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);

  // Set direction to "closing" (towards the mechanical endstop)
  GPIO_PinOutClear(DIR_PORT, DIR_PIN);

  for (int i = 0; i < max_homing_steps; i++) {
    if (s_limit_event_flag) {
      break; // either success or error was signaled from the IRQ
    }

    motor_step();
    sl_sleeptimer_delay_millisecond(10);
  }

  // Evaluate homing result
  if (!s_limit_event_flag) {
    // No limit event within max steps -> homing timeout error
    s_motor_error = MOTOR_ERR_HOMING_TIMEOUT;
    s_motor_state = MOTOR_STATE_ERROR;
    motor_report_error_if_changed();
    app_log("Homing failed: limit switch did not trigger within max steps\r\n");
  } else if (s_motor_error == MOTOR_ERR_NONE) {
    // Successful homing: treat current position as 0%
    current_motor_steps    = 0;
    current_motor_position = 0;
    s_motor_state          = MOTOR_STATE_IDLE;
    motor_report_error_if_changed();
    app_log("Homing successful: window is now at 0%%\r\n");
  } else {
    // s_motor_error was set by IRQ (unexpected limit event)
    app_log("Homing aborted due to error (code=%d)\r\n", (int)s_motor_error);
  }

  // Disable motor driver when finished
  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);

  if (s_motor_error == MOTOR_ERR_NONE) {
      current_motor_steps    = 0;
      current_motor_position = 0;

      // Report final 0% position over BLE
      update_report_motor_characteristic(current_motor_position);
      send_report_motor_notification();

      s_motor_state = MOTOR_STATE_IDLE;
  }
}


void motor_step(void)
{
  // Send a pulse to STEP
  GPIO_PinOutSet(STEP_PORT, STEP_PIN);
  sl_sleeptimer_delay_millisecond(1);
  GPIO_PinOutClear(STEP_PORT, STEP_PIN);

  // Remember when the motor last moved (for idle-grace window)
    s_last_motor_move_ts = sl_sleeptimer_get_tick_count();
}

int percentage_to_steps(uint8_t percent)
{

  const int total_steps = 1800;
  return (percent * total_steps) / 100;
}

/*sl_status_t motor_move_to_percent(int target_percent)
{
  int target_steps = percentage_to_steps(target_percent);
  int current_steps = percentage_to_steps(current_motor_position);
  int steps_needed = target_steps - current_steps;

  // Ha nincs léptetés, nem küldünk frissítést
  if (steps_needed == 0) {
    return SL_STATUS_OK;
  }

  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);  //enable motor

  // Irány beállítása
  if (steps_needed > 0) {
    // Nyitás (emelés): állítsuk magasra a DIR_PIN-t
    GPIO_PinOutSet(DIR_PORT, DIR_PIN);
  } else {
    // Zárás (csukás): állítsuk alacsonyra a DIR_PIN-t
    GPIO_PinOutClear(DIR_PORT, DIR_PIN);
    steps_needed = -steps_needed;  // pozitív érték a ciklushoz
  }

  // Mozgás lépésenként
  for (int i = 0; i < steps_needed; i++) {

    // Lépésvezérlés: egy lépés leadása
    motor_step();

    // Frissítjük a lokális pozíciót: itt egy egyszerű lineáris frissítés, a kalibrációtól függően módosítani kell
    if (GPIO_PinOutGet(DIR_PORT, DIR_PIN)) {
      current_motor_steps++;  // emelésnél növeljük
    } else {
      current_motor_steps--;  // csukásnál csökkentjük
    }

    new_percent = current_motor_steps /18;

    if (new_percent != current_motor_position) {
        current_motor_position = new_percent;

        update_report_motor_characteristic(current_motor_position);
        send_report_motor_notification();
      }
    // Késleltetés a következő lépés előtt
    sl_sleeptimer_delay_millisecond(10);
  }

  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);  //disable motor

  return SL_STATUS_OK;
}*/

sl_status_t motor_move_to_percent(int target_percent)
{
  if (s_motor_state == MOTOR_STATE_ERROR) {
    app_log("Motor is in error state, refusing to move (err=%d)\r\n",
            (int)s_motor_error);
    return SL_STATUS_FAIL;
  }

  int target_steps  = percentage_to_steps(target_percent);
  int current_steps = percentage_to_steps(current_motor_position);
  int steps_needed  = target_steps - current_steps;

  if (steps_needed == 0) {
    return SL_STATUS_OK;
  }

  s_motor_state      = MOTOR_STATE_MOVING;
  s_motor_error      = MOTOR_ERR_NONE;
  s_limit_event_flag = false;

  // Enable motor (active low)
  GPIO_PinOutClear(ENABLE_PORT, ENABLE_PIN);

  // Set direction
  if (steps_needed > 0) {
    // Opening (raising): DIR = 1
    GPIO_PinOutSet(DIR_PORT, DIR_PIN);
  } else {
    // Closing (lowering): DIR = 0
    GPIO_PinOutClear(DIR_PORT, DIR_PIN);
    steps_needed = -steps_needed;
  }

  for (int i = 0; i < steps_needed; i++) {

    // Abort if an error was signaled by the limit switch IRQ
    if (s_motor_error != MOTOR_ERR_NONE) {
      app_log("Motor movement aborted due to error (err=%d)\r\n",
              (int)s_motor_error);
      break;
    }

    // Normal step
    motor_step();

    // Update logical step counter
    if (GPIO_PinOutGet(DIR_PORT, DIR_PIN)) {
      current_motor_steps++;
    } else {
      current_motor_steps--;
    }

    // Convert steps to percent (hard-coded mapping: 1800 steps = 100%)
    uint8_t new_percent = (uint8_t)(current_motor_steps / 18);

    if (new_percent != current_motor_position) {
      current_motor_position = new_percent;

      // Update GATT characteristic and send notification
      update_report_motor_characteristic(current_motor_position);
      send_report_motor_notification();
    }

    sl_sleeptimer_delay_millisecond(10);
  }

  // Disable motor when done or aborted
  GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN);

  if (s_motor_error == MOTOR_ERR_NONE) {
    s_motor_state = MOTOR_STATE_IDLE;
    motor_report_error_if_changed();
    return SL_STATUS_OK;
  } else {
    s_motor_state = MOTOR_STATE_ERROR;
    motor_report_error_if_changed();
    return SL_STATUS_FAIL;
  }
}

#define LIMIT_OK_WINDOW_STEPS   50    // +/- 50 steps around 0 is "near closed"

void limit_switch_irq_cb(uint8_t pin)
{
  (void)pin;

  uint32_t now      = sl_sleeptimer_get_tick_count();
  uint32_t dt_ticks = now - s_last_limit_irq_ts;

  // ---------------------------------------------------------------------------
  // 1) Debounce: ignore events that are too close in time (contact bounce)
  // ---------------------------------------------------------------------------
  if (dt_ticks < sl_sleeptimer_ms_to_tick(LIMIT_DEBOUNCE_MS)) {
    return;
  }
  s_last_limit_irq_ts = now;

  bool level          = GPIO_PinInGet(LIMIT_SWITCH_PORT, LIMIT_SWITCH_PIN);
  bool motor_enabled  = (GPIO_PinOutGet(ENABLE_PORT, ENABLE_PIN) == 0); // active low
  bool dir_is_closing = (GPIO_PinOutGet(DIR_PORT, DIR_PIN) == 0);      // 0 = closing
  int  steps          = current_motor_steps;

  // Optional debug (ha még kell)
  // app_log("IRQ: level=%d, enabled=%d, state=%d, dir_closing=%d, steps=%d\r\n",
  //         level, motor_enabled, (int)s_motor_state, dir_is_closing, steps);

  // ---------------------------------------------------------------------------
  // 2) Idle + motor disabled: ignore bouncing for a short time after last move
  //    This avoids spurious errors right after homing or a commanded move.
  // ---------------------------------------------------------------------------
  if (s_motor_state == MOTOR_STATE_IDLE && !motor_enabled) {
    uint32_t idle_ticks = now - s_last_motor_move_ts;
    if (idle_ticks < sl_sleeptimer_ms_to_tick(LIMIT_IDLE_GRACE_MS)) {
      // Still in the grace window after a commanded move/homing -> ignore noise
      return;
    }
  }

  // ---------------------------------------------------------------------------
  // 3) HOMING: pressed while closing -> success, everything else ignored
  // ---------------------------------------------------------------------------
  if (s_motor_state == MOTOR_STATE_HOMING) {
    if (dir_is_closing &&
        motor_enabled &&
        (level == LIMIT_SWITCH_PRESSED_LEVEL)) {

      // Valid homing event: we reached the mechanical zero
      s_limit_event_flag = true;
      s_motor_error      = MOTOR_ERR_NONE;
    }
    return;  // During homing we only care about this condition.
  }

  // ---------------------------------------------------------------------------
    // 4) NORMAL MOVING state
    // ---------------------------------------------------------------------------
    if (s_motor_state == MOTOR_STATE_MOVING) {

      bool near_zero = (steps >= -LIMIT_OK_WINDOW_STEPS &&
                        steps <=  LIMIT_OK_WINDOW_STEPS);

      if (dir_is_closing) {
        // ---- CLOSING direction ----
        // PRESSED near zero = normális zárás (0% felé), ne legyen error.
        if (level == LIMIT_SWITCH_PRESSED_LEVEL) {

          if (near_zero) {
            // Optionally: snap to exact zero here if you want
            // current_motor_steps = 0;
            return;
          }

          // Far from zero + pressed while closing -> unexpected hit on endstop.
          s_motor_error      = MOTOR_ERR_LIMIT_UNEXPECTED;
          s_motor_state      = MOTOR_STATE_ERROR;
          s_limit_event_flag = true;
          GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN); // disable motor for safety
        }

        // RELEASED closing közben nem érdekes.
        return;
      } else {
        // ---- OPENING direction ----

        // A 0 körüli zónában (épp elhagyjuk az endstopot) bármi történik, ne legyen error.
        if (near_zero) {
          return;
        }

        // Ha már messze vagyunk 0-tól, és a limit switch PRESSED lesz,
        // az biztosan hiba (leszakadt, visszarántotta valami, kábelzárlat, stb.)
        if (level == LIMIT_SWITCH_PRESSED_LEVEL) {
          s_motor_error      = MOTOR_ERR_LIMIT_UNEXPECTED;
          s_motor_state      = MOTOR_STATE_ERROR;
          s_limit_event_flag = true;
          GPIO_PinOutSet(ENABLE_PORT, ENABLE_PIN); // disable motor for safety
        }

        // RELEASED opening közben: nem érdekes.
        return;
      }
    }


  // ---------------------------------------------------------------------------
  // 5) ERROR or any other state: ignore further events,
  //    the application-level logic already handles error recovery.
  // ---------------------------------------------------------------------------
}


static uint8_t s_last_motor_err_reported = 0xFF;

void motor_report_error_if_changed(void)
{
  uint8_t err = (uint8_t)s_motor_error;

  if (err != s_last_motor_err_reported) {
    s_last_motor_err_reported = err;
    shared_set_motor_err(err);
    sl_bt_external_signal(SIG_MOTOR);
  }
}
