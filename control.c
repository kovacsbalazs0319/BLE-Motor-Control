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

#define STEP_PORT gpioPortC
#define STEP_PIN 0
#define DIR_PORT gpioPortC
#define DIR_PIN 1
#define LIMIT_SWITCH_PORT gpioPortD
#define LIMIT_SWITCH_PIN 3

int current_motor_steps = 0;
extern uint8_t current_motor_position;
uint8_t new_percent;

void init_DIR_and_STEP_pins(void)
{
  GPIO_PinModeSet(STEP_PORT, STEP_PIN, gpioModePushPull, 0);
  GPIO_PinModeSet(DIR_PORT, DIR_PIN, gpioModePushPull, 0);
}

void move_motor_to_closed_state (void)
{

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
}


void motor_step(void)
{
  // Send a pulse to STEP
  GPIO_PinOutSet(STEP_PORT, STEP_PIN);
  sl_sleeptimer_delay_millisecond(1);
  GPIO_PinOutClear(STEP_PORT, STEP_PIN);
}

int percentage_to_steps(uint8_t percent)
{

  const int total_steps = 1800;
  return (percent * total_steps) / 100;
}

sl_status_t motor_move_to_percent(int target_percent)
{
  int target_steps = percentage_to_steps(target_percent);
  int current_steps = percentage_to_steps(current_motor_position);
  int steps_needed = target_steps - current_steps;

  // Ha nincs léptetés, nem küldünk frissítést
  if (steps_needed == 0) {
    return SL_STATUS_OK;
  }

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
  return SL_STATUS_OK;
}
