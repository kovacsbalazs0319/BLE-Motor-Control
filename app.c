/***************************************************************************//**
 * @file
 * @brief Core application logic.
 *******************************************************************************
 * # License
 * <b>Copyright 2021 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * SPDX-License-Identifier: Zlib
 *
 * The licensor of this software is Silicon Laboratories Inc.
 *
 * This software is provided 'as-is', without any express or implied
 * warranty. In no event will the authors be held liable for any damages
 * arising from the use of this software.
 *
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it
 * freely, subject to the following restrictions:
 *
 * 1. The origin of this software must not be misrepresented; you must not
 *    claim that you wrote the original software. If you use this software
 *    in a product, an acknowledgment in the product documentation would be
 *    appreciated but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be
 *    misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 *
 ******************************************************************************/
#include "em_common.h"
#include "app_assert.h"
#include "app_log.h"
#include "sl_bluetooth.h"
#include "gatt_db.h"
#include "app.h"
#include "sl_simple_button_instances.h"
#include "sl_simple_led_instances.h"
#include "control.h"

// The advertising set handle allocated from Bluetooth stack.
static uint8_t advertising_set_handle = 0xff;

// Updates the Motor Position Feedback characteristic.
sl_status_t update_report_motor_characteristic(uint8_t data_send);
// Sends notification of the Motor Position Feedback characteristic.
sl_status_t send_report_motor_notification(void);
// Sends notification of the Motor Error characteristic.
sl_status_t send_motor_error_notification(uint8_t data_send);

// Current motor position in percent (0..100), shared with control.c
uint8_t current_motor_position;

/**************************************************************************//**
 * Application Init.
 *****************************************************************************/
SL_WEAK void app_init(void)
{
  // Initialize motor control GPIOs and limit switch interrupt, then home to 0%
  app_log_info("Application init: homing motor to closed state\r\n");

  init_DIR_and_STEP_pins();
  init_limit_switch_irq();

  // Reset the window to closed state on every boot for current_motor_position reference.
  move_motor_to_closed_state();
}

/**************************************************************************//**
 * Application Process Action.
 *****************************************************************************/
SL_WEAK void app_process_action(void)
{
  /////////////////////////////////////////////////////////////////////////////
  // Put your additional application code here!                              //
  // This is called infinitely.                                              //
  // Do not call blocking functions from here!                               //
  /////////////////////////////////////////////////////////////////////////////
}

/**************************************************************************//**
 * Bluetooth stack event handler.
 * This overrides the dummy weak implementation.
 *
 * @param[in] evt Event coming from the Bluetooth stack.
 *****************************************************************************/
void sl_bt_on_event(sl_bt_msg_t *evt)
{
  sl_status_t sc;

  switch (SL_BT_MSG_ID(evt->header)) {
    // -------------------------------
    // This event indicates the device has started and the radio is ready.
    // Do not call any stack command before receiving this boot event!
    case sl_bt_evt_system_boot_id:
      // Create an advertising set.
      sc = sl_bt_advertiser_create_set(&advertising_set_handle);
      app_assert_status(sc);

      // Generate data for advertising
      sc = sl_bt_legacy_advertiser_generate_data(advertising_set_handle,
                                                 sl_bt_advertiser_general_discoverable);
      app_assert_status(sc);

      // Set advertising interval to 100ms.
      sc = sl_bt_advertiser_set_timing(
        advertising_set_handle,
        160, // min. adv. interval (milliseconds * 1.6)
        160, // max. adv. interval (milliseconds * 1.6)
        0,   // adv. duration
        0);  // max. num. adv. events
      app_assert_status(sc);

      // Start advertising and enable connections.
      sc = sl_bt_legacy_advertiser_start(advertising_set_handle,
                                         sl_bt_legacy_advertiser_connectable);
      app_assert_status(sc);

      // Button events can be received from now on.
      sl_button_enable(SL_SIMPLE_BUTTON_INSTANCE(0));

      // Check the current motor state, then update the characteristic and
      // send an initial notification.
      sc = update_report_motor_characteristic(current_motor_position);
      app_log_status_error(sc);

      if (sc == SL_STATUS_OK) {
        sc = send_report_motor_notification();
        app_log_status_error(sc);
      }
      break;

    // -------------------------------
    // This event indicates that a new connection was opened.
    case sl_bt_evt_connection_opened_id:
      app_log_info("Connection opened.\r\n");
      break;

    // -------------------------------
    // This event indicates that a connection was closed.
    case sl_bt_evt_connection_closed_id:
      app_log_info("Connection closed.\r\n");

      // On disconnect, move the window back to the closed state.
      move_motor_to_closed_state();

      // Generate data for advertising
      sc = sl_bt_legacy_advertiser_generate_data(advertising_set_handle,
                                                 sl_bt_advertiser_general_discoverable);
      app_assert_status(sc);

      // Restart advertising after client has disconnected.
      sc = sl_bt_legacy_advertiser_start(advertising_set_handle,
                                         sl_bt_legacy_advertiser_connectable);
      app_assert_status(sc);
      break;

    // -------------------------------
    // This event indicates that the value of an attribute in the local GATT
    // database was changed by a remote GATT client.
    case sl_bt_evt_gatt_server_attribute_value_id:
      // The value of the gattdb_motor_control characteristic was changed.
      if (gattdb_motor_control == evt->data.evt_gatt_server_attribute_value.attribute) {
        uint8_t data_recv;
        size_t data_recv_len;

        // Read characteristic value.
        sc = sl_bt_gatt_server_read_attribute_value(gattdb_motor_control,
                                                    0,
                                                    sizeof(data_recv),
                                                    &data_recv_len,
                                                    &data_recv);
        (void)data_recv_len;
        app_log_status_error(sc);

        if (sc != SL_STATUS_OK) {
          break;
        }

        app_log_info("Received target motor position: %d%%\r\n", data_recv);

        // Move motor to requested position (0% uses a dedicated homing function).
        if (data_recv == 0) {
          move_motor_to_closed_state();
        } else {
          motor_move_to_percent(data_recv);
        }
      }
      break;

    // -------------------------------
    // This event occurs when the remote device enabled or disabled the
    // notification.
    case sl_bt_evt_gatt_server_characteristic_status_id:
      // ---- REPORT MOTOR NOTIFICATION (position) ----
      if (gattdb_report_motor
          == evt->data.evt_gatt_server_characteristic_status.characteristic) {

        if (evt->data.evt_gatt_server_characteristic_status.client_config_flags
            & sl_bt_gatt_notification) {

          app_log_info("Notification enabled for report_motor.\r\n");
          sc = send_report_motor_notification();
          app_log_status_error(sc);

        } else {
          app_log_info("Notification disabled for report_motor.\r\n");
        }
      }

      // ---- MOTOR ERROR NOTIFICATION ----
      else if (gattdb_motor_error
          == evt->data.evt_gatt_server_characteristic_status.characteristic) {

        if (evt->data.evt_gatt_server_characteristic_status.client_config_flags
            & sl_bt_gatt_notification) {

          app_log_info("Notification enabled for motor_error.\r\n");

          uint8_t err = shared_get_motor_err();
          sc = send_motor_error_notification(err);
          app_log_status_error(sc);

        } else {
          app_log_info("Notification disabled for motor_error.\r\n");
        }
      }

      break;

    ///////////////////////////////////////////////////////////////////////////
    // Additional event handlers                                              //
    ///////////////////////////////////////////////////////////////////////////

    case sl_bt_evt_system_external_signal_id: {
      uint32_t sig = evt->data.evt_system_external_signal.extsignals;

      if (sig & SIG_MOTOR) {
        uint8_t err = shared_get_motor_err();
        app_log("External motor error signal, err=%u\r\n", (unsigned)err);

        (void)send_motor_error_notification(err);
      }
    } break;

    // -------------------------------
    // Default event handler.
    default:
      break;
  }
}

/***************************************************************************//**
 * Updates the Motor Position Feedback characteristic.
 *
 * Writes the current motor position into the local GATT table.
 ******************************************************************************/
sl_status_t update_report_motor_characteristic(uint8_t data_send)
{
  sl_status_t sc;

  // Write attribute in the local GATT database.
  sc = sl_bt_gatt_server_write_attribute_value(gattdb_report_motor,
                                               0,
                                               sizeof(data_send),
                                               &data_send);
  if (sc == SL_STATUS_OK) {
    app_log_info("Attribute written (report_motor): 0x%02x\r\n", (int)data_send);
  }

  return sc;
}

/***************************************************************************//**
 * Sends notification of the Motor Position Feedback characteristic.
 *
 * Reads the current motor state from the local GATT database and sends it as a
 * notification. Used by Home Assistant to display the current position.
 ******************************************************************************/
sl_status_t send_report_motor_notification(void)
{
  sl_status_t sc;
  uint8_t data_send;
  size_t data_len;

  // Read report_motor characteristic stored in local GATT database.
  sc = sl_bt_gatt_server_read_attribute_value(gattdb_report_motor,
                                              0,
                                              sizeof(data_send),
                                              &data_len,
                                              &data_send);
  if (sc != SL_STATUS_OK) {
    return sc;
  }

  // Send characteristic notification.
  sc = sl_bt_gatt_server_notify_all(gattdb_report_motor,
                                    sizeof(data_send),
                                    &data_send);
  if (sc == SL_STATUS_OK) {
    app_log_append(" Notification sent (report_motor): 0x%02x\r\n",
                   (int)data_send);
  }
  return sc;
}

/***************************************************************************//**
 * Sends notification of the Motor Error characteristic.
 *
 * Sends the current motor error code as a notification. This is used by
 * Home Assistant to display motor fault conditions (e.g. unexpected limit hit,
 * homing timeout, etc.).
 ******************************************************************************/
sl_status_t send_motor_error_notification(uint8_t data_send)
{
  sl_status_t sc;

  app_log("Data to send (motor_error): %u\r\n", (unsigned)data_send);

  sc = sl_bt_gatt_server_notify_all(gattdb_motor_error,
                                    sizeof(data_send),
                                    &data_send);
  if (sc == SL_STATUS_OK) {
    app_log_append(" Notification sent (motor_error): 0x%02x\r\n",
                   (int)data_send);
  } else {
    app_log("Cannot send gattdb_motor_error. sc = %ld\r\n", (long)sc);
  }
  return sc;
}
