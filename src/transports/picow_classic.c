#include "bt_kmn/picow_classic.h"
#include "command_dispatcher.h"
#include "command_reader.h"
#include "logger.h"
#include "tx_buffer.h"
#include "pico/cyw43_arch.h"
#include <btstack.h>
#include <pico/types.h>

#include <stdio.h>
#include <string.h>

#define RFCOMM_SERVER_CHANNEL 1

static uint16_t rfcomm_channel_id;
static uint16_t rfcomm_mtu;
static uint8_t spp_service_buffer[150];
static btstack_packet_callback_registration_t hci_event_callback_registration;

static void handle_serial_input(uint8_t *packet, int size) {
  for (int i = 0; i < size; i++) {
    char ch = packet[i];
    char *command = command_reader_feed(ch);
    if (command != NULL) {
      bt_log("Running command...");
      bool success = bt_run_command(command);
      if (success) {
        bt_log("Command completed.");
      }
    }
  }
}

static bt_tx_buffer_t output_buffer;
static bool send_event_pending;
static bool requesting_send_event;
static bool send_failed;

// Request at most one event at a time. If BTstack calls the handler before
// returning, the loop schedules any remaining data without recursive requests.
static void request_serial_output(void) {
  if (requesting_send_event) {
    return;
  }

  // BTstack may emit CAN_SEND_NOW synchronously from the request itself.
  requesting_send_event = true;
  send_failed = false;
  while (rfcomm_channel_id != 0 && output_buffer.count > 0 &&
         !send_event_pending && !send_failed) {
    send_event_pending = true;
    uint8_t status = rfcomm_request_can_send_now_event(rfcomm_channel_id);
    if (status != ERROR_CODE_SUCCESS) {
      send_event_pending = false;
      printf("RFCOMM send request failed: 0x%02x\n", status);
      break;
    }
  }
  requesting_send_event = false;
}

static void handle_serial_output(void) {
  send_event_pending = false;
  if (rfcomm_channel_id == 0 || rfcomm_mtu == 0) {
    return;
  }

  // Send one contiguous queue span, no larger than the negotiated RFCOMM MTU.
  uint8_t *data;
  size_t length = bt_tx_buffer_peek(&output_buffer, &data, rfcomm_mtu);
  if (length == 0) {
    return;
  }

  uint8_t status = rfcomm_send(rfcomm_channel_id, data, (uint16_t)length);
  if (status != ERROR_CODE_SUCCESS) {
    // Do not remove unsent data or retry indefinitely inside the callback.
    send_failed = true;
    printf("RFCOMM send failed: 0x%02x\n", status);
    return;
  }

  // Only remove bytes after BTstack accepts the packet.
  bt_tx_buffer_consume(&output_buffer, length);
  request_serial_output();
}

static void packet_handler(
    uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size
) {
  UNUSED(channel);

  /* LISTING_PAUSE */
  bd_addr_t event_addr;
  uint8_t rfcomm_channel_nr;

  switch (packet_type) {
  case HCI_EVENT_PACKET:
    switch (hci_event_packet_get_type(packet)) {
      /* LISTING_RESUME */
    case HCI_EVENT_PIN_CODE_REQUEST:
      // inform about legacy pairing with pin code - should only happen before
      // Core v2.1
      printf(
          "Pin code request for Legacy Pairing received -> abort pairing'\n"
      );
      hci_event_pin_code_request_get_bd_addr(packet, event_addr);
      gap_pin_code_negative(event_addr);
      break;

    case HCI_EVENT_USER_CONFIRMATION_REQUEST:
      // ssp: inform about user confirmation request
      // printf(
      //    "SSP User Confirmation Request with numeric value '%06"PRIu32"'\n",
      //    little_endian_read_32(packet, 8)
      //);
      printf("Accepting Pairing - TODO: require actual user action\n");
      hci_event_user_confirmation_request_get_bd_addr(packet, event_addr);
      gap_ssp_confirmation_response(event_addr);
      break;

    case RFCOMM_EVENT_INCOMING_CONNECTION:
      rfcomm_event_incoming_connection_get_bd_addr(packet, event_addr);
      rfcomm_channel_nr =
          rfcomm_event_incoming_connection_get_server_channel(packet);
      uint16_t incoming_channel_id =
          rfcomm_event_incoming_connection_get_rfcomm_cid(packet);
      printf(
          "RFCOMM channel %u requested for %s\n", rfcomm_channel_nr,
          bd_addr_to_str(event_addr)
      );
      rfcomm_accept_connection(incoming_channel_id);
      break;

    case RFCOMM_EVENT_CHANNEL_OPENED:
      if (rfcomm_event_channel_opened_get_status(packet)) {
        printf(
            "RFCOMM channel open failed, status 0x%02x\n",
            rfcomm_event_channel_opened_get_status(packet)
        );
      } else {
        rfcomm_channel_id = rfcomm_event_channel_opened_get_rfcomm_cid(packet);
        rfcomm_mtu = rfcomm_event_channel_opened_get_max_frame_size(packet);
        bt_tx_buffer_reset(&output_buffer);
        send_event_pending = false;
        command_reader_reset();
        printf(
            "RFCOMM channel open succeeded. New RFCOMM Channel ID %u, max "
            "frame size %u\n",
            rfcomm_channel_id, rfcomm_mtu
        );
      }
      break;

    case RFCOMM_EVENT_CAN_SEND_NOW:
      if (rfcomm_event_can_send_now_get_rfcomm_cid(packet) == rfcomm_channel_id) {
        handle_serial_output();
      }
      break;

    case RFCOMM_EVENT_CHANNEL_CLOSED:
      if (rfcomm_event_channel_closed_get_rfcomm_cid(packet) == rfcomm_channel_id) {
        command_reader_reset();
        bt_tx_buffer_reset(&output_buffer);
        send_event_pending = false;
        rfcomm_channel_id = 0;
        rfcomm_mtu = 0;
        printf("RFCOMM channel closed\n");
      }
      break;

    default:
      break;
    }
    break;

  case RFCOMM_DATA_PACKET:
    handle_serial_input(packet, size);
    break;

  default:
    break;
  }
}

void bt_kmn_picow_classic_setup(bt_kmn_picow_classic_config_t config) {
  cyw43_arch_init();
  command_reader_reset();
  bt_tx_buffer_reset(&output_buffer);
  rfcomm_channel_id = 0;
  rfcomm_mtu = 0;
  send_event_pending = false;
  requesting_send_event = false;
  send_failed = false;
  bt_set_log_callback(bt_kmn_picow_classic_send);

  hci_event_callback_registration.callback = &packet_handler;
  hci_add_event_handler(&hci_event_callback_registration);

  l2cap_init();

  rfcomm_init();
  rfcomm_register_service(packet_handler, RFCOMM_SERVER_CHANNEL, 0xffff);

  sdp_init();
  memset(spp_service_buffer, 0, sizeof(spp_service_buffer));
  spp_create_sdp_record(
      spp_service_buffer, sdp_create_service_record_handle(),
      RFCOMM_SERVER_CHANNEL, "KMN bluetooth SDK"
  );
  btstack_assert(de_get_len(spp_service_buffer) <= sizeof(spp_service_buffer));
  sdp_register_service(spp_service_buffer);

  gap_discoverable_control(1);
  gap_ssp_set_io_capability(SSP_IO_CAPABILITY_DISPLAY_YES_NO);
  gap_set_local_name(config.serviceName);

  hci_power_control(HCI_POWER_ON);
};

void bt_kmn_picow_classic_send(const char *message) {
  if (rfcomm_channel_id == 0 || message == NULL) {
    return;
  }

  // Enqueue complete messages so a full queue cannot emit a truncated line.
  size_t length = strlen(message);
  if (!bt_tx_buffer_write(&output_buffer, message, length)) {
    printf("RFCOMM output buffer full; message discarded\n");
    request_serial_output();
    return;
  }
  request_serial_output();
}

void bt_kmn_picow_classic_poll(void);
