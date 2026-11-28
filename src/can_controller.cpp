#include "cnfx_can/can_controller.h"

#include <cstring>

namespace cnfx {
namespace can {

bool CanController::register_handler(uint32_t id, can_handler_t handler) {
  if (handler == nullptr) {
    return false;
  }
  return install_handler(id, nullptr,
                         reinterpret_cast<any_handler_t>(handler),
                         &RawHandler::call);
}

bool CanController::install_handler(uint32_t id, void* context,
                                    any_handler_t handler,
                                    handler_call_t call) {
  if (id > 0x7FF || handler == nullptr || call == nullptr) {
    return false;
  }

  if (handler_count_ >= MAX_HANDLERS) {
    return false;
  }

  HandlerEntry& entry = handlers_[handler_count_++];
  entry.id = id;
  entry.context = context;
  entry.handler = handler;
  entry.call = call;
  return true;
}

bool CanController::send(uint32_t id, const void *data, uint8_t len) {
  if (len > 8) {
    return false;
  }

  can_frame_t frame = {};
  frame.id = id;
  frame.len = len;
  memcpy(frame.data, data, len);
  return send_frame(frame);
}

void CanController::poll() {
#if defined(ARDUINO_ARCH_ESP32)
  check_bus_state();
#endif

  can_frame_t frame;

  while (receive_frame(&frame)) {
    for (uint8_t i = 0; i < handler_count_; ++i) {
      if (handlers_[i].id == frame.id) {
        handlers_[i].call(frame, handlers_[i].context,
                          handlers_[i].handler);
      }
    }
  }
}

#if defined(ARDUINO_ARCH_STM32)

bool CanController::begin() {
  m_can.begin();
  m_can.setBaudRate(500000);
  m_can.setFilter(0, 0, 0);
  return true;
}

bool CanController::send_frame(const can_frame_t &frame) {
  CAN_message_t message = {};
  message.id = frame.id;
  message.len = frame.len;
  message.flags.remote = false;
  message.flags.extended = false;
  memcpy(message.buf, frame.data, frame.len);
  return m_can.write(message);
}

bool CanController::receive_frame(can_frame_t *frame) {
  CAN_message_t message = {};

  if (!m_can.read(message)) {
    return false;
  }
  if (message.flags.remote || message.len > 8) {
    return false;
  }

  frame->id = message.id;
  frame->len = message.len;
  memcpy(frame->data, message.buf, message.len);
  return true;
}

#elif defined(ARDUINO_ARCH_ESP32)

bool CanController::begin(gpio_num_t rx_pin, gpio_num_t tx_pin) {
  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(tx_pin, rx_pin, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    return false;
  }
  if (twai_start() != ESP_OK) {
    twai_driver_uninstall();
    return false;
  }
  return true;
}

void CanController::check_bus_state() {
  twai_status_info_t status = {};
  if (twai_get_status_info(&status) != ESP_OK) {
    return;
  }

  tx_error_count_ = status.tx_error_counter;
  rx_error_count_ = status.rx_error_counter;
  tx_failed_count_ = status.tx_failed_count;
  rx_missed_count_ = status.rx_missed_count;
  rx_overrun_count_ = status.rx_overrun_count;
  arb_lost_count_ = status.arb_lost_count;
  bus_error_count_ = status.bus_error_count;

  if (status.state == TWAI_STATE_BUS_OFF) {
    if (!bus_off_active_) {
      ++bus_off_count_;
      bus_off_active_ = true;
      twai_initiate_recovery();
    }
  } else if (bus_off_active_ && status.state == TWAI_STATE_STOPPED) {
    if (twai_start() == ESP_OK) {
      bus_off_active_ = false;
    }
  } else if (status.state == TWAI_STATE_RUNNING) {
    bus_off_active_ = false;
  }
}

bool CanController::send_frame(const can_frame_t &frame) {
  twai_message_t message = {};
  message.identifier = frame.id;
  message.extd = false;
  message.rtr = false;
  message.data_length_code = frame.len;
  memcpy(message.data, frame.data, frame.len);
  return twai_transmit(&message, pdMS_TO_TICKS(0)) == ESP_OK;
}

bool CanController::receive_frame(can_frame_t *frame) {
  twai_message_t message = {};

  if (twai_receive(&message, 0) != ESP_OK) {
    return false;
  }
  if (message.rtr || message.data_length_code > 8) {
    return false;
  }

  frame->id = message.identifier;
  frame->len = message.data_length_code;
  memcpy(frame->data, message.data, message.data_length_code);
  return true;
}

#endif

} // namespace can
} // namespace cnfx
