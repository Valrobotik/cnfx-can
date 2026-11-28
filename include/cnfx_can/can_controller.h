#pragma once

#include <Arduino.h>

#include <cstring>

#include "can_struct.h"

#if defined(ARDUINO_ARCH_STM32)
#include "STM32_CAN.h"
#elif defined(ARDUINO_ARCH_ESP32)
#include "driver/twai.h"
#else
#error "cnfx-can supports only STM32 and ESP32"
#endif

namespace cnfx {
namespace can {

typedef void (*can_handler_t)(const can_frame_t& frame);
typedef void (*any_handler_t)();
typedef void (*handler_call_t)(const can_frame_t& frame, void* context,
                               any_handler_t handler);

template <typename Message, typename Context>
struct TypedHandler {
  static void call(const can_frame_t& frame, void* context,
                   any_handler_t erased_handler) {
    if (frame.len != static_cast<uint8_t>(sizeof(Message))) {
      return;
    }

    Message message;
    memcpy(&message, frame.data, sizeof(Message));
    reinterpret_cast<void (*)(Context*, const Message&)>(erased_handler)(
        static_cast<Context*>(context), message);
  }
};

template <typename Message>
struct TypedHandler<Message, void> {
  static void call(const can_frame_t& frame, void* context,
                   any_handler_t erased_handler) {
    (void)context;

    if (frame.len != static_cast<uint8_t>(sizeof(Message))) {
      return;
    }

    Message message;
    memcpy(&message, frame.data, sizeof(Message));
    reinterpret_cast<void (*)(const Message&)>(erased_handler)(message);
  }
};

struct RawHandler {
  static void call(const can_frame_t& frame, void* context,
                   any_handler_t erased_handler) {
    (void)context;
    reinterpret_cast<can_handler_t>(erased_handler)(frame);
  }
};

class CanController {
 public:
#if defined(ARDUINO_ARCH_ESP32)
  bool begin(gpio_num_t rx_pin, gpio_num_t tx_pin);
#elif defined(ARDUINO_ARCH_STM32)
  bool begin();
#endif

  bool register_handler(uint32_t id, can_handler_t handler);

  template <typename Message>
  bool register_handler(void (*handler)(const Message&)) {
    if (handler == nullptr) {
      return false;
    }
    return install_handler(Message::ID, nullptr,
                           reinterpret_cast<any_handler_t>(handler),
                           &TypedHandler<Message, void>::call);
  }

  template <typename Message, typename Context>
  bool register_handler(Context* context,
                        void (*handler)(Context*, const Message&)) {
    if (context == nullptr || handler == nullptr) {
      return false;
    }
    return install_handler(Message::ID, context,
                           reinterpret_cast<any_handler_t>(handler),
                           &TypedHandler<Message, Context>::call);
  }

  bool send(uint32_t id, const void* data, uint8_t len);

  template <typename Message>
  bool send(const Message& message) {
    return send(Message::ID, &message, static_cast<uint8_t>(sizeof(Message)));
  }

  void poll();

  uint32_t bus_off_count() const { return bus_off_count_; }
  uint32_t tx_error_count() const { return tx_error_count_; }
  uint32_t rx_error_count() const { return rx_error_count_; }
  uint32_t tx_failed_count() const { return tx_failed_count_; }
  uint32_t rx_missed_count() const { return rx_missed_count_; }
  uint32_t rx_overrun_count() const { return rx_overrun_count_; }
  uint32_t arb_lost_count() const { return arb_lost_count_; }
  uint32_t bus_error_count() const { return bus_error_count_; }

 private:
  struct HandlerEntry {
    uint32_t id;
    void* context;
    any_handler_t handler;
    handler_call_t call;
  };

  static constexpr uint8_t MAX_HANDLERS = 32;
  HandlerEntry handlers_[MAX_HANDLERS];
  uint8_t handler_count_ = 0;

  bool install_handler(uint32_t id, void* context, any_handler_t handler,
                       handler_call_t call);

  uint32_t bus_off_count_ = 0;
  uint32_t tx_error_count_ = 0;
  uint32_t rx_error_count_ = 0;
  uint32_t tx_failed_count_ = 0;
  uint32_t rx_missed_count_ = 0;
  uint32_t rx_overrun_count_ = 0;
  uint32_t arb_lost_count_ = 0;
  uint32_t bus_error_count_ = 0;

  bool send_frame(const can_frame_t& frame);
  bool receive_frame(can_frame_t* frame);

#if defined(ARDUINO_ARCH_ESP32)
  void check_bus_state();
  bool bus_off_active_ = false;
#elif defined(ARDUINO_ARCH_STM32)
  STM32_CAN m_can{CAN1, DEF};
#endif
};

}  // namespace can
}  // namespace cnfx
