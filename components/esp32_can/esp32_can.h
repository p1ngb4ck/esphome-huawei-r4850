#pragma once

#ifdef USE_ESP32

#include "esphome/components/canbus/canbus.h"
#include "esphome/core/component.h"

#include <atomic>

#if __has_include(<esp_twai_onchip.h>)
#define ESP32_CAN_NODE_API
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#else
#include <driver/twai.h>
#endif

namespace esphome::esp32_can {

enum CanMode : uint8_t {
  CAN_MODE_NORMAL = 0,
  CAN_MODE_LISTEN_ONLY = 1,
  CAN_MODE_NO_ACK = 2,
};

class ESP32Can final : public canbus::Canbus {
 public:
  void set_rx(int rx) { rx_ = rx; }
  void set_tx(int tx) { tx_ = tx; }
  void set_mode(CanMode mode) { mode_ = mode; }
  void set_bit_rate_bps(uint32_t bit_rate_bps) { this->bit_rate_bps_ = bit_rate_bps; }
  void set_tx_queue_len(uint32_t tx_queue_len) { this->tx_queue_len_ = tx_queue_len; }
  void set_rx_queue_len(uint32_t rx_queue_len) { this->rx_queue_len_ = rx_queue_len; }
  void set_tx_enqueue_timeout_ms(uint32_t tx_enqueue_timeout_ms) {
    this->tx_enqueue_timeout_ms_ = tx_enqueue_timeout_ms;
  }
  canbus::CanStatus get_status() override;
  ESP32Can() {};

 protected:
  bool setup_internal() override;
  canbus::CanEventFlags get_events() override;
  canbus::Error send_message(struct canbus::CanFrame *frame) override;
  canbus::Error read_message(struct canbus::CanFrame *frame) override;

  int rx_{-1};
  int tx_{-1};
  CanMode mode_{CAN_MODE_NORMAL};
  bool recovery_pending_{false};
  uint32_t bit_rate_bps_{125000};
  uint32_t tx_enqueue_timeout_ms_{0};
  optional<uint32_t> tx_queue_len_{};
  optional<uint32_t> rx_queue_len_{};

#ifdef ESP32_CAN_NODE_API
  static constexpr uint32_t DEFAULT_QUEUE_LEN = 5;
  static constexpr uint32_t DRIVER_TX_SLOTS_MAX = 8;

  struct RxItem {
    uint32_t id;
    uint8_t dlc;
    bool extended;
    bool rtr;
    uint8_t data[TWAI_FRAME_MAX_LEN];
  };
  struct TxSlot {
    twai_frame_t frame;
    uint8_t data[TWAI_FRAME_MAX_LEN];
  };

  static bool on_rx_done_(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx);
  static bool on_tx_done_(twai_node_handle_t handle, const twai_tx_done_event_data_t *edata, void *user_ctx);
  static bool on_state_change_(twai_node_handle_t handle, const twai_state_change_event_data_t *edata,
                               void *user_ctx);
  static bool on_error_(twai_node_handle_t handle, const twai_error_event_data_t *edata, void *user_ctx);
  void release_(bool disable_node);

  twai_node_handle_t node_{nullptr};
  RxItem *rx_items_{nullptr};
  uint32_t rx_slot_count_{0};
  std::atomic<uint32_t> rx_head_{0};
  std::atomic<uint32_t> rx_tail_{0};
  TxSlot *tx_slots_{nullptr};
  uint32_t tx_slot_count_{0};
  uint32_t tx_next_{0};
  std::atomic<uint32_t> event_passive_{0};
  std::atomic<uint32_t> event_active_{0};
  std::atomic<uint32_t> event_bus_off_{0};
  std::atomic<uint32_t> event_rx_queue_full_{0};
  std::atomic<bool> bus_off_state_{false};
  std::atomic<uint32_t> tx_failed_{0};
  std::atomic<uint32_t> rx_missed_{0};
  std::atomic<uint32_t> arb_lost_{0};
  std::atomic<uint32_t> bus_errors_{0};
#else
  void handle_bus_off_recovery_();

  bool restart_pending_{false};
  twai_handle_t twai_handle_{nullptr};
#endif
};

}  // namespace esphome::esp32_can

#endif
