#ifdef USE_ESP32
#include "esp32_can.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <esp_attr.h>

#include <algorithm>
#include <cstring>

namespace esphome::esp32_can {

ESPHOME_LOG_TAG(TAG, "esp32_can");

#ifdef ESP32_CAN_NODE_API

#ifdef CONFIG_TWAI_ISR_CACHE_SAFE
#define ESP32_CAN_ISR_ATTR IRAM_ATTR
static constexpr uint8_t BUFFER_ALLOC_FLAGS = RAMAllocator<uint8_t>::ALLOC_INTERNAL;
#else
#define ESP32_CAN_ISR_ATTR
static constexpr uint8_t BUFFER_ALLOC_FLAGS = RAMAllocator<uint8_t>::NONE;
#endif

static inline __attribute__((always_inline)) void isr_count(std::atomic<uint32_t> &counter) {
  counter.store(counter.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}

ESP32_CAN_ISR_ATTR bool ESP32Can::on_rx_done_(twai_node_handle_t handle, const twai_rx_done_event_data_t *,
                                              void *user_ctx) {
  auto *self = static_cast<ESP32Can *>(user_ctx);
  const uint32_t head = self->rx_head_.load(std::memory_order_relaxed);
  const uint32_t tail = self->rx_tail_.load(std::memory_order_acquire);
  const uint32_t next = (head + 1 == self->rx_slot_count_) ? 0 : head + 1;
  uint8_t scratch[TWAI_FRAME_MAX_LEN];
  const bool full = next == tail;
  RxItem *item = full ? nullptr : &self->rx_items_[head];
  twai_frame_t frame = {};
  frame.buffer = full ? scratch : item->data;
  frame.buffer_len = TWAI_FRAME_MAX_LEN;
  if (twai_node_receive_from_isr(handle, &frame) != ESP_OK) {
    return false;
  }
  if (full) {
    isr_count(self->rx_missed_);
    self->event_rx_queue_full_.store(1, std::memory_order_relaxed);
    return false;
  }
  item->extended = frame.header.ide;
  item->rtr = frame.header.rtr;
  item->id = frame.header.id & (item->extended ? TWAI_EXT_ID_MASK : TWAI_STD_ID_MASK);
  item->dlc = static_cast<uint8_t>(frame.header.dlc);
  self->rx_head_.store(next, std::memory_order_release);
  return false;
}

ESP32_CAN_ISR_ATTR bool ESP32Can::on_tx_done_(twai_node_handle_t, const twai_tx_done_event_data_t *edata,
                                              void *user_ctx) {
  if (!edata->is_tx_success) {
    isr_count(static_cast<ESP32Can *>(user_ctx)->tx_failed_);
  }
  return false;
}

ESP32_CAN_ISR_ATTR bool ESP32Can::on_state_change_(twai_node_handle_t, const twai_state_change_event_data_t *edata,
                                                   void *user_ctx) {
  auto *self = static_cast<ESP32Can *>(user_ctx);
  switch (edata->new_sta) {
    case TWAI_ERROR_PASSIVE:
      self->event_passive_.store(1, std::memory_order_relaxed);
      break;
    case TWAI_ERROR_BUS_OFF:
      self->event_bus_off_.store(1, std::memory_order_relaxed);
      break;
    case TWAI_ERROR_ACTIVE:
      if (edata->old_sta == TWAI_ERROR_PASSIVE || edata->old_sta == TWAI_ERROR_BUS_OFF) {
        self->event_active_.store(1, std::memory_order_relaxed);
      }
      break;
    default:
      break;
  }
  self->bus_off_state_.store(edata->new_sta == TWAI_ERROR_BUS_OFF, std::memory_order_relaxed);
  return false;
}

ESP32_CAN_ISR_ATTR bool ESP32Can::on_error_(twai_node_handle_t, const twai_error_event_data_t *edata,
                                            void *user_ctx) {
  auto *self = static_cast<ESP32Can *>(user_ctx);
  const twai_error_flags_t &flags = edata->err_flags;
  if (flags.bit_err || flags.form_err || flags.stuff_err || flags.ack_err) {
    isr_count(self->bus_errors_);
  }
  if (flags.arb_lost) {
    isr_count(self->arb_lost_);
  }
  return false;
}

void ESP32Can::release_(bool disable_node) {
  if (this->node_ != nullptr) {
    if (disable_node) {
      twai_node_disable(this->node_);
    }
    twai_node_delete(this->node_);
    this->node_ = nullptr;
  }
  if (this->rx_items_ != nullptr) {
    RAMAllocator<RxItem>(BUFFER_ALLOC_FLAGS).deallocate(this->rx_items_, this->rx_slot_count_);
    this->rx_items_ = nullptr;
  }
  if (this->tx_slots_ != nullptr) {
    RAMAllocator<TxSlot>(BUFFER_ALLOC_FLAGS).deallocate(this->tx_slots_, this->tx_slot_count_);
    this->tx_slots_ = nullptr;
  }
}

bool ESP32Can::setup_internal() {
  const bool listen_only = this->mode_ == CAN_MODE_LISTEN_ONLY;
  if (listen_only) {
    ESP_LOGI(TAG, "CAN bus configured in LISTEN_ONLY mode (passive, no ACKs)");
  } else if (this->mode_ == CAN_MODE_NO_ACK) {
    ESP_LOGI(TAG, "CAN bus configured in NO_ACK mode (transmit without requiring ACK)");
  }

  this->rx_slot_count_ = std::max<uint32_t>(this->rx_queue_len_.value_or(DEFAULT_QUEUE_LEN), 1) + 1;
  this->rx_items_ = RAMAllocator<RxItem>(BUFFER_ALLOC_FLAGS).allocate(this->rx_slot_count_);
  if (this->rx_items_ == nullptr) {
    ESP_LOGE(TAG, "Could not allocate %" PRIu32 " receive slots", this->rx_slot_count_);
    return false;
  }

  const uint32_t tx_depth = listen_only ? 0 : std::max<uint32_t>(this->tx_queue_len_.value_or(DEFAULT_QUEUE_LEN), 1);
  if (!listen_only) {
    this->tx_slot_count_ = tx_depth + DRIVER_TX_SLOTS_MAX + 1;
    this->tx_slots_ = RAMAllocator<TxSlot>(BUFFER_ALLOC_FLAGS).allocate(this->tx_slot_count_);
    if (this->tx_slots_ == nullptr) {
      ESP_LOGE(TAG, "Could not allocate %" PRIu32 " transmit slots", this->tx_slot_count_);
      this->release_(false);
      return false;
    }
  }

  twai_onchip_node_config_t node_config = {};
  node_config.io_cfg.tx = static_cast<gpio_num_t>(this->tx_);
  node_config.io_cfg.rx = static_cast<gpio_num_t>(this->rx_);
  node_config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
  node_config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
  node_config.bit_timing.bitrate = this->bit_rate_bps_;
  node_config.fail_retry_cnt = -1;
  node_config.tx_queue_depth = tx_depth;
  node_config.flags.enable_listen_only = listen_only;
  node_config.flags.enable_self_test = this->mode_ == CAN_MODE_NO_ACK;

  esp_err_t err = twai_new_node_onchip(&node_config, &this->node_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Creating the TWAI node failed: %s", esp_err_to_name(err));
    this->node_ = nullptr;
    this->release_(false);
    return false;
  }

  twai_event_callbacks_t callbacks = {};
  callbacks.on_tx_done = ESP32Can::on_tx_done_;
  callbacks.on_rx_done = ESP32Can::on_rx_done_;
  callbacks.on_state_change = ESP32Can::on_state_change_;
  callbacks.on_error = ESP32Can::on_error_;
  err = twai_node_register_event_callbacks(this->node_, &callbacks, this);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Registering the TWAI callbacks failed: %s", esp_err_to_name(err));
    this->release_(false);
    return false;
  }
  err = twai_node_enable(this->node_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Starting the TWAI node failed: %s", esp_err_to_name(err));
    this->release_(true);
    return false;
  }
  return true;
}

canbus::CanEventFlags ESP32Can::get_events() {
  if (this->node_ == nullptr) {
    return {};
  }
  uint8_t events = 0;
  if (this->event_passive_.exchange(0, std::memory_order_relaxed) != 0) {
    events |= canbus::CAN_EVENT_PASSIVE;
  }
  if (this->event_active_.exchange(0, std::memory_order_relaxed) != 0) {
    events |= canbus::CAN_EVENT_ACTIVE;
  }
  if (this->event_bus_off_.exchange(0, std::memory_order_relaxed) != 0) {
    events |= canbus::CAN_EVENT_BUS_OFF;
    this->recovery_pending_ = true;
  }
  if (this->event_rx_queue_full_.exchange(0, std::memory_order_relaxed) != 0) {
    events |= canbus::CAN_EVENT_RX_QUEUE_FULL;
  }
  if (this->recovery_pending_) {
    if (twai_node_recover(this->node_) != ESP_OK) {
      this->status_set_error(LOG_STR("Recovery after bus off failed"));
    } else {
      this->recovery_pending_ = false;
      this->status_clear_error();
    }
  }
  return static_cast<canbus::CanEventFlags>(events);
}

canbus::CanStatus ESP32Can::get_status() {
  canbus::CanStatus status;
  twai_node_status_t node_status = {};
  if (this->node_ != nullptr && twai_node_get_info(this->node_, &node_status, nullptr) == ESP_OK) {
    status.bus_off = node_status.state == TWAI_ERROR_BUS_OFF;
    status.rx_error_counter = static_cast<uint8_t>(std::min<uint16_t>(node_status.rx_error_count, UINT8_MAX));
    status.tx_error_counter = static_cast<uint8_t>(std::min<uint16_t>(node_status.tx_error_count, UINT8_MAX));
    status.tx_failed_count = this->tx_failed_.load(std::memory_order_relaxed);
    status.rx_missed_count = this->rx_missed_.load(std::memory_order_relaxed);
    status.arb_lost_count = this->arb_lost_.load(std::memory_order_relaxed);
    status.bus_error_count = this->bus_errors_.load(std::memory_order_relaxed);
  } else {
    ESP_LOGD(TAG, "failed to get CAN status");
  }
  return status;
}

canbus::Error ESP32Can::send_message(struct canbus::CanFrame *frame) {
  if (this->mode_ == CAN_MODE_LISTEN_ONLY) {
    ESP_LOGW(TAG, "Cannot send messages in LISTEN_ONLY mode");
    return canbus::ERROR_FAIL;
  }
  if (this->node_ == nullptr || this->tx_slots_ == nullptr) {
    return canbus::ERROR_FAIL;
  }
#ifdef USE_CANBUS_FD
  if (frame->fd) {
    return canbus::ERROR_FAILTX;
  }
#endif
  if (frame->can_data_length_code > canbus::CAN_MAX_DATA_LENGTH) {
    return canbus::ERROR_FAILTX;
  }
  if (this->bus_off_state_.load(std::memory_order_relaxed)) {
    return canbus::ERROR_ALLTXBUSY;
  }

  TxSlot &slot = this->tx_slots_[this->tx_next_];
  slot.frame = {};
  slot.frame.header.id = frame->can_id & (frame->use_extended_id ? TWAI_EXT_ID_MASK : TWAI_STD_ID_MASK);
  slot.frame.header.ide = frame->use_extended_id;
  slot.frame.header.rtr = frame->remote_transmission_request;
  slot.frame.header.dlc = frame->can_data_length_code;
  slot.frame.buffer = slot.data;
  if (!frame->remote_transmission_request) {
    std::memcpy(slot.data, frame->data, frame->can_data_length_code);
    slot.frame.buffer_len = frame->can_data_length_code;
  }

  if (twai_node_transmit(this->node_, &slot.frame, static_cast<int>(this->tx_enqueue_timeout_ms_)) != ESP_OK) {
    return canbus::ERROR_ALLTXBUSY;
  }
  this->tx_next_ = (this->tx_next_ + 1) % this->tx_slot_count_;
  return canbus::ERROR_OK;
}

canbus::Error ESP32Can::read_message(struct canbus::CanFrame *frame) {
  if (this->node_ == nullptr) {
    return canbus::ERROR_FAIL;
  }
  const uint32_t tail = this->rx_tail_.load(std::memory_order_relaxed);
  if (tail == this->rx_head_.load(std::memory_order_acquire)) {
    return canbus::ERROR_NOMSG;
  }
  const RxItem &item = this->rx_items_[tail];
  frame->can_id = item.id;
  frame->use_extended_id = item.extended;
  frame->remote_transmission_request = item.rtr;
  frame->can_data_length_code = item.dlc;
  if (!item.rtr) {
    std::memcpy(frame->data, item.data, std::min<uint8_t>(item.dlc, canbus::CAN_MAX_DATA_LENGTH));
  }
  this->rx_tail_.store((tail + 1 == this->rx_slot_count_) ? 0 : tail + 1, std::memory_order_release);
  return canbus::ERROR_OK;
}

#else

#undef CAN_IO_UNUSED
#define CAN_IO_UNUSED (static_cast<gpio_num_t>(-1))

static bool get_bitrate(canbus::CanSpeed bitrate, twai_timing_config_t *t_config) {
  switch (bitrate) {
#if defined(USE_ESP32_VARIANT_ESP32C3) || defined(USE_ESP32_VARIANT_ESP32C6) || defined(USE_ESP32_VARIANT_ESP32C61) || \
    defined(USE_ESP32_VARIANT_ESP32H2) || defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || \
    defined(USE_ESP32_VARIANT_ESP32S3)
    case canbus::CAN_1KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_1KBITS();
      return true;
    case canbus::CAN_5KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_5KBITS();
      return true;
    case canbus::CAN_10KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_10KBITS();
      return true;
    case canbus::CAN_12K5BPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_12_5KBITS();
      return true;
    case canbus::CAN_16KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_16KBITS();
      return true;
#endif
#if defined(USE_ESP32_VARIANT_ESP32C3) || defined(USE_ESP32_VARIANT_ESP32C6) || defined(USE_ESP32_VARIANT_ESP32C61) || \
    defined(USE_ESP32_VARIANT_ESP32H2) || defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || \
    defined(USE_ESP32_VARIANT_ESP32S3) || (defined(USE_ESP32_VARIANT_ESP32) && CONFIG_ESP32_REV_MIN_FULL >= 200)
    case canbus::CAN_20KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_20KBITS();
      return true;
#endif
    case canbus::CAN_25KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_25KBITS();
      return true;
    case canbus::CAN_50KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_50KBITS();
      return true;
    case canbus::CAN_100KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_100KBITS();
      return true;
    case canbus::CAN_125KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_125KBITS();
      return true;
    case canbus::CAN_250KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_250KBITS();
      return true;
    case canbus::CAN_500KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_500KBITS();
      return true;
    case canbus::CAN_800KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_800KBITS();
      return true;
    case canbus::CAN_1000KBPS:
      *t_config = (twai_timing_config_t) TWAI_TIMING_CONFIG_1MBITS();
      return true;
    default:
      return false;
  }
}

bool ESP32Can::setup_internal() {
  static int next_twai_ctrl_num = 0;
  if (static_cast<unsigned>(next_twai_ctrl_num) >= SOC_TWAI_CONTROLLER_NUM) {
    ESP_LOGW(TAG, "Maximum number of esp32_can components created already");
    this->mark_failed();
    return false;
  }

  twai_mode_t twai_mode = TWAI_MODE_NORMAL;
  if (this->mode_ == CAN_MODE_LISTEN_ONLY) {
    twai_mode = TWAI_MODE_LISTEN_ONLY;
    ESP_LOGI(TAG, "CAN bus configured in LISTEN_ONLY mode (passive, no ACKs)");
  } else if (this->mode_ == CAN_MODE_NO_ACK) {
    twai_mode = TWAI_MODE_NO_ACK;
    ESP_LOGI(TAG, "CAN bus configured in NO_ACK mode (transmit without requiring ACK)");
  }

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t) this->tx_, (gpio_num_t) this->rx_, twai_mode);
  g_config.controller_id = next_twai_ctrl_num++;
  g_config.alerts_enabled = TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE | TWAI_ALERT_BUS_OFF |
                            TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_RX_QUEUE_FULL;
  if (this->tx_queue_len_.has_value()) {
    g_config.tx_queue_len = this->tx_queue_len_.value();
  }
  if (this->rx_queue_len_.has_value()) {
    g_config.rx_queue_len = this->rx_queue_len_.value();
  }

  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_timing_config_t t_config;

  if (!get_bitrate(this->bit_rate_, &t_config)) {
    this->mark_failed();
    return false;
  }

  if (twai_driver_install_v2(&g_config, &t_config, &f_config, &(this->twai_handle_)) != ESP_OK) {
    this->mark_failed();
    return false;
  }

  if (twai_start_v2(this->twai_handle_) != ESP_OK) {
    this->mark_failed();
    return false;
  }
  return true;
}

canbus::CanEventFlags ESP32Can::get_events() {
  if (this->twai_handle_ == nullptr) {
    return {};
  }

  uint32_t alerts;
  esp_err_t err = twai_read_alerts_v2(this->twai_handle_, &alerts, 0);
  if (err != ESP_OK) {
    if (err != ESP_ERR_TIMEOUT) {
      ESP_LOGD(TAG, "failed to get CAN events");
    }
    alerts = 0;
  }

  uint8_t events = 0;
  if (alerts & TWAI_ALERT_ERR_PASS) {
    events |= canbus::CAN_EVENT_PASSIVE;
  }
  if (alerts & TWAI_ALERT_ERR_ACTIVE) {
    events |= canbus::CAN_EVENT_ACTIVE;
  }
  if (alerts & TWAI_ALERT_BUS_OFF) {
    events |= canbus::CAN_EVENT_BUS_OFF;
    this->recovery_pending_ = true;
  }
  if (alerts & TWAI_ALERT_BUS_RECOVERED) {
    this->restart_pending_ = true;
  }
  if (this->recovery_pending_ || this->restart_pending_) {
    this->handle_bus_off_recovery_();
  }
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) {
    events |= canbus::CAN_EVENT_RX_QUEUE_FULL;
  }
  return static_cast<canbus::CanEventFlags>(events);
}

void ESP32Can::handle_bus_off_recovery_() {
  if (this->recovery_pending_) {
    if (twai_initiate_recovery_v2(this->twai_handle_) != ESP_OK) {
      this->status_set_error(LOG_STR("Recovery after bus off failed"));
      return;
    }
    this->recovery_pending_ = false;
  }
  if (this->restart_pending_) {
    if (twai_start_v2(this->twai_handle_) != ESP_OK) {
      this->status_set_error(LOG_STR("Restart after bus off failed"));
      return;
    }
    this->restart_pending_ = false;
  }
  this->status_clear_error();
}

canbus::CanStatus ESP32Can::get_status() {
  canbus::CanStatus status;

  twai_status_info_t twai_status;

  if (this->twai_handle_ != nullptr && twai_get_status_info_v2(this->twai_handle_, &twai_status) == ESP_OK) {
    status.bus_off = (twai_status.state == TWAI_STATE_BUS_OFF) || (twai_status.state == TWAI_STATE_RECOVERING);
    status.rx_error_counter = twai_status.rx_error_counter;
    status.tx_error_counter = twai_status.tx_error_counter;

    status.tx_failed_count = twai_status.tx_failed_count;
    status.rx_missed_count = twai_status.rx_missed_count;
    status.rx_overrun_count = twai_status.rx_overrun_count;
    status.arb_lost_count = twai_status.arb_lost_count;
    status.bus_error_count = twai_status.bus_error_count;
  } else {
    ESP_LOGD(TAG, "failed to get CAN status");
  }

  return status;
}

canbus::Error ESP32Can::send_message(struct canbus::CanFrame *frame) {
  if (this->mode_ == CAN_MODE_LISTEN_ONLY) {
    ESP_LOGW(TAG, "Cannot send messages in LISTEN_ONLY mode");
    return canbus::ERROR_FAIL;
  }

  if (this->twai_handle_ == nullptr) {
    return canbus::ERROR_FAIL;
  }

  if (frame->can_data_length_code > canbus::CAN_MAX_DATA_LENGTH) {
    return canbus::ERROR_FAILTX;
  }

  uint32_t flags = TWAI_MSG_FLAG_NONE;
  if (frame->use_extended_id) {
    flags |= TWAI_MSG_FLAG_EXTD;
  }
  if (frame->remote_transmission_request) {
    flags |= TWAI_MSG_FLAG_RTR;
  }

  twai_message_t message = {
      .flags = flags,
      .identifier = frame->can_id,
      .data_length_code = frame->can_data_length_code,
      .data = {},
  };
  if (!frame->remote_transmission_request) {
    memcpy(message.data, frame->data, frame->can_data_length_code);
  }

  if (twai_transmit_v2(this->twai_handle_, &message, pdMS_TO_TICKS(this->tx_enqueue_timeout_ms_)) == ESP_OK) {
    return canbus::ERROR_OK;
  }
  return canbus::ERROR_ALLTXBUSY;
}

canbus::Error ESP32Can::read_message(struct canbus::CanFrame *frame) {
  if (this->twai_handle_ == nullptr) {
    return canbus::ERROR_FAIL;
  }

  twai_message_t message;

  if (twai_receive_v2(this->twai_handle_, &message, 0) != ESP_OK) {
    return canbus::ERROR_NOMSG;
  }

  frame->can_id = message.identifier;
  frame->use_extended_id = message.flags & TWAI_MSG_FLAG_EXTD;
  frame->remote_transmission_request = message.flags & TWAI_MSG_FLAG_RTR;
  frame->can_data_length_code = message.data_length_code;

  if (!frame->remote_transmission_request) {
    size_t dlc =
        message.data_length_code < canbus::CAN_MAX_DATA_LENGTH ? message.data_length_code : canbus::CAN_MAX_DATA_LENGTH;
    memcpy(frame->data, message.data, dlc);
  }

  return canbus::ERROR_OK;
}

#endif

}  // namespace esphome::esp32_can

#endif
