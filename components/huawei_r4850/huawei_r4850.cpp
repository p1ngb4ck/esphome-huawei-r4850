#include "huawei_r4850.h"

#include <cctype>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

namespace esphome::huawei_r4850 {

ESPHOME_LOG_TAG(TAG, "huawei_r4850");

static constexpr uint8_t R48xx_PROTO_PSU = 0x20;
static constexpr uint8_t R48xx_PROTO_SMU = 0x21;

static constexpr uint8_t R48xx_ADDR_BROADCAST = 0x00;

static constexpr uint8_t R48xx_CMD_UNSOLICITED = 0x11;
static constexpr uint8_t R48xx_CMD_ADDR_NEGOTIATION = 0x10;

static constexpr uint8_t R48xx_CMD_DATA = 0x40;
static constexpr uint8_t R48xx_CMD_INFO = 0x50;
static constexpr uint8_t R48xx_CMD_ELABEL = 0xD2;
static constexpr uint8_t R48xx_CMD_CONTROL = 0x80;
static constexpr uint8_t R48xx_CMD_REGISTER_GET = 0x82;

static constexpr uint16_t R48xx_INFO_CHARACTERISTIC_DATA = 0x001;
static constexpr uint16_t R48xx_INFO_SLOT_ID = 0x006;

static constexpr uint16_t R48xx_DATA_OPERATING_HOURS = 0x10E;
static constexpr uint16_t R48xx_DATA_INPUT_POWER = 0x170;
static constexpr uint16_t R48xx_DATA_INPUT_FREQ = 0x171;
static constexpr uint16_t R48xx_DATA_INPUT_CURRENT = 0x172;
static constexpr uint16_t R48xx_DATA_OUTPUT_POWER = 0x173;
static constexpr uint16_t R48xx_DATA_EFFICIENCY = 0x174;
static constexpr uint16_t R48xx_DATA_OUTPUT_VOLTAGE = 0x175;
static constexpr uint16_t R48xx_DATA_OUTPUT_CURRENT_MAX = 0x176;
static constexpr uint16_t R48xx_DATA_INPUT_VOLTAGE = 0x178;
static constexpr uint16_t R48xx_DATA_OUTPUT_TEMPERATURE = 0x17F;
static constexpr uint16_t R48xx_DATA_INPUT_TEMPERATURE = 0x180;
static constexpr uint16_t R48xx_DATA_OUTPUT_CURRENT_FAST = 0x181;
static constexpr uint16_t R48xx_DATA_OUTPUT_CURRENT_SLOW = 0x182;
static constexpr uint16_t R48xx_DATA_STATUS_FLAGS = 0x183;
static constexpr uint16_t R48xx_DATA_FAN_STATUS = 0x187;

static constexpr uint8_t R48xx_FRAME_LENGTH = 8;
static constexpr uint32_t R48xx_INIT_REQUEST_TIMEOUT = 5000;
static constexpr uint32_t R48xx_RENEGOTIATION_SETTLE_TIME = 3000;
static constexpr uint32_t R48xx_BROADCAST_SPREAD = 1000;
static constexpr size_t R48xx_ELABEL_RESERVE = 256;

static inline int32_t read_be32(const uint8_t *data) {
  return static_cast<int32_t>((static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) |
                              (static_cast<uint32_t>(data[2]) << 8) | static_cast<uint32_t>(data[3]));
}

void HuaweiR4850Component::setup() {
  if (this->psu_slot_id_.has_value()) {
    snprintf(this->addr_log_str_, sizeof(this->addr_log_str_), "[slot %04" PRIx16 "]", this->psu_slot_id_.value());
  } else {
    snprintf(this->addr_log_str_, sizeof(this->addr_log_str_), "[addr %" PRIu8 "]", this->psu_addr_.value_or(0));
  }

#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 12, 0)
  this->canbus_->add_frame_callback([this](const canbus::CanFrame &frame) {
    if (frame.remote_transmission_request)
      return;
    this->handle_frame_(frame.can_id, frame.use_extended_id, frame.data, frame.payload_length());
  });
#else
  this->canbus_->add_callback([this](uint32_t can_id, bool extended_id, bool rtr, const std::vector<uint8_t> &data) {
    if (rtr)
      return;
    this->handle_frame_(can_id, extended_id, data.data(), static_cast<uint8_t>(data.size()));
  });
#endif

#ifdef USE_BINARY_SENSOR
  this->publish_sensor_state_(this->canbus_connectivity_binary_sensor_, false);
#endif
}

void HuaweiR4850Component::dump_config() {
  ESP_LOGCONFIG(TAG, "Huawei R48xx %s:", this->get_addr_log_str());
  if (this->psu_slot_id_.has_value()) {
    ESP_LOGCONFIG(TAG, "  Slot ID: 0x%04" PRIx16, this->psu_slot_id_.value());
  } else {
    ESP_LOGCONFIG(TAG, "  Address: %" PRIu8, this->psu_addr_.value_or(0));
  }
  ESP_LOGCONFIG(TAG, "  Connection timeout: %" PRIu32 " ms", this->connection_timeout_);
  LOG_UPDATE_INTERVAL(this);
}

void HuaweiR4850Component::set_resend_interval(uint32_t interval) {
  this->set_interval("resend", interval, [this]() { this->resend_inputs(); });
}

void HuaweiR4850Component::resend_inputs(bool force) {
  if (this->init_status_ != R4850InitStatus::Ready)
    return;
  for (auto *input : this->registered_inputs_) {
    if (force) {
      input->resend_state();
    } else {
      input->handle_resend();
    }
  }
}

void HuaweiR4850Component::send_input(uint8_t num_input) {
  if (num_input >= this->registered_inputs_.size()) {
    ESP_LOGW(TAG, "%s Input %" PRIu8 " does not exist", this->get_addr_log_str(), num_input);
    return;
  }
  this->registered_inputs_[num_input]->resend_state();
}

void HuaweiR4850Component::set_init_status_(R4850InitStatus init_status) {
  this->init_status_ = init_status;
  switch (init_status) {
    case R4850InitStatus::NegotiatingAddress:
    case R4850InitStatus::AddressConflict:
      this->handle_psu_connectivity_(false);
      break;

    case R4850InitStatus::Init:
      this->last_unsolicited_message_ = 0;
      this->handle_psu_connectivity_(false);
      break;

    case R4850InitStatus::GetAddressBySlot:
      this->psu_addr_.reset();
      this->last_init_request_ = 0;
      break;

    case R4850InitStatus::WaitForUnsolicited:
      this->last_init_request_ = 0;
      break;

    case R4850InitStatus::GetElabel:
      this->has_received_elabel_response_ = false;
      this->last_init_request_ = 0;
      break;

    case R4850InitStatus::GetInfo:
      this->has_received_info_response_ = false;
      this->last_init_request_ = 0;
      break;

    case R4850InitStatus::Ready:
      this->handle_psu_connectivity_(true);
      break;
  }
}

void HuaweiR4850Component::send_request_(uint8_t addr, uint8_t command, uint16_t register_id) {
  const uint32_t can_id = canid_pack_(R48xx_PROTO_SMU, addr, command, true, false);
  const uint8_t data[R48xx_FRAME_LENGTH] = {
      static_cast<uint8_t>((register_id >> 8) & 0x0F), static_cast<uint8_t>(register_id & 0xFF), 0, 0, 0, 0, 0, 0};
  this->canbus_->send_data(can_id, true, false, data, sizeof(data));
}

void HuaweiR4850Component::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  const bool recent_unsolicited =
      this->last_unsolicited_message_ != 0 && (now - this->last_unsolicited_message_ < this->connection_timeout_);

  switch (this->init_status_) {
    case R4850InitStatus::NegotiatingAddress:
      if ((now - this->last_renegotiation_message_) > R48xx_RENEGOTIATION_SETTLE_TIME) {
        ESP_LOGI(TAG, "%s Address (re-)negotiation seems complete -> init", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::Init);
      }
      break;

    case R4850InitStatus::AddressConflict:
      break;

    case R4850InitStatus::Init:
      if (this->psu_slot_id_.has_value()) {
        ESP_LOGI(TAG, "%s Address unknown -> get address by slot id", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::GetAddressBySlot);
      } else {
        ESP_LOGI(TAG, "%s Address known -> wait for unsolicited messages", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::WaitForUnsolicited);
      }
      break;

    case R4850InitStatus::GetAddressBySlot:
      if (this->psu_addr_.has_value()) {
        ESP_LOGI(TAG, "%s Received address %" PRIu8 " -> wait for unsolicited messages", this->get_addr_log_str(),
                 this->psu_addr_.value());
        this->set_init_status_(R4850InitStatus::WaitForUnsolicited);
      } else if (this->last_init_request_ == 0) {
        this->last_init_request_ = now - R48xx_INIT_REQUEST_TIMEOUT + (random_uint32() % R48xx_BROADCAST_SPREAD);
      } else if ((now - this->last_init_request_) > R48xx_INIT_REQUEST_TIMEOUT) {
        ESP_LOGD(TAG, "%s Sending broadcast PSU info request", this->get_addr_log_str());
        this->send_request_(R48xx_ADDR_BROADCAST, R48xx_CMD_INFO);
        this->last_init_request_ = now;
      }
      break;

    case R4850InitStatus::WaitForUnsolicited:
      if (recent_unsolicited) {
        ESP_LOGI(TAG, "%s Got unsolicited messages on CAN bus -> getting E-Label", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::GetElabel);
      } else if (this->psu_slot_id_.has_value()) {
        if (this->last_init_request_ == 0) {
          this->last_init_request_ = now;
        } else if ((now - this->last_init_request_) > R48xx_INIT_REQUEST_TIMEOUT) {
          ESP_LOGW(TAG, "%s No unsolicited messages received lately -> init", this->get_addr_log_str());
          this->set_init_status_(R4850InitStatus::Init);
        }
      }
      break;

    case R4850InitStatus::GetElabel:
      if (!recent_unsolicited) {
        ESP_LOGW(TAG, "%s No unsolicited messages received lately -> init", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::Init);
      } else if (this->has_received_elabel_response_) {
        ESP_LOGI(TAG, "%s Received E-label response -> getting PSU info", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::GetInfo);
      } else if (this->last_init_request_ == 0 || (now - this->last_init_request_) > R48xx_INIT_REQUEST_TIMEOUT) {
        ESP_LOGD(TAG, "%s Sending E-label request", this->get_addr_log_str());
        this->raw_elabel_response_.clear();
        this->raw_elabel_response_.reserve(R48xx_ELABEL_RESERVE);
        this->send_request_(this->psu_addr_.value(), R48xx_CMD_ELABEL);
        this->last_init_request_ = now;
      }
      break;

    case R4850InitStatus::GetInfo:
      if (!recent_unsolicited) {
        ESP_LOGW(TAG, "%s No unsolicited messages received lately -> init", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::Init);
      } else if (this->has_received_info_response_) {
        ESP_LOGI(TAG, "%s Received PSU info response -> ready to poll", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::Ready);
      } else if (this->last_init_request_ == 0 || (now - this->last_init_request_) > R48xx_INIT_REQUEST_TIMEOUT) {
        ESP_LOGD(TAG, "%s Sending PSU info request", this->get_addr_log_str());
        this->psu_nominal_current_.reset();
        this->send_request_(this->psu_addr_.value(), R48xx_CMD_INFO);
        this->last_init_request_ = now;
      }
      break;

    case R4850InitStatus::Ready:
      if (!recent_unsolicited) {
        ESP_LOGW(TAG, "%s No unsolicited messages received lately -> init", this->get_addr_log_str());
        this->set_init_status_(R4850InitStatus::Init);
      }
      break;
  }
}

void HuaweiR4850Component::update() {
  if (this->init_status_ != R4850InitStatus::Ready)
    return;

  ESP_LOGD(TAG, "%s Sending data request message", this->get_addr_log_str());
  this->send_request_(this->psu_addr_.value(), R48xx_CMD_DATA);

  if (this->needs_fan_status_)
    this->send_request_(this->psu_addr_.value(), R48xx_CMD_REGISTER_GET, R48xx_DATA_FAN_STATUS);
}

void HuaweiR4850Component::set_value(uint16_t register_id, const RegisterValue &data) {
  if (this->init_status_ != R4850InitStatus::Ready) {
    ESP_LOGW(TAG, "%s Value %03x set error: not ready", this->get_addr_log_str(), register_id);
    return;
  }

  const uint32_t can_id = canid_pack_(R48xx_PROTO_SMU, this->psu_addr_.value(), R48xx_CMD_CONTROL, true, false);
  uint8_t message[R48xx_FRAME_LENGTH];
  message[0] = static_cast<uint8_t>((register_id >> 8) & 0x0F);
  message[1] = static_cast<uint8_t>(register_id & 0xFF);
  std::memcpy(message + 2, data.data(), data.size());
  this->canbus_->send_data(can_id, true, false, message, sizeof(message));
}

void HuaweiR4850Component::set_value(uint16_t register_id, const std::vector<uint8_t> &data) {
  if (data.size() != R48XX_VALUE_LENGTH) {
    ESP_LOGE(TAG, "%s Invalid data count for register id %03x", this->get_addr_log_str(), register_id);
    return;
  }
  RegisterValue value;
  std::memcpy(value.data(), data.data(), R48XX_VALUE_LENGTH);
  this->set_value(register_id, value);
}

void HuaweiR4850Component::handle_frame_(uint32_t can_id, bool extended_id, const uint8_t *message, uint8_t length) {
  if (length < R48xx_FRAME_LENGTH || !extended_id)
    return;

  uint8_t proto, psu_addr, cmd;
  bool src_controller, incomplete;
  canid_unpack_(can_id, &proto, &psu_addr, &cmd, &src_controller, &incomplete);

  if (proto == R48xx_PROTO_PSU && cmd == R48xx_CMD_ADDR_NEGOTIATION && !src_controller) {
    if (this->init_status_ != R4850InitStatus::NegotiatingAddress) {
      this->set_init_status_(R4850InitStatus::NegotiatingAddress);
      ESP_LOGI(TAG, "%s Address (re-)negotiation started -> wait for addresses to be negotiated",
               this->get_addr_log_str());
    }
    this->last_renegotiation_message_ = millis();
    return;
  }

  if (this->psu_slot_id_.has_value() && proto == R48xx_PROTO_SMU && cmd == R48xx_CMD_INFO && !src_controller)
    this->handle_info_for_slot_id_(psu_addr, message);

  if (!this->psu_addr_.has_value() || psu_addr != this->psu_addr_.value() || src_controller)
    return;

  if (cmd == R48xx_CMD_UNSOLICITED) {
    this->last_unsolicited_message_ = millis();
    return;
  }

  const uint8_t error_type = (message[0] & 0xF0) >> 4;
  const uint16_t register_id = ((message[0] & 0x0F) << 8) | message[1];
  const uint8_t *data = message + 2;

  switch (cmd) {
    case R48xx_CMD_DATA:
    case R48xx_CMD_REGISTER_GET:
      this->handle_status_update_(error_type, register_id, data);
      break;
    case R48xx_CMD_CONTROL:
      this->handle_control_update_(error_type, register_id, data);
      break;
    case R48xx_CMD_ELABEL:
      this->handle_elabel_(incomplete, data);
      break;
    case R48xx_CMD_INFO:
      this->handle_info_(incomplete, register_id, data);
      break;
    default:
      break;
  }
}

void HuaweiR4850Component::handle_psu_connectivity_(bool connected) {
  if (connected == this->psu_connected_)
    return;
  this->psu_connected_ = connected;

#ifdef USE_BINARY_SENSOR
  this->publish_sensor_state_(this->canbus_connectivity_binary_sensor_, connected);
#endif

  if (connected) {
    for (auto *input : this->registered_inputs_)
      input->handle_connected();
    this->connected_callbacks_.call();
    return;
  }

#ifdef USE_SENSOR
  for (auto *sensor : {this->operating_hours_sensor_, this->input_voltage_sensor_, this->input_frequency_sensor_,
                       this->input_current_sensor_, this->input_power_sensor_, this->input_temp_sensor_,
                       this->efficiency_sensor_, this->output_voltage_sensor_, this->output_current_sensor_,
                       this->output_current_setpoint_sensor_, this->output_power_sensor_, this->output_temp_sensor_,
                       this->fan_duty_cycle_min_sensor_, this->fan_duty_cycle_target_sensor_, this->fan_rpm_sensor_}) {
    this->publish_sensor_state_(sensor, NAN);
  }
#endif

  for (auto *input : this->registered_inputs_)
    input->handle_timeout();
  this->disconnected_callbacks_.call();
}

void HuaweiR4850Component::handle_status_update_(uint8_t error_type, uint16_t register_id, const uint8_t *data) {
  if (this->init_status_ != R4850InitStatus::Ready) {
    ESP_LOGV(TAG, "%s Received status update while not ready (probably old), discarding.", this->get_addr_log_str());
    return;
  }

  if (error_type != 0) {
    ESP_LOGW(TAG, "%s Value %03x get error: %d", this->get_addr_log_str(), register_id, error_type);
    return;
  }

  [[maybe_unused]] const int32_t value = read_be32(data + 2);
  [[maybe_unused]] const float scaled = value / 1024.0f;
  switch (register_id) {
#ifdef USE_SENSOR
    case R48xx_DATA_OPERATING_HOURS:
      this->publish_sensor_state_(this->operating_hours_sensor_, value);
      break;
    case R48xx_DATA_INPUT_POWER:
      this->publish_sensor_state_(this->input_power_sensor_, scaled);
      break;
    case R48xx_DATA_INPUT_FREQ:
      this->publish_sensor_state_(this->input_frequency_sensor_, scaled);
      break;
    case R48xx_DATA_INPUT_CURRENT:
      this->publish_sensor_state_(this->input_current_sensor_, scaled);
      break;
    case R48xx_DATA_OUTPUT_POWER:
      this->publish_sensor_state_(this->output_power_sensor_, scaled);
      break;
    case R48xx_DATA_EFFICIENCY:
      this->publish_sensor_state_(this->efficiency_sensor_, scaled * 100.0f);
      break;
    case R48xx_DATA_OUTPUT_VOLTAGE:
      this->publish_sensor_state_(this->output_voltage_sensor_, scaled);
      break;
    case R48xx_DATA_OUTPUT_CURRENT_MAX:
      this->publish_sensor_state_(this->output_current_setpoint_sensor_,
                                  scaled * this->psu_nominal_current_.value_or(NAN));
      break;
    case R48xx_DATA_INPUT_VOLTAGE:
      this->publish_sensor_state_(this->input_voltage_sensor_, scaled);
      break;
    case R48xx_DATA_OUTPUT_TEMPERATURE:
      this->publish_sensor_state_(this->output_temp_sensor_, scaled);
      break;
    case R48xx_DATA_INPUT_TEMPERATURE:
      this->publish_sensor_state_(this->input_temp_sensor_, scaled);
      break;
    case R48xx_DATA_OUTPUT_CURRENT_FAST:
      this->publish_sensor_state_(this->output_current_sensor_, scaled);
      break;
    case R48xx_DATA_OUTPUT_CURRENT_SLOW:
      break;
    case R48xx_DATA_FAN_STATUS: {
      const uint16_t duty_min = ((data[0] << 8) | data[1]) / 256;
      const uint16_t duty_target = ((data[2] << 8) | data[3]) / 256;
      const uint16_t rpm = duty_target > 0 ? ((data[4] << 8) | data[5]) : 0;
      this->publish_sensor_state_(this->fan_duty_cycle_min_sensor_, duty_min);
      this->publish_sensor_state_(this->fan_duty_cycle_target_sensor_, duty_target);
      this->publish_sensor_state_(this->fan_rpm_sensor_, rpm);
      break;
    }
#endif

    case R48xx_DATA_STATUS_FLAGS: {
#ifdef USE_BINARY_SENSOR
      const uint32_t status_flags = static_cast<uint32_t>(read_be32(data + 2));
      const bool input_power_failure = status_flags & (1UL << 29);
      this->publish_sensor_state_(this->ac_present_binary_sensor_, !input_power_failure);
#endif
      break;
    }

    default:
      break;
  }

  ESP_LOGV(TAG, "%s Status %03x: %02x %02x %02x %02x %02x %02x", this->get_addr_log_str(), register_id, data[0],
           data[1], data[2], data[3], data[4], data[5]);
}

void HuaweiR4850Component::handle_control_update_(uint8_t error_type, uint16_t register_id, const uint8_t *data) {
  if (this->init_status_ != R4850InitStatus::Ready) {
    ESP_LOGV(TAG, "%s Received control update while not ready (probably old), discarding.", this->get_addr_log_str());
    return;
  }

  if (error_type == 0) {
    for (auto *input : this->registered_inputs_)
      input->handle_update(register_id, data);
    ESP_LOGD(TAG, "%s Value %03x set OK: %02x %02x %02x %02x %02x %02x", this->get_addr_log_str(), register_id,
             data[0], data[1], data[2], data[3], data[4], data[5]);
  } else {
    for (auto *input : this->registered_inputs_)
      input->handle_error(register_id, data);
    ESP_LOGW(TAG, "%s Value %03x set error: %d", this->get_addr_log_str(), register_id, error_type);
  }
}

void HuaweiR4850Component::handle_elabel_(bool incomplete, const uint8_t *data) {
  if (this->init_status_ != R4850InitStatus::GetElabel) {
    ESP_LOGV(TAG, "%s Received E-Label while not ready (probably old), discarding.", this->get_addr_log_str());
    return;
  }

  this->raw_elabel_response_.append(reinterpret_cast<const char *>(data), R48XX_VALUE_LENGTH);
  if (incomplete)
    return;

  const char *pos = this->raw_elabel_response_.data();
  const char *end = pos + this->raw_elabel_response_.size();
  while (pos < end) {
    const char *line_end = static_cast<const char *>(std::memchr(pos, '\n', end - pos));
    if (line_end == nullptr)
      line_end = end;
    this->handle_elabel_line_(pos, line_end - pos);
    pos = line_end + 1;
  }

  this->raw_elabel_response_.clear();
  this->raw_elabel_response_.shrink_to_fit();
  this->has_received_elabel_response_ = true;
}

void HuaweiR4850Component::handle_elabel_line_(const char *line, size_t length) {
  if (length == 0 || line[0] == '/')
    return;
  const char *separator = static_cast<const char *>(std::memchr(line, '=', length));
  if (separator == nullptr)
    return;

  const size_t key_length = separator - line;
  std::string value;
  value.reserve(length - key_length - 1);
  for (const char *c = separator + 1; c < line + length && *c != '\0'; c++) {
    if (!std::isspace(static_cast<unsigned char>(*c)))
      value.push_back(*c);
  }

  ESP_LOGD(TAG, "%s %.*s: %s", this->get_addr_log_str(), static_cast<int>(key_length), line, value.c_str());

#ifdef USE_TEXT_SENSOR
  struct ElabelMapping {
    const char *key;
    text_sensor::TextSensor *sensor;
  };
  const ElabelMapping mappings[] = {
      {"BoardType", this->board_type_text_sensor_},
      {"BarCode", this->serial_number_text_sensor_},
      {"Item", this->item_text_sensor_},
      {"Model", this->model_text_sensor_},
  };
  for (const auto &mapping : mappings) {
    if (mapping.sensor != nullptr && std::strlen(mapping.key) == key_length &&
        std::strncmp(mapping.key, line, key_length) == 0) {
      this->publish_sensor_state_(mapping.sensor, value.c_str());
      break;
    }
  }
#endif
}

void HuaweiR4850Component::handle_info_(bool incomplete, uint16_t register_id, const uint8_t *data) {
  if (this->init_status_ != R4850InitStatus::GetInfo) {
    ESP_LOGV(TAG, "%s Received info while not ready (probably old), discarding.", this->get_addr_log_str());
    return;
  }

  if (register_id == R48xx_INFO_CHARACTERISTIC_DATA) {
    const uint16_t raw_value = (data[2] << 8) | data[3];
    const uint16_t nominal_current = (raw_value & 0x3FF) >> 1;
    if (nominal_current == 0) {
      ESP_LOGW(TAG, "%s Invalid nominal current 0", this->get_addr_log_str());
      return;
    }
    this->psu_nominal_current_ = nominal_current;
    ESP_LOGV(TAG, "%s Nominal current: %f", this->get_addr_log_str(), this->psu_nominal_current_.value());
  }

  if (this->psu_nominal_current_.has_value() && !incomplete)
    this->has_received_info_response_ = true;
}

void HuaweiR4850Component::handle_info_for_slot_id_(uint8_t psu_addr, const uint8_t *message) {
  const uint16_t register_id = ((message[0] & 0x0F) << 8) | message[1];
  if (register_id != R48xx_INFO_SLOT_ID)
    return;

  const uint16_t slot_id = (message[2] << 8) | message[3];
  ESP_LOGV(TAG, "%s Found PSU with slot id %04" PRIx16 " address %" PRIu8, this->get_addr_log_str(), slot_id,
           psu_addr);
  if (slot_id != this->psu_slot_id_.value())
    return;

  if (this->init_status_ == R4850InitStatus::GetAddressBySlot)
    this->psu_addr_ = psu_addr;

  if (this->init_status_ != R4850InitStatus::AddressConflict && this->psu_addr_.has_value() &&
      this->psu_addr_.value() != psu_addr) {
    ESP_LOGE(TAG, "%s Detected slot id conflict: address %" PRIu8 " and %" PRIu8 " both have slot id %04" PRIx16,
             this->get_addr_log_str(), this->psu_addr_.value(), psu_addr, slot_id);
    this->set_init_status_(R4850InitStatus::AddressConflict);
  }
}

uint32_t HuaweiR4850Component::canid_pack_(uint8_t proto, uint8_t addr, uint8_t command, bool src_controller,
                                           bool incomplete) {
  uint32_t id = 0;
  id |= static_cast<uint32_t>(proto & 0x3F) << 23;
  id |= static_cast<uint32_t>(addr & 0x7F) << 16;
  id |= static_cast<uint32_t>(command) << 8;
  id |= static_cast<uint32_t>(src_controller) << 7;
  id |= static_cast<uint32_t>(0x1F) << 2;
  id |= static_cast<uint32_t>(0x01) << 1;
  id |= static_cast<uint32_t>(incomplete);
  return id;
}

void HuaweiR4850Component::canid_unpack_(uint32_t can_id, uint8_t *proto, uint8_t *addr, uint8_t *command,
                                         bool *src_controller, bool *incomplete) {
  *proto = (can_id & 0x1F800000) >> 23;
  *addr = (can_id & 0x007F0000) >> 16;
  *command = (can_id & 0x0000FF00) >> 8;
  *src_controller = (can_id & 0x00000080) >> 7;
  *incomplete = (can_id & 0x00000001);
}

}  // namespace esphome::huawei_r4850
