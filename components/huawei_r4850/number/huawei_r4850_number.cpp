#include "huawei_r4850_number.h"

#include <algorithm>
#include <cmath>

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"

namespace esphome::huawei_r4850 {

ESPHOME_LOG_TAG(TAG, "huawei_r4850.number");

static constexpr uint16_t SET_VOLTAGE_FUNCTION = 0x100;
static constexpr uint16_t SET_DEFAULT_VOLTAGE_FUNCTION = 0x101;
static constexpr uint16_t SET_CURRENT_FUNCTION = 0x103;
static constexpr uint16_t SET_DEFAULT_CURRENT_FUNCTION = 0x104;
static constexpr uint16_t SET_INPUT_CURRENT_FUNCTION = 0x109;
static constexpr uint16_t SET_FAN_DUTY_CYCLE = 0x114;

static constexpr int32_t MAX_CURRENT_RAW = 1250;

static RegisterValue encode_value(uint8_t first, uint8_t second, int32_t raw) {
  const uint32_t value = static_cast<uint32_t>(raw);
  return {first,
          second,
          static_cast<uint8_t>((value >> 24) & 0xFF),
          static_cast<uint8_t>((value >> 16) & 0xFF),
          static_cast<uint8_t>((value >> 8) & 0xFF),
          static_cast<uint8_t>(value & 0xFF)};
}

static int32_t decode_raw(const uint8_t *data) {
  return static_cast<int32_t>((static_cast<uint32_t>(data[2]) << 24) | (static_cast<uint32_t>(data[3]) << 16) |
                              (static_cast<uint32_t>(data[4]) << 8) | static_cast<uint32_t>(data[5]));
}

void HuaweiR4850Number::setup() {
  if (this->last_state_.has_value() || !this->restore_value_)
    return;

#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 7, 0)
  this->pref_ = this->make_entity_preference<float>();
#else
  this->pref_ = global_preferences->make_preference<float>(this->get_object_id_hash());
#endif
  float value;
  if (this->pref_.load(&value) && !std::isnan(value))
    this->last_state_ = clamp(value, this->traits.get_min_value(), this->traits.get_max_value());
}

void HuaweiR4850Number::control(float value) {
  this->last_state_ = value;
  this->send_state(value);
  if (this->restore_value_)
    this->pref_.save(&value);
}

void HuaweiR4850Number::resend_state() {
  if (this->last_state_.has_value())
    this->send_state(this->last_state_.value());
}

void HuaweiR4850Number::handle_resend() {
  if (this->resend_)
    this->resend_state();
}

void HuaweiR4850Number::handle_connected() { this->resend_state(); }

void HuaweiR4850Number::send_state(float value) {
  if (std::isnan(value))
    return;
  value = clamp(value, this->traits.get_min_value(), this->traits.get_max_value());

  switch (this->register_id_) {
    case SET_VOLTAGE_FUNCTION:
    case SET_DEFAULT_VOLTAGE_FUNCTION:
      this->parent_->set_value(this->register_id_, encode_value(0x00, 0x00, static_cast<int32_t>(value * 1024.0f)));
      break;

    case SET_CURRENT_FUNCTION:
    case SET_DEFAULT_CURRENT_FUNCTION: {
      const std::optional<float> nominal_current = this->parent_->get_psu_nominal_current();
      if (!nominal_current.has_value() || nominal_current.value() <= 0.0f) {
        ESP_LOGW(TAG, "%s Can't set current limit without nominal current", this->parent_->get_addr_log_str());
        break;
      }
      const float raw_float = std::max(value, 0.0f) / nominal_current.value() * 1024.0f;
      int32_t raw = raw_float >= MAX_CURRENT_RAW ? MAX_CURRENT_RAW + 1 : static_cast<int32_t>(raw_float);
      if (raw > MAX_CURRENT_RAW) {
        ESP_LOGW(TAG, "%s Can't set current limit above max. current, setting to max (%.2fA)",
                 this->parent_->get_addr_log_str(), nominal_current.value() / 1024.0f * MAX_CURRENT_RAW);
        raw = MAX_CURRENT_RAW;
      }
      this->parent_->set_value(this->register_id_, encode_value(0x00, 0x00, raw));
      break;
    }

    case SET_INPUT_CURRENT_FUNCTION:
      if (value > 0.0f) {
        this->parent_->set_value(this->register_id_, encode_value(0x00, 0x01, static_cast<int32_t>(value * 1024.0f)));
      } else {
        this->parent_->set_value(this->register_id_, encode_value(0x00, 0x00, 0));
      }
      break;

    case SET_FAN_DUTY_CYCLE: {
      const uint16_t raw = static_cast<uint16_t>(value / 100.0f * 25600.0f);
      this->parent_->set_value(this->register_id_, RegisterValue{static_cast<uint8_t>((raw >> 8) & 0xFF),
                                                    static_cast<uint8_t>(raw & 0xFF), 0x00, 0x00, 0x00, 0x00});
      break;
    }

    default:
      break;
  }
}

float HuaweiR4850Number::decode_(const uint8_t *data) const {
  switch (this->register_id_) {
    case SET_VOLTAGE_FUNCTION:
    case SET_DEFAULT_VOLTAGE_FUNCTION:
      return decode_raw(data) / 1024.0f;

    case SET_CURRENT_FUNCTION:
    case SET_DEFAULT_CURRENT_FUNCTION: {
      const std::optional<float> nominal_current = this->parent_->get_psu_nominal_current();
      if (!nominal_current.has_value() || nominal_current.value() <= 0.0f) {
        ESP_LOGW(TAG, "%s Can't read current limit without nominal current", this->parent_->get_addr_log_str());
        return NAN;
      }
      return decode_raw(data) / 1024.0f * nominal_current.value();
    }

    case SET_INPUT_CURRENT_FUNCTION:
      return data[1] != 0 ? decode_raw(data) / 1024.0f : 0.0f;

    case SET_FAN_DUTY_CYCLE:
      return static_cast<int16_t>((data[0] << 8) | data[1]) / 25600.0f * 100.0f;

    default:
      return NAN;
  }
}

void HuaweiR4850Number::handle_update(uint16_t register_id, const uint8_t *data) {
  if (register_id != this->register_id_)
    return;
  this->publish_state(std::round(this->decode_(data) * 10.0f) / 10.0f);
}

void HuaweiR4850Number::handle_error(uint16_t register_id, const uint8_t *data) {
  if (register_id != this->register_id_)
    return;

  if (register_id == SET_FAN_DUTY_CYCLE) {
    if (this->state == 0.0f)
      this->handle_update(register_id, data);
    this->publish_state(0.0f);
    return;
  }
  this->publish_state(NAN);
}

void HuaweiR4850Number::handle_timeout() { this->publish_state(NAN); }

}  // namespace esphome::huawei_r4850
