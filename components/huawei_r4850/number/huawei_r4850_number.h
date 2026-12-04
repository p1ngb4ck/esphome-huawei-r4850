#pragma once

#include "../huawei_r4850.h"

#include <optional>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/number/number.h"

namespace esphome::huawei_r4850 {

class HuaweiR4850Number final : public number::Number, public Component, public HuaweiR4850Input {
 public:
  void setup() override;

  void set_parent(HuaweiR4850Component *parent, uint16_t register_id) {
    this->parent_ = parent;
    this->register_id_ = register_id;
  }
  void set_restore_value(bool restore_value) { this->restore_value_ = restore_value; }
  void set_resend(bool resend) { this->resend_ = resend; }

  void send_state(float value);

  void handle_update(uint16_t register_id, const uint8_t *data) override;
  void handle_error(uint16_t register_id, const uint8_t *data) override;
  void handle_connected() override;
  void handle_timeout() override;
  void handle_resend() override;
  void resend_state() override;

 protected:
  HuaweiR4850Component *parent_{nullptr};
  uint16_t register_id_{0};
  std::optional<float> last_state_{};
  bool restore_value_{false};
  bool resend_{false};

  void control(float value) override;
  float decode_(const uint8_t *data) const;

  ESPPreferenceObject pref_;
};

}  // namespace esphome::huawei_r4850
