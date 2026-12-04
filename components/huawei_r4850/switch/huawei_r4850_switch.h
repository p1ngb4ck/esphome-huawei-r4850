#pragma once

#include "../huawei_r4850.h"

#include <optional>

#include "esphome/core/component.h"
#include "esphome/components/switch/switch.h"

namespace esphome::huawei_r4850 {

class HuaweiR4850Switch final : public switch_::Switch, public Component, public HuaweiR4850Input {
 public:
  void setup() override;

  void set_parent(HuaweiR4850Component *parent, uint16_t register_id) {
    this->parent_ = parent;
    this->register_id_ = register_id;
  }
  void set_resend(bool resend) { this->resend_ = resend; }

  void handle_update(uint16_t register_id, const uint8_t *data) override;
  void handle_error(uint16_t register_id, const uint8_t *data) override {}
  void handle_connected() override;
  void handle_timeout() override {}
  void handle_resend() override;
  void resend_state() override;

 protected:
  HuaweiR4850Component *parent_{nullptr};
  uint16_t register_id_{0};
  std::optional<bool> last_state_{};
  bool resend_{false};

  void send_state_(bool state);

  void write_state(bool state) override;
  bool assumed_state() override { return true; }
};

}  // namespace esphome::huawei_r4850
