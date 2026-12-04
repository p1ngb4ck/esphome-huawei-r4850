#include "huawei_r4850_switch.h"

namespace esphome::huawei_r4850 {

void HuaweiR4850Switch::setup() {
  auto initial_state = this->get_initial_state_with_restore_mode();
  if (initial_state.has_value())
    this->last_state_ = initial_state.value() != this->is_inverted();
}

void HuaweiR4850Switch::write_state(bool state) {
  this->last_state_ = state;
  this->send_state_(state);
}

void HuaweiR4850Switch::send_state_(bool state) {
  this->parent_->set_value(this->register_id_,
                           RegisterValue{0x00, static_cast<uint8_t>(state ? 0x01 : 0x00), 0x00, 0x00, 0x00, 0x00});
}

void HuaweiR4850Switch::resend_state() {
  if (this->last_state_.has_value())
    this->send_state_(this->last_state_.value());
}

void HuaweiR4850Switch::handle_resend() {
  if (this->resend_)
    this->resend_state();
}

void HuaweiR4850Switch::handle_connected() { this->resend_state(); }

void HuaweiR4850Switch::handle_update(uint16_t register_id, const uint8_t *data) {
  if (register_id != this->register_id_)
    return;
  this->publish_state(data[1] != 0);
}

}  // namespace esphome::huawei_r4850
