#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/macros.h"
#include "esphome/core/version.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#include "esphome/components/canbus/canbus.h"

namespace esphome::huawei_r4850 {

static constexpr size_t R48XX_VALUE_LENGTH = 6;
using RegisterValue = std::array<uint8_t, R48XX_VALUE_LENGTH>;

class HuaweiR4850Input {
 public:
  virtual void handle_update(uint16_t register_id, const uint8_t *data) = 0;
  virtual void handle_error(uint16_t register_id, const uint8_t *data) = 0;
  virtual void handle_connected() = 0;
  virtual void handle_timeout() = 0;
  virtual void handle_resend() = 0;
  virtual void resend_state() = 0;
};

enum class R4850InitStatus : uint8_t {
  NegotiatingAddress,
  AddressConflict,
  Init,
  GetAddressBySlot,
  WaitForUnsolicited,
  GetElabel,
  GetInfo,
  Ready,
};

class HuaweiR4850Component final : public PollingComponent {
#ifdef USE_SENSOR
  SUB_SENSOR(operating_hours)
  SUB_SENSOR(input_voltage)
  SUB_SENSOR(input_frequency)
  SUB_SENSOR(input_current)
  SUB_SENSOR(input_power)
  SUB_SENSOR(input_temp)
  SUB_SENSOR(efficiency)
  SUB_SENSOR(output_voltage)
  SUB_SENSOR(output_current)
  SUB_SENSOR(output_current_setpoint)
  SUB_SENSOR(output_power)
  SUB_SENSOR(output_temp)
#endif

#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(board_type)
  SUB_TEXT_SENSOR(serial_number)
  SUB_TEXT_SENSOR(item)
  SUB_TEXT_SENSOR(model)
#endif

#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(canbus_connectivity)
  SUB_BINARY_SENSOR(ac_present)
#endif

 public:
  explicit HuaweiR4850Component(canbus::Canbus *canbus) : canbus_(canbus) {}
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;

  const char *get_addr_log_str() const { return this->addr_log_str_; }

  void set_value(uint16_t register_id, const RegisterValue &data);
  void set_value(uint16_t register_id, const std::vector<uint8_t> &data);

#ifdef USE_SENSOR
  void set_fan_duty_cycle_min_sensor(sensor::Sensor *fan_duty_cycle_min_sensor) {
    this->fan_duty_cycle_min_sensor_ = fan_duty_cycle_min_sensor;
    this->needs_fan_status_ = true;
  }
  void set_fan_duty_cycle_target_sensor(sensor::Sensor *fan_duty_cycle_target_sensor) {
    this->fan_duty_cycle_target_sensor_ = fan_duty_cycle_target_sensor;
    this->needs_fan_status_ = true;
  }
  void set_fan_rpm_sensor(sensor::Sensor *fan_rpm_sensor) {
    this->fan_rpm_sensor_ = fan_rpm_sensor;
    this->needs_fan_status_ = true;
  }
#endif

  void register_input(HuaweiR4850Input *input) { this->registered_inputs_.push_back(input); }

  void set_psu_address(uint8_t value) { this->psu_addr_ = value; }
  void set_psu_slot_id(uint16_t value) { this->psu_slot_id_ = value; }
  void set_connection_timeout(uint32_t timeout) { this->connection_timeout_ = timeout; }

  std::optional<float> get_psu_nominal_current() const { return this->psu_nominal_current_; }
  bool is_ready() const { return this->init_status_ == R4850InitStatus::Ready; }

  void set_resend_interval(uint32_t interval);
  void resend_inputs(bool force = false);
  void send_input(uint8_t num_input);

  template<typename F> void add_on_connected_callback(F &&callback) {
    this->connected_callbacks_.add(std::forward<F>(callback));
  }
  template<typename F> void add_on_disconnected_callback(F &&callback) {
    this->disconnected_callbacks_.add(std::forward<F>(callback));
  }

 protected:
  canbus::Canbus *canbus_;
  std::optional<uint8_t> psu_addr_{};
  std::optional<uint16_t> psu_slot_id_{};
  char addr_log_str_[16]{};

  uint32_t connection_timeout_{1000};
  uint32_t last_renegotiation_message_{0};
  uint32_t last_init_request_{0};
  uint32_t last_unsolicited_message_{0};

  R4850InitStatus init_status_{R4850InitStatus::Init};
  bool psu_connected_{false};
  bool needs_fan_status_{false};
  bool has_received_elabel_response_{false};
  bool has_received_info_response_{false};

  std::string raw_elabel_response_;
  std::optional<float> psu_nominal_current_{};

  std::vector<HuaweiR4850Input *> registered_inputs_{};
  CallbackManager<void()> connected_callbacks_{};
  CallbackManager<void()> disconnected_callbacks_{};

#ifdef USE_SENSOR
  void publish_sensor_state_(sensor::Sensor *sensor, float state) {
    if (sensor != nullptr)
      sensor->publish_state(state);
  }

  sensor::Sensor *fan_duty_cycle_min_sensor_{nullptr};
  sensor::Sensor *fan_duty_cycle_target_sensor_{nullptr};
  sensor::Sensor *fan_rpm_sensor_{nullptr};
#endif

#ifdef USE_TEXT_SENSOR
  void publish_sensor_state_(text_sensor::TextSensor *sensor, const char *state) {
    if (sensor != nullptr)
      sensor->publish_state(state);
  }
#endif

#ifdef USE_BINARY_SENSOR
  void publish_sensor_state_(binary_sensor::BinarySensor *sensor, bool state) {
    if (sensor != nullptr)
      sensor->publish_state(state);
  }
#endif

  void set_init_status_(R4850InitStatus init_status);
  void send_request_(uint8_t addr, uint8_t command, uint16_t register_id = 0);
  void handle_frame_(uint32_t can_id, bool extended_id, const uint8_t *message, uint8_t length);
  void handle_elabel_line_(const char *line, size_t length);

  void handle_psu_connectivity_(bool connected);
  void handle_status_update_(uint8_t error_type, uint16_t register_id, const uint8_t *data);
  void handle_control_update_(uint8_t error_type, uint16_t register_id, const uint8_t *data);
  void handle_elabel_(bool incomplete, const uint8_t *data);
  void handle_info_(bool incomplete, uint16_t register_id, const uint8_t *data);
  void handle_info_for_slot_id_(uint8_t psu_addr, const uint8_t *message);

  static uint32_t canid_pack_(uint8_t proto, uint8_t addr, uint8_t command, bool src_controller, bool incomplete);
  static void canid_unpack_(uint32_t can_id, uint8_t *proto, uint8_t *addr, uint8_t *command, bool *src_controller,
                            bool *incomplete);
};

template<typename... Ts> class ResendInputsAction final : public Action<Ts...>, public Parented<HuaweiR4850Component> {
 public:
  void play(const Ts &...x) override { this->parent_->resend_inputs(true); }
};

template<typename... Ts> class ResendInputAction final : public Action<Ts...>, public Parented<HuaweiR4850Input> {
 public:
  void play(const Ts &...x) override { this->parent_->resend_state(); }
};

template<typename... Ts> class IsReadyCondition final : public Condition<Ts...>, public Parented<HuaweiR4850Component> {
 public:
  bool check(const Ts &...x) override { return this->parent_->is_ready(); }
};

}  // namespace esphome::huawei_r4850
