#pragma once
namespace esphome {
namespace binary_sensor {
class BinarySensor {
 public:
  void publish_state(bool next) {
    state = next;
    has = true;
  }
  bool has_state() const { return has; }
  bool state = false;
  bool has = false;
};
}  // namespace binary_sensor
}  // namespace esphome
