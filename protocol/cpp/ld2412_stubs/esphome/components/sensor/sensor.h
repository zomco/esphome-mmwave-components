#pragma once
#include <cmath>
namespace esphome {
namespace sensor {
class Sensor {
 public:
  void publish_state(float next) {
    state = next;
    has = true;
  }
  bool has_state() const { return has && std::isfinite(state); }
  float state = 0;
  bool has = false;
};
}  // namespace sensor
}  // namespace esphome
