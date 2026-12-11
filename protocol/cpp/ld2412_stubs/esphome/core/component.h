#pragma once
#include <cstdint>
namespace esphome {
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
};
namespace setup_priority {
static constexpr float DATA = 0;
}
}  // namespace esphome
inline uint32_t &ld2412_test_millis() {
  static uint32_t now = 0;
  return now;
}
inline uint32_t millis() { return ld2412_test_millis(); }
