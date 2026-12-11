#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>
namespace esphome {
namespace uart {
class UARTDevice {
 public:
  void write_array(const uint8_t *data, size_t len) { tx.insert(tx.end(), data, data + len); }
  size_t available() { return rx.size(); }
  bool read_array(uint8_t *data, size_t len) {
    if (len > rx.size())
      return false;
    // Test hook: lets a test advance the clock while bytes are read, which is
    // what the real driver does when it waits for the rest of a frame.
    if (on_read)
      on_read();
    std::copy(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(len), data);
    rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(len));
    return true;
  }
  bool read_byte(uint8_t *data) { return this->read_array(data, 1); }
  int read() {
    uint8_t data;
    if (!this->read_byte(&data))
      return -1;
    return data;
  }
  std::vector<uint8_t> tx;
  std::vector<uint8_t> rx;
  std::function<void()> on_read;
};
}  // namespace uart
}  // namespace esphome
