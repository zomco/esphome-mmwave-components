"""Host regression for the LD2453 C++ frame parser (requires clang++ or g++).

Covers the in-repo protocol example, a legal empty frame, a rejected tail,
an on-axis occupied target, and a resolution-only slot that must not become
a live (0, 0) target. No serial port and no hardware.
"""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def compiler():
    return shutil.which("clang++") or shutil.which("g++")


class LD2453ProtocolTest(unittest.TestCase):
    @unittest.skipUnless(compiler(), "clang++ or g++ required")
    def test_wire_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            stubs = {
                "core/component.h": """
#pragma once
#include <cstdint>
#include <cstdlib>
namespace esphome {
inline uint32_t now = 1000;
inline uint32_t millis() { return now; }
inline void delay(uint32_t ms) { now += ms; }
namespace setup_priority { constexpr float DATA = 600; }
class Component { public: virtual void setup() {} virtual void loop() {}
virtual void dump_config() {} virtual float get_setup_priority() const { return 0; } };
}
""",
                "core/log.h": """
#pragma once
#include <cstdio>
#include <string>
inline std::string logs;
#define ESP_LOGD(tag, fmt, ...) do { char b[1024]; snprintf(b, sizeof(b), fmt, ##__VA_ARGS__); logs += std::string(b) + "\\n"; } while (0)
#define ESP_LOGI ESP_LOGD
#define ESP_LOGW ESP_LOGD
#define ESP_LOGE ESP_LOGD
#define ESP_LOGV ESP_LOGD
#define ESP_LOGCONFIG ESP_LOGD
#define LOG_SENSOR(...)
#define LOG_BINARY_SENSOR(...)
""",
                "components/uart/uart.h": """
#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
namespace esphome::uart { class UARTDevice { public:
int available() { return 0; } uint8_t read() { return 0; }
std::vector<uint8_t> tx;
void write_byte(uint8_t b) { tx.push_back(b); }
void write_array(const uint8_t *p, size_t n) { tx.insert(tx.end(), p, p + n); }
void write_str(const char *) {}
}; }
""",
                "components/sensor/sensor.h": """
#pragma once
#include <cmath>
namespace esphome::sensor { class Sensor { public:
float state = 0; bool known = false;
bool has_state() const { return known; }
void publish_state(float v) { state = v; known = true; } }; }
""",
                "components/binary_sensor/binary_sensor.h": """
#pragma once
namespace esphome::binary_sensor { class BinarySensor { public:
bool state = false; bool known = false;
bool has_state() const { return known; }
void publish_state(bool v) { state = v; known = true; } }; }
""",
                "components/text_sensor/text_sensor.h": """
#pragma once
#include <string>
namespace esphome::text_sensor { class TextSensor { public:
std::string last; int publishes = 0;
void publish_state(const std::string &v) { last = v; publishes++; } }; }
""",
            }
            for name, content in stubs.items():
                path = root / "esphome" / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(content, encoding="utf-8")
            source = root / "test.cpp"
            source.write_text(r'''
#include "ld2453.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>
using namespace esphome;

static mwcp_host::MwcpSample last_sample;
static int sample_count = 0;
static void on_sample(const mwcp_host::MwcpSample &sample, void *) {
  last_sample = sample;
  sample_count++;
}

class Radar : public ld2453::LD2453Component {
 public:
  Radar() {
    set_presence_sensor(&presence);
    set_target_frame_sensor(&frame);
    set_target_x_sensor(0, &x);
    set_target_y_sensor(0, &y);
    set_target_speed_sensor(0, &speed);
    set_target_resolution_sensor(0, &resolution);
    mwcp_set_observer(on_sample, nullptr);
  }
  void feed(const std::vector<uint8_t> &bytes) {
    for (uint8_t b : bytes) process_byte_(b);
  }
  void stale() { check_stale_(); }
  void presence_tick() { update_presence_(); }
  binary_sensor::BinarySensor presence;
  text_sensor::TextSensor frame;
  sensor::Sensor x, y, speed, resolution;
};

static std::vector<uint8_t> frame_with(const uint8_t slot0[8]) {
  std::vector<uint8_t> b{0xAA, 0xFF, 0x03, 0x00};
  b.insert(b.end(), slot0, slot0 + 8);
  b.insert(b.end(), 16, 0x00);
  b.push_back(0x55);
  b.push_back(0xCC);
  return b;
}

static void near(float got, float want) {
  assert(std::isfinite(got));
  assert(std::fabs(got - want) < 0.05f);
}

int main() {
  assert(std::string(ld2453::LD2453Component().mwcp_configured_model()) == "ld2453");
  assert(std::string(ld2453::LD2453Component().mwcp_dimension()) == "2D");
  assert(ld2453::LD2453Component().mwcp_max_targets() == 3);

  // Official protocol example: one occupied target, two all-zero slots.
  {
    Radar r;
    const uint8_t slot[] = {0x0E, 0x03, 0xB1, 0x86, 0x10, 0x00, 0x40, 0x01};
    r.feed(frame_with(slot));
    assert(sample_count == 1);
    assert(last_sample.has_presence && last_sample.presence);
    assert(last_sample.target_count == 1);
    assert(last_sample.targets[0].slot == 0);
    assert(last_sample.targets[0].xy);
    near(last_sample.targets[0].local_x_cm, -78.2f);
    near(last_sample.targets[0].local_y_cm, 171.3f);
    assert(last_sample.targets[0].has_speed);
    near(last_sample.targets[0].speed_cm_s, -16.f);
    assert(last_sample.has_distance);
    assert(last_sample.distance_cm == 188);
    near(r.x.state, -78.2f);
    near(r.y.state, 171.3f);
    near(r.speed.state, -16.f);
    near(r.resolution.state, 320.f);
    assert(r.presence.state);
    assert(r.frame.last.find("[-78.2,171.3,-16]") != std::string::npos);
  }

  // Legal unoccupied frame: all three slots zero. Presence is explicitly false.
  {
    int before = sample_count;
    Radar r;
    const uint8_t slot[8] = {};
    r.feed(frame_with(slot));
    assert(sample_count == before + 1);
    assert(last_sample.has_presence && !last_sample.presence);
    assert(last_sample.target_count == 0);
    assert(!last_sample.has_distance);
    assert(std::isnan(r.x.state));
    assert(r.frame.last.find("\"t\":[]") != std::string::npos);
    assert(!r.presence.state);
  }

  // A broken tail is not a frame and must not invent unoccupied or zero.
  {
    int before = sample_count;
    Radar r;
    std::vector<uint8_t> bad{0xAA, 0xFF, 0x03, 0x00};
    bad.insert(bad.end(), 24, 0x00);
    bad.push_back(0x55);
    bad.push_back(0x00);
    r.feed(bad);
    r.feed(std::vector<uint8_t>(12, 0xAA));
    assert(sample_count == before);
    assert(!r.x.has_state());
    assert(!r.presence.has_state());
    assert(r.frame.publishes == 0);
  }

  // On-axis occupied target: x is zero, y is not. Resolution may be zero.
  {
    Radar r;
    const uint8_t slot[] = {0x00, 0x00, 0xE8, 0x83, 0x00, 0x00, 0x00, 0x00};
    r.feed(frame_with(slot));
    assert(last_sample.presence);
    assert(last_sample.target_count == 1);
    near(last_sample.targets[0].local_x_cm, 0.f);
    near(last_sample.targets[0].local_y_cm, 100.f);
    assert(r.frame.last.find("[0.0,100.0,0]") != std::string::npos);
    near(r.x.state, 0.f);
    near(r.y.state, 100.f);
  }

  // The other axis: y is zero, x is not. It stays a target.
  {
    Radar r;
    const uint8_t slot[] = {0xE8, 0x83, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    r.feed(frame_with(slot));
    assert(last_sample.presence);
    assert(last_sample.target_count == 1);
    near(last_sample.targets[0].local_x_cm, 100.f);
    near(last_sample.targets[0].local_y_cm, 0.f);
    assert(r.frame.last.find("[100.0,0.0,0]") != std::string::npos);
    near(r.x.state, 100.f);
    near(r.y.state, 0.f);
  }

  // Resolution-only slot is not a live (0,0) target.
  {
    Radar r;
    const uint8_t slot[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x01};
    r.feed(frame_with(slot));
    assert(last_sample.has_presence && !last_sample.presence);
    assert(last_sample.target_count == 0);
    assert(std::isnan(r.x.state));
    assert(std::isnan(r.resolution.state));
    assert(r.frame.last.find("0.0,0.0") == std::string::npos);
    assert(r.frame.last.find("\"t\":[]") != std::string::npos);
  }

  // Fresh sample, then a one-second gap clears coordinates without a new sample.
  // Presence stays until its own hysteresis, then becomes false.
  {
    Radar r;
    const uint8_t slot[] = {0x0E, 0x03, 0xB1, 0x86, 0x10, 0x00, 0x40, 0x01};
    r.feed(frame_with(slot));
    int seen = sample_count;
    now = 2001;
    r.stale();
    r.presence_tick();
    assert(sample_count == seen);
    assert(std::isnan(r.x.state));
    assert(r.presence.state);
    now = 2501;
    r.presence_tick();
    assert(!r.presence.state);
    assert(sample_count == seen);
  }

  // Query-tracking ACK uses the sent command word OR 0x0100.
  {
    logs.clear();
    Radar r;
    const uint8_t ack[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x06, 0x00, 0x91, 0x01, 0x00, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01};
    r.feed(std::vector<uint8_t>(ack, ack + sizeof(ack)));
    assert(logs.find("Single Target") != std::string::npos);
  }
  return 0;
}
''', encoding="utf-8")
            binary = root / "test.exe"
            component = ROOT / "components" / "ld2453"
            host = ROOT / "components" / "mmwave_host"
            cmd = [compiler(), "-std=c++17", "-Wall", "-Wextra", "-D_USE_MATH_DEFINES",
                   "-static-libgcc", "-static-libstdc++",
                   "-I", str(root), "-I", str(component), "-I", str(host),
                   str(source), str(component / "ld2453.cpp"), "-o", str(binary)]
            subprocess.run(cmd, check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
