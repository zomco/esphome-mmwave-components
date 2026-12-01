"""Host regression tests for LD2410B UART parsing -> MwcpHost observer -> MWCP telemetry."""
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _compiler() -> str | None:
    return shutil.which("g++") or shutil.which("clang++")


class LD2410BProtocolTest(unittest.TestCase):
    @unittest.skipUnless(_compiler(), "C++ compiler required for native LD2410B host test")
    def test_production_uart_to_telemetry_pipeline(self):
        compiler = _compiler()
        assert compiler is not None
        with tempfile.TemporaryDirectory() as tmp:
            root = pathlib.Path(tmp)
            stubs = {
                "core/component.h": """
#pragma once
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include <cmath>
#include <cstdint>
#include <cstdlib>
using std::strtol;
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
namespace esphome {
inline uint32_t now_ms = 1000;
inline uint32_t millis() { return now_ms; }
namespace setup_priority { constexpr float DATA = 600; }
class Component {
 public:
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0; }
};
}
""",
                "core/log.h": """
#pragma once
#define ESP_LOGD(...)
#define ESP_LOGI(...)
#define ESP_LOGW(...)
#define ESP_LOGE(...)
#define ESP_LOGV(...)
#define ESP_LOGCONFIG(...)
#define LOG_SENSOR(...)
#define LOG_BINARY_SENSOR(...)
#define LOG_TEXT_SENSOR(...)
""",
                "components/uart/uart.h": """
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>
namespace esphome::uart {
class UARTDevice {
 public:
  std::vector<uint8_t> rx;
  size_t rx_pos = 0;
  std::vector<uint8_t> tx;
  void push_rx(const std::vector<uint8_t> &bytes) { rx.insert(rx.end(), bytes.begin(), bytes.end()); }
  size_t available() const { return rx_pos < rx.size() ? rx.size() - rx_pos : 0; }
  uint8_t read() { return rx_pos < rx.size() ? rx[rx_pos++] : 0; }
  bool read_array(uint8_t *dst, size_t len) {
    if (available() < len) return false;
    std::memcpy(dst, rx.data() + rx_pos, len);
    rx_pos += len;
    return true;
  }
  void write_byte(uint8_t b) { tx.push_back(b); }
  void write_array(const uint8_t *p, size_t n) { tx.insert(tx.end(), p, p + n); }
};
}
""",
                "components/sensor/sensor.h": """
#pragma once
namespace esphome::sensor {
class Sensor {
 public:
  bool has = false;
  float state = 0;
  bool has_state() const { return has; }
  void publish_state(float v) { has = true; state = v; }
};
}
""",
                "components/binary_sensor/binary_sensor.h": """
#pragma once
namespace esphome::binary_sensor {
class BinarySensor {
 public:
  bool has = false;
  bool state = false;
  bool has_state() const { return has; }
  void publish_state(bool v) { has = true; state = v; }
};
}
""",
                "components/text_sensor/text_sensor.h": """
#pragma once
#include <string>
namespace esphome::text_sensor {
class TextSensor {
 public:
  std::string state;
  void publish_state(const std::string &v) { state = v; }
};
}
""",
            }
            for name, content in stubs.items():
                path = root / "esphome" / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(content, encoding="utf-8")

            test_cpp = root / "test_ld2410b_host.cpp"
            test_cpp.write_text(
                r'''
#include "ld2410b.h"
#include "mwcp_service.h"

#include <cassert>
#include <cstring>
#include <string>
#include <vector>

using namespace esphome;

namespace {

struct HostBridge {
  mwcp_host::RadarView radar_view{};
  mwcp_host::Service service{};
};

void rpc(mwcp_host::Service &svc, uint32_t session, uint32_t req, uint16_t code, const char *json, char *out,
         size_t cap, uint32_t *out_session) {
  const bool ok = svc.handle(now_ms, session, req, code, reinterpret_cast<const uint8_t *>(json), std::strlen(json),
                             out, cap, out_session);
  assert(ok);
}

std::string next_telemetry(mwcp_host::Service &svc) {
  char buf[2048]{};
  uint16_t code = 0;
  while (svc.next_event(buf, sizeof(buf), &code)) {
    if (code == 0x8001) return std::string(buf);
  }
  return "";
}

std::vector<uint8_t> make_basic_frame(uint8_t target_state, uint16_t mov_cm, uint8_t mov_e, uint16_t still_cm,
                                      uint8_t still_e, uint16_t detect_cm) {
  return {
      0xF4, 0xF3, 0xF2, 0xF1,
      0x0D, 0x00,
      0x02, 0xAA,
      target_state,
      static_cast<uint8_t>(mov_cm & 0xFF), static_cast<uint8_t>(mov_cm >> 8),
      mov_e,
      static_cast<uint8_t>(still_cm & 0xFF), static_cast<uint8_t>(still_cm >> 8),
      still_e,
      static_cast<uint8_t>(detect_cm & 0xFF), static_cast<uint8_t>(detect_cm >> 8),
      0x55, 0x00,
      0xF8, 0xF7, 0xF6, 0xF5,
  };
}

}  // namespace

int main() {
  ld2410b::LD2410BComponent radar;
  binary_sensor::BinarySensor presence;
  sensor::Sensor target_state;
  sensor::Sensor detect_dist;
  sensor::Sensor light;
  binary_sensor::BinarySensor out_pin;
  radar.set_presence_sensor(&presence);
  radar.set_target_state_sensor(&target_state);
  radar.set_detection_distance_sensor(&detect_dist);
  radar.set_light_sensor(&light);
  radar.set_out_pin_sensor(&out_pin);
  assert(std::strcmp(radar.mwcp_configured_model(), "ld2410b") == 0);
  assert(std::strcmp(radar.mwcp_dimension(), "1D") == 0);
  assert(radar.mwcp_max_targets() == 1);

  HostBridge bridge;
  mwcp_host::Identity id{};
  id.device_id = "ld2410b-test";
  id.configured_model = radar.mwcp_configured_model();
  id.dimension = radar.mwcp_dimension();
  id.firmware_version = "v0.0.0-local.20261201";
  id.git_sha = "94678deba32e42c08715e28446c86bba71421180";
  id.release_channel = "development";
  id.build_profile = "ld2410b-local-candidate";
  id.cap_revision = "mwcp-cap-2";
  id.max_targets = radar.mwcp_max_targets();
  id.features = radar.mwcp_features();
  bridge.service.begin(id, "0123456789abcdef0123456789abcdef");
  bridge.service.set_radar(&bridge.radar_view);

  // Mirror components/mmwave_host/mmwave_host.cpp:393-407 observer bridge verbatim.
  radar.mwcp_set_observer(
      [](const mwcp_host::MwcpSample &sample, void *user) {
        auto *ctx = static_cast<HostBridge *>(user);
        mwcp_host::apply_frame(ctx->radar_view, sample);
        ctx->service.note_observation();
      },
      &bridge);

  char resp[4096]{};
  uint32_t sid = 0;
  rpc(bridge.service, 0, 1, 0x0001,
      "{\"client\":{\"name\":\"test\",\"version\":\"1\"},\"nonce\":\"0123456789abcdef0123456789abcdef\","
      "\"protocol\":{\"major\":1,\"minor_max\":0},\"max_payload\":4096}",
      resp, sizeof(resp), &sid);
  rpc(bridge.service, sid, 2, 0x0030, "{\"streams\":[{\"id\":\"telemetry\",\"max_rate_hz\":10}]}", resp,
      sizeof(resp), &sid);

  // 1. Pre-frame / no UART RX: radar_frames stays 0, source_seq stays 0, presence unknown.
  radar.loop();
  rpc(bridge.service, sid, 3, 0x0012, "{}", resp, sizeof(resp), &sid);
  assert(std::strstr(resp, "\"radar_link\":\"waiting\"") != nullptr);
  assert(std::strstr(resp, "\"radar_frames\":0") != nullptr);
  assert(std::strstr(resp, "\"last_radar_frame_ms\":null") != nullptr);
  bridge.service.poll(now_ms);
  std::string t0 = next_telemetry(bridge.service);
  assert(!t0.empty());
  assert(t0.find("\"source_seq\":0,") != std::string::npos);
  assert(t0.find("\"presence\":{\"value\":null,\"quality\":\"unknown\",\"sample_ms\":null}") != std::string::npos);
  assert(t0.find("\"distance.cm\":{\"value\":null,\"quality\":\"unknown\",\"sample_ms\":null}") != std::string::npos);

  // Negative check: elapsed time with zero UART frames must NOT fabricate source_seq.
  now_ms += 1500;
  radar.loop();
  bridge.service.poll(now_ms);
  std::string t_idle = next_telemetry(bridge.service);
  assert(!t_idle.empty());
  assert(t_idle.find("\"source_seq\":0,") != std::string::npos);
  assert(bridge.radar_view.frames == 0);

  // 2. Official LD2410B protocol manual 2.3.2 basic frame + live target basic frame (57 cm).
  now_ms += 200;
  // Manual p.20 basic report example: F4 F3 F2 F1 0D 00 02 AA 02 51 00 00 00 00 3B 00 00 55 00 F8 F7 F6 F5
  radar.push_rx({0xF4, 0xF3, 0xF2, 0xF1, 0x0D, 0x00, 0x02, 0xAA, 0x02, 0x51, 0x00, 0x00,
                 0x00, 0x00, 0x3B, 0x00, 0x00, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5});
  radar.loop();
  assert(bridge.radar_view.frames == 1);
  assert(bridge.radar_view.source_seq == 1);

  now_ms += 150;
  radar.push_rx(make_basic_frame(0x03, 57, 60, 57, 45, 57));
  radar.loop();
  assert(bridge.radar_view.frames == 2);
  assert(bridge.radar_view.source_seq == 2);
  assert(presence.state);
  assert(detect_dist.state == 57.0f);
  rpc(bridge.service, sid, 4, 0x0012, "{}", resp, sizeof(resp), &sid);
  assert(std::strstr(resp, "\"radar_link\":\"healthy\"") != nullptr);
  assert(std::strstr(resp, "\"radar_frames\":2") != nullptr);
  bridge.service.poll(now_ms);
  std::string t_target = next_telemetry(bridge.service);
  assert(t_target.find("\"source_seq\":2,") != std::string::npos);
  assert(t_target.find("\"presence\":{\"value\":true,\"quality\":\"valid\",") != std::string::npos);
  assert(t_target.find("\"distance.cm\":{\"value\":57,\"quality\":\"valid\",") != std::string::npos);
  assert(t_target.find("\"motion.state\":{\"value\":3,\"quality\":\"valid\",") != std::string::npos);
  assert(t_target.find("\"targets_quality\":\"valid\"") != std::string::npos);
  assert(t_target.find("\"range_cm\":57") != std::string::npos);

  // 3. Engineering frame (Table 15, 45 bytes, 145 cm = 0x0091) WITH [04 03 02 01] payload collision bytes.
  now_ms += 150;
  radar.push_rx({
      0xF4, 0xF3, 0xF2, 0xF1, 0x23, 0x00, 0x01, 0xAA,
      0x01, 0x91, 0x00, 0x50, 0x00, 0x00, 0x10, 0x91, 0x00,
      0x08, 0x08,
      // Moving gates 0..8 containing [04, 03, 02, 01] matching CMD_FRAME_FOOTER!
      0x30, 0x20, 0x04, 0x03, 0x02, 0x01, 0x05, 0x06, 0x07,
      // Still gates 0..8
      0x00, 0x00, 0x15, 0x10, 0x08, 0x04, 0x02, 0x01, 0x00,
      0x60, 0x01,
      0x55, 0x00,
      0xF8, 0xF7, 0xF6, 0xF5,
  });
  radar.loop();
  assert(bridge.radar_view.frames == 3);
  assert(bridge.radar_view.source_seq == 3);
  assert(detect_dist.state == 145.0f);
  assert(light.state == 96.0f);
  assert(out_pin.state);
  bridge.service.poll(now_ms);
  std::string t_eng = next_telemetry(bridge.service);
  assert(t_eng.find("\"source_seq\":3,") != std::string::npos);
  assert(t_eng.find("\"distance.cm\":{\"value\":145,\"quality\":\"valid\",") != std::string::npos);
  assert(t_eng.find("\"range_cm\":145") != std::string::npos);

  // 4. Valid absence frame (target_state=0x00): advances source_seq to 4 and clears distance to unknown.
  now_ms += 150;
  radar.push_rx(make_basic_frame(0x00, 0, 0, 0, 0, 0));
  radar.loop();
  assert(bridge.radar_view.frames == 4);
  assert(bridge.radar_view.source_seq == 4);
  assert(!presence.state);
  bridge.service.poll(now_ms);
  std::string t_clear = next_telemetry(bridge.service);
  assert(t_clear.find("\"source_seq\":4,") != std::string::npos);
  assert(t_clear.find("\"presence\":{\"value\":false,\"quality\":\"valid\",") != std::string::npos);
  assert(t_clear.find("\"targets_quality\":\"unsupported\",\"targets_ms\":null,\"targets\":null") != std::string::npos);
  assert(t_clear.find("\"distance.cm\":{\"value\":null,\"quality\":\"unknown\",\"sample_ms\":null}") != std::string::npos);

  // 5. Negative controls: truncated frame, invalid data_type, and stale UART gap must NOT advance source_seq.
  now_ms += 150;
  // Truncated (14 bytes) even with header+tail+footer must be dropped.
  radar.push_rx({0xF4, 0xF3, 0xF2, 0xF1, 0x04, 0x00, 0x02, 0xAA, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5});
  // Unsupported data_type (0x03) with full length must be dropped.
  std::vector<uint8_t> bad_type = make_basic_frame(0x01, 50, 50, 0, 0, 50);
  bad_type[6] = 0x03;
  radar.push_rx(bad_type);
  radar.loop();
  assert(bridge.radar_view.frames == 4);
  assert(bridge.radar_view.source_seq == 4);

  // Wait beyond stale thresholds (UART stale 1000ms + MWCP status stale 2000ms).
  now_ms += 3000;
  radar.loop();
  rpc(bridge.service, sid, 5, 0x0012, "{}", resp, sizeof(resp), &sid);
  assert(std::strstr(resp, "\"radar_link\":\"stale\"") != nullptr);
  assert(std::strstr(resp, "\"radar_frames\":4") != nullptr);
  bridge.service.poll(now_ms);
  std::string t_stale = next_telemetry(bridge.service);
  assert(t_stale.find("\"source_seq\":4,") != std::string::npos);
  return 0;
}
''',
                encoding="utf-8",
            )
            exe = root / "test_ld2410b_host.exe"
            ld2410b_dir = ROOT / "components" / "ld2410b"
            host_dir = ROOT / "components" / "mmwave_host"
            proto_dir = ROOT / "protocol" / "cpp"
            cmd = [
                compiler,
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-I",
                str(root),
                "-I",
                str(ld2410b_dir),
                "-I",
                str(host_dir),
                "-I",
                str(proto_dir),
                str(test_cpp),
                str(ld2410b_dir / "ld2410b.cpp"),
                str(host_dir / "mwcp_service.cpp"),
                str(proto_dir / "mwcp_codec.cpp"),
                str(proto_dir / "mwcp_json.cpp"),
                "-o",
                str(exe),
            ]
            subprocess.run(cmd, check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
