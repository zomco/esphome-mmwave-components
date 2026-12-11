// Drives the production LD2412 parser. Distances come from protocol table 13,
// not from distance-gate centers.
#include "ld2412.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

namespace {
int failures = 0;

void expect(bool ok, const char *name) {
  if (!ok) {
    std::printf("FAIL %s\n", name);
    failures++;
  }
}

struct Capture {
  mwcp_host::RadarView view{};
  int samples = 0;
  bool saw_expired = false;
};

void on_sample(const mwcp_host::MwcpSample &sample, void *user) {
  auto *cap = static_cast<Capture *>(user);
  cap->samples++;
  if (sample.link_expired)
    cap->saw_expired = true;
  mwcp_host::apply_frame(cap->view, sample);
}

std::string hex_of(const uint8_t *data, size_t len) {
  static const char *digits = "0123456789ABCDEF";
  std::string out;
  for (size_t i = 0; i < len; i++) {
    if (i)
      out.push_back(' ');
    out.push_back(digits[data[i] >> 4]);
    out.push_back(digits[data[i] & 0x0F]);
  }
  return out;
}

const uint8_t kNormal[] = {0xF4, 0xF3, 0xF2, 0xF1, 0x0B, 0x00, 0x02, 0xAA, 0x02, 0x51, 0x00,
                           0x00, 0x00, 0x00, 0x3B, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5};
const uint8_t kEngineering[] = {
    0xF4, 0xF3, 0xF2, 0xF1, 0x2B, 0x00, 0x01, 0xAA, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0D, 0x0D, 0x00,
    0x03, 0x02, 0x01, 0x00, 0x00, 0x00, 0x00, 0x02, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x7E, 0x61,
    0x0D, 0x0F, 0x05, 0x05, 0x04, 0x02, 0x01, 0x02, 0x01, 0xE3, 0x00, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5};

void push_basic(esphome::ld2412::ld2412Component &radar, uint8_t state, uint16_t moving, uint8_t moving_energy,
                uint16_t still, uint8_t still_energy) {
  uint8_t frame[sizeof(kNormal)];
  std::memcpy(frame, kNormal, sizeof(frame));
  frame[8] = state;
  frame[9] = static_cast<uint8_t>(moving & 0xFF);
  frame[10] = static_cast<uint8_t>(moving >> 8);
  frame[11] = moving_energy;
  frame[12] = static_cast<uint8_t>(still & 0xFF);
  frame[13] = static_cast<uint8_t>(still >> 8);
  frame[14] = still_energy;
  radar.inject_mock_data(hex_of(frame, sizeof(frame)));
}
}  // namespace

int main() {
  expect(sizeof(kNormal) == 21, "normal example length");
  expect(sizeof(kEngineering) == 53, "engineering example length");
  expect(kEngineering[45] == 0xE3, "engineering light byte");

  esphome::ld2412::ld2412Component radar;
  esphome::sensor::Sensor moving;
  esphome::sensor::Sensor still;
  esphome::sensor::Sensor detection;
  esphome::sensor::Sensor light;
  esphome::sensor::Sensor room_x;
  esphome::sensor::Sensor room_y;
  esphome::sensor::Sensor room_z;
  esphome::binary_sensor::BinarySensor presence;
  radar.set_moving_distance_sensor(&moving);
  radar.set_stationary_distance_sensor(&still);
  radar.set_detection_distance_sensor(&detection);
  radar.set_light_sensor(&light);
  radar.set_room_x_sensor(&room_x);
  radar.set_room_y_sensor(&room_y);
  radar.set_room_z_sensor(&room_z);
  radar.set_presence_sensor(&presence);
  Capture cap;
  radar.mwcp_set_observer(on_sample, &cap);

  radar.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  expect(cap.view.has_presence && cap.view.presence, "normal presence");
  expect(cap.view.has_distance && cap.view.distance_cm == 81, "normal 81 cm");
  expect(cap.view.target_n == 1 && cap.view.targets[0].range && cap.view.targets[0].range_cm == 81, "normal target");
  expect(moving.state == 81.f && still.state == 0.f, "normal raw fields");
  expect(cap.view.moving_energy == 0 && cap.view.still_energy == 0x3B, "normal energy stays energy");

  const int after_normal = cap.samples;
  radar.inject_mock_data(hex_of(kEngineering, sizeof(kEngineering)));
  expect(cap.samples == after_normal + 1, "engineering frame accepted");
  expect(cap.view.has_presence && cap.view.presence, "engineering presence");
  expect(!cap.view.has_distance && cap.view.target_n == 0, "engineering zero cm is unknown");
  expect(moving.state == 0.f && still.state == 0.f, "engineering raw centimeters stay zero");
  expect(light.state == 227.f, "engineering light");
  expect(!std::isfinite(detection.state), "unknown detection is not 0 cm");

  push_basic(radar, 0x01, 200, 10, 0, 0);
  expect(cap.view.presence && cap.view.distance_cm == 200 && cap.view.motion_state == 0x01, "moving 200 cm");

  push_basic(radar, 0x02, 0, 0, 150, 20);
  expect(cap.view.presence && cap.view.distance_cm == 150 && cap.view.motion_state == 0x02, "stationary 150 cm");

  // A zero centimeter field is not a measurement, even with energy: the
  // published card treats 0 as an unusable distance for every 1-D model, and
  // the module cannot resolve a target that close. Presence stays and the
  // distance is unknown.
  push_basic(radar, 0x01, 0, 12, 0, 0);
  expect(cap.view.presence && !cap.view.has_distance && cap.view.target_n == 0,
         "zero centimeter with energy is unknown, not a target");
  expect(!std::isfinite(detection.state), "zero centimeter does not publish 0 cm");

  push_basic(radar, 0x00, 0, 0, 0, 0);
  expect(cap.view.has_presence && !cap.view.presence && !cap.view.has_distance && cap.view.target_n == 0,
         "absence clears the target");

  push_basic(radar, 0x04, 40, 10, 0, 0);
  expect(cap.view.has_presence && !cap.view.presence && cap.view.target_n == 0, "noise floor is not presence");

  // Protocol table 11: the byte after the 0x55 tail is reserved. The real
  // module puts other values there, and those frames carry the target.
  uint8_t reserved[sizeof(kNormal)];
  std::memcpy(reserved, kNormal, sizeof(reserved));
  reserved[16] = 0xF1;
  radar.inject_mock_data(hex_of(reserved, sizeof(reserved)));
  expect(cap.view.presence && cap.view.has_distance && cap.view.distance_cm == 81 && cap.view.target_n == 1,
         "reserved byte after the tail marker does not reject the frame");

  uint8_t broken[10];
  std::memcpy(broken, kNormal, sizeof(broken));
  std::string sticky = hex_of(broken, sizeof(broken)) + " " + hex_of(kNormal, sizeof(kNormal));
  radar.inject_mock_data(sticky);
  expect(cap.view.presence && cap.view.distance_cm == 81, "truncated prefix then a valid frame");

  std::string garbage = std::string("00 11 ") + hex_of(kNormal, sizeof(kNormal)) + " " + hex_of(kEngineering, sizeof(kEngineering));
  radar.inject_mock_data(garbage);
  expect(cap.view.presence && !cap.view.has_distance && cap.view.target_n == 0, "sticky second frame wins");

  // ── MM-C75-R1: an incomplete measurement frame is not a target ──
  // Protocol tables 11 and 13: the inner block carries the data type, the 0xAA
  // head, the seven target bytes, the 0x55 tail and one reserved byte. This
  // 17-byte frame has only seven inner bytes, and the parser used to read the
  // following footer bytes as a 120 cm distance.
  const uint8_t kShortFrame[] = {0xF4, 0xF3, 0xF2, 0xF1, 0x07, 0x00, 0x02, 0xAA, 0x01,
                                 0x78, 0x00, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5};
  expect(sizeof(kShortFrame) == 17, "review counterexample length");

  push_basic(radar, 0x02, 0, 0, 150, 20);
  const int before_short = cap.samples;
  radar.inject_mock_data(hex_of(kShortFrame, sizeof(kShortFrame)));
  expect(cap.samples == before_short, "incomplete frame produces no sample");
  expect(cap.view.presence && cap.view.has_distance && cap.view.distance_cm == 150 && cap.view.target_n == 1,
         "incomplete frame leaves the previous measurement untouched");
  expect(cap.view.distance_cm != 120, "incomplete frame does not publish 120 cm");

  // One byte short of the basic structure.
  const uint8_t kOneShort[] = {0xF4, 0xF3, 0xF2, 0xF1, 0x0A, 0x00, 0x02, 0xAA, 0x02, 0x51,
                               0x00, 0x00, 0x00, 0x00, 0x55, 0xF8, 0xF7, 0xF6, 0xF5};
  const int before_one_short = cap.samples;
  radar.inject_mock_data(hex_of(kOneShort, sizeof(kOneShort)));
  expect(cap.samples == before_one_short, "a basic frame one byte short produces no sample");

  // An unknown data type with the basic length is not a measurement either.
  uint8_t unknown_type[sizeof(kNormal)];
  std::memcpy(unknown_type, kNormal, sizeof(unknown_type));
  unknown_type[6] = 0x03;
  const int before_unknown = cap.samples;
  radar.inject_mock_data(hex_of(unknown_type, sizeof(unknown_type)));
  expect(cap.samples == before_unknown, "an unknown data type produces no sample");

  // Marker mismatches.
  uint8_t bad_head[sizeof(kNormal)];
  std::memcpy(bad_head, kNormal, sizeof(bad_head));
  bad_head[7] = 0xAB;
  const int before_head = cap.samples;
  radar.inject_mock_data(hex_of(bad_head, sizeof(bad_head)));
  expect(cap.samples == before_head, "a wrong head marker produces no sample");

  uint8_t bad_tail[sizeof(kNormal)];
  std::memcpy(bad_tail, kNormal, sizeof(bad_tail));
  bad_tail[15] = 0x54;
  const int before_tail = cap.samples;
  radar.inject_mock_data(hex_of(bad_tail, sizeof(bad_tail)));
  expect(cap.samples == before_tail, "a wrong tail marker produces no sample");

  // A legal frame right after a malformed one still parses.
  const int before_recover = cap.samples;
  std::string recover = hex_of(kShortFrame, sizeof(kShortFrame)) + " " + hex_of(kNormal, sizeof(kNormal));
  radar.inject_mock_data(recover);
  expect(cap.samples == before_recover + 1 && cap.view.distance_cm == 81 && cap.view.target_n == 1,
         "a legal frame after a malformed one still parses");

  // A valid distance followed by presence with an unknown distance: the derived
  // coordinates must express unknown, not keep the previous target and not zero.
  push_basic(radar, 0x02, 0, 0, 150, 20);
  expect(std::isfinite(room_y.state) && room_y.state == 150.f, "a valid distance publishes coordinates");
  push_basic(radar, 0x01, 0, 12, 0, 0);
  expect(cap.view.presence && !cap.view.has_distance && cap.view.target_n == 0,
         "presence with an unknown distance stays presence without a target");
  expect(!std::isfinite(room_x.state) && !std::isfinite(room_y.state) && !std::isfinite(room_z.state),
         "an unknown distance makes the derived coordinates unknown");
  push_basic(radar, 0x00, 0, 0, 0, 0);
  expect(cap.view.has_presence && !cap.view.presence && cap.view.target_n == 0,
         "a valid absence still clears presence and the target");

  // An invalid frame must not refresh the freshness of a valid measurement and
  // must not fake an absence.
  ld2412_test_millis() = 10000;
  esphome::ld2412::ld2412Component stale;
  Capture stale_cap;
  stale.mwcp_set_observer(on_sample, &stale_cap);
  stale.setup();
  stale.loop();
  stale.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  stale.inject_mock_data("reset");
  ld2412_test_millis() = 11500;
  stale.inject_mock_data(hex_of(kShortFrame, sizeof(kShortFrame)));
  stale.inject_mock_data("reset");
  ld2412_test_millis() = 11501;
  stale.loop();
  expect(stale_cap.saw_expired, "an invalid frame does not refresh the measurement freshness");
  expect(!stale_cap.view.has_presence && !stale_cap.view.has_distance && stale_cap.view.target_n == 0,
         "expiry after an invalid frame is unknown, not absence");

  ld2412_test_millis() = 1000;
  radar.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  radar.inject_mock_data("reset");
  radar.loop();
  ld2412_test_millis() = 2001;
  radar.loop();
  expect(cap.saw_expired && !cap.view.has_presence && !cap.view.has_distance && cap.view.target_n == 0,
         "uart timeout is not absence and drops the old target");
  expect(!presence.has_state() || presence.state, "uart timeout does not publish absence");
  expect(!std::isfinite(detection.state) && !std::isfinite(moving.state) && !std::isfinite(still.state),
         "uart timeout makes the numeric distance entities unknown");
  const int expired_samples = cap.samples;
  radar.loop();
  expect(cap.samples == expired_samples, "timeout is reported once");

  // A byte read a few milliseconds after the loop-start timestamp must not be
  // treated as a silent link. The unsigned difference used to underflow and
  // reported a false expiry on every such read.
  Capture late_cap;
  esphome::ld2412::ld2412Component late_read;
  late_read.mwcp_set_observer(on_sample, &late_cap);
  late_read.setup();
  ld2412_test_millis() = 5000;
  late_read.rx.assign(kNormal, kNormal + sizeof(kNormal));
  late_read.on_read = [] { ld2412_test_millis() += 3; };
  late_read.loop();
  expect(!late_cap.saw_expired, "a read after the loop start does not expire the link");
  expect(late_cap.view.has_presence && late_cap.view.presence && late_cap.view.distance_cm == 81,
         "the frame read in that loop still publishes presence and distance");
  late_read.on_read = nullptr;

  const uint8_t enable[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01};
  const uint8_t eng[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x62, 0x00, 0x04, 0x03, 0x02, 0x01};
  const uint8_t end[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01};

  // The default build sends no command while the module keeps reporting. A
  // dead link is the only case that writes, and that is the bounded recovery
  // tested below.
  ld2412_test_millis() = 30000;
  esphome::ld2412::ld2412Component quiet;
  quiet.setup();
  quiet.loop();
  quiet.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  quiet.inject_mock_data("reset");
  ld2412_test_millis() = 30300;
  quiet.loop();
  expect(quiet.tx.empty(), "default build sends no command while the module reports");

  // The session starts only once the module reports. A command sent before
  // the first data frame left the module in config mode with no data.
  esphome::ld2412::ld2412Component boot;
  boot.set_engineering_mode(true);
  boot.setup();
  ld2412_test_millis() = 10;
  boot.loop();
  expect(boot.tx.empty(), "no command before the module reports");
  boot.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  boot.loop();
  expect(boot.tx.size() == sizeof(enable) && std::memcmp(boot.tx.data(), enable, sizeof(enable)) == 0,
         "enable-config matches protocol 2.2.1");
  const uint8_t enable_ack[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x08, 0x00, 0xFF, 0x01,
                                0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01};
  boot.inject_mock_data(hex_of(enable_ack, sizeof(enable_ack)));
  boot.loop();
  expect(boot.tx.size() == sizeof(enable) + sizeof(eng) &&
             std::memcmp(boot.tx.data() + sizeof(enable), eng, sizeof(eng)) == 0,
         "engineering command waits for enable ACK");
  const uint8_t eng_ack[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0x62, 0x01, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01};
  boot.inject_mock_data(hex_of(eng_ack, sizeof(eng_ack)));
  boot.loop();
  expect(boot.tx.size() == sizeof(enable) + sizeof(eng) + sizeof(end) &&
             std::memcmp(boot.tx.data() + sizeof(enable) + sizeof(eng), end, sizeof(end)) == 0,
         "end-config has no command value");

  // A module that never reports still gets the session after the bounded wait.
  esphome::ld2412::ld2412Component late;
  late.set_engineering_mode(true);
  late.setup();
  ld2412_test_millis() = 100;
  late.loop();
  expect(late.tx.empty(), "still waiting for the module");
  ld2412_test_millis() = 100 + 5001;
  late.loop();
  expect(late.tx.size() == sizeof(enable) && std::memcmp(late.tx.data(), enable, sizeof(enable)) == 0,
         "enable-config after the ready timeout");

  // A refused enable ACK must not send engineering mode, and must still leave
  // config mode with end-config.
  esphome::ld2412::ld2412Component refused;
  refused.set_engineering_mode(true);
  refused.setup();
  ld2412_test_millis() = 20;
  refused.loop();
  refused.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  refused.loop();
  expect(refused.tx.size() == sizeof(enable) && std::memcmp(refused.tx.data(), enable, sizeof(enable)) == 0,
         "refused session sent enable-config");
  const uint8_t bad_ack[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x08, 0x00, 0xFF, 0x01,
                             0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01};
  refused.inject_mock_data(hex_of(bad_ack, sizeof(bad_ack)));
  const size_t before = refused.tx.size();
  refused.loop();
  expect(refused.tx.size() == before + sizeof(end) && std::memcmp(refused.tx.data() + before, end, sizeof(end)) == 0,
         "a failed session still sends end-config");
  expect(refused.tx.size() == sizeof(enable) + sizeof(end), "failed enable ACK does not send engineering mode");

  // A link that goes silent gets a bounded end-config recovery: a module left
  // in config mode reports nothing and end-config is the documented way out.
  ld2412_test_millis() = 100;
  esphome::ld2412::ld2412Component silent;
  silent.setup();
  silent.loop();
  silent.inject_mock_data(hex_of(kNormal, sizeof(kNormal)));
  silent.inject_mock_data("reset");
  ld2412_test_millis() = 200;
  silent.loop();
  const size_t before_recovery = silent.tx.size();
  for (int i = 1; i <= 4; i++) {
    ld2412_test_millis() = 200 + static_cast<uint32_t>(i) * 6000;
    silent.loop();
  }
  expect(silent.tx.size() == before_recovery + 3 * sizeof(end), "silent link sends end-config three times and stops");

  // A module that never reported since boot is silent since our own boot.
  ld2412_test_millis() = 100;
  esphome::ld2412::ld2412Component never;
  never.setup();
  never.loop();
  for (int i = 1; i <= 4; i++) {
    ld2412_test_millis() = 100 + static_cast<uint32_t>(i) * 6000;
    never.loop();
  }
  expect(never.tx.size() == 3 * sizeof(end), "a module that never reported also gets the bounded recovery");

  if (failures) {
    std::printf("%d failed\n", failures);
    return 1;
  }
  std::printf("ld2412 frame test passed\n");
  return 0;
}
