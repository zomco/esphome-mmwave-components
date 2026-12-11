#include "ld2412.h"

#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>

namespace esphome {
namespace ld2412 {

static const char *const TAG = "ld2412";

// UART 静默超时（ms）。超过该时长没有收到任何字节，则认为雷达已离线，
// 主动把 presence 等状态推回 false，避免永久锁定在 on。
static const uint32_t UART_STALE_TIMEOUT_MS = 1000;

// Commands
static constexpr uint8_t CMD_ENABLE_CONF = 0xFF;
static constexpr uint8_t CMD_DISABLE_CONF = 0xFE;
static constexpr uint8_t CMD_ENABLE_ENG = 0x62;

// Boot session timing. The module answers commands only once it is reporting,
// so the first command waits for a data frame or BOOT_READY_TIMEOUT_MS.
static constexpr uint32_t BOOT_READY_TIMEOUT_MS = 5000;
static constexpr uint32_t BOOT_ACK_TIMEOUT_MS = 500;
static constexpr uint8_t BOOT_MAX_TRIES = 3;

// Recovery for a silent link. A module left in config mode reports nothing and
// only end-config brings it back, so a long silence sends that command a few
// times and then stops.
static constexpr uint32_t RECOVERY_SILENCE_MS = 5000;
static constexpr uint32_t RECOVERY_RETRY_MS = 5000;
static constexpr uint8_t RECOVERY_MAX_TRIES = 3;

// Header & Footer size
static constexpr uint8_t HEADER_FOOTER_SIZE = 4;
static constexpr uint8_t CMD_FRAME_HEADER[HEADER_FOOTER_SIZE] = {0xFD, 0xFC, 0xFB, 0xFA};
static constexpr uint8_t CMD_FRAME_FOOTER[HEADER_FOOTER_SIZE] = {0x04, 0x03, 0x02, 0x01};
static constexpr uint8_t DATA_FRAME_HEADER[HEADER_FOOTER_SIZE] = {0xF4, 0xF3, 0xF2, 0xF1};
static constexpr uint8_t DATA_FRAME_FOOTER[HEADER_FOOTER_SIZE] = {0xF8, 0xF7, 0xF6, 0xF5};

// Protocol table 12: the two data types a frame may carry.
static constexpr uint8_t DATA_TYPE_ENGINEERING = 0x01;
static constexpr uint8_t DATA_TYPE_BASIC = 0x02;

// Protocol tables 11 and 13: the inner block of a basic frame is the data type,
// the 0xAA head, the seven target bytes of table 13, the 0x55 tail and one
// reserved byte. Table 15 appends the two maximum-gate bytes, 14 + 14 gate
// energies, the light value and one more reserved byte. A frame whose inner
// block is any other length does not carry a complete measurement.
static constexpr size_t BASIC_INNER_LEN = 11;
static constexpr size_t ENGINEERING_INNER_LEN = 43;
static constexpr size_t FRAME_OVERHEAD = HEADER_FOOTER_SIZE + 2 + HEADER_FOOTER_SIZE;

static inline bool validate_header_footer(const uint8_t *header_footer, const uint8_t *buffer) {
  return std::memcmp(header_footer, buffer, HEADER_FOOTER_SIZE) == 0;
}

void ld2412Component::setup() {
  ESP_LOGCONFIG(TAG, "Setting up ld2412 Component...");
  this->boot_ms_ = millis();
  // The first loop sends enable-config and then waits for its ACK.
  // Protocol 2.2.1: any other command is ignored until that ACK succeeds.
  this->boot_phase_ = BootPhase::kIdle;
}

void ld2412Component::dump_config() {
  ESP_LOGCONFIG(TAG, "ld2412:");
  LOG_BINARY_SENSOR("  ", "Presence", this->presence_sensor_);
  LOG_SENSOR("  ", "Target State", this->target_state_sensor_);
  LOG_SENSOR("  ", "Moving Distance", this->moving_distance_sensor_);
  LOG_SENSOR("  ", "Moving Energy", this->moving_energy_sensor_);
  LOG_SENSOR("  ", "Stationary Distance", this->stationary_distance_sensor_);
  LOG_SENSOR("  ", "Stationary Energy", this->stationary_energy_sensor_);
  LOG_SENSOR("  ", "Light Sensor", this->light_sensor_);

  for (size_t i = 0; i < TOTAL_GATES; i++) {
    if (this->gate_move_sensors_[i] != nullptr) {
      LOG_SENSOR("  ", "Gate Move Energy", this->gate_move_sensors_[i]);
    }
    if (this->gate_still_sensors_[i] != nullptr) {
      LOG_SENSOR("  ", "Gate Still Energy", this->gate_still_sensors_[i]);
    }
  }

  ESP_LOGCONFIG(TAG, "  Calibration:");
  ESP_LOGCONFIG(TAG, "    Radar X: %.1f cm", cal_.radar_x);
  ESP_LOGCONFIG(TAG, "    Radar Y: %.1f cm", cal_.radar_y);
  ESP_LOGCONFIG(TAG, "    Radar Z: %.1f cm", cal_.radar_z);
  ESP_LOGCONFIG(TAG, "    Yaw: %.1f°", cal_.yaw);
  ESP_LOGCONFIG(TAG, "    Pitch: %.1f°", cal_.pitch);
  ESP_LOGCONFIG(TAG, "    Roll: %.1f°", cal_.roll);
  ESP_LOGCONFIG(TAG, "    Distance Min: %.1f cm", cal_.distance_min);
  ESP_LOGCONFIG(TAG, "    Distance Max: %.1f cm", cal_.distance_max);
  ESP_LOGCONFIG(TAG, "    Engineering mode: %s", this->engineering_mode_ ? "enabled" : "disabled (no config session)");
}

void ld2412Component::loop() {
  const uint32_t now = millis();
  this->service_boot_(now);

  if (this->mock_active_until_ > 0 && now < this->mock_active_until_) {
    while (this->available())
      this->read();
    return;
  }

  size_t avail = this->available();
  if (avail > 0)
    this->last_rx_ms_ = now;
  uint8_t buf[MAX_LINE_LENGTH];
  while (avail > 0) {
    size_t to_read = std::min(avail, sizeof(buf));
    if (!this->read_array(buf, to_read)) {
      break;
    }
    avail -= to_read;
    for (size_t i = 0; i < to_read; i++) {
      this->readline_(buf[i]);
    }
  }

  this->check_uart_stale_(now);
  this->service_recovery_(now);
}

void ld2412Component::service_recovery_(uint32_t now) {
  // A session owns the module while it runs.
  if (this->boot_phase_ != BootPhase::kDone && this->boot_phase_ != BootPhase::kFailed)
    return;
  // A module that never reported since boot is silent since our own boot; a
  // module that reported once is silent since its last byte.
  const uint32_t since = this->last_rx_ms_ != 0 ? this->last_rx_ms_ : this->boot_ms_;
  const int32_t silent = static_cast<int32_t>(now - since);
  if (silent < static_cast<int32_t>(RECOVERY_SILENCE_MS)) {
    this->recovery_tries_ = 0;
    this->recovery_sent_ = false;
    return;
  }
  if (this->recovery_tries_ >= RECOVERY_MAX_TRIES)
    return;
  if (this->recovery_sent_ &&
      static_cast<int32_t>(now - this->recovery_started_ms_) < static_cast<int32_t>(RECOVERY_RETRY_MS))
    return;
  this->recovery_sent_ = true;
  this->recovery_started_ms_ = now;
  this->recovery_tries_++;
  ESP_LOGW(TAG, "LD2412 link silent for %d ms; sending end-config to leave config mode (try %u)", silent,
           static_cast<unsigned>(this->recovery_tries_));
  // Protocol 2.2.2: end-config has no command value.
  this->send_command_(CMD_DISABLE_CONF, nullptr, 0);
}

void ld2412Component::check_uart_stale_(uint32_t now) {
  (void) now;
  // The expiry is about measurements, not bytes: last_rx_ms_ is stamped while
  // bytes are read, which can be a few milliseconds after the loop-start
  // timestamp. An unsigned difference against that timestamp underflows in that
  // case and reported a false expiry, so the comparison uses the current clock
  // and a signed difference. Only a frame that passed the structural check
  // refreshes last_valid_ms_, so malformed traffic cannot keep an old
  // measurement alive.
  if (this->last_valid_ms_ == 0)
    return;
  const int32_t elapsed = static_cast<int32_t>(millis() - this->last_valid_ms_);
  if (elapsed <= static_cast<int32_t>(UART_STALE_TIMEOUT_MS)) {
    this->link_expired_sent_ = false;
    return;
  }

  if (this->link_expired_sent_)
    return;
  this->link_expired_sent_ = true;
  ESP_LOGW(TAG, "LD2412 UART silent for %d ms; link expired, presence and distance are unknown",
           static_cast<int>(elapsed));
  // Numeric entities become unknown so no consumer keeps drawing an expired
  // measurement. Binary entities keep their last value: they cannot express
  // unknown, and clearing them would publish an absence that was never
  // measured.
  const float unknown = std::numeric_limits<float>::quiet_NaN();
  if (this->detection_distance_sensor_ != nullptr)
    this->detection_distance_sensor_->publish_state(unknown);
  if (this->moving_distance_sensor_ != nullptr)
    this->moving_distance_sensor_->publish_state(unknown);
  if (this->stationary_distance_sensor_ != nullptr)
    this->stationary_distance_sensor_->publish_state(unknown);
  if (this->moving_energy_sensor_ != nullptr)
    this->moving_energy_sensor_->publish_state(unknown);
  if (this->stationary_energy_sensor_ != nullptr)
    this->stationary_energy_sensor_->publish_state(unknown);
  if (this->room_x_sensor_ != nullptr)
    this->room_x_sensor_->publish_state(unknown);
  if (this->room_y_sensor_ != nullptr)
    this->room_y_sensor_->publish_state(unknown);
  if (this->room_z_sensor_ != nullptr)
    this->room_z_sensor_->publish_state(unknown);
  // Do not publish presence false. That is a measured absence, and this
  // timeout only means the UART stopped.
  mwcp_host::MwcpSample sample;
  sample.sample_ms = millis();
  sample.link_expired = true;
  this->emit_mwcp_(sample);
}

void ld2412Component::readline_(int readch) {
  if (readch < 0)
    return;
  this->last_rx_ms_ = millis();
  if (this->buffer_pos_ >= MAX_LINE_LENGTH - 1) {
    this->buffer_pos_ = 0;
  }
  this->buffer_data_[this->buffer_pos_++] = static_cast<uint8_t>(readch);
  this->consume_frames_();
}

void ld2412Component::consume_frames_() {
  while (this->buffer_pos_ >= HEADER_FOOTER_SIZE) {
    size_t start = 0;
    bool data = false;
    bool command = false;
    for (; start + HEADER_FOOTER_SIZE <= this->buffer_pos_; start++) {
      if (validate_header_footer(DATA_FRAME_HEADER, this->buffer_data_ + start)) {
        data = true;
        break;
      }
      if (validate_header_footer(CMD_FRAME_HEADER, this->buffer_data_ + start)) {
        command = true;
        break;
      }
    }
    if (!data && !command) {
      if (this->buffer_pos_ > 3) {
        std::memmove(this->buffer_data_, this->buffer_data_ + this->buffer_pos_ - 3, 3);
        this->buffer_pos_ = 3;
      }
      return;
    }
    if (start > 0) {
      std::memmove(this->buffer_data_, this->buffer_data_ + start, this->buffer_pos_ - start);
      this->buffer_pos_ = static_cast<uint8_t>(this->buffer_pos_ - start);
    }
    if (this->buffer_pos_ < 6)
      return;
    const uint16_t inner =
        static_cast<uint16_t>(this->buffer_data_[4]) | (static_cast<uint16_t>(this->buffer_data_[5]) << 8);
    const size_t total = static_cast<size_t>(6 + inner + HEADER_FOOTER_SIZE);
    if (inner < 4 || total > MAX_LINE_LENGTH - 1) {
      std::memmove(this->buffer_data_, this->buffer_data_ + 1, this->buffer_pos_ - 1);
      this->buffer_pos_--;
      continue;
    }
    if (this->buffer_pos_ < total)
      return;
    const uint8_t *footer = data ? DATA_FRAME_FOOTER : CMD_FRAME_FOOTER;
    if (std::memcmp(this->buffer_data_ + total - HEADER_FOOTER_SIZE, footer, HEADER_FOOTER_SIZE) != 0) {
      std::memmove(this->buffer_data_, this->buffer_data_ + 1, this->buffer_pos_ - 1);
      this->buffer_pos_--;
      continue;
    }
    if (data)
      this->handle_periodic_data_(total);
    else
      this->handle_ack_data_(total);
    std::memmove(this->buffer_data_, this->buffer_data_ + total, this->buffer_pos_ - total);
    this->buffer_pos_ = static_cast<uint8_t>(this->buffer_pos_ - total);
  }
}

void ld2412Component::send_command_(uint8_t command_str, const uint8_t *command_value, uint8_t command_value_len) {
  this->write_array(CMD_FRAME_HEADER, sizeof(CMD_FRAME_HEADER));
  uint8_t len = 2;
  if (command_value != nullptr)
    len = static_cast<uint8_t>(len + command_value_len);
  uint8_t len_cmd[] = {len, 0x00, command_str, 0x00};
  this->write_array(len_cmd, sizeof(len_cmd));
  if (command_value != nullptr)
    this->write_array(command_value, command_value_len);
  this->write_array(CMD_FRAME_FOOTER, sizeof(CMD_FRAME_FOOTER));
  this->boot_ack_seen_ = false;
}

void ld2412Component::start_cleanup_(uint32_t now) {
  // Protocol 2.2.2: end-config has no command value. A session that failed
  // part-way still has to leave config mode, otherwise the module stops
  // reporting data entirely.
  this->send_command_(CMD_DISABLE_CONF, nullptr, 0);
  this->boot_phase_ = BootPhase::kWaitCleanup;
  this->boot_deadline_ms_ = now + BOOT_ACK_TIMEOUT_MS;
  this->boot_tries_ = 0;
}

void ld2412Component::service_boot_(uint32_t now) {
  if (this->boot_phase_ == BootPhase::kDone || this->boot_phase_ == BootPhase::kFailed)
    return;
  const uint8_t enable_value[2] = {0x01, 0x00};

  if (this->boot_phase_ == BootPhase::kIdle) {
    this->boot_started_ms_ = now;
    if (!this->engineering_mode_) {
      // Nothing to configure. The module reports presence and distance on its
      // own, and a config session would silence it while it runs.
      this->boot_phase_ = BootPhase::kDone;
      return;
    }
    this->boot_phase_ = BootPhase::kWaitReady;
    return;
  }

  if (this->boot_phase_ == BootPhase::kWaitReady) {
    // The module answers commands only once it is reporting. On COM27 a
    // command sent before the first data frame left the module in config
    // mode with no data at all, so the session waits for a data frame or a
    // bounded timeout.
    if (!this->data_frame_seen_ && (now - this->boot_started_ms_) < BOOT_READY_TIMEOUT_MS)
      return;
    this->send_command_(CMD_ENABLE_CONF, enable_value, sizeof(enable_value));
    this->boot_phase_ = BootPhase::kWaitEnable;
    this->boot_deadline_ms_ = now + BOOT_ACK_TIMEOUT_MS;
    this->boot_tries_ = 0;
    return;
  }

  if (this->boot_phase_ == BootPhase::kWaitCleanup) {
    if (this->boot_ack_seen_ || static_cast<int32_t>(now - this->boot_deadline_ms_) >= 0) {
      this->boot_phase_ = BootPhase::kFailed;
      ESP_LOGW(TAG, "LD2412 config session failed; end-config was sent to leave config mode");
    }
    return;
  }

  if (!this->boot_ack_seen_) {
    if (static_cast<int32_t>(now - this->boot_deadline_ms_) < 0)
      return;
    if (this->boot_tries_++ < BOOT_MAX_TRIES - 1) {
      if (this->boot_phase_ == BootPhase::kWaitEnable)
        this->send_command_(CMD_ENABLE_CONF, enable_value, sizeof(enable_value));
      else if (this->boot_phase_ == BootPhase::kWaitEngineering)
        this->send_command_(CMD_ENABLE_ENG, nullptr, 0);
      else
        this->send_command_(CMD_DISABLE_CONF, nullptr, 0);
      this->boot_deadline_ms_ = now + BOOT_ACK_TIMEOUT_MS;
      return;
    }
    if (this->boot_phase_ == BootPhase::kWaitEnd) {
      this->boot_phase_ = BootPhase::kFailed;
      ESP_LOGW(TAG, "LD2412 end-config was not acknowledged");
      return;
    }
    this->start_cleanup_(now);
    return;
  }

  const uint8_t expect = this->boot_phase_ == BootPhase::kWaitEnable
                             ? CMD_ENABLE_CONF
                             : (this->boot_phase_ == BootPhase::kWaitEngineering ? CMD_ENABLE_ENG : CMD_DISABLE_CONF);
  if (this->boot_ack_cmd_ != expect || !this->boot_ack_ok_) {
    if (this->boot_phase_ == BootPhase::kWaitEnd) {
      this->boot_phase_ = BootPhase::kFailed;
      ESP_LOGW(TAG, "LD2412 end-config ACK failed");
      return;
    }
    this->start_cleanup_(now);
    return;
  }

  if (this->boot_phase_ == BootPhase::kWaitEnable) {
    this->send_command_(CMD_ENABLE_ENG, nullptr, 0);
    this->boot_phase_ = BootPhase::kWaitEngineering;
    this->boot_deadline_ms_ = now + BOOT_ACK_TIMEOUT_MS;
    this->boot_tries_ = 0;
  } else if (this->boot_phase_ == BootPhase::kWaitEngineering) {
    this->send_command_(CMD_DISABLE_CONF, nullptr, 0);
    this->boot_phase_ = BootPhase::kWaitEnd;
    this->boot_deadline_ms_ = now + BOOT_ACK_TIMEOUT_MS;
    this->boot_tries_ = 0;
  } else {
    this->boot_phase_ = BootPhase::kDone;
  }
}

bool ld2412Component::handle_ack_data_(size_t frame_len) {
  if (frame_len < 14 || !validate_header_footer(CMD_FRAME_HEADER, this->buffer_data_))
    return false;
  if (this->buffer_data_[7] != 0x01)
    return false;
  this->boot_ack_seen_ = true;
  this->boot_ack_cmd_ = this->buffer_data_[6];
  this->boot_ack_ok_ = this->buffer_data_[8] == 0x00 && this->buffer_data_[9] == 0x00;
  return this->boot_ack_ok_;
}

void ld2412Component::handle_periodic_data_(size_t frame_len) {
  // Protocol tables 10 to 15. A data frame is a measurement only when its inner
  // block has the complete structure its data type defines. Reading fields out
  // of a shorter block turned the following footer bytes into a distance and
  // published a target the module never reported.
  if (frame_len <= FRAME_OVERHEAD)
    return;
  const size_t inner_len = frame_len - FRAME_OVERHEAD;
  const uint8_t data_type = this->buffer_data_[6];
  size_t required_inner = 0;
  if (data_type == DATA_TYPE_BASIC)
    required_inner = BASIC_INNER_LEN;
  else if (data_type == DATA_TYPE_ENGINEERING)
    required_inner = ENGINEERING_INNER_LEN;
  if (required_inner == 0 || inner_len != required_inner)
    return;
  if (!validate_header_footer(DATA_FRAME_HEADER, this->buffer_data_))
    return;
  if (this->buffer_data_[7] != 0xAA)
    return;
  // Table 11: the byte after the 0x55 tail is reserved and carries no defined
  // value. Requiring it to be 0x00 dropped every real frame that reported a
  // target (COM27, 2026-12-10), so it is deliberately not checked.
  if (this->buffer_data_[6 + required_inner - 2] != 0x55)
    return;

  // Only a frame that passed every structural check counts as the module
  // reporting, and only it refreshes the measurement freshness.
  this->data_frame_seen_ = true;
  this->last_valid_ms_ = millis();

  const bool engineering_mode = data_type == DATA_TYPE_ENGINEERING;
  const uint8_t target_state = this->buffer_data_[8];

  if (this->target_state_sensor_ != nullptr &&
      (!this->target_state_sensor_->has_state() || this->target_state_sensor_->state != target_state)) {
    this->target_state_sensor_->publish_state(target_state);
  }

  // Protocol table 14: only 0x01..0x03 are person states. 0x04..0x06 are
  // noise-floor results and are not presence.
  const bool presence = target_state >= 0x01 && target_state <= 0x03;

  // Table 13, little-endian centimeters (protocol 2.1.1). The normal-mode
  // example on page 19 is state 0x02 with 0x0051 in the moving field.
  const uint16_t moving_distance = (uint16_t(this->buffer_data_[10]) << 8) | this->buffer_data_[9];
  const uint8_t moving_energy = this->buffer_data_[11];
  const uint16_t stationary_distance = (uint16_t(this->buffer_data_[13]) << 8) | this->buffer_data_[12];
  const uint8_t stationary_energy = this->buffer_data_[14];

  if (this->moving_distance_sensor_ != nullptr)
    this->moving_distance_sensor_->publish_state(moving_distance);
  if (this->moving_energy_sensor_ != nullptr)
    this->moving_energy_sensor_->publish_state(moving_energy);
  if (this->stationary_distance_sensor_ != nullptr)
    this->stationary_distance_sensor_->publish_state(stationary_distance);
  if (this->stationary_energy_sensor_ != nullptr)
    this->stationary_energy_sensor_->publish_state(stationary_energy);

  // A non-zero field is the measurement. A zero centimeter field is not one:
  // the module cannot resolve a target that close, and the published card
  // treats 0 as an unusable distance for every 1-D model. Presence stays, the
  // distance becomes unknown and no target is published. Gate energy is never
  // converted into centimeters.
  uint16_t detection_distance = 0;
  bool distance_known = false;
  if (presence && moving_distance > 0) {
    detection_distance = moving_distance;
    distance_known = true;
  } else if (presence && stationary_distance > 0) {
    detection_distance = stationary_distance;
    distance_known = true;
  }
  if (this->detection_distance_sensor_ != nullptr) {
    this->detection_distance_sensor_->publish_state(distance_known ? static_cast<float>(detection_distance)
                                                                   : std::numeric_limits<float>::quiet_NaN());
  }

  if (engineering_mode) {
    // The structural check above guarantees the table 15 offsets.
    for (uint8_t i = 0; i < TOTAL_GATES; i++) {
      if (this->gate_move_sensors_[i] != nullptr)
        this->gate_move_sensors_[i]->publish_state(this->buffer_data_[17 + i]);
      if (this->gate_still_sensors_[i] != nullptr)
        this->gate_still_sensors_[i]->publish_state(this->buffer_data_[31 + i]);
    }
    if (this->light_sensor_ != nullptr)
      this->light_sensor_->publish_state(this->buffer_data_[45]);
  }

  // Coordinate Transformation
  bool in_boundary = false;
  bool have_position = false;
  if (presence && distance_known) {
    auto pos = Transform3D::transform(0.0f, static_cast<float>(detection_distance), 0.0f, this->cal_);
    in_boundary = pos.in_boundary;
    have_position = true;
    if (this->room_x_sensor_ != nullptr)
      this->room_x_sensor_->publish_state(pos.room_x);
    if (this->room_y_sensor_ != nullptr)
      this->room_y_sensor_->publish_state(pos.room_y);
    if (this->room_z_sensor_ != nullptr)
      this->room_z_sensor_->publish_state(pos.room_z);
    if (this->in_boundary_sensor_ != nullptr &&
        (!this->in_boundary_sensor_->has_state() || this->in_boundary_sensor_->state != pos.in_boundary)) {
      this->in_boundary_sensor_->publish_state(pos.in_boundary);
    }
  } else if (!presence) {
    if (this->room_x_sensor_ != nullptr)
      this->room_x_sensor_->publish_state(0);
    if (this->room_y_sensor_ != nullptr)
      this->room_y_sensor_->publish_state(0);
    if (this->room_z_sensor_ != nullptr)
      this->room_z_sensor_->publish_state(0);
    if (this->in_boundary_sensor_ != nullptr &&
        (!this->in_boundary_sensor_->has_state() || this->in_boundary_sensor_->state != false)) {
      this->in_boundary_sensor_->publish_state(false);
    }
  } else {
    // Presence with an unusable distance: the derived coordinates are unknown.
    // They must not keep the previous target's values, and zero would read as
    // a real position at the origin. in_boundary is a binary entity and cannot
    // express unknown, so it keeps its last value.
    const float unknown = std::numeric_limits<float>::quiet_NaN();
    if (this->room_x_sensor_ != nullptr)
      this->room_x_sensor_->publish_state(unknown);
    if (this->room_y_sensor_ != nullptr)
      this->room_y_sensor_->publish_state(unknown);
    if (this->room_z_sensor_ != nullptr)
      this->room_z_sensor_->publish_state(unknown);
  }

  // 边界门控：开启时，界外目标不算存在。发布放在最后，因为它要等
  // 上面的坐标变换算出 in_boundary 才能决定。
  // 只有真的算出了位置，边界才有资格否决存在状态。拿缺失的位置去
  // 否定存在，正是让雷达看起来坏掉的那类 bug。
  const bool gated = (this->boundary_gates_presence_ && have_position) ? (presence && in_boundary) : presence;
  if (this->presence_sensor_ != nullptr &&
      (!this->presence_sensor_->has_state() || this->presence_sensor_->state != gated)) {
    this->presence_sensor_->publish_state(gated);
  }

  {
    mwcp_host::MwcpSample sample;
    sample.sample_ms = millis();
    sample.has_presence = true;
    sample.presence = presence && target_state <= 0x03;
    sample.has_motion = target_state <= 0x03;
    sample.motion_state = target_state <= 0x03 ? target_state : 0;
    sample.has_moving_energy = true;
    sample.moving_energy = moving_energy;
    sample.has_still_energy = true;
    sample.still_energy = stationary_energy;
    if (distance_known) {
      sample.has_distance = true;
      sample.distance_cm = detection_distance;
      sample.target_count = 1;
      auto &slot = sample.targets[0];
      slot.slot = 0;
      slot.range = true;
      slot.range_cm = detection_distance;
    }
    this->emit_mwcp_(sample);
  }
  const bool located = presence && distance_known;
  const float range_cm = located ? static_cast<float>(detection_distance) : 0.f;
  const float speed = (target_state == 0x01) ? 999.f : 0.f;
  this->areas_.update_bands(located, in_boundary, range_cm, speed, millis());
  this->publish_areas_();
}

void ld2412Component::publish_areas_() {
  for (uint8_t i = 0; i < mmwave_area::Occupancy::kAreas; i++) {
    if (area_occupied_[i] == nullptr)
      continue;
    const bool on = areas_.occupied(i);
    if (!area_occupied_[i]->has_state() || area_occupied_[i]->state != on)
      area_occupied_[i]->publish_state(on);
  }
}

void ld2412Component::inject_mock_data(const std::string &data) {
  if (data == std::string("0") || data == std::string("reset")) {
    this->mock_active_until_ = 0;
    return;
  }
  this->mock_active_until_ = millis() + 10000;
  for (size_t i = 0; i < data.length(); i += 2) {
    while (i < data.length() && data[i] == ' ')
      i++;
    if (i + 1 >= data.length())
      break;
    std::string byteString = data.substr(i, 2);
    uint8_t byte = (uint8_t) strtol(byteString.c_str(), nullptr, 16);
    this->readline_(byte);
  }
}

}  // namespace ld2412
}  // namespace esphome
