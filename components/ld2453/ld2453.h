#pragma once

#include "mwcp_radar.h"

#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "area_occupancy.h"
#include "ld2453_transform.h"

#include <vector>
#include <cstdint>
#include <cmath>

namespace esphome {
namespace ld2453 {

struct TargetSensors {
  sensor::Sensor *x = nullptr;
  sensor::Sensor *y = nullptr;
  sensor::Sensor *speed = nullptr;
  sensor::Sensor *resolution = nullptr;
  sensor::Sensor *room_x = nullptr;
  sensor::Sensor *room_y = nullptr;
  sensor::Sensor *room_z = nullptr;
  binary_sensor::BinarySensor *in_boundary = nullptr;
};

class LD2453Component : public Component, public uart::UARTDevice, public esphome::mmwave_host::MwcpRadar {
 public:
  const char *mwcp_configured_model() const override { return "ld2453"; }
  const char *mwcp_dimension() const override { return "2D"; }
  int mwcp_max_targets() const override { return 3; }
  uint32_t mwcp_features() const override {
    return mwcp_host::MWCP_CAP_PRESENCE | mwcp_host::MWCP_CAP_DISTANCE | mwcp_host::MWCP_CAP_XY |
           mwcp_host::MWCP_CAP_SPEED | mwcp_host::MWCP_CAP_AREAS | mwcp_host::MWCP_CAP_INSTALL |
           mwcp_host::MWCP_CAP_BOUNDARY | mwcp_host::MWCP_CAP_RESET;
  }
  void mwcp_set_observer(mwcp_host::MwcpObserver fn, void *user) override {
    mwcp_observer_ = fn;
    mwcp_user_ = user;
  }
  void mwcp_set_applying(bool applying) override { mwcp_applying_ = applying; }
  void mwcp_apply_install(float x, float y, float z, float yaw, float pitch, float roll) override {
    set_radar_x(x);
    set_radar_y(y);
    set_radar_z(z);
    set_yaw(yaw);
    set_pitch(pitch);
    set_roll(roll);
  }
  void mwcp_clear_boundary() override { clear_polygon(); }
  void mwcp_add_boundary_point(float x, float y) override { add_polygon_point(x, y); }
  void mwcp_clear_area(uint8_t slot) override { clear_area(slot); }
  void mwcp_add_area_point(uint8_t slot, float x, float y) override { add_area_point(slot, x, y); }
  bool mwcp_export_legacy(mwcp_host::LegacyInstall *out) override {
    if (out == nullptr)
      return false;
    out->x = cal_.radar_x;
    out->y = cal_.radar_y;
    out->z = cal_.radar_z;
    out->yaw = cal_.yaw;
    out->pitch = cal_.pitch;
    out->roll = cal_.roll;
    out->has_polygon = !cal_.polygon.empty();
    out->polygon_n = static_cast<int>(cal_.polygon.size());
    if (out->polygon_n > 64)
      out->polygon_n = 64;
    for (int i = 0; i < out->polygon_n; i++) {
      out->polygon_xy[i * 2] = static_cast<int16_t>(cal_.polygon[static_cast<size_t>(i)].x);
      out->polygon_xy[i * 2 + 1] = static_cast<int16_t>(cal_.polygon[static_cast<size_t>(i)].y);
    }
    return true;
  }
  int mwcp_reset_module() override {
    restart_module();
    return 0;
  }
  void emit_mwcp_(const mwcp_host::MwcpSample &sample) {
    if (mwcp_observer_ != nullptr && !mwcp_applying_)
      mwcp_observer_(sample, mwcp_user_);
  }
  mwcp_host::MwcpObserver mwcp_observer_{nullptr};
  void *mwcp_user_{nullptr};
  bool mwcp_applying_{false};
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // ── Calibration setters ──
  const CalibrationParams &calibration() const { return cal_; }
  void set_radar_x(float v) { cal_.radar_x = v; }
  void set_radar_y(float v) { cal_.radar_y = v; }
  void set_radar_z(float v) { cal_.radar_z = v; }
  void set_yaw(float v) { cal_.yaw = v; }
  void set_pitch(float v) { cal_.pitch = v; }
  void set_roll(float v) { cal_.roll = v; }
  void set_distance_min(float v) { cal_.distance_min = v; }
  void set_distance_max(float v) { cal_.distance_max = v; }

  /// 追加一个多边形顶点（房间坐标系，cm）
  void add_polygon_point(float x, float y) { cal_.polygon.push_back(Vec2{x, y}); }
  /// 清空多边形（运行时可通过 text/button 实体调用以禁用边界过滤）
  void clear_polygon() { cal_.polygon.clear(); }
  /// 边界过滤是否门控 presence：true 时界外目标不计入存在检测（默认 true）
  void set_boundary_gates_presence(bool v) { boundary_gates_presence_ = v; }
  void clear_area(uint8_t i) { areas_.clear(i); }
  void add_area_point(uint8_t i, float x, float y) { areas_.add_point(i, x, y); }
  void set_area_hysteresis(float cm) { areas_.set_hysteresis(cm); }
  void set_area_still_speed(float cm_s) { areas_.set_still_speed(cm_s); }
  void set_area_confirm_ms(uint32_t ms) { areas_.set_confirm_ms(ms); }
  void set_area_clear_ms(uint32_t ms) { areas_.set_clear_ms(ms); }
  void set_area_pass_speed(float cm_s) { areas_.set_pass_speed(cm_s); }
  void set_area_occupied_sensor(uint8_t i, binary_sensor::BinarySensor *s) {
    if (i < mmwave_area::Occupancy::kAreas)
      area_occupied_[i] = s;
  }
  /// 目标消失后 presence 保持多久才置 false（迟滞窗口，ms）
  void set_presence_timeout(uint32_t ms) { presence_timeout_ = ms; }

  // ── Sensor setters ──
  void set_presence_sensor(binary_sensor::BinarySensor *s) { presence_sensor_ = s; }
  /// Set the optional 10 Hz atomic target-frame text sensor.
  void set_target_frame_sensor(text_sensor::TextSensor *s) { target_frame_sensor_ = s; }

  void set_target_x_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].x = s;
  }
  void set_target_y_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].y = s;
  }
  void set_target_speed_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].speed = s;
  }
  void set_target_resolution_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].resolution = s;
  }
  void set_target_room_x_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].room_x = s;
  }
  void set_target_room_y_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].room_y = s;
  }
  void set_target_room_z_sensor(uint8_t idx, sensor::Sensor *s) {
    if (idx < 3)
      targets_[idx].room_z = s;
  }
  void set_target_in_boundary_sensor(uint8_t idx, binary_sensor::BinarySensor *s) {
    if (idx < 3)
      targets_[idx].in_boundary = s;
  }

  void inject_mock_data(const std::string &data);

  // ── Configuration Commands ──
  void set_tracking_mode(uint8_t mode);  // 1 = Single, 2 = Multi
  void query_parameters();
  void factory_reset();
  void restart_module();

 protected:
  void process_byte_(uint8_t byte);
  void process_packet_();
  void publish_target_frame_();
  /// 仅在数值变化时发布（ESPHome 不会对数值 sensor 去重）
  void publish_if_changed_(sensor::Sensor *s, float value);
  /// 把一个目标槽位置空：坐标发布 NAN，in_boundary 置 false。
  void publish_empty_target_(uint8_t idx);
  /// 帧级看门狗：长时间解析不出数据帧时清空所有目标。
  void check_stale_();
  /// presence 的唯一发布点，带迟滞（见 .cpp 中的说明）。
  void update_presence_();
  void publish_areas_();
  void process_ack_();
  void send_command_(uint16_t command, const uint8_t *command_value, uint8_t command_value_len);
  void handle_ack_data_(uint16_t command, uint16_t status, const uint8_t *data, uint8_t data_len);
  int16_t decode_value_(uint8_t low, uint8_t high);

  uint32_t mock_active_until_{0};
  std::vector<uint8_t> rx_buffer_;
  uint32_t last_rx_ms_{0};
  /// 最后一次**成功解析出数据帧**的时刻。与 last_rx_ms_ 不同，它不会被
  /// 那些没能通过帧头/帧尾校验的字节刷新，所以失步时它会停住。
  uint32_t last_frame_ms_{0};
  uint32_t last_publish_ms_{0};
  uint32_t last_frame_publish_ms_{0};
  uint32_t frame_id_{0};
  bool config_mode_{false};
  bool boundary_gates_presence_{true};
  /// 见 update_presence_：模组会在相邻帧之间丢掉边缘目标，没有迟滞的话
  /// presence 会以数赫兹的频率抖动。
  uint32_t presence_timeout_{1500};
  uint32_t last_presence_ms_{0};

  CalibrationParams cal_;

  mmwave_area::Occupancy areas_;
  mmwave_area::Sample area_samples_[3]{};
  binary_sensor::BinarySensor *area_occupied_[mmwave_area::Occupancy::kAreas]{};
  binary_sensor::BinarySensor *presence_sensor_ = nullptr;
  text_sensor::TextSensor *target_frame_sensor_ = nullptr;
  TargetSensors targets_[3];
};

}  // namespace ld2453
}  // namespace esphome
