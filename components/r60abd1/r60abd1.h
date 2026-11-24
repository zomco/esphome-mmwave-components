#pragma once

#include "mwcp_radar.h"

#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "area_occupancy.h"
#include "r60abd1_transform.h"
#include "r60_probe_stats.h"
#include "presence_sample.h"

#include <vector>
#include <cstdint>

namespace esphome {
namespace r60abd1 {

struct R60HostObservation {
  uint8_t kind = 0;
  bool presence = false;
  uint8_t motion = 0;
  uint8_t body = 0;
  uint16_t distance_cm = 0;
  int16_t local_x = 0;
  int16_t local_y = 0;
  int16_t local_z = 0;
  float room_x = 0;
  float room_y = 0;
  bool in_boundary = true;
  float rate = 0;
  uint32_t sample_ms = 0;
};
typedef void (*R60HostObserver)(const R60HostObservation &sample, void *user);

// ─── 帧解析状态机 ─────────────────────────────────────────────────────────────

enum class ParseState : uint8_t {
  IDLE,
  HDR2,  // 已收到 0x53，等待 0x59
  CTRL,
  CMD,
  LEN_H,
  LEN_L,
  DATA,
  CHECKSUM,
  TAIL1,  // 等待 0x54
  TAIL2,  // 等待 0x43
};

static constexpr uint8_t FRAME_HDR1 = 0x53;
static constexpr uint8_t FRAME_HDR2 = 0x59;
static constexpr uint8_t FRAME_TAIL1 = 0x54;
static constexpr uint8_t FRAME_TAIL2 = 0x43;
static constexpr size_t MAX_DATA_LEN = 32;

// ─── 控制字 ──────────────────────────────────────────────────────────────────

static constexpr uint8_t CTRL_HEARTBEAT = 0x01;
static constexpr uint8_t CTRL_PRODUCT = 0x02;
static constexpr uint8_t CTRL_WORK_STATE = 0x05;
static constexpr uint8_t CTRL_PRESENCE = 0x80;
static constexpr uint8_t CTRL_BREATH = 0x81;
static constexpr uint8_t CTRL_SLEEP = 0x84;
static constexpr uint8_t CTRL_HEART = 0x85;

// ─── 组件类 ──────────────────────────────────────────────────────────────────

class R60ABD1Component : public Component, public uart::UARTDevice, public esphome::mmwave_host::MwcpRadar {
 public:
  const char *mwcp_configured_model() const override { return "r60abd1"; }
  const char *mwcp_dimension() const override { return "2D"; }
  int mwcp_max_targets() const override { return 1; }
  uint32_t mwcp_features() const override { return mwcp_host::MWCP_CAP_R60; }
  void mwcp_set_observer(mwcp_host::MwcpObserver fn, void *user) override {
    mwcp_observer_ = fn;
    mwcp_user_ = user;
    set_host_observer(forward_mwcp, this);
  }
  static void forward_mwcp(const R60HostObservation &sample, void *user);
  bool mwcp_is_r60() const override { return true; }
  void mwcp_set_applying(bool applying) override { set_host_applying(applying); }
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
    reset_module();
    return 0;
  }
  // ── 生命周期 ────────────────────────────────────────────────────────────
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // ── 校准参数 setters（由 __init__.py 在 setup 时调用；
  //    也可在运行时通过 number 实体的 set_action 调用）─────────────────────
  void set_radar_x(float v) { cal_.radar_x = v; }
  void set_radar_y(float v) { cal_.radar_y = v; }
  void set_radar_z(float v) { cal_.radar_z = v; }
  void set_yaw(float v) { cal_.yaw = v; }
  void set_pitch(float v) { cal_.pitch = v; }
  void set_roll(float v) { cal_.roll = v; }
  /// 设置径向距离下限（cm）; 0 = 不设下限
  void set_distance_min(float v) { cal_.distance_min = v; }
  /// 设置径向距离上限（cm）; 0 = 不设上限
  void set_distance_max(float v) { cal_.distance_max = v; }

  /**
   * 追加一个多边形顶点（房间坐标系，cm）
   * __init__.py 为每个 polygon 条目调用一次此方法，
   * 避免在代码生成阶段传递 std::vector。
   */
  void add_polygon_point(float x, float y) { cal_.polygon.push_back(Vec2{x, y}); }

  /** 清空多边形（可在运行时通过按钮实体调用以禁用边界过滤）*/
  void clear_polygon() { cal_.polygon.clear(); }

  /// 边界过滤是否门控 presence：true 时界外目标不计入存在检测（默认 true）
  void set_boundary_gates_presence(bool v) { boundary_gates_presence_ = v; }
  const R60ProbeStats &probe_stats() const { return probe_stats_; }
  bool last_raw_presence() const { return last_raw_presence_; }
  void set_host_observer(R60HostObserver fn, void *user) {
    host_observer_ = fn;
    host_observer_user_ = user;
  }
  void set_host_applying(bool applying) { host_applying_ = applying; }
  const CalibrationParams &calibration() const { return cal_; }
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

  // ── 传感器 setters（由 __init__.py 注册传感器对象）────────────────────
  void set_presence_sensor(binary_sensor::BinarySensor *s) { presence_sensor_ = s; }
  void set_motion_sensor(sensor::Sensor *s) { motion_sensor_ = s; }
  void set_body_movement_sensor(sensor::Sensor *s) { body_movement_ = s; }
  void set_body_distance_sensor(sensor::Sensor *s) { body_distance_ = s; }
  void set_raw_x_sensor(sensor::Sensor *s) { raw_x_ = s; }
  void set_raw_y_sensor(sensor::Sensor *s) { raw_y_ = s; }
  void set_raw_z_sensor(sensor::Sensor *s) { raw_z_ = s; }
  void set_room_x_sensor(sensor::Sensor *s) { room_x_ = s; }
  void set_room_y_sensor(sensor::Sensor *s) { room_y_ = s; }
  void set_room_z_sensor(sensor::Sensor *s) { room_z_ = s; }
  void set_in_boundary_sensor(binary_sensor::BinarySensor *s) { in_boundary_sensor_ = s; }
  void set_target_frame_sensor(text_sensor::TextSensor *s) { target_frame_ = s; }
  void set_breath_value_sensor(sensor::Sensor *s) { breath_value_ = s; }
  void set_breath_state_sensor(text_sensor::TextSensor *s) { breath_state_ = s; }
  void set_heart_rate_sensor(sensor::Sensor *s) { heart_rate_ = s; }
  void set_in_bed_sensor(binary_sensor::BinarySensor *s) { in_bed_sensor_ = s; }
  void set_sleep_state_sensor(text_sensor::TextSensor *s) { sleep_state_ = s; }
  void set_awake_duration_sensor(sensor::Sensor *s) { awake_duration_ = s; }
  void set_light_sleep_duration_sensor(sensor::Sensor *s) { light_sleep_dur_ = s; }
  void set_deep_sleep_duration_sensor(sensor::Sensor *s) { deep_sleep_dur_ = s; }
  void set_sleep_score_sensor(sensor::Sensor *s) { sleep_score_ = s; }
  void set_sleep_quality_sensor(text_sensor::TextSensor *s) { sleep_quality_ = s; }

  // ── 命令发送（公开，供 button/lambda 直接调用）────────────────────────
  void send_cmd(uint8_t ctrl, uint8_t cmd, const uint8_t *data, uint16_t len);
  void enable_presence() {
    const uint8_t d = 0x01;
    send_cmd(CTRL_PRESENCE, 0x00, &d, 1);
  }
  void query_presence() {
    uint8_t frame[10];
    write_presence_query(frame);
    write_array(frame, sizeof(frame));
  }
  void enable_breath() {
    const uint8_t d = 0x01;
    send_cmd(CTRL_BREATH, 0x00, &d, 1);
  }
  void enable_heart_rate() {
    const uint8_t d = 0x01;
    send_cmd(CTRL_HEART, 0x00, &d, 1);
  }
  void enable_sleep() {
    const uint8_t d = 0x01;
    send_cmd(CTRL_SLEEP, 0x00, &d, 1);
  }
  void reset_module() {
    this->initialized_ = false;
    const uint8_t d = 0x0F;
    send_cmd(CTRL_HEARTBEAT, 0x02, &d, 1);
  }
  void query_init_state() {
    const uint8_t d = 0x0F;
    send_cmd(CTRL_WORK_STATE, 0x81, &d, 1);
  }

  // ── 测试接口（供 HA Service Call 直接注入十六进制数据）─────────────────────
  void inject_mock_data(const std::string &hex_str);

 protected:
  void process_byte_(uint8_t byte);
  void dispatch_frame_();
  void handle_presence_frame_();
  void handle_breath_frame_();
  void handle_heart_frame_();
  void handle_sleep_frame_();
  void handle_work_state_frame_();
  void publish_position_(int16_t rx, int16_t ry, int16_t rz);
  /// 结合 0x80 存在帧与最近一次坐标帧的边界判定后发布 presence
  void publish_presence_();

  // 帧解析状态
  ParseState parse_state_{ParseState::IDLE};
  uint8_t ctrl_{0}, cmd_{0};
  uint16_t data_len_{0}, data_idx_{0};
  uint8_t rx_buf_[MAX_DATA_LEN]{};
  uint8_t checksum_accum_{0};

  bool initialized_{false};
  PresenceRefresh presence_refresh_{};
  uint32_t last_rx_ms_{0};
  uint32_t last_publish_ms_{0};
  uint32_t frame_id_{0};
  R60ProbeStats probe_stats_{};
  R60HostObserver host_observer_{nullptr};
  void *host_observer_user_{nullptr};
  mwcp_host::MwcpObserver mwcp_observer_{nullptr};
  void *mwcp_user_{nullptr};
  bool host_applying_{false};
  void notify_host_(const R60HostObservation &sample) {
    if (host_observer_ != nullptr && !host_applying_)
      host_observer_(sample, host_observer_user_);
  }
  text_sensor::TextSensor *target_frame_{nullptr};
  void publish_target_frame_(int16_t rx, int16_t ry, int16_t rz);

  // presence 与坐标来自不同的帧（0x80/0x01 与 0x80/0x0E），
  // 因此分别缓存，任一方更新时都重新计算最终的 presence。
  bool boundary_gates_presence_{true};
  bool last_raw_presence_{false};
  bool last_in_boundary_{true};
  void publish_areas_();
  mmwave_area::Occupancy areas_;
  mmwave_area::Sample area_sample_{};
  binary_sensor::BinarySensor *area_occupied_[mmwave_area::Occupancy::kAreas]{};

  CalibrationParams cal_;

  // 传感器指针（全部可为 nullptr，组件自动跳过未注册的传感器）
  binary_sensor::BinarySensor *presence_sensor_ = nullptr;
  sensor::Sensor *motion_sensor_ = nullptr;
  sensor::Sensor *body_movement_ = nullptr;
  sensor::Sensor *body_distance_ = nullptr;
  sensor::Sensor *raw_x_ = nullptr;
  sensor::Sensor *raw_y_ = nullptr;
  sensor::Sensor *raw_z_ = nullptr;
  sensor::Sensor *room_x_ = nullptr;
  sensor::Sensor *room_y_ = nullptr;
  sensor::Sensor *room_z_ = nullptr;
  binary_sensor::BinarySensor *in_boundary_sensor_ = nullptr;
  sensor::Sensor *breath_value_ = nullptr;
  text_sensor::TextSensor *breath_state_ = nullptr;
  sensor::Sensor *heart_rate_ = nullptr;
  binary_sensor::BinarySensor *in_bed_sensor_ = nullptr;
  text_sensor::TextSensor *sleep_state_ = nullptr;
  sensor::Sensor *awake_duration_ = nullptr;
  sensor::Sensor *light_sleep_dur_ = nullptr;
  sensor::Sensor *deep_sleep_dur_ = nullptr;
  sensor::Sensor *sleep_score_ = nullptr;
  text_sensor::TextSensor *sleep_quality_ = nullptr;

  // ── 测试模拟数据状态 ───────────────────────────────────────────────────
  uint32_t mock_active_until_{0};
};

inline void R60ABD1Component::forward_mwcp(const R60HostObservation &sample, void *user) {
  auto *self = static_cast<R60ABD1Component *>(user);
  if (self == nullptr || self->mwcp_observer_ == nullptr)
    return;
  mwcp_host::MwcpSample out{};
  out.sample_ms = sample.sample_ms;
  out.r60_kind = sample.kind;
  out.presence = sample.presence;
  out.distance_cm = sample.distance_cm;
  out.local_z_cm = sample.local_z;
  out.r60_local_x = sample.local_x;
  out.r60_local_y = sample.local_y;
  out.r60_room_x = sample.room_x;
  out.r60_room_y = sample.room_y;
  out.r60_in_boundary = sample.in_boundary;
  out.r60_rate = sample.rate;
  self->mwcp_observer_(out, self->mwcp_user_);
}

}  // namespace r60abd1
}  // namespace esphome