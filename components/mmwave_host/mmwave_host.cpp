#include "mmwave_host.h"

#include "mwcp_wifi_adapter.h"

#include <cstdlib>

#include "radar_observe.h"
#include "mwcp_codec.h"

#include "esphome/components/logger/logger.h"
#include "esphome/components/wifi/wifi_component.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"

// A scan is only started when ESPHome can prove which scan a completion
// belongs to. The pinned patch (scripts/apply_esphome_patch.py) provides
// start_scan_for_component() and the completion listener; without it,
// wifi.scan fails with UNSUPPORTED instead of guessing.
#if defined(MWCP_WIFI_SCAN_OWNERSHIP) && defined(USE_WIFI_SCAN_COMPLETION_LISTENERS)
#define MWCP_OWNED_SCAN 1
#endif

#include "driver/usb_serial_jtag.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace esphome {
namespace mmwave_host {
namespace {

static const char *const TAG = "mmwave_host";

#ifdef MWCP_OWNED_SCAN
int copy_current_scan(void *user, mwcp_host::WifiAp *out, int cap, bool *truncated) {
  (void) user;
  int n = 0;
  if (truncated)
    *truncated = false;
  auto *wifi = wifi::global_wifi_component;
  if (wifi == nullptr)
    return 0;
  // Runs from the WiFi component's main-loop event processing
  // (wifi_loop_ -> wifi_process_event_), not from the Wi-Fi event task, so the
  // results are stable without taking the cross-task scan results lock.
  for (const auto &item : wifi->get_scan_result()) {
    if (n >= cap) {
      if (truncated)
        *truncated = true;
      break;
    }
    snprintf(out[n].ssid, sizeof(out[n].ssid), "%s", item.get_ssid().c_str());
    out[n].rssi = item.get_rssi();
    snprintf(out[n].auth, sizeof(out[n].auth), "%s", mwcp_host::scan_auth_name(item.get_with_auth()));
    out[n].hidden = item.get_is_hidden();
    n++;
  }
  return n;
}

class ScanCompletionListener : public wifi::WiFiScanCompletionListener {
 public:
  void set_owner(mwcp_host::ScanOwner *owner) { owner_ = owner; }

  void on_wifi_scan_completion(uint32_t generation, uint32_t status, uint16_t number) override {
    if (owner_ == nullptr)
      return;
    owner_->on_completion(generation, status, number, copy_current_scan, nullptr);
  }

 private:
  mwcp_host::ScanOwner *owner_{nullptr};
};

ScanCompletionListener g_scan_completion_listener;
#endif  // MWCP_OWNED_SCAN

}  // namespace

void MwcpHost::on_error(mwcp::Status, void *) {}

void MwcpHost::on_frame(const mwcp::Frame &frame, void *user) {
  if (frame.kind != 1 || frame.payload == nullptr)
    return;
  auto *self = static_cast<MwcpHost *>(user);
  // Deferred dispatch (F-10 fix): see the member comment in the header.
  // The stash owns a bounded payload copy (G2-R3-01) - a later frame in the
  // same parser push, even a bad-CRC one, cannot rewrite what will be
  // dispatched. Full-slot policy (idempotent resend overwrite / different
  // request dropped and counted) is in DeferredRequest.
  self->deferred_.stash(frame);
}

bool MwcpHost::load_slot(void *user, int slot, uint8_t *dst, size_t len) {
  auto *self = static_cast<MwcpHost *>(user);
  if (!self->prefs_ready_ || slot < 0 || slot > 1)
    return false;
  return self->slot_pref_[slot].load(dst, len);
}

bool MwcpHost::sync_storage(void *) { return global_preferences->sync(); }

bool MwcpHost::store_slot(void *user, int slot, const uint8_t *src, size_t len) {
  auto *self = static_cast<MwcpHost *>(user);
  if (!self->prefs_ready_ || slot < 0 || slot > 1)
    return false;
  return self->slot_pref_[slot].save(src, len);
}

mwcp_host::ScanStart MwcpHost::platform_start_scan(void *user, uint32_t *generation) {
#ifndef MWCP_OWNED_SCAN
  // Stock ESPHome cannot attribute scan completions to a request; refusing here
  // makes wifi.scan return UNSUPPORTED instead of publishing another scan's
  // access points as this request's result.
  (void) user;
  (void) generation;
  return mwcp_host::ScanStart::kUnsupported;
#else
  auto *self = static_cast<MwcpHost *>(user);
  if (!self->scan_completion_registered_ || wifi::global_wifi_component == nullptr)
    return mwcp_host::ScanStart::kUnsupported;
  mwcp_host::OwnedWifiApi api{};
  api.user = self;
  api.disabled = [](void *) { return wifi::global_wifi_component->is_disabled(); };
  api.roaming = [](void *) { return wifi::global_wifi_component->is_roaming(); };
  api.request_suppression = [](void *) {
#ifdef USE_WIFI_RUNTIME_ROAMING_SUPPRESSION
    wifi::global_wifi_component->request_roaming_suppression();
#endif
  };
  api.release_suppression = [](void *) {
#ifdef USE_WIFI_RUNTIME_ROAMING_SUPPRESSION
    wifi::global_wifi_component->release_roaming_suppression();
#endif
  };
  api.start = [](void *, uint32_t *gen) { return wifi::global_wifi_component->start_scan_for_component(gen); };
  return mwcp_host::acquire_owned_scan(api, generation);
#endif
}

void MwcpHost::platform_finish_scan(void *) {
#ifdef USE_WIFI_RUNTIME_ROAMING_SUPPRESSION
  if (wifi::global_wifi_component != nullptr)
    wifi::global_wifi_component->release_roaming_suppression();
#endif
}

mwcp_host::ScanStart MwcpHost::start_scan(void *user) {
  auto *self = static_cast<MwcpHost *>(user);
  return self->scan_owner_.start(millis());
}

int MwcpHost::poll_scan(void *user, mwcp_host::WifiAp *out, int cap, bool *truncated) {
  auto *self = static_cast<MwcpHost *>(user);
  return self->scan_owner_.poll(millis(), out, cap, truncated);
}

bool MwcpHost::start_connect(void *user, const char *ssid, const char *password, const char *auth) {
  auto *self = static_cast<MwcpHost *>(user);
  if (wifi::global_wifi_component == nullptr)
    return false;
  (void) auth;
  wifi::WiFiAP current = wifi::global_wifi_component->get_sta();
  snprintf(self->saved_ssid_, sizeof(self->saved_ssid_), "%s", current.get_ssid().c_str());
  snprintf(self->saved_pass_, sizeof(self->saved_pass_), "%s", current.get_password().c_str());
  wifi::WiFiAP ap;
  ap.set_ssid(ssid);
  ap.set_password(password);
  // Provisioning must win the radio: set_sta() replaces the network list with
  // this AP, points the retry state machine at it and skips the cooldown, so
  // the YAML network's reconnect loop cannot steal the connect window back
  // (G2 F-2: the provision job raced the absent-SSID retry storm and always
  // missed its deadline). persist_wifi() repeats the set_sta on success; the
  // rollback below restores the saved network either way.
  wifi::global_wifi_component->set_sta(ap);
  wifi::global_wifi_component->start_connecting(ap);
  snprintf(self->wanted_ssid_, sizeof(self->wanted_ssid_), "%s", ssid);
  self->connect_state_ = 0;
  self->connect_ip_[0] = 0;
  return true;
}

int MwcpHost::poll_connect(void *user, char *ip, size_t ip_cap, int *rssi) {
  auto *self = static_cast<MwcpHost *>(user);
  if (wifi::global_wifi_component == nullptr)
    return -1;
  if (!wifi::global_wifi_component->is_connected())
    return 0;
  char ssid[33]{};
  wifi::global_wifi_component->wifi_ssid_to(ssid);
  if (self->wanted_ssid_[0] && std::strcmp(ssid, self->wanted_ssid_) != 0)
    return 0;
  auto ips = wifi::global_wifi_component->wifi_sta_ip_addresses();
  if (ips.empty())
    return 0;
  char buf[40]{};
  ips[0].str_to(buf);
  if (buf[0] == 0 || std::strcmp(buf, "0.0.0.0") == 0)
    return 0;
  snprintf(ip, ip_cap, "%s", buf);
  snprintf(self->connect_ip_, sizeof(self->connect_ip_), "%s", buf);
  *rssi = wifi::global_wifi_component->wifi_rssi();
  self->connect_state_ = 1;
  return 1;
}

// Commit step of the dual-key save: refresh the boot-created preference
// object. save_wifi_sta() writes that object as well as calling set_sta() and
// retriggering the connect; the persisted slots are updated by the plan.
static bool commit_save_wifi_sta(void *user, const char *ssid, const char *password) {
  (void) user;
  wifi::global_wifi_component->save_wifi_sta(ssid, password);
  return true;
}

bool MwcpHost::persist_wifi(void *user, const char *ssid, const char *password) {
  (void) user;
  if (wifi::global_wifi_component == nullptr || ssid == nullptr || password == nullptr)
    return false;
  uint32_t ap_only = 0;
  uint32_t configured = 0;
  mwcp_host::wifi_persist_keys(App.get_config_version_hash(), &ap_only, &configured);
  const uint32_t keys[2] = {ap_only, configured};
  const int key_count = keys[0] == keys[1] ? 1 : 2;
  ESPPreferenceObject prefs[2];
  wifi::SavedWifiSettings previous[2]{};
  mwcp_host::WifiKeySlot slots[2];
  for (int i = 0; i < key_count; i++) {
    prefs[i] = global_preferences->make_preference<wifi::SavedWifiSettings>(keys[i], true);
    slots[i].have_prev = prefs[i].load(&previous[i]);
    snprintf(slots[i].prev_ssid, sizeof(slots[i].prev_ssid), "%s", previous[i].ssid);
    snprintf(slots[i].prev_pass, sizeof(slots[i].prev_pass), "%s", previous[i].password);
    mwcp_host::PersistOps ops{};
    ops.user = &prefs[i];
    ops.write = [](void *stored_ptr, const char *wssid, const char *wpass) {
      auto *stored = static_cast<ESPPreferenceObject *>(stored_ptr);
      wifi::SavedWifiSettings save{};
      strncpy(save.ssid, wssid, sizeof(save.ssid) - 1);
      strncpy(save.password, wpass, sizeof(save.password) - 1);
      return stored->save(&save);
    };
    ops.sync = [](void *) { return global_preferences->sync(); };
    ops.readback = [](void *stored_ptr, char *out_ssid, size_t ssid_cap, char *out_pass, size_t pass_cap) {
      auto *stored = static_cast<ESPPreferenceObject *>(stored_ptr);
      wifi::SavedWifiSettings got{};
      if (!stored->load(&got))
        return false;
      snprintf(out_ssid, ssid_cap, "%s", got.ssid);
      snprintf(out_pass, pass_cap, "%s", got.password);
      return true;
    };
    slots[i].ops = ops;
  }
  const mwcp_host::WifiSavePlan plan{slots, key_count, commit_save_wifi_sta, nullptr};
  return mwcp_host::persist_wifi_plan(plan, ssid, password);
}

bool MwcpHost::rollback_wifi(void *user) {
  auto *self = static_cast<MwcpHost *>(user);
  if (wifi::global_wifi_component == nullptr)
    return false;
  wifi::WiFiAP ap;
  ap.set_ssid(self->saved_ssid_);
  ap.set_password(self->saved_pass_);
  // Mirror start_connect(): give the retry state machine the saved network
  // back, or it would keep retrying the failed provision target.
  if (self->saved_ssid_[0])
    wifi::global_wifi_component->set_sta(ap);
  wifi::global_wifi_component->start_connecting(ap);
  memset(self->saved_pass_, 0, sizeof(self->saved_pass_));
  return true;
}

void MwcpHost::setup() {
  uint8_t mac[6]{};
  const bool mac_known = esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK;
  uint32_t r0 = esp_random();
  uint32_t r1 = esp_random();
  uint16_t r2 = static_cast<uint16_t>(esp_random());
  uint8_t raw[16];
  memcpy(raw, mac, 6);
  raw[6] = static_cast<uint8_t>(r0);
  raw[7] = static_cast<uint8_t>(r0 >> 8);
  raw[8] = static_cast<uint8_t>(r0 >> 16);
  raw[9] = static_cast<uint8_t>(r0 >> 24);
  raw[10] = static_cast<uint8_t>(r1);
  raw[11] = static_cast<uint8_t>(r1 >> 8);
  raw[12] = static_cast<uint8_t>(r1 >> 16);
  raw[13] = static_cast<uint8_t>(r1 >> 24);
  raw[14] = static_cast<uint8_t>(r2);
  raw[15] = static_cast<uint8_t>(r2 >> 8);
  for (int i = 0; i < 16; i++)
    snprintf(boot_id_ + i * 2, 3, "%02x", raw[i]);
  snprintf(device_id_, sizeof(device_id_), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  mwcp_host::Identity id{};
  id.device_id = device_id_;
  snprintf(mac_address_, sizeof(mac_address_), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
           mac[5]);
  id.mac_address = mac_known ? mac_address_ : nullptr;
#ifdef CONFIG_IDF_TARGET
  id.chip_model = CONFIG_IDF_TARGET;
#endif
#ifdef CONFIG_IDF_TARGET_ESP32C3
  id.wifi_band = "2.4 GHz";
#endif
  if (radar_ != nullptr) {
    id.configured_model = radar_->mwcp_configured_model();
    id.dimension = radar_->mwcp_dimension();
    id.cap_revision = radar_->mwcp_is_r60() ? "r60-cap-1" : "mwcp-cap-2";
    id.max_targets = radar_->mwcp_max_targets();
    id.features = radar_->mwcp_features();
  } else {
    id.configured_model = "unconfigured";
    id.dimension = "1D";
    id.cap_revision = "unconfigured";
    id.max_targets = 0;
    id.features = mwcp_host::MWCP_CAP_PRESENCE;
  }
#ifdef ESPHOME_PROJECT_VERSION
  id.firmware_version = ESPHOME_PROJECT_VERSION;
#elif defined(MWCP_FIRMWARE_VERSION)
  id.firmware_version = MWCP_FIRMWARE_VERSION;
#else
  id.firmware_version = "mwcp-host";
#endif
#ifdef MWCP_GIT_SHA
  id.git_sha = MWCP_GIT_SHA;
#else
  id.git_sha = nullptr;
#endif
#ifdef MWCP_RELEASE_CHANNEL
  id.release_channel = MWCP_RELEASE_CHANNEL;
#else
  id.release_channel = "development";
#endif
#ifdef MWCP_BUILD_PROFILE
  id.build_profile = MWCP_BUILD_PROFILE;
#else
  id.build_profile = "host-enabled";
#endif
  service_.begin(id, boot_id_);
  slot_pref_[0] = global_preferences->make_preference(1536, 0x4d573001, true);
  slot_pref_[1] = global_preferences->make_preference(1536, 0x4d573002, true);
  prefs_ready_ = true;
  mwcp_host::StoragePort storage{};
  storage.load = load_slot;
  storage.store = store_slot;
  storage.user = this;
  storage.sync = sync_storage;
  mwcp_host::WifiPort wifi{start_scan, poll_scan, start_connect, poll_connect, persist_wifi, rollback_wifi, this};
  service_.set_storage(storage);
  service_.set_wifi(wifi);
  service_.set_radar(&radar_view_);
  service_.set_publish_hook([](void *user) { static_cast<MwcpHost *>(user)->apply_to_radar(); }, this);
  mwcp_host::ScanPlatform scan_platform{platform_start_scan, platform_finish_scan, this};
  scan_owner_.configure(scan_platform);
#ifdef MWCP_OWNED_SCAN
  static bool completion_listener_added = false;
  if (!completion_listener_added && wifi::global_wifi_component != nullptr) {
    g_scan_completion_listener.set_owner(&scan_owner_);
    wifi::global_wifi_component->add_scan_completion_listener(&g_scan_completion_listener);
    completion_listener_added = true;
  }
  scan_completion_registered_ = completion_listener_added;
#else
  scan_completion_registered_ = false;
#endif
  if (!scan_completion_registered_)
    ESP_LOGE(TAG, "Wi-Fi scan unavailable; wifi.scan will fail with UNSUPPORTED");
  service_.set_radar_action(
      [](void *user) {
        auto *radar = static_cast<MwcpRadar *>(user);
        if (radar == nullptr)
          return -1;
        return radar->mwcp_reset_module();
      },
      radar_);
  service_.load_storage();
  // ESPHome runs setup in descending priority. The merged on_boot trigger is
  // -100 and has already restored install, the outer boundary and the host
  // area bindings. This component is -200, so storage did not exist during
  // that trigger. Migrate once from the complete restored source, and only
  // when those bindings exist. 1D firmware never binds them.
  const bool host_areas_bound = area_global_[0] != nullptr || area_global_[1] != nullptr || area_global_[2] != nullptr;
  if (host_areas_bound)
    finish_boot_config();
  else if (service_.has_durable())
    apply_to_radar();
  if (radar_ != nullptr) {
    radar_->mwcp_set_observer(
        [](const mwcp_host::MwcpSample &sample, void *user) {
          auto *self = static_cast<MwcpHost *>(user);
          if (sample.r60_kind != 0) {
            // P-G2-01: kind 5 does not set has_presence. Kind 1 is a real
            // 0x80 0x01 report or a 0x80 0x81 query reply, nothing else.
            mwcp_host::apply_observation(self->radar_view_, sample.r60_kind, sample.presence, sample.distance_cm,
                                         sample.r60_local_x, sample.r60_local_y, sample.local_z_cm, sample.r60_room_x,
                                         sample.r60_room_y, sample.r60_in_boundary, sample.r60_rate, sample.sample_ms);
          } else {
            mwcp_host::apply_frame(self->radar_view_, sample);
          }
          self->service().note_observation();
        },
        this);
  }
  // The rings must hold a full maximal frame (4096-byte payload + header +
  // COBS overhead ~ 4144 wire bytes): with the original 1024-byte rings a
  // max-legal CONFIG_VALIDATE/COMMIT killed the USB data path outright on
  // hardware - the peripheral stopped delivering RX while the CPU kept
  // running (G2 bench finding F-10). 4608 >= any wire frame, so a maximal
  // burst never has to wrap a full ring.
  usb_serial_jtag_driver_config_t cfg = {};
  cfg.rx_buffer_size = 4608;
  cfg.tx_buffer_size = 4608;
  const esp_err_t err = usb_serial_jtag_driver_install(&cfg);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    ESP_LOGW(TAG, "usb install %d", static_cast<int>(err));
  if (logger::global_logger != nullptr) {
    logger::global_logger->add_log_callback(this, [](void *self, uint8_t, const char *, const char *message, size_t) {
      auto *host = static_cast<MwcpHost *>(self);
      if (host->in_log_)
        return;
      host->in_log_ = true;
      host->service().push_log_at(message ? message : "", millis(), "info");
      host->in_log_ = false;
    });
  }
  // RSSI is sampled by a dedicated low-priority task (see sample_rssi_()):
  // esp_wifi_sta_get_ap_info() behind wifi_rssi() can stall for the whole
  // Wi-Fi driver-busy window, and calling it from loop() froze the TX pump
  // on the G2 bench (batch 5-7 "USB wedge").
  xTaskCreate(rssi_task_trampoline_, "mwcp_rssi", 3072, this, 1, reinterpret_cast<TaskHandle_t *>(&rssi_task_));
}

void MwcpHost::rssi_task_trampoline_(void *arg) {
  auto *self = static_cast<MwcpHost *>(arg);
  while (true) {
    vTaskDelay(pdMS_TO_TICKS(2000));
    self->sample_wifi_state_();
  }
}

// Runs in the low-priority sampling task: every query here may block on the
// Wi-Fi driver lock for the duration of a driver-busy window, which is fine
// away from loop() - only RSSI/SSID freshness suffers.
void MwcpHost::sample_wifi_state_() {
  auto *wifi = wifi::global_wifi_component;
  if (wifi == nullptr || !wifi->is_connected())
    return;
  if (service_.scan_pending())
    return;
  char ssid[33]{};
  wifi_ap_record_t ap{};
  if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK)
    return;
  memcpy(ssid, ap.ssid, sizeof(ap.ssid));
  const int rssi = ap.rssi;
  char ip[40] = "null";
  const auto ips = wifi->wifi_sta_ip_addresses();
  if (!ips.empty()) {
    char buf[40]{};
    ips[0].str_to(buf);
    if (buf[0] != 0 && strcmp(buf, "0.0.0.0") != 0)
      snprintf(ip, sizeof(ip), "%s", buf);
  }
  portENTER_CRITICAL(&wifi_cache_mux_);
  memcpy(live_ssid_, ssid, sizeof(live_ssid_));
  strlcpy(live_ip_, ip, sizeof(live_ip_));
  live_rssi_ = rssi;
  live_channel_ = ap.primary;
  have_rssi_ = true;
  portEXIT_CRITICAL(&wifi_cache_mux_);
}

void MwcpHost::apply_to_radar() {
  if (radar_ == nullptr)
    return;
  const uint32_t feat = radar_->mwcp_features();
  const bool legacy = radar_->mwcp_is_r60();
  const bool pose = legacy || (feat & mwcp_host::MWCP_CAP_INSTALL) != 0;
  const bool boundary = legacy || (feat & mwcp_host::MWCP_CAP_BOUNDARY) != 0;
  const bool areas = legacy || (feat & mwcp_host::MWCP_CAP_AREAS) != 0;
  float x = 0, y = 0, z = 0, yaw = 0, pitch = 0, roll = 0;
  if (pose)
    service_.export_install(&x, &y, &z, &yaw, &pitch, &roll);
  radar_->mwcp_set_applying(true);
  if (pose)
    radar_->mwcp_apply_install(x, y, z, yaw, pitch, roll);
  if (boundary) {
    radar_->mwcp_clear_boundary();
    int16_t xy[128];
    int n = 0;
    service_.export_boundary(xy, &n);
    for (int i = 0; i < n; i++)
      radar_->mwcp_add_boundary_point(xy[i * 2], xy[i * 2 + 1]);
  }
  if (areas) {
    for (uint8_t i = 0; i < 3; i++)
      radar_->mwcp_clear_area(i);
    for (int i = 0; i < service_.area_count(); i++) {
      int slot = 0, points = 0;
      bool enabled = false;
      if (!service_.area_slot(i, &slot, &enabled, &points) || !enabled)
        continue;
      for (int p = 0; p < points; p++) {
        int px = 0, py = 0;
        if (service_.area_point(i, p, &px, &py))
          radar_->mwcp_add_area_point(static_cast<uint8_t>(slot), static_cast<float>(px), static_cast<float>(py));
      }
    }
  }
  radar_->mwcp_set_applying(false);
  publish_areas_to_ha();
  publish_polygon_to_ha();
}

void MwcpHost::bind_polygon(text::Text *entity, std::string *global) {
  polygon_text_ = entity;
  polygon_global_ = global;
}

void MwcpHost::publish_polygon_to_ha() {
  if (polygon_text_ == nullptr && polygon_global_ == nullptr)
    return;
  // Static: config commits reach this on the small main task.
  static char text[1024];
  if (!service_.export_boundary_text(text, sizeof(text)))
    return;
  if (polygon_global_ != nullptr)
    *polygon_global_ = text;
  if (polygon_text_ != nullptr)
    polygon_text_->publish_state(text);
}

void MwcpHost::finish_boot_config() {
  mwcp_host::LegacyInstall legacy{};
  const mwcp_host::LegacyInstall *staged = nullptr;
  if (radar_ != nullptr && radar_->mwcp_export_legacy(&legacy)) {
    for (int i = 0; i < 3; i++)
      legacy.area_text[i] = area_global_[i] != nullptr ? area_global_[i]->c_str() : nullptr;
    staged = &legacy;
  }
  if (!service_.adopt_boot_sources(staged)) {
    if (!service_.has_durable())
      ESP_LOGE(TAG, "legacy migration held; area globals were not cleared");
    return;
  }
  apply_to_radar();
}

void MwcpHost::bind_area_slot(uint8_t slot, text::Text *entity, std::string *global) {
  if (slot > 2)
    return;
  area_text_[slot] = entity;
  area_global_[slot] = global;
}

void MwcpHost::publish_areas_to_ha() {
  for (uint8_t slot = 0; slot < 3; slot++) {
    if (area_text_[slot] == nullptr && area_global_[slot] == nullptr)
      continue;
    char text[256];
    if (!service_.export_area_text(slot, text, sizeof(text)))
      text[0] = 0;
    const char *existing = area_global_[slot] != nullptr ? area_global_[slot]->c_str() : "";
    char published[256];
    char global_value[256];
    if (!mwcp_host::publish_area_source(published, sizeof(published), global_value, sizeof(global_value),
                                        service_.has_durable(), text, existing))
      continue;
    if (area_global_[slot] != nullptr)
      *area_global_[slot] = global_value;
    if (area_text_[slot] != nullptr)
      area_text_[slot]->publish_state(published);
  }
}

bool MwcpHost::commit_area_text(uint8_t slot, const char *text) {
  if (!service_.apply_area_text(slot, text, millis()))
    return false;
  apply_to_radar();
  return true;
}

bool MwcpHost::submit_polygon(const char *text) {
  // The committed canonical text is the only value published. Template text
  // must not be optimistic: TemplateText::control publishes the raw input
  // after set_action and would overwrite this.
  // Static: HA text callbacks reach this from the small main task stack.
  static char published[1024];
  const bool ok = service_.commit_polygon_text(text, millis(), published, sizeof(published));
  if (polygon_global_ != nullptr)
    *polygon_global_ = published;
  if (polygon_text_ != nullptr)
    polygon_text_->publish_state(published);
  if (ok)
    apply_to_radar();
  return ok;
}

bool MwcpHost::submit_number(const char *key, float value) {
  if (!service_.apply_ha_number(key, value, millis()))
    return false;
  apply_to_radar();
  return true;
}

void MwcpHost::loop() {
  const uint32_t now = millis();
  // Keep the service's WIFI_STATUS fields truthful for a YAML-connected
  // device (G2 F-8). All Wi-Fi queries live in the sampling task; this path
  // only copies the cache - wifi_ssid_to()/wifi_rssi() from loop() stalled
  // the main loop for whole driver-busy windows (G2 bench, batches 5-7
  // "USB wedge").
  if (wifi::global_wifi_component != nullptr) {
    const bool live_connected = wifi::global_wifi_component->is_connected();
    char live_ssid[33];
    char live_ip[40];
    int live_rssi = 0;
    int live_channel = 0;
    bool rssi_known = false;
    portENTER_CRITICAL(&wifi_cache_mux_);
    memcpy(live_ssid, live_ssid_, sizeof(live_ssid));
    strlcpy(live_ip, live_ip_, sizeof(live_ip));
    if (live_connected && have_rssi_) {
      live_rssi = live_rssi_;
      live_channel = live_channel_;
      rssi_known = true;
    }
    portEXIT_CRITICAL(&wifi_cache_mux_);
    service_.note_wifi_state(live_connected, live_ssid, live_connected ? live_ip : "null", rssi_known, live_rssi,
                             live_channel);
  }
  int n = usb_serial_jtag_read_bytes(rx_, sizeof(rx_), 0);
  if (n > 0)
    parser_.push(rx_, static_cast<size_t>(n), now, on_frame, on_error, this);
  parser_.poll(now, on_error, this);
  // Deferred dispatch (F-10 fix): dispatch the stashed request only after
  // the parser has consumed everything the driver had, keeping the USB RX
  // FIFO drained during the long parse. The stash owns its payload
  // (G2-R3-01); dispatching reads the stash synchronously, and nothing
  // rewrites it until the next on_frame.
  if (deferred_.has()) {
    mwcp_dispatch_request(service_, link_, now, deferred_.session_id_, deferred_.request_id_, deferred_.code_,
                          deferred_.payload_, deferred_.payload_length_);
    deferred_.clear();
  }
  // G2-R3-01 (r3d): forward the kept same-id/different-body conflict to the
  // Service AFTER the original request. The Service's replay cache answers
  // ID_REUSE (protocol 3.2) without executing the conflicting body. The
  // slot is static and single; this stays bounded and keeps the RX
  // callback copy-only.
  if (deferred_.has_conflict()) {
    mwcp_dispatch_request(service_, link_, now, deferred_.conflict_session_, deferred_.conflict_request_,
                          deferred_.conflict_code_, deferred_.conflict_payload_, deferred_.conflict_length_);
    deferred_.clear_conflict();
  }
  link_.pump([&](const uint8_t *data, size_t want) { return usb_serial_jtag_write_bytes(data, want, 0); }, now);
  scan_owner_.tick(now);
  service_.poll(now);
  mwcp_forward_events(service_, link_);
  if (service_.restart_pending() && link_.control_accepted_by_driver() && usb_serial_jtag_wait_tx_done(0) == ESP_OK) {
    service_.ack_restart();
    esp_restart();
  }
}

}  // namespace mmwave_host
}  // namespace esphome
