#include "mwcp_service.h"

#include <cstdio>
#include <cstring>
#include <string>

static int g_failed = 0;

static void expect(bool ok, const char *name) {
  if (!ok) {
    std::fprintf(stderr, "FAIL %s\n", name);
    g_failed++;
  }
}

struct MemStore {
  bool present[2];
  uint8_t data[2][4096];
  size_t len[2];
  bool fail_store;
  int corrupt;
};

static bool mem_load(void *user, int slot, uint8_t *dst, size_t len) {
  MemStore *m = static_cast<MemStore *>(user);
  if (slot < 0 || slot > 1 || !m->present[slot] || m->len[slot] < len)
    return false;
  std::memcpy(dst, m->data[slot], len);
  if (m->corrupt == slot + 1)
    dst[16] ^= 0xff;
  return true;
}

static bool mem_store(void *user, int slot, const uint8_t *src, size_t len) {
  MemStore *m = static_cast<MemStore *>(user);
  if (m->fail_store || len > sizeof(m->data[0]))
    return false;
  std::memcpy(m->data[slot], src, len);
  m->len[slot] = len;
  m->present[slot] = true;
  return true;
}

struct WifiFake {
  int scans;
  int connects;
  bool persist_ok;
  bool rolled;
  char last_ssid[33];
};

static mwcp_host::ScanStart wifi_scan(void *user) {
  static_cast<WifiFake *>(user)->scans++;
  return mwcp_host::ScanStart::kStarted;
}
static int wifi_poll_scan(void *user, mwcp_host::WifiAp *out, int cap, bool *truncated) {
  (void) user;
  if (cap < 2)
    return 0;
  std::snprintf(out[0].ssid, sizeof(out[0].ssid), "b");
  out[0].rssi = -70;
  std::snprintf(out[0].auth, sizeof(out[0].auth), "wpa2_psk");
  out[0].hidden = false;
  std::snprintf(out[1].ssid, sizeof(out[1].ssid), "a");
  out[1].rssi = -40;
  std::snprintf(out[1].auth, sizeof(out[1].auth), "open");
  out[1].hidden = false;
  *truncated = false;
  return 2;
}
static bool wifi_connect(void *user, const char *ssid, const char *, const char *) {
  WifiFake *w = static_cast<WifiFake *>(user);
  w->connects++;
  std::snprintf(w->last_ssid, sizeof(w->last_ssid), "%s", ssid);
  return true;
}
static int wifi_poll_connect(void *user, char *ip, size_t ip_cap, int *rssi) {
  (void) user;
  std::snprintf(ip, ip_cap, "10.0.0.8");
  *rssi = -48;
  return 1;
}
static bool wifi_persist(void *user, const char *, const char *) { return static_cast<WifiFake *>(user)->persist_ok; }
static bool wifi_rollback(void *user) {
  static_cast<WifiFake *>(user)->rolled = true;
  return true;
}

static mwcp_host::Identity ident() {
  mwcp_host::Identity id{};
  id.device_id = "g2-host";
  id.configured_model = "r60abd1";
  id.dimension = "2D";
  id.firmware_version = "g2";
  id.git_sha = "9a524b8";
  id.release_channel = "development";
  id.build_profile = "host-test";
  id.cap_revision = "r60-cap-1";
  id.max_targets = 1;
  return id;
}

static void call(mwcp_host::Service &svc, uint32_t now, uint32_t session, uint32_t req, uint16_t code, const char *json,
                 char *out, size_t cap, uint32_t *sid, bool *sent) {
  *sent =
      svc.handle(now, session, req, code, reinterpret_cast<const uint8_t *>(json), std::strlen(json), out, cap, sid);
}

static void test_network_metadata() {
  mwcp_host::Service svc;
  auto id = ident();
  id.chip_model = "esp32c3";
  id.mac_address = "00:11:22:33:44:55";
  id.wifi_band = "2.4 GHz";
  svc.begin(id, "0123456789abcdef0123456789abcdef");
  char out[2048];
  uint32_t sid = 0;
  bool sent = false;
  call(svc, 1000, 0, 1, 0x0001,
       "{\"client\":{\"name\":\"test\",\"version\":\"1\"},\"nonce\":\"0123456789abcdef0123456789abcdef\","
       "\"protocol\":{\"major\":1,\"minor_max\":0},\"max_payload\":4096}",
       out, sizeof(out), &sid, &sent);
  call(svc, 2000, sid, 2, 0x0010, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"chip_model\":\"esp32c3\""), "reported chip model");
  expect(std::strstr(out, "\"mac_address\":\"00:11:22:33:44:55\""), "reported station MAC");
  svc.note_wifi_state(true, "Lab", "192.168.1.50", true, -45, 6);
  call(svc, 3000, sid, 3, 0x0050, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"band\":\"2.4 GHz\""), "connected radio band");
  expect(std::strstr(out, "\"channel\":6"), "connected radio channel");
  expect(std::strstr(out, "\"rssi_dbm\":-45"), "connected RSSI retained");
  svc.note_wifi_state(false, "", "null", false, 0);
  call(svc, 4000, sid, 4, 0x0050, "{}", out, sizeof(out), &sid, &sent);
  expect(std::strstr(out, "\"band\":null,\"channel\":null"), "disconnect clears radio metadata");
}

static bool hello(mwcp_host::Service &svc, char *out, size_t cap, uint32_t *sid) {
  bool sent = false;
  call(svc, 1000, 0, 1, 0x0001,
       "{\"client\":{\"name\":\"test\",\"version\":\"1\"},\"nonce\":\"0123456789abcdef0123456789abcdef\","
       "\"protocol\":{\"major\":1,\"minor_max\":0},\"max_payload\":4096}",
       out, cap, sid, &sent);
  return sent;
}

static bool page_has(mwcp_host::Service &svc, uint32_t sid, char *out, const char *needle) {
  bool sent = false;
  call(svc, 1100, sid, 2, 0x0011, "{}", out, 4096, &sid, &sent);
  for (int page = 0; page < 12; page++) {
    if (!sent)
      return false;
    if (std::strstr(out, needle))
      return true;
    const char *cursor = std::strstr(out, "\"next_cursor\":\"");
    if (!cursor)
      return false;
    cursor += std::strlen("\"next_cursor\":\"");
    const char *end = std::strchr(cursor, '"');
    if (!end || end - cursor > 80)
      return false;
    char body[160];
    std::snprintf(body, sizeof(body), "{\"cursor\":\"%.*s\"}", static_cast<int>(end - cursor), cursor);
    call(svc, static_cast<uint32_t>(1200 + page), sid, static_cast<uint32_t>(3 + page), 0x0011, body, out, 4096, &sid,
         &sent);
  }
  return false;
}

static bool config_objects_legal(const char *page) {
  const char *p = page;
  while ((p = std::strstr(p, "\"kind\":\"config\"")) != nullptr) {
    const char *end = std::strchr(p, '}');
    if (!end)
      return false;
    for (const char *s = p; s + 11 < end; s++) {
      if (std::memcmp(s, "\"supported\"", 11) == 0)
        return false;
    }
    p = end + 1;
  }
  return true;
}

// Walks real catalog pages. Request ids start at req and stay above it.
static bool pages_legal(mwcp_host::Service &svc, uint32_t sid, char *out, uint32_t now, uint32_t req,
                        const char *needle, const char *needle2) {
  bool sent = false;
  bool found = needle == nullptr;
  bool found2 = needle2 == nullptr;
  // A full catalog is 10 RPCs, the per-second budget. Start a fresh window
  // and do not step the clock backwards behind an earlier page walk.
  call(svc, now, sid, req, 0x0011, "{}", out, 4096, &sid, &sent);
  for (int page = 0; page < 12; page++) {
    if (!sent || !config_objects_legal(out))
      return false;
    if (needle && std::strstr(out, needle))
      found = true;
    if (needle2 && std::strstr(out, needle2))
      found2 = true;
    const char *cursor = std::strstr(out, "\"next_cursor\":\"");
    if (!cursor)
      return found && found2;
    cursor += std::strlen("\"next_cursor\":\"");
    const char *end = std::strchr(cursor, '"');
    if (!end || end - cursor > 80)
      return false;
    char body[160];
    std::snprintf(body, sizeof(body), "{\"cursor\":\"%.*s\"}", static_cast<int>(end - cursor), cursor);
    call(svc, now + 1 + static_cast<uint32_t>(page), sid, req + 1 + static_cast<uint32_t>(page), 0x0011, body, out,
         4096, &sid, &sent);
  }
  return false;
}

static int g_shared_pubs = 0;
static float g_shared_yaw = -999;
static void note_shared_publish(void *user) {
  g_shared_pubs++;
  float yaw = 0;
  static_cast<mwcp_host::Service *>(user)->export_install(nullptr, nullptr, nullptr, &yaw, nullptr, nullptr);
  g_shared_yaw = yaw;
}

static void test_model_frames() {
  char out[4096];
  uint32_t sid = 0;
  bool sent = false;
  mwcp_host::Service legacy;
  auto id = ident();
  legacy.begin(id, "0123456789abcdef0123456789abcdef");
  expect(hello(legacy, out, sizeof(out), &sid), "legacy hello");
  expect(page_has(legacy, sid, out,
                  "\"id\":\"position.xy\",\"supported\":true,\"max_targets\":1,\"target_id_stable\":false,"
                  "\"expected_interval_ms\":2000"),
         "legacy xy catalog bytes");
  expect(pages_legal(legacy, sid, out, 5000, 20, nullptr, nullptr), "legacy config catalog has no supported");

  mwcp_host::Service r60;
  id.features = mwcp_host::MWCP_CAP_R60;
  r60.begin(id, "0123456789abcdef0123456789abcdef");
  expect(hello(r60, out, sizeof(out), &sid), "r60 hello");
  expect(page_has(r60, sid, out,
                  "\"id\":\"position.xy\",\"supported\":true,\"max_targets\":1,\"target_id_stable\":false,"
                  "\"expected_interval_ms\":2000"),
         "r60 mask keeps legacy xy bytes");
  expect(pages_legal(r60, sid, out, 5000, 20, nullptr, nullptr), "r60 config catalog has no supported");

  mwcp_host::Service one;
  id = ident();
  id.configured_model = "ld2410b";
  id.dimension = "1D";
  id.cap_revision = "mwcp-cap-2";
  id.max_targets = 1;
  id.features = mwcp_host::MWCP_CAP_PRESENCE | mwcp_host::MWCP_CAP_DISTANCE | mwcp_host::MWCP_CAP_MOTION |
                mwcp_host::MWCP_CAP_RESET;
  one.begin(id, "0123456789abcdef0123456789abcdef");
  expect(hello(one, out, sizeof(out), &sid), "1d hello");
  expect(page_has(one, sid, out, "\"id\":\"position.xy\",\"supported\":false"), "1d xy unsupported");
  call(one, 2000, sid, 30, 0x0020, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "install.z_cm") == nullptr, "1d config omits install");
  call(one, 2100, sid, 31, 0x0022,
       "{\"base_revision\":\"1\",\"op_id\":\"11111111-2222-3333-4444-555555555555\",\"changes\":{\"install.z_"
       "cm\":600}}",
       out, sizeof(out), &sid, &sent);
  int z = 0;
  one.config_z(&z);
  expect(sent && std::strstr(out, "UNSUPPORTED") && z == 220, "1d install write rejected");
  call(one, 2200, sid, 32, 0x0040, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "radar.reset_module"), "reset stays when supported");

  mwcp_host::Service fixed;
  id.features = mwcp_host::MWCP_CAP_PRESENCE | mwcp_host::MWCP_CAP_DISTANCE;
  fixed.begin(id, "0123456789abcdef0123456789abcdef");
  expect(hello(fixed, out, sizeof(out), &sid), "no-reset hello");
  call(fixed, 2300, sid, 33, 0x0040, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "device.restart") && std::strstr(out, "radar.reset_module") == nullptr,
         "reset action removed");

  mwcp_host::RadarView view{};
  mwcp_host::MwcpSample sample{};
  sample.sample_ms = 5000;
  sample.has_presence = true;
  sample.presence = true;
  sample.has_distance = true;
  sample.distance_cm = 123;
  sample.has_motion = true;
  sample.motion_state = 1;
  sample.target_count = 1;
  sample.targets[0].slot = 0;
  sample.targets[0].range = true;
  sample.targets[0].range_cm = 123;
  mwcp_host::apply_frame(view, sample);
  expect(view.target_n == 1 && view.has_distance && view.distance_cm == 123, "frame copies range");
  one.set_radar(&view);
  call(one, 5000, sid, 40, 0x0030, "{\"streams\":[{\"id\":\"telemetry\",\"max_rate_hz\":1}]}", out, sizeof(out),
       &sid, &sent);
  expect(sent, "telemetry subscribed");
  one.poll(5000);
  char event[2048];
  uint16_t code = 0;
  expect(one.next_event(event, sizeof(event), &code) && code == 0x8001, "telemetry event");
  expect(std::strstr(event, "\"range_cm\":123") && std::strstr(event, "local_cm") == nullptr, "1d target json");
  expect(std::strstr(event, "\"boundary\":\"not_applicable\"") && std::strstr(event, "\"speed_cm_s\":null"),
         "1d speed and boundary");
  expect(std::strstr(event, "\"speed.cm_s\":{\"value\":null,\"quality\":\"unsupported\""),
         "top speed unsupported");

  mwcp_host::MwcpSample gone{};
  gone.sample_ms = 6000;
  gone.has_presence = true;
  gone.presence = false;
  mwcp_host::apply_frame(view, gone);
  expect(!view.has_distance && view.target_n == 0, "absent distance cleared not zeroed");

  mwcp_host::MwcpSample xy{};
  xy.sample_ms = 8000;
  xy.has_presence = true;
  xy.presence = true;
  xy.target_count = 1;
  xy.targets[0].slot = 1;
  xy.targets[0].xy = true;
  xy.targets[0].local_x_cm = 10;
  xy.targets[0].local_y_cm = -20;
  xy.targets[0].has_room = true;
  xy.targets[0].room_x_cm = 30.5f;
  xy.targets[0].room_y_cm = 40;
  xy.targets[0].in_boundary = true;
  xy.targets[0].has_speed = true;
  xy.targets[0].speed_cm_s = 12.5f;
  mwcp_host::apply_frame(view, xy);
  view.source_seq = 2;
  one.poll(8000);
  expect(one.next_event(event, sizeof(event), &code) && code == 0x8001, "2d telemetry event");
  expect(std::strstr(event, "\"id\":\"t1\"") && std::strstr(event, "\"local_cm\":[10.0,-20.0]") &&
             std::strstr(event, "\"speed_cm_s\":12.5") && std::strstr(event, "range_cm") == nullptr,
         "2d same-frame target");
  expect(pages_legal(one, sid, out, 9000, 50,
                     "\"id\":\"install.x_cm\",\"type\":\"number\",\"unit\":\"cm\",\"minimum\":-2000,"
                     "\"maximum\":2000,\"step\":1,\"writable\":false,\"domain\":\"host\"",
                     nullptr),
         "1d install is listed but not writable");
}

static void test_shared_config() {
  MemStore mem{};
  mwcp_host::Service svc;
  auto id = ident();
  id.configured_model = "ld2450";
  id.dimension = "2D";
  id.cap_revision = "mwcp-cap-2";
  id.max_targets = 3;
  id.features = mwcp_host::MWCP_CAP_PRESENCE | mwcp_host::MWCP_CAP_DISTANCE | mwcp_host::MWCP_CAP_XY |
                mwcp_host::MWCP_CAP_SPEED | mwcp_host::MWCP_CAP_AREAS | mwcp_host::MWCP_CAP_INSTALL |
                mwcp_host::MWCP_CAP_BOUNDARY | mwcp_host::MWCP_CAP_RESET;
  svc.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort storage{mem_load, mem_store, &mem};
  svc.set_storage(storage);
  svc.set_publish_hook(note_shared_publish, &svc);
  mwcp_host::LegacyInstall legacy{};
  legacy.x = 10;
  legacy.y = -20;
  legacy.z = 180;
  legacy.yaw = 15;
  legacy.has_polygon = true;
  legacy.polygon_n = 4;
  const int16_t poly[] = {0, 0, 100, 0, 100, 100, 0, 100};
  std::memcpy(legacy.polygon_xy, poly, sizeof(poly));
  expect(svc.migrate_legacy(legacy), "first legacy migration");
  float x = 0, y = 0, z = 0, yaw = 0, pitch = 0, roll = 0;
  svc.export_install(&x, &y, &z, &yaw, &pitch, &roll);
  int n = 0;
  svc.export_boundary(nullptr, &n);
  expect(x == 10 && y == -20 && z == 180 && yaw == 15 && n == 4, "migration copied install and polygon");
  legacy.z = 200;
  expect(!svc.migrate_legacy(legacy), "migration does not repeat");
  svc.export_install(&x, &y, &z, &yaw, &pitch, &roll);
  expect(z == 180 && std::strcmp(svc.revision(), "1") == 0, "durable host config wins over a later global");

  char out[4096];
  uint32_t sid = 0;
  bool sent = false;
  expect(hello(svc, out, sizeof(out), &sid), "2d hello");
  expect(pages_legal(svc, sid, out, 4000, 2,
                     "\"id\":\"install.x_cm\",\"type\":\"number\",\"unit\":\"cm\",\"minimum\":-2000,"
                     "\"maximum\":2000,\"step\":1,\"writable\":true,\"domain\":\"host\"",
                     "\"id\":\"geometry.boundary_cm\",\"type\":\"array\",\"unit\":\"cm\",\"writable\":true,"
                     "\"domain\":\"host\""),
         "2d config is writable and schema-legal");
  g_shared_pubs = 0;
  call(svc, 6000, sid, 30, 0x0022,
       "{\"base_revision\":\"1\",\"op_id\":\"aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee\",\"changes\":{\"install.yaw_deg\":30}}",
       out, sizeof(out), &sid, &sent);
  svc.export_install(nullptr, nullptr, nullptr, &yaw, nullptr, nullptr);
  expect(sent && std::strstr(out, "\"revision\":\"2\"") && yaw == 30 && g_shared_pubs == 1 && g_shared_yaw == 30,
         "usb commit updates the shared value");
  expect(svc.apply_ha_number("install.yaw_deg", 45, 6100), "ha number commit");
  svc.export_install(nullptr, nullptr, nullptr, &yaw, nullptr, nullptr);
  expect(yaw == 45 && std::strcmp(svc.revision(), "3") == 0 && g_shared_yaw == 45, "ha and usb share the value");
  call(svc, 6200, sid, 31, 0x0022,
       "{\"base_revision\":\"2\",\"op_id\":\"bbbbbbbb-bbbb-cccc-dddd-eeeeeeeeeeee\",\"changes\":{\"install.yaw_deg\":10}}",
       out, sizeof(out), &sid, &sent);
  svc.export_install(nullptr, nullptr, nullptr, &yaw, nullptr, nullptr);
  expect(sent && std::strstr(out, "REVISION_CONFLICT") && yaw == 45 && std::strcmp(svc.revision(), "3") == 0,
         "stale draft does not apply");
  mem.fail_store = true;
  expect(!svc.apply_ha_number("install.yaw_deg", 60, 6300), "storage failure rejected");
  svc.export_install(nullptr, nullptr, nullptr, &yaw, nullptr, nullptr);
  expect(yaw == 45 && std::strcmp(svc.revision(), "3") == 0, "storage failure rolls back");
  mem.fail_store = false;

  expect(!svc.apply_ha_changes("{\"geometry.boundary_cm\":[[0,0],[1,0]]}", 6400), "short polygon rejected");
  svc.export_boundary(nullptr, &n);
  expect(n == 4, "rejected polygon leaves the old boundary");
  expect(svc.apply_ha_changes("{\"geometry.boundary_cm\":null}", 6500), "boundary clear");
  svc.export_boundary(nullptr, &n);
  expect(n == 0, "boundary cleared");
  expect(svc.apply_ha_changes("{\"geometry.boundary_cm\":[[0,0],[100,0],[100,100],[0,100]]}", 6600), "boundary set");
  svc.export_boundary(nullptr, &n);
  expect(n == 4, "nonempty polygon stored");
  expect(svc.apply_area_text(0, "0,0;100,0;100,100", 6700), "area commit");
  expect(svc.area_count() == 1, "one area");
  expect(svc.apply_ha_number("install.x_cm", 12, 6800), "install change after area");
  char area[128];
  expect(svc.area_count() == 1 && svc.export_area_text(0, area, sizeof(area)) && std::strstr(area, "0,0"),
         "install change keeps the area");
  svc.export_boundary(nullptr, &n);
  svc.export_install(&x, nullptr, nullptr, &yaw, nullptr, nullptr);
  expect(n == 4 && x == 12 && yaw == 45, "area commit keeps the boundary");

  mwcp_host::Service restored;
  restored.begin(id, "ffffffffffffffffffffffffffffffff");
  restored.set_storage(storage);
  restored.load_storage();
  float rx = 0, ryaw = 0;
  int rn = 0;
  restored.export_install(&rx, nullptr, nullptr, &ryaw, nullptr, nullptr);
  restored.export_boundary(nullptr, &rn);
  char rarea[128];
  expect(rx == 12 && ryaw == 45 && rn == 4 && restored.area_count() == 1 &&
             restored.export_area_text(0, rarea, sizeof(rarea)) && std::strstr(rarea, "0,0") &&
             std::strcmp(restored.revision(), svc.revision()) == 0,
         "reboot reloads the host record");
}

static std::string template_text_after_control(bool optimistic, const char *input, const char *action_published) {
  // ESPHome TemplateText::control runs set_action, then publishes the raw
  // input when optimistic is set. See template_text.cpp control().
  std::string state = action_published ? action_published : "";
  if (optimistic)
    state = input ? input : "";
  return state;
}

static bool load_text(const char *rel, std::string *out) {
  const char *prefixes[] = {"", "submodules/mmwave-component/", "../", "../../", "../../../"};
  for (const char *prefix : prefixes) {
    const std::string path = std::string(prefix) + rel;
    FILE *file = std::fopen(path.c_str(), "rb");
    if (!file)
      continue;
    std::string data;
    char buf[1024];
    size_t n = 0;
    while ((n = std::fread(buf, 1, sizeof(buf), file)) > 0)
      data.append(buf, n);
    std::fclose(file);
    *out = data;
    return true;
  }
  return false;
}

static std::string entity_window(const std::string &text, const char *marker) {
  const size_t at = text.find(marker);
  if (at == std::string::npos)
    return "";
  const size_t next = text.find("\n    name:", at + std::strlen(marker));
  if (next == std::string::npos)
    return text.substr(at);
  return text.substr(at, next - at);
}

static void test_polygon_publish_source() {
  MemStore mem{};
  mwcp_host::Service svc;
  auto id = ident();
  id.configured_model = "ld2450";
  id.dimension = "2D";
  id.features = mwcp_host::MWCP_CAP_BOUNDARY;
  svc.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort storage{mem_load, mem_store, &mem};
  svc.set_storage(storage);
  char published[256];
  expect(svc.commit_polygon_text("0,0;100,0;100,100;0,100", 1000, published, sizeof(published)), "legal polygon commits");
  expect(std::strcmp(published, "0,0;100,0;100,100;0,100") == 0, "legal polygon publishes canonical text");
  const char *revision = svc.revision();
  char saved[24];
  std::snprintf(saved, sizeof(saved), "%s", revision);
  expect(!svc.commit_polygon_text("0,0;100,0", 1100, published, sizeof(published)), "short polygon rejected");
  expect(std::strcmp(published, "0,0;100,0;100,100;0,100") == 0, "rejection publishes the committed polygon");
  expect(std::strcmp(svc.revision(), saved) == 0, "rejection keeps the revision");
  int n = 0;
  svc.export_boundary(nullptr, &n);
  expect(n == 4, "rejection keeps the radar boundary");
  const std::string kept = template_text_after_control(false, "0,0;100,0", published);
  const std::string overwritten = template_text_after_control(true, "0,0;100,0", published);
  expect(kept == published, "non-optimistic entity keeps the committed text");
  expect(overwritten == "0,0;100,0" && overwritten != kept, "optimistic mode would hide the committed text");
  mem.fail_store = true;
  expect(!svc.commit_polygon_text("0,0;50,0;50,50", 1200, published, sizeof(published)), "polygon storage failure");
  mem.fail_store = false;
  expect(std::strcmp(published, "0,0;100,0;100,100;0,100") == 0, "storage failure publishes the old polygon");
  expect(std::strcmp(svc.revision(), saved) == 0, "storage failure keeps the revision");
  expect(svc.commit_polygon_text("", 1300, published, sizeof(published)), "polygon clear commits");
  expect(published[0] == 0, "clear publishes an empty polygon");
  svc.export_boundary(nullptr, &n);
  expect(n == 0, "clear removes the boundary");

  const char *models[] = {"ld2450.yaml", "ld2451.yaml", "ld2452.yaml", "ld2453.yaml", "ld2454.yaml",
                          "r60abd1_mwcp.yaml"};
  for (const char *model : models) {
    std::string text;
    const std::string rel = std::string("tests/common/") + model;
    expect(load_text(rel.c_str(), &text), model);
    const std::string window = entity_window(text, "Zone Polygon");
    expect(window.find("optimistic: false") != std::string::npos, "zone polygon is not optimistic");
    expect(window.find("optimistic: true") == std::string::npos, "zone polygon has no optimistic overwrite");
    expect(window.find("submit_polygon") != std::string::npos, "zone polygon uses the host submit path");
    expect(window.find("publish_state") == std::string::npos, "zone polygon does not publish the raw input");
    expect(window.find("g_polygon) = x") == std::string::npos, "zone polygon does not store the raw input");
  }
  std::string areas;
  expect(load_text("tests/common/_areas_host.yaml", &areas), "areas host yaml");
  expect(areas.find("finish_boot_config") == std::string::npos, "area bind does not migrate before storage");
  expect(areas.find("bind_area_slot") != std::string::npos, "area bind still attaches restored globals");
  expect(areas.find("optimistic: true") == std::string::npos, "area text stays non-optimistic");
  int area_false = 0;
  for (size_t at = 0; (at = areas.find("optimistic: false", at)) != std::string::npos; at += 17)
    area_false++;
  expect(area_false == 3, "three area texts stay non-optimistic");
}

static void test_legacy_area_migration() {
  char area0[] = "0,0;200,0;200,80";
  char area1[] = "";
  char area2[] = "5,5;40,5;40,30;10,30";
  const char area0_saved[] = "0,0;200,0;200,80";
  const char area2_saved[] = "5,5;40,5;40,30;10,30";
  mwcp_host::LegacyInstall legacy{};
  legacy.x = 30;
  legacy.y = 40;
  legacy.z = 210;
  legacy.yaw = 20;
  legacy.has_polygon = true;
  legacy.polygon_n = 4;
  const int16_t poly[] = {0, 0, 300, 0, 300, 200, 0, 200};
  std::memcpy(legacy.polygon_xy, poly, sizeof(poly));
  legacy.area_text[0] = area0;
  legacy.area_text[1] = area1;
  legacy.area_text[2] = area2;

  MemStore mem{};
  mwcp_host::Service svc;
  auto id = ident();
  id.configured_model = "ld2450";
  id.dimension = "2D";
  id.cap_revision = "mwcp-cap-2";
  id.max_targets = 3;
  id.features = mwcp_host::MWCP_CAP_PRESENCE | mwcp_host::MWCP_CAP_DISTANCE | mwcp_host::MWCP_CAP_XY |
                mwcp_host::MWCP_CAP_SPEED | mwcp_host::MWCP_CAP_AREAS | mwcp_host::MWCP_CAP_INSTALL |
                mwcp_host::MWCP_CAP_BOUNDARY | mwcp_host::MWCP_CAP_RESET;
  svc.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort storage{mem_load, mem_store, &mem};
  svc.set_storage(storage);
  expect(svc.adopt_boot_sources(&legacy), "first boot migrates staged areas");
  expect(svc.has_durable() && std::strcmp(svc.revision(), "1") == 0, "migration creates one host revision");
  legacy.z = 999;
  expect(svc.adopt_boot_sources(&legacy), "durable boot does not migrate again");
  float x = 0, z = 0, yaw = 0;
  svc.export_install(&x, nullptr, &z, &yaw, nullptr, nullptr);
  int n = 0;
  svc.export_boundary(nullptr, &n);
  char got0[128];
  char got2[128];
  expect(x == 30 && z == 210 && yaw == 20 && n == 4, "migration keeps install and boundary");
  expect(svc.area_count() == 2 && svc.export_area_text(0, got0, sizeof(got0)) && std::strcmp(got0, area0_saved) == 0 &&
             svc.export_area_text(2, got2, sizeof(got2)) && std::strcmp(got2, area2_saved) == 0,
         "migration stores both legal areas");
  char entity[128];
  char global_value[128];
  expect(mwcp_host::publish_area_source(entity, sizeof(entity), global_value, sizeof(global_value), svc.has_durable(),
                                        got0, area0),
         "durable publish uses the host area");
  expect(std::strcmp(entity, area0_saved) == 0 && std::strcmp(global_value, area0_saved) == 0,
         "entity and global follow the host area");
  char out[8192];
  uint32_t sid = 0;
  bool sent = false;
  expect(hello(svc, out, sizeof(out), &sid), "area migration hello");
  call(svc, 2000, sid, 30, 0x0020, "{}", out, sizeof(out), &sid, &sent);
  bool saw_areas = false;
  for (int page = 0; page < 8 && sent; page++) {
    if (std::strstr(out, "[0,0],[200,0],[200,80]") && std::strstr(out, "[5,5],[40,5],[40,30],[10,30]"))
      saw_areas = true;
    const char *cursor = std::strstr(out, "\"next_cursor\":\"cfg:");
    if (!cursor)
      break;
    cursor += std::strlen("\"next_cursor\":\"");
    const char *end = std::strchr(cursor, '"');
    if (!end || end - cursor > 80)
      break;
    char body[160];
    std::snprintf(body, sizeof(body), "{\"cursor\":\"%.*s\"}", static_cast<int>(end - cursor), cursor);
    call(svc, static_cast<uint32_t>(2100 + page), sid, static_cast<uint32_t>(31 + page), 0x0020, body, out, sizeof(out),
         &sid, &sent);
  }
  expect(saw_areas, "CONFIG_GET returns the migrated areas");

  mwcp_host::Service restored;
  restored.begin(id, "ffffffffffffffffffffffffffffffff");
  restored.set_storage(storage);
  restored.load_storage();
  char conflict[] = "9,9;8,8;7,7";
  mwcp_host::LegacyInstall again{};
  again.z = 1;
  again.area_text[0] = conflict;
  const char *loaded_rev = restored.revision();
  char rev_saved[24];
  std::snprintf(rev_saved, sizeof(rev_saved), "%s", loaded_rev);
  expect(restored.adopt_boot_sources(&again), "existing host record wins");
  expect(std::strcmp(restored.revision(), rev_saved) == 0, "reboot does not bump the revision");
  restored.export_area_text(0, got0, sizeof(got0));
  restored.export_install(nullptr, nullptr, &z, nullptr, nullptr, nullptr);
  expect(std::strcmp(got0, area0_saved) == 0 && z == 210, "old globals do not replace the host record");
  expect(mwcp_host::publish_area_source(entity, sizeof(entity), global_value, sizeof(global_value), true, got0, conflict),
         "durable host may replace a conflicting global");
  expect(std::strcmp(entity, area0_saved) == 0, "published text is the host area, not the old global");

  char invalid[] = "0,0;100,0";
  char invalid_saved[32];
  std::snprintf(invalid_saved, sizeof(invalid_saved), "%s", invalid);
  mwcp_host::LegacyInstall bad{};
  bad.x = 77;
  bad.z = 10;
  bad.area_text[0] = invalid;
  MemStore empty{};
  mwcp_host::Service held;
  held.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort empty_storage{mem_load, mem_store, &empty};
  held.set_storage(empty_storage);
  expect(!held.adopt_boot_sources(&bad), "invalid area holds migration");
  expect(!held.has_durable() && held.area_count() == 0, "invalid area is not stored");
  held.export_install(&x, nullptr, &z, nullptr, nullptr, nullptr);
  expect(x == 0 && z == 220, "failed migration does not keep a partial install");
  expect(std::strcmp(invalid, invalid_saved) == 0, "invalid global is left unchanged");
  expect(std::strcmp(held.storage_state(), "degraded") == 0, "invalid migration is visible");
  expect(!empty.present[0] && !empty.present[1], "invalid migration writes no blob");
  expect(!mwcp_host::publish_area_source(entity, sizeof(entity), global_value, sizeof(global_value), held.has_durable(),
                                         "", invalid),
         "empty host does not clear the old area");
  expect(std::strcmp(invalid, invalid_saved) == 0, "refused publish leaves the old area");

  char legal[] = "0,0;10,0;10,10";
  char legal_saved[32];
  std::snprintf(legal_saved, sizeof(legal_saved), "%s", legal);
  mwcp_host::LegacyInstall stored{};
  stored.x = 12;
  stored.z = 50;
  stored.area_text[0] = legal;
  MemStore failing{};
  failing.fail_store = true;
  mwcp_host::Service broke;
  broke.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort failing_storage{mem_load, mem_store, &failing};
  broke.set_storage(failing_storage);
  expect(!broke.adopt_boot_sources(&stored), "storage failure holds migration");
  expect(!broke.has_durable() && broke.area_count() == 0, "storage failure keeps areas empty");
  broke.export_install(&x, nullptr, &z, nullptr, nullptr, nullptr);
  expect(x == 0 && z == 220, "storage failure rolls the install back");
  expect(std::strcmp(legal, legal_saved) == 0, "storage failure leaves the old area global");
  expect(std::strcmp(broke.storage_state(), "degraded") == 0, "storage failure is visible");
  expect(!mwcp_host::publish_area_source(entity, sizeof(entity), global_value, sizeof(global_value), false, "", legal),
         "failed migration does not publish an empty area");
}

static void test_boot_source_order() {
  char area0[] = "0,0;200,0;200,80";
  char area2[] = "5,5;40,5;40,30;10,30";
  const char area0_saved[] = "0,0;200,0;200,80";
  const char area2_saved[] = "5,5;40,5;40,30;10,30";
  mwcp_host::LegacyInstall legacy{};
  legacy.x = 30;
  legacy.y = 15;
  legacy.z = 210;
  legacy.yaw = 20;
  legacy.has_polygon = true;
  legacy.polygon_n = 4;
  const int16_t poly[] = {0, 0, 300, 0, 300, 200, 0, 200};
  for (int i = 0; i < 8; i++)
    legacy.polygon_xy[i] = poly[i];
  legacy.area_text[0] = area0;
  legacy.area_text[1] = "";
  legacy.area_text[2] = area2;

  auto id = ident();
  id.configured_model = "ld2450";
  id.dimension = "2D";
  id.features = mwcp_host::MWCP_CAP_BOUNDARY;
  mwcp_host::Service early;
  early.begin(id, "0123456789abcdef0123456789abcdef");
  expect(!early.adopt_boot_sources(&legacy), "adopt before storage is refused");
  expect(!early.has_durable() && early.area_count() == 0, "early adopt stores nothing");
  expect(std::strcmp(early.storage_state(), "healthy") == 0, "early adopt does not degrade storage");
  expect(std::strcmp(area0, area0_saved) == 0 && std::strcmp(area2, area2_saved) == 0,
         "early adopt leaves the restored area text");
  float x = 0, y = 0, z = 0, yaw = 0;
  early.export_install(&x, &y, &z, &yaw, nullptr, nullptr);
  expect(x == 0 && y == 0 && z == 220 && yaw == 0, "early adopt leaves the default install");

  MemStore mem{};
  mwcp_host::StoragePort storage{mem_load, mem_store, &mem};
  early.set_storage(storage);
  early.load_storage();
  expect(!early.has_durable() && early.area_count() == 0, "empty storage is not a host record");
  expect(early.adopt_boot_sources(&legacy), "restored sources migrate after storage is ready");
  early.export_install(&x, &y, &z, &yaw, nullptr, nullptr);
  int n = 0;
  int16_t xy[8]{};
  early.export_boundary(xy, &n);
  char got0[128];
  char got2[128];
  expect(early.has_durable() && std::strcmp(early.revision(), "1") == 0, "first boot creates one revision");
  expect(x == 30 && y == 15 && z == 210 && yaw == 20 && n == 4, "boot applies the restored install and boundary");
  expect(xy[0] == 0 && xy[1] == 0 && xy[2] == 300 && xy[3] == 0 && xy[6] == 0 && xy[7] == 200,
         "boot keeps the restored boundary points");
  expect(early.area_count() == 2 && early.export_area_text(0, got0, sizeof(got0)) &&
             std::strcmp(got0, area0_saved) == 0 && early.export_area_text(2, got2, sizeof(got2)) &&
             std::strcmp(got2, area2_saved) == 0,
         "boot stores both restored areas");
  char entity[128];
  char global_value[128];
  expect(mwcp_host::publish_area_source(entity, sizeof(entity), global_value, sizeof(global_value), early.has_durable(),
                                        got0, area0),
         "boot publish uses the committed area");
  expect(std::strcmp(entity, area0_saved) == 0 && std::strcmp(global_value, area0_saved) == 0,
         "entity and global match the restored area");

  mwcp_host::Service reloaded;
  reloaded.begin(id, "ffffffffffffffffffffffffffffffff");
  reloaded.set_storage(storage);
  reloaded.load_storage();
  char conflict[] = "9,9;8,8;7,7";
  mwcp_host::LegacyInstall again{};
  again.z = 1;
  again.area_text[0] = conflict;
  expect(reloaded.has_durable(), "reload finds the host record");
  expect(reloaded.adopt_boot_sources(&again), "durable reload does not migrate again");
  reloaded.export_install(&x, &y, &z, &yaw, nullptr, nullptr);
  reloaded.export_area_text(0, got0, sizeof(got0));
  reloaded.export_boundary(xy, &n);
  expect(x == 30 && y == 15 && z == 210 && yaw == 20 && n == 4 && std::strcmp(got0, area0_saved) == 0,
         "reload keeps the host install, boundary and areas");
  expect(std::strcmp(conflict, "9,9;8,8;7,7") == 0, "conflicting old global stays intact");

  std::string host;
  expect(load_text("components/mmwave_host/mmwave_host.cpp", &host), "host setup source");
  const size_t loaded = host.find("service_.load_storage();");
  const size_t armed = host.find("host_areas_bound");
  const size_t call = host.find("finish_boot_config();");
  expect(loaded != std::string::npos && armed != std::string::npos && call != std::string::npos && loaded < armed &&
             armed < call,
         "migration runs after storage load and only when areas are bound");
  expect(host.find("finish_boot_config();", call + 1) == std::string::npos, "setup migrates only once");
  const char *one_d[] = {"ld2410b.yaml", "ld2410c.yaml", "ld2411s.yaml", "ld2412.yaml", "ld2420.yaml",
                         "rd03e.yaml"};
  for (const char *model : one_d) {
    std::string text;
    expect(load_text((std::string("tests/common/") + model).c_str(), &text), model);
    expect(text.find("_areas_host.yaml") == std::string::npos, "1D does not include the 2D migration boot");
    expect(text.find("_areas_1d.yaml") != std::string::npos, "1D keeps its own area boot");
  }
}

int main() {
  test_boot_source_order();
  test_polygon_publish_source();
  test_legacy_area_migration();
  test_network_metadata();
  test_model_frames();
  test_shared_config();
  MemStore mem{};
  WifiFake wifi{};
  wifi.persist_ok = true;
  mwcp_host::Service svc;
  mwcp_host::Identity id = ident();
  svc.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort storage{mem_load, mem_store, &mem};
  mwcp_host::WifiPort wport{wifi_scan,    wifi_poll_scan, wifi_connect, wifi_poll_connect,
                            wifi_persist, wifi_rollback,  &wifi};
  svc.set_storage(storage);
  svc.set_wifi(wport);
  mwcp_host::RadarView radar{};
  svc.set_radar(&radar);

  char out[2048];
  uint32_t sid = 0;
  bool sent = false;
  call(svc, 1000, 0, 1, 0x0001,
       "{\"client\":{\"name\":\"mmwave-web-console\",\"version\":\"0.1.0\"},\"nonce\":"
       "\"0123456789abcdef0123456789abcdef\","
       "\"protocol\":{\"major\":1,\"minor_max\":0},\"max_payload\":4096}",
       out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"boot_id\":\"0123456789abcdef0123456789abcdef\""), "hello boot");
  expect(std::strlen("0123456789abcdef0123456789abcdef") == 32, "boot width");

  call(svc, 1100, sid, 2, 0x0002, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "uptime_ms"), "ping");
  char first[2048];
  std::snprintf(first, sizeof(first), "%s", out);
  call(svc, 1200, sid, 2, 0x0002, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strcmp(first, out) == 0, "replay");
  call(svc, 1300, sid, 2, 0x0012, "{}", out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "ID_REUSE"), "id reuse");

  int z = 0;
  svc.config_z(&z);
  call(svc, 1400, sid, 3, 0x0021, "{\"base_revision\":\"1\",\"changes\":{\"install.z_cm\":600}}", out, sizeof(out),
       &sid, &sent);
  int z_after = 0;
  svc.config_z(&z_after);
  expect(sent && std::strstr(out, "\"valid\":true") && z_after == z, "validate has no side effect");

  call(
      svc, 1500, sid, 4, 0x0022,
      "{\"base_revision\":\"1\",\"op_id\":\"01234567-89ab-cdef-0123-456789abcdef\",\"changes\":{\"install.z_cm\":600}}",
      out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"persisted\":true") && std::strstr(out, "\"revision\":\"2\""), "commit");
  svc.config_z(&z);
  expect(z == 600, "commit applied");
  call(
      svc, 1600, sid, 5, 0x0022,
      "{\"base_revision\":\"1\",\"op_id\":\"01234567-89ab-cdef-0123-456789abcdef\",\"changes\":{\"install.z_cm\":600}}",
      out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"revision\":\"2\""), "commit idempotent");
  call(
      svc, 1700, sid, 6, 0x0022,
      "{\"base_revision\":\"2\",\"op_id\":\"01234567-89ab-cdef-0123-456789abcdef\",\"changes\":{\"install.z_cm\":220}}",
      out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "OP_ID_REUSE"), "op reuse");

  mem.fail_store = true;
  call(
      svc, 1800, sid, 7, 0x0022,
      "{\"base_revision\":\"2\",\"op_id\":\"aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee\",\"changes\":{\"install.z_cm\":220}}",
      out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "STORAGE_FAILED"), "store failure visible");
  svc.config_z(&z);
  expect(z == 600, "failed persist rolls back");
  mem.fail_store = false;

  for (int i = 0; i < 8; i++) {
    char body[160];
    std::snprintf(body, sizeof(body),
                  "{\"action_id\":\"radar.reset_module\",\"op_id\":\"%08d-2222-3333-4444-555555555555\",\"params\":{},"
                  "\"confirm\":\"radar.reset_module\"}",
                  i + 1);
    call(svc, 2000, sid, static_cast<uint32_t>(20 + i), 0x0041, body, out, sizeof(out), &sid, &sent);
    expect(sent && std::strstr(out, "job-"), "reset admitted");
  }
  expect(svc.record_count() == 8, "eight records");
  for (uint32_t step = 1; step <= 29; step++) {
    call(svc, 2000 + step * 10000, sid, 100 + step, 0x0002, "{}", out, sizeof(out), &sid, &sent);
    expect(sent, "keepalive");
  }
  char again[180];
  std::snprintf(again, sizeof(again),
                "{\"action_id\":\"radar.reset_module\",\"op_id\":\"%08d-2222-3333-4444-555555555555\",\"params\":{},"
                "\"confirm\":\"radar.reset_module\"}",
                1);
  call(svc, 2000 + 299999, sid, 200, 0x0041, again, out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "\"job_id\""), "idempotent at full capacity");
  call(svc, 2000 + 299999, sid, 201, 0x0041,
       "{\"action_id\":\"radar.reset_module\",\"op_id\":\"99999999-2222-3333-4444-555555555555\",\"params\":{},"
       "\"confirm\":\"radar.reset_module\"}",
       out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "capacity") && svc.record_count() == 8, "299999 protected");
  const char *wifi_before = svc.wifi_state();
  call(svc, 2000 + 299999, sid, 202, 0x0052,
       "{\"op_id\":\"abababab-2222-3333-4444-555555555555\",\"ssid\":\"x\",\"auth\":\"wpa2_psk\",\"password\":"
       "\"secret123\"}",
       out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "capacity") && std::strcmp(svc.wifi_state(), wifi_before) == 0 && wifi.connects == 0,
         "capacity has no wifi side effect");
  expect(std::strstr(out, "secret123") == nullptr, "password not in capacity error");
  call(svc, 2000 + 300000, sid, 203, 0x0041,
       "{\"action_id\":\"radar.reset_module\",\"op_id\":\"88888888-2222-3333-4444-555555555555\",\"params\":{},"
       "\"confirm\":\"radar.reset_module\"}",
       out, sizeof(out), &sid, &sent);
  expect(sent && std::strstr(out, "job-"), "300000 reclaim");
  call(svc, 2000 + 300001, sid, 204, 0x0041,
       "{\"action_id\":\"device.restart\",\"op_id\":\"77777777-2222-3333-4444-555555555555\",\"params\":{},\"confirm\":"
       "\"device.restart\"}",
       out, sizeof(out), &sid, &sent);
  expect(sent && svc.restart_pending() && std::strstr(out, "job-"), "restart accepted not finished");
  call(svc, 2000 + 300001, sid, 205, 0x0042, "{\"op_id\":\"77777777-2222-3333-4444-555555555555\"}", out, sizeof(out),
       &sid, &sent);
  expect(std::strstr(out, "\"state\":\"running\"") && std::strstr(out, "succeeded") == nullptr,
         "restart not succeeded");

  char rev_before[24];
  std::snprintf(rev_before, sizeof(rev_before), "%s", svc.revision());
  svc.begin(id, "fedcba9876543210fedcba9876543210");
  expect(std::strcmp(svc.boot_id(), "fedcba9876543210fedcba9876543210") == 0, "new boot");
  expect(svc.record_count() == 0, "reboot clears jobs");
  expect(std::strcmp(svc.revision(), rev_before) == 0, "reboot keeps config");
  call(svc, 10, 0, 1, 0x0001,
       "{\"client\":{\"name\":\"mmwave-web-console\",\"version\":\"0.1.0\"},\"nonce\":"
       "\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\","
       "\"protocol\":{\"major\":1,\"minor_max\":0},\"max_payload\":4096}",
       out, sizeof(out), &sid, &sent);
  call(svc, 20, sid, 2, 0x0042, "{\"job_id\":\"job-1\"}", out, sizeof(out), &sid, &sent);
  expect(std::strstr(out, "\"state\":\"unknown\""), "old job unknown after reboot");

  call(svc, 30, sid, 3, 0x0050, "{}", out, sizeof(out), &sid, &sent);
  expect(std::strstr(out, "password") == nullptr, "status has no password");

  mem.corrupt = 1;
  MemStore bad{};
  bad.present[0] = bad.present[1] = true;
  bad.len[0] = bad.len[1] = sizeof(bad.data[0]);
  std::memset(bad.data[0], 1, sizeof(bad.data[0]));
  std::memset(bad.data[1], 2, sizeof(bad.data[1]));
  mwcp_host::Service broken;
  broken.begin(id, "0123456789abcdef0123456789abcdef");
  mwcp_host::StoragePort badport{mem_load, mem_store, &bad};
  broken.set_storage(badport);
  broken.load_storage();
  expect(std::strcmp(broken.storage_state(), "recovery_required") == 0, "both slots corrupt");
  mwcp_host::LegacyInstall legacy{};
  legacy.z = 220;
  expect(!broken.migrate_legacy(legacy), "no silent factory reset");

  // A coloured ESPHome log line must reach the logs stream. The JSON escaper
  // rejects bytes below 0x20, so ANSI escapes used to drop every line and the
  // stream stayed empty while logs_dropped climbed.
  mwcp_host::Service logsvc;
  logsvc.begin(id, "0123456789abcdef0123456789abcdef");
  expect(hello(logsvc, out, sizeof(out), &sid), "log service hello");
  call(logsvc, 1000, sid, 41, 0x0030, "{\"streams\":[{\"id\":\"logs\",\"max_rate_hz\":20}]}", out, sizeof(out), &sid,
       &sent);
  expect(sent, "logs subscribed");
  logsvc.push_log_at("\033[0;33m[W][ld2412:070]: link expired\033[0m", 1000, "warn");
  char logevent[2048];
  uint16_t logcode = 0;
  expect(logsvc.next_event(logevent, sizeof(logevent), &logcode) && logcode == 0x8005, "coloured log event");
  expect(std::strstr(logevent, "link expired") != nullptr && std::strstr(logevent, "\033") == nullptr,
         "log text without escapes");

  if (g_failed)
    return 1;
  std::printf("mwcp service test passed\n");
  return 0;
}
