// Orbit, the photo turntable: plate motor, lift servo, and a Bluetooth volume key that makes a phone's camera app take the picture.
// config.h is generated from the CAD by forge/rig_firmware.py. All decisions are in scan.h.
// Send "hil" within half a second of a reset and it skips the radio and runs on "T" lines from the serial port (scan.h): the emulator check.
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <BLE.h>
#include <Wire.h>
#include <hid/HIDTypes.h>
#include "scan.h"
#include "page.h"

static Scan scan; static SemaphoreHandle_t lock_; static bool hil = false; static volatile bool phone = false;
static Preferences store; static WebServer server(80); static DNSServer dns; static String ap_name, ap_pass;
static Stream *const PORT[] = {&Serial, &Serial0};
struct Hold { Hold() { xSemaphoreTake(lock_, portMAX_DELAY); } ~Hold() { xSemaphoreGive(lock_); } };

// ---- the lift servo hangs on a PCA9685 servo board. Its outputs stay off from power-up until they are written.
static volatile bool s_board = false; static int s_off = 0; static uint32_t s_seen = 0;      // off: when its pulse ends, in 1/4096 of 20 ms
static bool pca(uint8_t reg, uint8_t v) { Wire.beginTransmission(0x40); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0; }
static void arm_write() {
  if (!s_board) { if (!(pca(0x00, 0x30) && pca(0xFE, 121) && pca(0x01, 0x04) && pca(0x00, 0x20))) return; delay(1); }      // 50 Hz, registers count up by themselves
  Wire.beginTransmission(0x40); Wire.write(0x06 + 4 * ARM_SOCKET); Wire.write(0); Wire.write(0); Wire.write(s_off & 255); Wire.write(s_off ? s_off >> 8 : 0x10); s_board = Wire.endTransmission() == 0;
}

static void hardware() {                                 // what the scan decided, onto the pins
  static int coils = -1, arm = -1; int c = coils_now(scan), d = scan.servo ? (int)lroundf(arm_pulse_us(scan.arm, scan.dir) * 4096 / 20000) : 0;
  if (c != coils) { coils = c; for (int i = 0; i < 4; i++) digitalWrite(PIN_IN[i], c >> i & 1); }
  if (!hil && (d != arm || millis() - s_seen > 500)) { s_off = arm = d; s_seen = millis(); arm_write(); }      // twice a second in any case: a board that lost its power for a moment comes back
}

// ---- the phone's volume key
static const uint8_t REPORTS[] = {USAGE_PAGE(1), 0x0C, USAGE(1), 0x01, COLLECTION(1), 0x01, REPORT_ID(1), 1, USAGE_PAGE(1), 0x0C, LOGICAL_MINIMUM(1), 0, LOGICAL_MAXIMUM(1), 1,
                                  USAGE(1), 0xE9, REPORT_SIZE(1), 1, REPORT_COUNT(1), 1, HIDINPUT(1), 0x02, REPORT_COUNT(1), 7, HIDINPUT(1), 0x03, END_COLLECTION(0)};    // one bit: volume up
static BLECharacteristic key_report;
static void key_send(bool down) { uint8_t r = down; key_report.setValue(&r, 1); key_report.notify(); }
static void ble_begin() {
  if (!BLE.begin(ROBOT_NAME)) { Serial.println("Bluetooth does not start"); return; }
  BLE.getSecurity().setAuthenticationMode(true, false, true);                             // the phone remembers it after one pairing
  BLEServer s = BLE.createServer();
  s.onConnect([](BLEServer, const BLEConnInfo &) { phone = true; });
  s.onDisconnect([](BLEServer, const BLEConnInfo &, uint8_t) { phone = false; BLE.startAdvertising(); });
  static BLEHIDDevice hid(s); hid.manufacturer("robot-forge"); hid.pnp(0x02, 0x303A, 0x0001, 0x0100); hid.hidInfo(0x00, 0x01);
  hid.reportMap(REPORTS, sizeof REPORTS); key_report = hid.inputReport(1); s.start();
  BLEAdvertising a = BLE.getAdvertising(); a.setAppearance(BLE_APPEARANCE_HID_KEYBOARD); a.setScanResponse(true); a.start();
}

static void scan_task(void *) {
  for (TickType_t t = xTaskGetTickCount();;) { vTaskDelayUntil(&t, pdMS_TO_TICKS(1)); Hold h; scan.phone = phone; scan_tick(scan); hardware(); }
}
static bool run_line(const char *l, char *out, size_t n) {
  { Hold h; if (scan_line(scan, l, out, n)) {
      hardware(); if (hil) return true;
      static int saved = 99; int now = scan.dir_known ? scan.dir : 0, per = store.getInt("per", PER_RING);      // the two choices that must survive the switch
      if (saved == 99) saved = store.getInt("dir", 0);
      if (now != saved) store.putInt("dir", saved = now);
      if (scan.per != per) store.putInt("per", scan.per);
      return true;
  } }
  if (!strcmp(l, "check")) snprintf(out, n, s_board ? "servo board answers" : "NO answer from the servo board: look at the wires on SDA, SCL, VCC and GND");
  else if (!strcmp(l, "wifi")) snprintf(out, n, "%s %s http://192.168.4.1", ap_name.c_str(), ap_pass.c_str());
  else if (!strcmp(l, "hil")) snprintf(out, n, hil ? "HIL ready" : "ERR send hil right after a reset");
  else { snprintf(out, n, "ERR commands: start timer stop middle plate check test rose sank per photo still after status wifi"); return false; }
  return true;
}
static void wifi_begin() {
  WiFi.mode(WIFI_AP); uint8_t mac[6]; WiFi.softAPmacAddress(mac); char id[8]; snprintf(id, sizeof id, "-%02X%02X", mac[4], mac[5]); ap_name = String(ROBOT_NAME) + id;
  String pw = store.getString("pass", "");
  if (pw.length() < 10) { pw = ""; const char *abc = "abcdefghjkmnpqrstuvwxyz23456789"; for (int i = 0; i < 10; i++) pw += abc[esp_random() % 31]; store.putString("pass", pw); }
  WiFi.softAP(ap_name.c_str(), pw.c_str()); ap_pass = pw; WiFi.setTxPower(WIFI_POWER_11dBm); dns.start(53, "*", WiFi.softAPIP());
  server.on("/cmd", [] { char out[200]; String c = server.arg("c"); bool ok = c.length() < 40 && c != "wifi" && run_line(c.c_str(), out, sizeof out); server.send(ok ? 200 : 400, "text/plain", ok ? out : "ERR"); });
  server.onNotFound([] { server.send_P(200, "text/html", PAGE); });
  server.begin();
}
static bool read_port(Stream &p, char *buf, int &n) {
  while (p.available()) { int c = p.read(); if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; n = 0; return true; } } else if (n < 99) buf[n++] = (char)c; else n = 0; }
  return false;
}
static char s_buf[2][100]; static int s_n[2];

void setup() {
  for (int p : PIN_IN) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(0, INPUT_PULLUP); lock_ = xSemaphoreCreateMutex();
  Serial.begin(921600); Serial.setTxTimeoutMs(0); Serial0.setRxBufferSize(1024); Serial0.begin(921600);
  for (uint32_t t0 = millis(); millis() - t0 < 500 && !hil; delay(5)) for (int i = 0; i < 2; i++) if (read_port(*PORT[i], s_buf[i], s_n[i]) && !strcmp(s_buf[i], "hil")) hil = true;
  if (hil) { Serial0.println("HIL ready"); return; }
  Wire.begin(PIN_SDA, PIN_SCL, 400000); Wire.setTimeOut(8); store.begin("orbit", false);
  { int d = store.getInt("dir", 0); if (d) { scan.dir = d; scan.dir_known = true; } scan.per = constrain(store.getInt("per", PER_RING), 8, 48); }
  wifi_begin(); ble_begin();
  xTaskCreatePinnedToCore(scan_task, "scan", 6144, nullptr, 10, nullptr, 1);
}
void loop() {
  static char out[200]; static bool key = false, button = true; static uint32_t since = 0;
  for (int i = 0; i < 2; i++) if (read_port(*PORT[i], s_buf[i], s_n[i])) {
    if (hil && *s_buf[i] == 'T') { scan_test(scan, s_buf[i], [](const char *b) { Serial0.println(b); }, hardware); continue; }
    run_line(s_buf[i], out, sizeof out); PORT[i]->println(out);
  }
  if (hil) return;
  bool k; { Hold h; k = scan.key; } if (k != key) { key = k; if (phone) key_send(k); }
  bool b = digitalRead(0);                               // the board's BOOT button: start, or stop when it runs
  if (b != button && millis() - since > 60) { button = b; since = millis(); if (!b) { bool idle; { Hold h; idle = scan.phase == IDLE; } run_line(idle ? "start" : "stop", out, sizeof out); } }
  server.handleClient(); dns.processNextRequest(); delay(2);
}
