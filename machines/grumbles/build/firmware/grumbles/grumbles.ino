// One firmware for every robot-forge machine. config.h and policy.h are generated from its CAD and its trained walk.
//   control task, 50 Hz: IMU -> brain.h -> servo pulses, guarded by the watchdog
//   face task: eyes on the OLED.  loop(): text commands on USB and UART, and the web page.
// Send "hil" within half a second of a reset and the robot skips Wi-Fi and I2C and takes its sensor readings from the
// serial line instead, one tick per line (see shell.h). That is how the emulator check drives this same binary.
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_sleep.h>
#include "shell.h"
#include "servo_out.h"
#include "imu.h"
#include "light.h"
#if HAS_FACE
#include "face.h"
#endif
#include "edge.h"
#include "camera.h"
#include "web.h"

static Brain brain; static SemaphoreHandle_t lock_; static bool hil = false;
static Preferences store; static WebServer server(80); static DNSServer dns;
static String ap_name, ap_pass;
#if ARDUINO_USB_CDC_ON_BOOT
static Stream *const PORT[] = {&Serial, &Serial0};
#else
static Stream *const PORT[] = {&Serial};
#endif
static const int N_PORT = sizeof PORT / sizeof PORT[0];
struct Hold { Hold() { xSemaphoreTake(lock_, portMAX_DELAY); } ~Hold() { xSemaphoreGive(lock_); } };

static void write_pulses() { for (int j = 0; j < NJ; j++) servo_write(j, pulse_half_us(brain, j)); if (!hil) servos_show(); }
static float battery_v() { return PIN_VBAT < 0 ? 0 : analogReadMilliVolts(PIN_VBAT) * .001f * VBAT_DIV; }

static volatile uint8_t s_edge = 0;
static void control_task(void *) {
  esp_task_wdt_add(nullptr);
  for (TickType_t t = xTaskGetTickCount();;) {
    vTaskDelayUntil(&t, pdMS_TO_TICKS(20));
    esp_task_wdt_reset();
    if (hil) continue;
    Sense s = {}; if (HAS_IMU) imu_read(s); s.vbat = battery_v(); s.edge = edge_read(); s_edge = s.edge;
    uint8_t w; { Hold h; brain_tick(brain, s); write_pulses(); w = light_level(brain); }
    light_write(w);
  }
}
static volatile bool face_up = false;
#if HAS_FACE
static void face_task(void *) {
  if (!face_begin()) vTaskDelete(nullptr);
  for (face_up = true;; vTaskDelay(pdMS_TO_TICKS(60))) {
    Mode now; { Hold h; now = brain.mode; }
    if (now == M_SLEEP) { face_dark(); face_up = false; vTaskDelete(nullptr); }
    if (now == M_LOWBATT) { face_text("BATTERY EMPTY", "Switch off, then\nunplug the battery.", "Charge it outside\nthe robot."); continue; }
    if (now == M_NOBATT && millis() > 20000) { face_text("NO BATTERY READING", "I will not walk.\nCheck the two sense", "resistors and\ntheir wire."); continue; }
    if (millis() < 20000 && ap_pass.length() && !WiFi.softAPgetStationNum()) { face_text(("Wi-Fi: " + ap_name).c_str(), ("Password:\n" + ap_pass).c_str(), "then open\nhttp://192.168.4.1"); continue; }
    Brain b; { Hold h; b = brain; }
    face_draw(b, millis());
  }
}
#endif

static bool run_line(const char *line, char *out, size_t n) {
  bool ticked = false, known; float trim[NJ] = {};
  {
    Hold h; known = shell_line(brain, line, out, n, hil, ticked);
    if (ticked) write_pulses();
    memcpy(trim, brain.trim, sizeof trim);
  }
  if (known) return true;
  if (!strcmp(line, "save")) { bool ok = store.putBytes("trim", trim, sizeof trim) == sizeof trim; snprintf(out, n, ok ? "saved" : "ERR flash"); }
  else if (!strcmp(line, "check")) {                    // what answers, for the tests in the guide: -1 this robot has none, 0 no answer, 1 fine
    float v; bool imu = s_imu_ok; { Hold h; v = brain.vbat; }
    snprintf(out, n, "check battery=%d servoboard=%d motion=%d camera=%d edges=%s volts=%.2f", PIN_VBAT < 0 ? -1 : v > VBAT_NONE && v < VBAT_HIGH, SERVO_I2C ? s_board : -1, HAS_IMU ? imu : -1, HAS_CAM ? s_cam : -1,
             N_EDGE ? (String(s_edge & 1) + (s_edge >> 1 & 1) + (s_edge >> 2 & 1) + (s_edge >> 3 & 1)).c_str() : "none", v);
  }
  else if (!strcmp(line, "turn picture")) { bool o = !store.getBool("over", HAS_CAM > 1); store.putBool("over", o); cam_turn(o); snprintf(out, n, "ok"); }
  else if (!strcmp(line, "wifi")) snprintf(out, n, "%s %s http://192.168.4.1", ap_name.c_str(), ap_pass.c_str());
  else if (!strcmp(line, "hil")) snprintf(out, n, hil ? "HIL ready %d" : "ERR send hil right after a reset", NJ);
  else if (!strcmp(line, "reboot")) { { Hold h; brain_off(brain, M_OFF); write_pulses(); } delay(50); ESP.restart(); }
  else { snprintf(out, n, "ERR commands: go look life light stop pose wiggle trim save on off status check wifi reboot"); return false; }
  return true;
}

static void wifi_begin() {
  WiFi.mode(WIFI_AP);                                   // the radio also feeds the random number generator
  uint8_t mac[6]; WiFi.softAPmacAddress(mac); char id[8]; snprintf(id, sizeof id, "-%02X%02X", mac[4], mac[5]); ap_name = String(ROBOT_NAME) + id;
  String pw = store.getString("pass", "");
  if (pw.length() < 10) {                               // made once, on the robot: it is never in a file or a build
    pw = ""; const char *abc = "abcdefghjkmnpqrstuvwxyz23456789"; for (int i = 0; i < 10; i++) pw += abc[esp_random() % 31];
    store.putString("pass", pw);
  }
  WiFi.softAP(ap_name.c_str(), pw.c_str()); ap_pass = pw;
  WiFi.setTxPower(WIFI_POWER_11dBm);                    // full power bursts reset some cheap boards (sesame-robot issue 54)
  dns.start(53, "*", WiFi.softAPIP());
  server.on("/cmd", [] { char out[512]; String c = server.arg("c"); bool ok = c.length() < 200 && run_line(c == "wifi" ? "" : c.c_str(), out, sizeof out); server.send(ok ? 200 : 400, "text/plain", ok ? out : "ERR"); });
  server.on("/info", [] {
    Brain b; { Hold h; b = brain; }
    static const char *const YES[] = {"false", "true"};
    String s = String("{\"fixed\":") + YES[FIXED_BASE] + ",\"cam\":" + YES[s_cam] + ",\"life\":" + YES[b.life] + (LED_N ? String(",\"light\":[") + YES[b.light] + "," + String(b.light_set * 100, 0) + "]" : String("")) + String(",\"name\":\"" ROBOT_NAME "\",\"vx\":") + String(VX_MAX, 3) + ",\"wz\":" + String(WZ_MAX, 2) + ",\"poses\":[";
    for (int i = 0; i < N_POSES; i++) s += String(i ? ",\"" : "\"") + POSE_NAME[i] + "\"";
    s += "],\"joints\":["; for (int j = 0; j < NJ; j++) s += String(j ? ",[\"" : "[\"") + JOINT[j].name + "\"," + String(b.trim[j], 1) + "]";
    server.send(200, "application/json", s + "]}");
  });
  server.onNotFound([] { server.send_P(200, "text/html", PAGE); });
  server.begin();
}

// a line editor per port; answers go to the port that asked
static bool read_port(Stream &p, char *buf, int &n) {
  while (p.available()) {
    int c = p.read();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; n = 0; return true; } }
    else if (n < 199) buf[n++] = (char)c; else n = 0;
  }
  return false;
}
static char s_buf[2][200]; static int s_n[2];

void setup() {
#if !SERVO_I2C
  for (int j = 0; j < NJ; j++) { pinMode(JOINT[j].pin, OUTPUT); digitalWrite(JOINT[j].pin, LOW); }
#endif
  lock_ = xSemaphoreCreateMutex();
  Serial.begin(921600);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0); Serial0.setRxBufferSize(1024); Serial0.begin(921600);
#endif
  store.begin("robot", false); float t[NJ];
  if (store.getBytes("trim", t, sizeof t) == sizeof t) for (int j = 0; j < NJ; j++) if (isfinite(t[j])) brain.trim[j] = clampf(t[j], -TRIM_MAX, TRIM_MAX);
  for (uint32_t t0 = millis(); millis() - t0 < 500 && !hil; delay(5))
    for (int i = 0; i < N_PORT; i++) if (read_port(*PORT[i], s_buf[i], s_n[i]) && !strcmp(s_buf[i], "hil")) hil = true;
#if ARDUINO_USB_CDC_ON_BOOT && N_EDGE
  if (!hil) Serial0.end();                              // two of its pins feed the edge sensors
#endif
  if (!hil) edge_begin();
  servos_begin();
  brain_start(brain);
#if FIXED_BASE
  brain.rest = 1000; brain.rng = hil ? 1 : esp_random() | 1;                  // 20 s to join the Wi-Fi and press Centre before it looks around
#endif
#if LED_N
  brain.light = store.getBool("light", true); brain.light_set = clampf(store.getFloat("bright", .6f), .05f, 1);
  light_begin();
#endif
  if (hil) for (int i = 0; i < N_PORT; i++) PORT[i]->printf("HIL ready %d\n", NJ);
  else { Wire.begin(PIN_SDA, PIN_SCL, 400000); Wire.setTimeOut(8);
#if IMU_SDA >= 0
    pinMode(IMU_POWER, OUTPUT); digitalWrite(IMU_POWER, HIGH); delay(100); Wire1.begin(IMU_SDA, IMU_SCL, 400000); Wire1.setTimeOut(8);      // a pin of the brain feeds the sensor; it needs a moment to start
#endif
    if (HAS_IMU) imu_begin(); cam_begin(store.getBool("over", HAS_CAM > 1)); wifi_begin();
#if HAS_FACE
    xTaskCreate(face_task, "face", 6144, nullptr, 1, nullptr);
#endif
  }
  esp_task_wdt_config_t w = {}; w.timeout_ms = 1000; w.trigger_panic = true;      // stuck for a second: reset, and the servos go limp
  if (esp_task_wdt_reconfigure(&w) != ESP_OK) esp_task_wdt_init(&w);
  xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, 10, nullptr, portNUM_PROCESSORS - 1);
  for (int i = 0; i < N_PORT; i++) PORT[i]->printf("%s ready, last reset %d\n", ROBOT_NAME, (int)esp_reset_reason());
}

// Flat battery: everything that can be switched off by software is. The converter and the servos' own electronics still draw a little, so the switch and the plug are the real end.
static void go_dark() {
  for (int i = 0; i < N_PORT; i++) { PORT[i]->println("asleep: battery empty or not readable. Switch off and unplug it. Only RESET wakes this chip."); }
  { Hold h; write_pulses(); }
  light_write(0);
  for (int i = 0; i < 20 && face_up; i++) delay(50);
  if (!hil) { server.stop(); dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); }
  delay(100); esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL); esp_deep_sleep_start();
}

void loop() {
  { Mode now; { Hold h; now = brain.mode;
#if ARDUINO_USB_CDC_ON_BOOT
    brain.usb = !hil && Serial.isPlugged();
#endif
  } if (now == M_SLEEP) go_dark(); }
  static char out[512];
  for (int i = 0; i < N_PORT; i++) if (read_port(*PORT[i], s_buf[i], s_n[i])) { run_line(s_buf[i], out, sizeof out); PORT[i]->println(out); }
#if LED_N                                                // the light comes back as it was left; written 3 s after the last change to spare the flash
  static bool on = store.getBool("light", true); static float set = store.getFloat("bright", .6f); static uint32_t since = 0;
  bool o; float v; { Hold h; o = brain.light; v = brain.light_set; }
  if (o == on && v == set) since = millis();
  else if (millis() - since > 3000) { store.putBool("light", on = o); store.putFloat("bright", set = v); }
#endif
  if (!hil) { server.handleClient(); dns.processNextRequest(); delay(2); }
}
