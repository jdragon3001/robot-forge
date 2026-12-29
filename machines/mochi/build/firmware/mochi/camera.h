// The camera on the XIAO ESP32-S3 Sense, as a moving picture on port 81. It has a task of its own, so walking never waits for it.
#pragma once
#include "config.h"
static bool s_cam = false;
#if HAS_CAM
#include <esp_camera.h>
#include <esp_http_server.h>
static esp_err_t cam_stream(httpd_req_t *r) {
  httpd_resp_set_type(r, "multipart/x-mixed-replace;boundary=f"); char h[80];
  for (;;) {
    camera_fb_t *f = esp_camera_fb_get(); if (!f) return ESP_FAIL;
    int n = snprintf(h, sizeof h, "\r\n--f\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)f->len);
    esp_err_t e = httpd_resp_send_chunk(r, h, n); if (e == ESP_OK) e = httpd_resp_send_chunk(r, (const char *)f->buf, f->len);
    esp_camera_fb_return(f); if (e != ESP_OK) return e;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}
static void cam_turn(bool over) { sensor_t *s = s_cam ? esp_camera_sensor_get() : nullptr; if (s) { s->set_vflip(s, over); s->set_hmirror(s, over); } }
static void cam_begin(bool over) {
  camera_config_t c = {}; c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0; c.pin_pwdn = c.pin_reset = -1;
  c.pin_xclk = 10; c.pin_sccb_sda = 40; c.pin_sccb_scl = 39; c.pin_vsync = 38; c.pin_href = 47; c.pin_pclk = 13;
  c.pin_d7 = 48; c.pin_d6 = 11; c.pin_d5 = 12; c.pin_d4 = 14; c.pin_d3 = 16; c.pin_d2 = 18; c.pin_d1 = 17; c.pin_d0 = 15;
  c.xclk_freq_hz = 20000000; c.pixel_format = PIXFORMAT_JPEG; c.frame_size = psramFound() ? FRAMESIZE_VGA : FRAMESIZE_QVGA; c.jpeg_quality = 14;
  c.fb_count = psramFound() ? 2 : 1; c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  s_cam = esp_camera_init(&c) == ESP_OK; if (!s_cam) return;
  cam_turn(over);
  httpd_handle_t h = nullptr; httpd_config_t k = HTTPD_DEFAULT_CONFIG(); k.server_port = 81; k.ctrl_port = 32769; k.max_open_sockets = 3; k.lru_purge_enable = true;
  httpd_uri_t u = {}; u.uri = "/"; u.method = HTTP_GET; u.handler = cam_stream;
  if (httpd_start(&h, &k) == ESP_OK) httpd_register_uri_handler(h, &u);
}
#else
static void cam_begin(bool) {}
static void cam_turn(bool) {}
#endif
