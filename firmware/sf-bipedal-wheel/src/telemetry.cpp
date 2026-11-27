#include "telemetry.h"
#include "pid.h"
#include "ppm.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ============================ 用户配置 ============================
// 热点始终开启；USE_STA=1 时同时尝试连接路由器
#define USE_STA       1
#define STA_RETRY_MS  20000

// 射频自检：仅在排查天线 / WiFi 问题时置 1，日常使用保持 0
#define RF_SELFTEST 0

#define AP_SSID   "SF-WheelBot"
#define AP_PASS   "12345678"
#define AP_CHANNEL 6        // 1/6/11 三选一，1 号太挤可以换 6

#define STA_SSID     "ZTE_302115"
#define STA_PASS     "1234567890"
// =================================================================

#define UDP_PORT        8888
#define SEND_PERIOD_MS  10      // 100 Hz
#define MAX_CMD_PAYLOAD 26

static WiFiUDP  g_udp;
static IPAddress g_remote;
static volatile bool g_hasClient = false;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static TelemetryFrame g_snap;
static uint16_t g_seq = 0;
static volatile bool g_clearErrorRequest = false;

// 打包缓冲：T33 追加 trim_int 后共 157 字节
static uint8_t g_pkt[157];

static inline void put_f32(uint8_t *&p, float v) { memcpy(p, &v, 4); p += 4; }
static inline void put_u32(uint8_t *&p, uint32_t v) { memcpy(p, &v, 4); p += 4; }
static inline void put_u16(uint8_t *&p, uint16_t v) { memcpy(p, &v, 2); p += 2; }
static inline void put_i16(uint8_t *&p, int16_t v) { memcpy(p, &v, 2); p += 2; }
static inline float get_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static inline uint16_t get_u16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }

static inline uint8_t checksum_xor(const uint8_t *p, size_t n) {
  uint8_t sum = 0;
  for (size_t i = 0; i < n; i++) sum ^= p[i];
  return sum;
}

static void sendReply(uint8_t status, uint8_t type, uint8_t reason,
                      const uint8_t *payload, uint8_t len) {
  if (!g_hasClient || len > MAX_CMD_PAYLOAD) return;
  uint8_t frame[40];
  frame[0] = 'W'; frame[1] = 'R'; frame[2] = status;
  frame[3] = type; frame[4] = reason; frame[5] = len;
  if (len > 0 && payload != nullptr) memcpy(frame + 6, payload, len);
  frame[6 + len] = checksum_xor(frame, 6 + len);
  g_udp.beginPacket(g_remote, UDP_PORT);
  g_udp.write(frame, 7 + len);
  g_udp.endPacket();
}

static void handleCommand(const uint8_t *rx, int n, const IPAddress &src) {
  if (!g_hasClient || src != g_remote) return;
  if (n < 5) return;
  uint8_t type = rx[2];
  uint8_t len = rx[3];
  wheelTestCancel();
  if (len > MAX_CMD_PAYLOAD || n != 5 + len) {
    sendReply(1, type, 2, nullptr, 0);
    return;
  }
  if (checksum_xor(rx, 4 + len) != rx[4 + len]) {
    sendReply(1, type, 3, nullptr, 0);
    return;
  }
  const bool movingAllowed = (up_start == 0);
  uint8_t payload[MAX_CMD_PAYLOAD];
  uint8_t *p = payload;

  if (type == 1 && len == 0) {  // PING
    float limit = (g_speedLimitOverride > 0.0f) ? g_speedLimitOverride : (float)speed_limit;
    put_f32(p, g_gyroYAlpha);
    put_f32(p, limit);
    put_f32(p, g_manualPid ? 1.0f : 0.0f);
    put_f32(p, (float)up_start);
    sendReply(0, type, 0, payload, 16);
    return;
  }

  if (type == 2 && len == 4) {  // SET_ALPHA
    float alpha = get_f32(rx + 4);
    if (!movingAllowed) { sendReply(1, type, 6, nullptr, 0); return; }
    if (!isfinite(alpha) || alpha < 0.001f || alpha > 0.2f) {
      sendReply(1, type, 5, nullptr, 0); return;
    }
    g_gyroYAlpha = alpha;
    put_f32(p, alpha);
    sendReply(0, type, 0, payload, 4);
    return;
  }

  if (type == 3 && len == 16) {  // SET_PID
    float vk = get_f32(rx + 4), bk = get_f32(rx + 8);
    float bd = get_f32(rx + 12), rk = get_f32(rx + 16);
    if (!movingAllowed) { sendReply(1, type, 6, nullptr, 0); return; }
    bool ok = isfinite(vk) && isfinite(bk) && isfinite(bd) && isfinite(rk) &&
              vk >= -3.0f && vk <= -0.30f &&
              bk >= -0.50f && bk <= -0.05f &&
              bd >= 0.0f && bd <= 0.20f &&
              rk >= 0.0f && rk <= 8.0f;
    if (!ok) { sendReply(1, type, 5, nullptr, 0); return; }
    g_manualPid = true;
    pidSetGains(vk, bk, bd, rk);
    put_f32(p, vk); put_f32(p, bk); put_f32(p, bd); put_f32(p, rk);
    sendReply(0, type, 0, payload, 16);
    return;
  }

  if (type == 4 && len == 0) {  // EXIT_MANUAL
    if (!g_manualPid) { sendReply(1, type, 7, nullptr, 0); return; }
    interpolatePID((int)ZeparamremoteValue);
    g_manualPid = false;
    put_f32(p, vel_kp); put_f32(p, balance_kp);
    put_f32(p, balance_kd); put_f32(p, robot_kp);
    sendReply(0, type, 0, payload, 16);
    return;
  }

  if (type == 5 && len == 4) {  // SET_LIMIT
    float limit = get_f32(rx + 4);
    if (!movingAllowed) { sendReply(1, type, 6, nullptr, 0); return; }
    if (!isfinite(limit) || limit < 1.0f || limit > 5.0f) {
      sendReply(1, type, 5, nullptr, 0); return;
    }
    g_speedLimitOverride = limit;
    put_f32(p, limit);
    sendReply(0, type, 0, payload, 4);
    return;
  }

  if (type == 6 && len == 0) {  // CLEAR_ERR
    portENTER_CRITICAL(&g_mux);
    g_clearErrorRequest = true;
    portEXIT_CRITICAL(&g_mux);
    sendReply(0, type, 0, nullptr, 0);
    return;
  }

  if (type == 7) {  // WHEEL_TEST
    if (len != 6) {
      sendReply(1, type, 2, nullptr, 0);
      return;
    }
    float target = get_f32(rx + 4);
    uint16_t durationMs = get_u16(rx + 8);
    float limit = (g_speedLimitOverride > 0.0f) ? g_speedLimitOverride : (float)speed_limit;
    bool ok = isfinite(target) &&
              fabsf(target) <= 3.0f &&
              fabsf(target) <= limit &&
              durationMs > 0 && durationMs <= 3000;
    if (!ok) {
      sendReply(1, type, 5, nullptr, 0);
      return;
    }
    if (up_start == 0) {
      sendReply(1, type, 8, nullptr, 0);
      return;
    }
    wheelTestStart(target, durationMs);
    put_f32(p, target);
    put_u16(p, durationMs);
    sendReply(0, type, 0, payload, 6);
    return;
  }

  if (type == 8) {  // SET_LQR
    if (len != 20) {
      sendReply(1, type, 2, nullptr, 0);
      return;
    }
    float gains[4];
    for (int i = 0; i < 4; i++) gains[i] = get_f32(rx + 4 + i * 4);
    float scale = get_f32(rx + 20);
    bool ok = isfinite(scale) && scale >= 0.0f && scale <= 1.0f;
    for (int i = 0; i < 4; i++) {
      ok = ok && isfinite(gains[i]) && fabsf(gains[i]) <= 50.0f;
    }
    if (!ok) {
      sendReply(1, type, 5, nullptr, 0);
      return;
    }
    lqrSetGains(gains, scale);
    for (int i = 0; i < 4; i++) put_f32(p, gains[i]);
    put_f32(p, scale);
    *p++ = 2;  // order_ver: [theta, theta_dot, x, v]
    sendReply(0, type, 0, payload, 21);
    return;
  }

  if (type == 10 && len == 4) {  // SET_TRIM
    float trim = get_f32(rx + 4);
    if (!isfinite(trim) || trim < -5.0f || trim > 5.0f) {
      sendReply(1, type, 5, nullptr, 0);
      return;
    }
    lqrSetTrim(trim);
    put_f32(p, trim);
    sendReply(0, type, 0, payload, 4);
    return;
  }

  if (type == 11 && len == 0) {  // TRIM_RESET
    lqrResetTrim();
    sendReply(0, type, 0, nullptr, 0);
    return;
  }

  sendReply(1, type, 1, nullptr, 0);
}

static void telemetryTask(void *pv) {
  for (;;) {
#if USE_STA
    static uint32_t lastWifiChk = 0;
    static uint32_t lastTry = 0;
    static bool staReported = false;
    uint32_t now = millis();
    if (now - lastWifiChk >= 2000) {
      lastWifiChk = now;
      if (WiFi.status() == WL_CONNECTED) {
        if (!staReported) {
          Serial.printf("[TELEM] STA 已连接 IP=%s\n", WiFi.localIP().toString().c_str());
          staReported = true;
        }
      } else {
        if (staReported) {
          Serial.println("[TELEM] STA 断开");
          staReported = false;
        }
        if (now - lastTry >= STA_RETRY_MS) {
          lastTry = now;
          WiFi.reconnect();
        }
      }
    }
#endif

    // 1. 收 PC 的探测包，记下它的 IP（这样代码里不用写死电脑 IP）
    int sz = g_udp.parsePacket();
    if (sz > 0) {
      uint8_t rx[32];
      int n = g_udp.read(rx, sizeof(rx));
      IPAddress src = g_udp.remoteIP();
      if (n == 5 && memcmp(rx, "HELLO", 5) == 0) {
        g_remote = src;
        g_hasClient = true;
      } else if (n >= 2 && rx[0] == 'W' && rx[1] == 'C') {
        handleCommand(rx, n, src);
      }
    }

    // 2. 有客户端就按 100 Hz 发
    if (g_hasClient) {
      TelemetryFrame f;
      portENTER_CRITICAL(&g_mux);
      f = g_snap;
      portEXIT_CRITICAL(&g_mux);

      uint8_t *p = g_pkt;
      p[0] = 'W'; p[1] = 'L'; p += 2;
      uint16_t seq = ++g_seq;
      memcpy(p, &seq, 2); p += 2;

      put_f32(p, f.pitch);
      put_f32(p, f.gyroY);
      put_f32(p, f.gyroY_raw);
      put_f32(p, f.roll);
      put_f32(p, f.gyroZ);
      put_f32(p, f.fb);
      put_f32(p, f.steer);
      put_f32(p, f.legH);
      put_f32(p, f.w1t);
      put_f32(p, f.w2t);
      put_f32(p, f.vel1);
      put_f32(p, f.vel2);
      put_f32(p, f.q1);
      put_f32(p, f.q2);
      put_f32(p, f.q3);
      put_f32(p, f.q4);
      put_u32(p, f.t_ms);
      *p++ = (uint8_t)f.up_start;
      *p++ = (uint8_t)f.eh_flag;
      *p++ = (uint8_t)f.gyro_ok;
      put_f32(p, f.gyroY_off);
      put_u32(p, f.imu_cnt);
      for (int i = 0; i < 4; i++) *p++ = f.err[i];
      for (int i = 0; i < 4; i++) *p++ = f.tmos[i];
      for (int i = 0; i < 4; i++) *p++ = f.tmot[i];
      put_u32(p, f.can_tx_fail);
      for (int i = 0; i < 4; i++) put_f32(p, f.q_fb[i]);
      for (int i = 0; i < 4; i++) put_f32(p, f.dq_fb[i]);
      for (int i = 0; i < 4; i++) put_u32(p, f.rx_cnt[i]);
      put_u32(p, f.rx_missed);
      *p++ = f.rx_fill;
      *p++ = f.lqr_state;
      put_i16(p, f.x_pos_mm);
      put_i16(p, f.trim_int);

      g_udp.beginPacket(g_remote, UDP_PORT);
      g_udp.write(g_pkt, sizeof(g_pkt));
      g_udp.endPacket();
    }

    vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));
  }
}

void telemetryInit() {
#if RF_SELFTEST
  // ---- 射频自检：先让板子自己扫一圈，确认 WiFi 硬件能收发 ----
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  int n = WiFi.scanNetworks(false, false);
  Serial.printf("[TELEM] RF自检: 扫描到 %d 个网络\n", n);
  for (int i = 0; i < n && i < 8; i++) {
    Serial.printf("   %d) %-24s ch=%-3d rssi=%d\n",
                  i, WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
  }
  Serial.printf("[TELEM] 本机 STA MAC: %s\n", WiFi.macAddress().c_str());
  if (n <= 0) {
    Serial.println("[TELEM] !! 扫不到任何网络 -> 天线/射频问题，热点一定发不出去");
  } else if (n < 3) {
    Serial.println("[TELEM] !! 只扫到很少的网络 -> 接收正常但灵敏度偏低，可能天线没接好");
  } else {
    Serial.println("[TELEM] 射频接收正常");
  }
  WiFi.scanDelete();
#endif

  // ---- 热点常开，STA 只发起连接、不阻塞启动 ----
  WiFi.mode(WIFI_AP_STA);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);   // 最大发射功率
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL, 0);  // 0 = 广播 SSID
  Serial.printf("[TELEM] softAP=%d IP=%s AP_MAC=%s\n",
                (int)ok,
                WiFi.softAPIP().toString().c_str(),
                WiFi.softAPmacAddress().c_str());
  if (!ok) Serial.println("[TELEM] !! softAP 启动失败");

#if USE_STA
  WiFi.setSleep(false);
  WiFi.begin(STA_SSID, STA_PASS);
  Serial.printf("[TELEM] STA 连接中: %s\n", STA_SSID);
#endif

  g_udp.begin(UDP_PORT);
  Serial.print("[TELEM] UDP listen on ");
  Serial.println(UDP_PORT);

  // 绑核心 0，优先级 1：不打断核心 1 上的控制循环和 IMU
  xTaskCreatePinnedToCore(telemetryTask, "telemetry", 4096, NULL, 1, NULL, 0);
}

void telemetryPublish(const TelemetryFrame &f) {
  portENTER_CRITICAL(&g_mux);
  g_snap = f;
  portEXIT_CRITICAL(&g_mux);
}

bool telemetryTakeClearErrorRequest() {
  portENTER_CRITICAL(&g_mux);
  bool requested = g_clearErrorRequest;
  g_clearErrorRequest = false;
  portEXIT_CRITICAL(&g_mux);
  return requested;
}
