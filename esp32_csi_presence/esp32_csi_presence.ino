/*
  ESP32-S3 Wi-Fi CSI 人検知（試作 1〜2 週目）

  自宅のルーターに 1 秒 100 回 ping を送り、返ってくる電波の CSI
  （チャネル状態情報）から「部屋で人が動いているか」を判定する。

  - ボード：ESP32-S3（Freenove ESP32-S3 WROOM で想定）
  - Arduino IDE：ボード「ESP32S3 Dev Module」、esp32 ボードパッケージ 3.x
  - 出力：シリアルプロッタ（115200bps）でグラフ表示
  - 内蔵 RGB LED（GPIO48）：緑＝無人、赤＝人の動きあり、青＝基準値の測定中、黄＝CSI が来ていない
  - TEXT_MODE 1 にするとシリアルモニタで日本語の状態表示

  使い方：
  1. 下の WIFI_SSID / WIFI_PASS を自宅の 2.4GHz の Wi-Fi に書き換える
  2. 書き込んで、ツール → シリアルプロッタ（115200bps）を開く
  3. 起動後 10 秒は部屋から出るか、じっとしている（無人の基準値を取る）
  4. 歩くと motion の線が threshold を超え、LED が赤になる
  5. 基準値を測り直したいときは、無人にしてからシリアルで「c」を送信
*/

#include <WiFi.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

// ===== 設定 =====
// Wi-Fi の名前とパスワードは、同じフォルダの secrets.h に書く
// （スケッチを更新しても消えない。secrets.h は Git には上げない）
#if __has_include("secrets.h")
#include "secrets.h"
#else
const char *WIFI_SSID = "YOUR_2.4GHz_SSID";
const char *WIFI_PASS = "YOUR_PASSWORD";
#endif

// 0 = シリアルプロッタ用（動きの強さを表示）
// 1 = 生データ出力（CSV。あとで Python で呼吸解析などに使う）。921600bps
#define RAW_MODE 0

// RAW_MODE 0 のときの表示方法
// 0 = シリアルプロッタ用（数値だけを出す。文字は出さない）
// 1 = シリアルモニタ用（1 秒ごとに日本語で状態を表示）
#define TEXT_MODE 0

const int PING_HZ = 100;              // ルーターへの ping 回数／秒
const uint32_t CALIB_MS = 10000;      // 起動後のキャリブレーション時間
const uint32_t HOLD_MS = 5000;        // 動きが止まってから「無人」にするまでの時間
const float THRESH_SIGMA = 4.0f;      // しきい値 = 平均 + 4σ
const int MOTION_WINDOW = 100;        // 何フレーム分を平均するか（100 = 約 1 秒。大きいほど安定・反応は遅い）
const int LED_PIN = 48;               // Freenove ESP32-S3 の RGB LED
// =================

// 文字のログはプロッタの表示を崩すので、プロッタ用の設定では出さない
#if RAW_MODE || TEXT_MODE
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...) do {} while (0)
#endif

#define MAX_SC 64     // LLTF のサブキャリア数
#define RING 256      // 差分値のリングバッファ

static uint8_t g_bssid[6];
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// コールバック → loop へ渡すデータ
static float g_diffRing[RING];
static uint32_t g_diffHead = 0;   // g_mux で保護
static uint32_t g_frames = 0;     // g_mux で保護

#if RAW_MODE
struct RawFrame {
  uint32_t ms;
  int8_t rssi;
  uint16_t len;
  int8_t buf[MAX_SC * 2];
};
static QueueHandle_t g_rawQueue;
#endif

static void ledColor(uint8_t r, uint8_t g, uint8_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  rgbLedWrite(LED_PIN, r, g, b);
#else
  neopixelWrite(LED_PIN, r, g, b);
#endif
}

// Wi-Fi タスクから呼ばれる。重い処理・Serial 出力はしない。
static void csiCallback(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 4) return;
  if (memcmp(info->mac, g_bssid, 6) != 0) return;  // ルーター以外の電波は無視

  int n = info->len / 2;
  if (n > MAX_SC) n = MAX_SC;
  const int8_t *b = info->buf;

  // 振幅を計算（buf は [虚部, 実部] の順）
  static float prevShape[MAX_SC];
  static bool hasPrev = false;
  float amp[MAX_SC];
  float sum = 0;
  int valid = 0;
  for (int i = 0; i < n; i++) {
    if (info->first_word_invalid && i < 2) { amp[i] = 0; continue; }
    float im = b[2 * i], re = b[2 * i + 1];
    amp[i] = sqrtf(im * im + re * re);
    if (amp[i] > 0) { sum += amp[i]; valid++; }
  }
  if (valid < 10 || sum <= 0) return;
  float mean = sum / valid;

  // 平均で割って「形」だけを見る（ルーター側の出力やゲインの変化を打ち消す）
  float diff = 0;
  for (int i = 0; i < n; i++) {
    float s = amp[i] / mean;
    if (hasPrev && amp[i] > 0) diff += fabsf(s - prevShape[i]);
    prevShape[i] = s;
  }
  diff = diff / valid * 100.0f;  // 1 フレームあたりの形の変化（%）

  portENTER_CRITICAL(&g_mux);
  if (hasPrev) {
    g_diffRing[g_diffHead % RING] = diff;
    g_diffHead++;
  }
  g_frames++;
  portEXIT_CRITICAL(&g_mux);
  hasPrev = true;

#if RAW_MODE
  RawFrame f;
  f.ms = millis();
  f.rssi = info->rx_ctrl.rssi;
  f.len = n * 2;
  memcpy(f.buf, b, f.len);
  xQueueSend(g_rawQueue, &f, 0);  // 満杯なら捨てる
#endif
}

static void startPing() {
  esp_ping_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = 1000 / PING_HZ;
  cfg.timeout_ms = 1000;
  cfg.data_size = 1;
  cfg.tos = 0;
  cfg.ttl = 64;
  cfg.task_stack_size = 3072;
  cfg.task_prio = 2;
  cfg.interface = 0;
  IPAddress gw = WiFi.gatewayIP();
  cfg.target_addr.type = IPADDR_TYPE_V4;
  cfg.target_addr.u_addr.ip4.addr = (uint32_t)gw;

  esp_ping_callbacks_t cbs;
  memset(&cbs, 0, sizeof(cbs));
  esp_ping_handle_t h;
  if (esp_ping_new_session(&cfg, &cbs, &h) == ESP_OK) {
    esp_ping_start(h);
  } else {
    LOG("ping の開始に失敗\n");
  }
}

static void startCsi() {
  wifi_ap_record_t ap;
  esp_wifi_sta_get_ap_info(&ap);
  memcpy(g_bssid, ap.bssid, 6);

  wifi_csi_config_t c;
  memset(&c, 0, sizeof(c));
  c.lltf_en = true;            // ルーターとの互換性のため LLTF のみ（esp-csi と同じ設定）
  c.htltf_en = false;
  c.stbc_htltf2_en = false;
  c.ltf_merge_en = true;
  c.channel_filter_en = true;
  c.manu_scale = true;
  c.shift = true;

  esp_wifi_set_csi_config(&c);
  esp_wifi_set_csi_rx_cb(csiCallback, nullptr);
  esp_wifi_set_csi(true);
}

// 直近 count 個の差分の平均
static float recentMotion(int count) {
  float s = 0;
  int got = 0;
  portENTER_CRITICAL(&g_mux);
  uint32_t head = g_diffHead;
  for (int i = 1; i <= count && i <= (int)head && i <= RING; i++) {
    s += g_diffRing[(head - i) % RING];
    got++;
  }
  portEXIT_CRITICAL(&g_mux);
  return got ? s / got : 0;
}

void setup() {
#if RAW_MODE
  Serial.begin(921600);
  g_rawQueue = xQueueCreate(64, sizeof(RawFrame));
#else
  Serial.begin(115200);
#endif
  delay(500);
  ledColor(0, 0, 20);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // 省電力で受信が間引かれるのを防ぐ
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  LOG("Wi-Fi 接続中");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    LOG(".");
  }
  LOG("\n");
  LOG("接続 OK  IP %s  ルーター %s  チャンネル %d  電波強度 %d dBm\n",
                WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(),
                WiFi.channel(), WiFi.RSSI());

  startCsi();
  startPing();
#if RAW_MODE
  Serial.println("ms,rssi,len,data(imag,real,...)");
#endif
}

void loop() {
#if RAW_MODE
  RawFrame f;
  while (xQueueReceive(g_rawQueue, &f, 0) == pdTRUE) {
    Serial.printf("%lu,%d,%u,", (unsigned long)f.ms, f.rssi, f.len);
    for (int i = 0; i < f.len; i++) {
      Serial.print(f.buf[i]);
      Serial.print(i + 1 < f.len ? ' ' : '\n');
    }
  }
  delay(1);
#else
  static uint32_t t0 = millis();
  static uint32_t lastPrint = 0, lastRateCheck = 0, lastFrames = 0, lastMotionMs = 0;
  static float calSum = 0, calSq = 0, threshold = 0;
  static int calN = 0;
  static bool calibrated = false, present = false;
  uint32_t now = millis();

  static uint32_t pps = 0;

  // シリアルで「c」を送ると基準値を測り直す（部屋を無人にしてから送る）
  while (Serial.available()) {
    if (Serial.read() == 'c') {
      t0 = now;
      calSum = calSq = 0;
      calN = 0;
      calibrated = false;
      present = false;
      threshold = 0;
    }
  }
#if TEXT_MODE
  static uint32_t lastText = 0;
#endif

  // 1 秒あたりの CSI 受信数
  if (now - lastRateCheck >= 1000) {
    portENTER_CRITICAL(&g_mux);
    uint32_t fr = g_frames;
    portEXIT_CRITICAL(&g_mux);
    pps = fr - lastFrames;
    lastFrames = fr;
    lastRateCheck = now;
  }

  if (now - lastPrint < 100) return;  // 10 回／秒で更新
  lastPrint = now;

  float motion = recentMotion(MOTION_WINDOW);

  if (!calibrated) {
    if (now - t0 > 2000) {  // 最初の 2 秒は捨てる
      calSum += motion;
      calSq += motion * motion;
      calN++;
    }
    if (now - t0 >= CALIB_MS && calN > 10) {
      float m = calSum / calN;
      float sd = sqrtf(fmaxf(calSq / calN - m * m, 0));
      threshold = fmaxf(m + THRESH_SIGMA * sd, m * 1.5f);
      calibrated = true;
    }
  } else {
    if (motion > threshold) {
      present = true;
      lastMotionMs = now;
    } else if (present && now - lastMotionMs > HOLD_MS) {
      present = false;
    }
  }

  // LED：黄＝CSI が来ていない、青＝基準値の測定中、赤＝人の動きあり、緑＝無人
  if (pps < 5 && now - t0 > 3000) ledColor(30, 20, 0);   // ほぼ届いていない時だけ黄
  else if (!calibrated) ledColor(0, 0, 20);
  else if (present) ledColor(40, 0, 0);
  else ledColor(0, 20, 0);

#if TEXT_MODE
  if (now - lastText >= 1000) {
    lastText = now;
    Serial.printf("CSI受信 %3lu回/秒  motion %6.2f  threshold %6.2f  %s\n",
                  (unsigned long)pps, motion, threshold,
                  !calibrated ? "基準値を測定中" : (present ? "人の動きあり" : "無人"));
  }
#else
  // シリアルプロッタ用：数値だけ、毎回同じ 3 本の線
  Serial.printf("motion:%.2f,threshold:%.2f,present:%.2f\n",
                motion, threshold, present ? threshold * 1.5f : 0.0f);
#endif
#endif
}
