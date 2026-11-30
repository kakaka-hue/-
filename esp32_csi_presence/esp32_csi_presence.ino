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
  3. 起動したら 10 秒以内に部屋を出て、さらに 15 秒待つ（LED が青の間に無人の基準値を取る）
  4. 歩くと motion の線が threshold を超え、LED が赤になる
  5. 基準値を測り直したいときは、シリアルで「c」を送信して 10 秒以内に部屋を出る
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

const int PING_HZ = 50;               // ルーターへの ping 回数／秒（多すぎるとルーターに切断されることがある）
const uint32_t CALIB_DELAY_MS = 10000; // 起動（または c 送信）から測定開始までの時間。この間に部屋を出る
const uint32_t CALIB_MS = 25000;       // 測定終了までの時間（10〜25 秒の 15 秒間、無人の状態を測る）
const uint32_t HOLD_MS = 5000;        // 動きが止まってから「無人」にするまでの時間
const float THRESH_SIGMA = 4.0f;      // しきい値 = 平均 + 4σ
const int SMOOTH = 5;                 // ノイズを減らすため、何フレームずつ平均してから見るか
const int MOTION_BLOCKS = 20;         // 平均したまとまりを何個分見るか（20×5 = 100 フレーム ≒ 2 秒。最大 BLOCK_RING）
const int LED_PIN = 48;               // Freenove ESP32-S3 の RGB LED
// =================

// 文字のログはプロッタの表示を崩すので、プロッタ用の設定では出さない
#if RAW_MODE || TEXT_MODE
#define LOG(...) Serial.printf(__VA_ARGS__)
#else
#define LOG(...) do {} while (0)
#endif

#define MAX_SC 64     // LLTF のサブキャリア数
#define BLOCK_RING 40   // 平均したまとまりの履歴（メモリを Wi-Fi 用に残すため小さくしている）

static uint8_t g_bssid[6];
static volatile int g_lastDiscReason = 0;  // 最後に Wi-Fi が切れた理由（0 = 切れていない）
static volatile uint32_t g_discCount = 0;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// コールバック → loop へ渡すデータ
static float g_block[BLOCK_RING][MAX_SC];  // g_mux で保護
static uint32_t g_blockHead = 0;           // g_mux で保護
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
  // SMOOTH フレームずつ平均して、まとまり 1 個にする
  static float acc[MAX_SC];
  static int accN = 0;
  for (int i = 0; i < MAX_SC; i++) acc[i] += (i < n) ? amp[i] / mean : 0;
  accN++;

  portENTER_CRITICAL(&g_mux);
  if (accN >= SMOOTH) {
    float *dst = g_block[g_blockHead % BLOCK_RING];
    for (int i = 0; i < MAX_SC; i++) dst[i] = acc[i] / accN;
    g_blockHead++;
  }
  g_frames++;
  portEXIT_CRITICAL(&g_mux);
  if (accN >= SMOOTH) {
    memset(acc, 0, sizeof(acc));
    accN = 0;
  }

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
// 直近 count 個のまとまりの間に、電波の「形」がどれだけゆらいだか（%）
// 1 フレームずつの差だと測定ノイズばかり拾うので、
// SMOOTH フレームずつ平均したものの、時間方向のばらつき（標準偏差）を見る
static float g_win[BLOCK_RING][MAX_SC];
static float recentMotion(int count) {
  portENTER_CRITICAL(&g_mux);
  uint32_t head = g_blockHead;
  if (count > BLOCK_RING) count = BLOCK_RING;
  if ((uint32_t)count > head) count = head;
  for (int k = 0; k < count; k++) {
    memcpy(g_win[k], g_block[(head - count + k) % BLOCK_RING], sizeof(g_win[0]));
  }
  portEXIT_CRITICAL(&g_mux);

  if (count < 3) return 0;
  float total = 0;
  int used = 0;
  for (int i = 0; i < MAX_SC; i++) {
    float sum = 0, sq = 0;
    bool zero = false;
    for (int k = 0; k < count; k++) {
      float v = g_win[k][i];
      if (v == 0) zero = true;
      sum += v;
      sq += v * v;
    }
    if (zero) continue;  // 使われていないサブキャリアは飛ばす
    float m = sum / count;
    total += sqrtf(fmaxf(sq / count - m * m, 0));
    used++;
  }
  return used ? total / used * 100.0f : 0;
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

  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    g_lastDiscReason = info.wifi_sta_disconnected.reason;
    g_discCount = g_discCount + 1;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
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

  // Wi-Fi が切れていたら再接続し、つながったらルーターの MAC を取り直す
  static bool wasConnected = true;
  static uint32_t lastReconnect = 0;
  bool connected = WiFi.status() == WL_CONNECTED;
  if (!connected && now - lastReconnect > 5000) {
    LOG("Wi-Fi 切断中（理由コード %d、切断 %lu 回目）。再接続します\n",
        g_lastDiscReason, (unsigned long)g_discCount);
    WiFi.reconnect();
    lastReconnect = now;
  }
  if (connected && !wasConnected) {
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) memcpy(g_bssid, ap.bssid, 6);
    LOG("Wi-Fi 再接続 OK  チャンネル %d  電波強度 %d dBm\n", WiFi.channel(), WiFi.RSSI());
  }
  wasConnected = connected;

  // シリアルで「c」を送ると基準値を測り直す（送ったら 10 秒以内に部屋を出る）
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

  float motion = recentMotion(MOTION_BLOCKS);

  if (!calibrated) {
    if (now - t0 > CALIB_DELAY_MS && pps >= 10) {  // 部屋を出るまでの時間と、CSI が来ていない間は捨てる
      calSum += motion;
      calSq += motion * motion;
      calN++;
    }
    if (now - t0 >= CALIB_MS && calN > 50) {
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
    Serial.printf("CSI受信 %3lu回/秒  電波 %4d dBm  motion %6.2f  threshold %6.2f  %s\n",
                  (unsigned long)pps, connected ? (int)WiFi.RSSI() : 0, motion, threshold,
                  !connected ? "Wi-Fi 切断中" :
                  !calibrated ? "基準値を測定中" : (present ? "人の動きあり" : "無人"));
  }
#else
  // シリアルプロッタ用：数値だけ、毎回同じ 3 本の線
  Serial.printf("motion:%.2f,threshold:%.2f,present:%.2f\n",
                motion, threshold, present ? threshold * 1.5f : 0.0f);
#endif
#endif
}
