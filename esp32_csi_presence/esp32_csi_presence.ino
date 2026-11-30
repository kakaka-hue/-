/*
  ESP32-S3 Wi-Fi CSI 人検知（2 台構成の受信側）

  送信機（csi_tx）が 1 秒 100 回出す電波の CSI（チャネル状態情報）から、
  「送信機と受信機の間・周りで人が動いているか」を判定する。
  家の Wi-Fi・ルーターは使わない。

  - ボード：ESP32-S3（Freenove ESP32-S3 WROOM で想定）
  - Arduino IDE：ボード「ESP32S3 Dev Module」、esp32 ボードパッケージ 3.x
  - 出力：シリアルプロッタ（TEXT_MODE 0）か、シリアルモニタ（TEXT_MODE 1）。115200bps
  - 内蔵 RGB LED（GPIO48）：緑＝無人、赤＝人の動きあり、青＝基準値の測定中、黄＝送信機の電波が来ていない

  使い方：
  1. 送信機（csi_tx）を別の ESP32 に書き込み、3〜5m 離して置く。CHANNEL と TX_MAC は両方で同じにする
  2. これを書き込み、シリアルモニタかプロッタを開く
  3. 起動したら 10 秒以内に部屋を出て、さらに 15 秒待つ（LED が青の間に無人の基準値を取る）
  4. 送信機と受信機の間を歩くと LED が赤になる
  5. 基準値を測り直したいときは、シリアルで「c」を送信して 10 秒以内に部屋を出る
*/

#include <WiFi.h>
#include "esp_wifi.h"

// ===== 設定 =====
// 送信機（csi_tx）と同じにする
const uint8_t CHANNEL = 6;
const uint8_t TX_MAC[6] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};

// 0 = シリアルプロッタ用（動きの強さを表示）
// 1 = 生データ出力（CSV。あとで Python で呼吸解析などに使う）。921600bps
#define RAW_MODE 0

// RAW_MODE 0 のときの表示方法
// 0 = シリアルプロッタ用（数値だけを出す。文字は出さない）
// 1 = シリアルモニタ用（1 秒ごとに日本語で状態を表示）
#define TEXT_MODE 1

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
#define BLOCK_RING 40   // 平均したまとまりの履歴

static volatile int g_lastRssi = 0;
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
  if (memcmp(info->mac, TX_MAC, 6) != 0) return;  // 送信機以外の電波は無視
  g_lastRssi = info->rx_ctrl.rssi;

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

  // 平均で割って「形」だけを見る（送信の強さや受信ゲインの変化を打ち消す）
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

static void startRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);  // 省電力で受信が間引かれるのを防ぐ
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
  esp_err_t e1 = esp_wifi_set_promiscuous(true);  // 自分宛てでない電波（送信機のブロードキャスト）も受け取る
  esp_err_t e2 = esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  wifi_csi_config_t c;
  memset(&c, 0, sizeof(c));
  c.lltf_en = true;
  c.htltf_en = false;
  c.stbc_htltf2_en = false;
  c.ltf_merge_en = true;
  c.channel_filter_en = true;
  c.manu_scale = true;
  c.shift = true;

  esp_err_t e3 = esp_wifi_set_csi_config(&c);
  esp_err_t e4 = esp_wifi_set_csi_rx_cb(csiCallback, nullptr);
  esp_err_t e5 = esp_wifi_set_csi(true);
  LOG("受信モード %s / チャンネル %d 設定 %s / CSI 設定 %s / コールバック %s / 開始 %s\n",
      esp_err_to_name(e1), CHANNEL, esp_err_to_name(e2), esp_err_to_name(e3),
      esp_err_to_name(e4), esp_err_to_name(e5));
}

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

  LOG("\n=== CSI 受信機 ===\n");
  startRadio();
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

  // LED：黄＝送信機の電波が来ていない、青＝基準値の測定中、赤＝人の動きあり、緑＝無人
  if (pps < 5 && now - t0 > 3000) ledColor(30, 20, 0);   // ほぼ届いていない時だけ黄
  else if (!calibrated) ledColor(0, 0, 20);
  else if (present) ledColor(40, 0, 0);
  else ledColor(0, 20, 0);

#if TEXT_MODE
  if (now - lastText >= 1000) {
    lastText = now;
    Serial.printf("CSI受信 %3lu回/秒  電波 %4d dBm  motion %6.2f  threshold %6.2f  %s\n",
                  (unsigned long)pps, pps ? g_lastRssi : 0, motion, threshold,
                  pps < 5 ? "送信機の電波が来ていない" :
                  !calibrated ? "基準値を測定中" : (present ? "人の動きあり" : "無人"));
  }
#else
  // シリアルプロッタ用：数値だけ、毎回同じ 3 本の線
  Serial.printf("motion:%.2f,threshold:%.2f,present:%.2f\n",
                motion, threshold, present ? threshold * 1.5f : 0.0f);
#endif
#endif
}
