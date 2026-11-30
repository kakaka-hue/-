/*
  ESP32-S3 Wi-Fi CSI 呼吸検知（2 台構成の受信側・試作 ②）

  送信機（csi_tx）の電波の CSI から、
  - 人が動いている
  - じっとしている人がいる（呼吸のリズムが見える）→ 呼吸数（回/分）
  - 呼吸も動きも見えない（無人の可能性）
  を判定する。

  - 送信機は今までの csi_tx をそのまま使う（CHANNEL と TX_MAC を同じにする）
  - Arduino IDE：ボード「ESP32S3 Dev Module」、esp32 ボードパッケージ 3.x
  - TEXT_MODE 1：シリアルモニタ（115200bps）に 1 秒ごとの状態
    TEXT_MODE 0：シリアルプロッタに呼吸の波形
  - LED：赤＝動いている、水色＝呼吸あり、緑＝呼吸も動きもない、青＝測定中、黄＝送信機の電波なし

  使い方：
  1. 2 台の間（線の近く）に座るか寝転ぶ。胸が 2 台を結ぶ線の近くに来るとよく取れる
  2. 20 秒じっとする（動くと測り直しになる）
  3. 呼吸数が出たら、自分で 1 分間の呼吸を数えて比べる
*/

#include <WiFi.h>
#include "esp_wifi.h"

// ===== 設定 =====
const uint8_t CHANNEL = 6;                                        // 送信機と同じ
const uint8_t TX_MAC[6] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};   // 送信機と同じ
#define TEXT_MODE 1
const float MOVE_TH = 18.0f;         // これを超えたら「動いている」。座っているだけで超えてしまうなら上げる
const float BREATH_MIN_CONF = 0.35f; // 呼吸のリズムの確からしさ（0〜1）がこれ以上なら「呼吸あり」
const int LED_PIN = 48;
// =================

#define MAX_SC 64
#define AVG 10        // 10 フレーム（100 回/秒 → 0.1 秒）ずつ平均して 1 サンプルにする
#define FS 10         // 1 秒あたりのサンプル数
#define WIN 200       // 解析に使う長さ（200 サンプル = 20 秒）
#define NSC 32        // 使うサブキャリア数
#define TOPK 8        // 呼吸の解析に使う、ゆれの大きいサブキャリアの数
#define LAG_MIN 20    // 呼吸の周期 2 秒（30 回/分）
#define LAG_MAX 80    // 呼吸の周期 8 秒（7.5 回/分）
#define HP_HALF 40    // ゆっくりした変化（約 8 秒より長い周期）を取り除く幅（片側 4 秒）

// Arduino IDE は関数の宣言をファイルの先頭に自動で足すので、型は一番上で定義しておく
struct Breath { float bpm; float conf; int best; };

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static int8_t g_sel[NSC];
static int g_nsel = 0;
static int16_t g_buf[WIN][NSC];   // g_mux で保護。振幅の「形」×1000
static uint32_t g_head = 0;       // g_mux で保護。書き込んだサンプル数
static uint32_t g_frames = 0;     // g_mux で保護
static volatile int g_rssi = 0;

static void ledColor(uint8_t r, uint8_t g, uint8_t b) { rgbLedWrite(LED_PIN, r, g, b); }

// Wi-Fi タスクから呼ばれる
static void csiCallback(void *, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 4) return;
  if (memcmp(info->mac, TX_MAC, 6) != 0) return;
  g_rssi = info->rx_ctrl.rssi;

  int n = info->len / 2;
  if (n > MAX_SC) n = MAX_SC;
  const int8_t *b = info->buf;
  float amp[MAX_SC];
  float sum = 0;
  int valid = 0;
  for (int i = 0; i < n; i++) {
    if (info->first_word_invalid && i < 2) { amp[i] = 0; continue; }
    float im = b[2 * i], re = b[2 * i + 1];
    amp[i] = sqrtf(im * im + re * re);
    if (amp[i] > 0) { sum += amp[i]; valid++; }
  }
  if (valid < NSC || sum <= 0) return;
  float mean = sum / valid;

  // 最初の 1 回だけ、使うサブキャリアを均等に選ぶ
  if (g_nsel == 0) {
    int idx[MAX_SC], m = 0;
    for (int i = 0; i < n; i++) if (amp[i] > 0) idx[m++] = i;
    for (int k = 0; k < NSC; k++) g_sel[k] = idx[(k * m) / NSC];
    g_nsel = NSC;
  }

  static float acc[NSC];
  static int accN = 0;
  for (int k = 0; k < NSC; k++) acc[k] += amp[g_sel[k]] / mean;
  accN++;

  portENTER_CRITICAL(&g_mux);
  if (accN >= AVG) {
    int16_t *dst = g_buf[g_head % WIN];
    for (int k = 0; k < NSC; k++) dst[k] = (int16_t)(acc[k] / accN * 1000.0f);
    g_head++;
  }
  g_frames++;
  portEXIT_CRITICAL(&g_mux);
  if (accN >= AVG) {
    memset(acc, 0, sizeof(acc));
    accN = 0;
  }
}

static void startRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  wifi_csi_config_t c;
  memset(&c, 0, sizeof(c));
  c.lltf_en = true;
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

// ---- 解析 ----
static int16_t s_copy[WIN][NSC];
static float s_x[NSC][WIN];      // 前処理したサブキャリアごとの波形
static float s_r[LAG_MAX + 1];

// 直近 WIN サンプルを古い順にコピー。戻り値は使えるサンプル数
static int copyWindow() {
  portENTER_CRITICAL(&g_mux);
  uint32_t head = g_head;
  int n = head < WIN ? head : WIN;
  for (int t = 0; t < n; t++) memcpy(s_copy[t], g_buf[(head - n + t) % WIN], sizeof(s_copy[0]));
  portEXIT_CRITICAL(&g_mux);
  return n;
}

// 直近 2 秒の動きの大きさ（%）
static float motionLast(int n) {
  int m = n < 2 * FS ? n : 2 * FS;
  if (m < 5) return 0;
  float total = 0;
  for (int k = 0; k < NSC; k++) {
    float s = 0, sq = 0;
    for (int t = n - m; t < n; t++) { float v = s_copy[t][k]; s += v; sq += v * v; }
    float mu = s / m;
    total += sqrtf(fmaxf(sq / m - mu * mu, 0));
  }
  return total / NSC / 10.0f;  // ×1000 で保存しているので /1000×100 = /10
}

// 呼吸のリズムを探す：トレンドを除いて平滑化 → ゆれの大きいサブキャリアの自己相関の山
static Breath analyzeBreath(int n) {
  Breath r = {0, 0, 0};
  float var[NSC];
  for (int k = 0; k < NSC; k++) {
    // ① 前後 4 秒の平均を引いて、呼吸より遅い変化（置き場所の温度やゲインのゆらぎ）を取り除く
    static float cs[WIN + 1];
    cs[0] = 0;
    for (int t = 0; t < n; t++) cs[t + 1] = cs[t] + s_copy[t][k];
    static float hp[WIN];
    for (int t = 0; t < n; t++) {
      int lo = t - HP_HALF < 0 ? 0 : t - HP_HALF;
      int hi = t + HP_HALF >= n ? n - 1 : t + HP_HALF;
      hp[t] = s_copy[t][k] - (cs[hi + 1] - cs[lo]) / (hi - lo + 1);
    }
    // ② 0.5 秒の移動平均で細かいノイズを消す
    float v = 0;
    for (int t = 0; t < n; t++) {
      float sm = 0; int c = 0;
      for (int j = t - 2; j <= t + 2; j++) if (j >= 0 && j < n) { sm += hp[j]; c++; }
      s_x[k][t] = sm / c;
      v += s_x[k][t] * s_x[k][t];
    }
    var[k] = v / n;
  }
  // ゆれの大きい TOPK 本を選ぶ
  bool used[NSC] = {false};
  int top[TOPK];
  for (int j = 0; j < TOPK; j++) {
    int bi = -1;
    for (int k = 0; k < NSC; k++) if (!used[k] && (bi < 0 || var[k] > var[bi])) bi = k;
    used[bi] = true;
    top[j] = bi;
  }
  r.best = top[0];
  // 自己相関を平均
  for (int l = 0; l <= LAG_MAX; l++) s_r[l] = 0;
  for (int j = 0; j < TOPK; j++) {
    float *x = s_x[top[j]];
    float e = 0;
    for (int t = 0; t < n; t++) e += x[t] * x[t];
    if (e <= 0) continue;
    for (int l = LAG_MIN - 1; l <= LAG_MAX && l < n - 1; l++) {
      float s = 0;
      for (int t = 0; t + l < n; t++) s += x[t] * x[t + l];
      s_r[l] += s / e * n / (n - l) / TOPK;  // 長さの違いを補正
    }
  }
  // 範囲内で一番高い山（両隣より高い点）
  for (int l = LAG_MIN; l < LAG_MAX && l < n - 2; l++) {
    if (s_r[l] > s_r[l - 1] && s_r[l] >= s_r[l + 1] && s_r[l] > r.conf) {
      r.conf = s_r[l];
      r.bpm = 60.0f * FS / l;
    }
  }
  return r;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  ledColor(0, 0, 20);
#if TEXT_MODE
  Serial.println("\n=== CSI 呼吸検知 ===");
#endif
  startRadio();
}

void loop() {
  static uint32_t lastAnalyze = 0, lastRate = 0, lastFrames = 0, pps = 0;
  static uint32_t lastMoveMs = 0;
  static float motion = 0;
  static Breath br = {0, 0, 0};
  static bool breathValid = false;
  uint32_t now = millis();

  if (now - lastRate >= 1000) {
    portENTER_CRITICAL(&g_mux);
    uint32_t fr = g_frames;
    portEXIT_CRITICAL(&g_mux);
    pps = fr - lastFrames;
    lastFrames = fr;
    lastRate = now;
  }

  if (now - lastAnalyze < 1000 / FS) return;  // 10 回/秒
  lastAnalyze = now;

  int n = copyWindow();
  motion = motionLast(n);
  if (motion > MOVE_TH) lastMoveMs = now;

  // 呼吸の解析は 1 秒に 1 回。最後に動いてから 20 秒（WIN 分）たってから
  static uint32_t lastBreath = 0;
  bool stillLongEnough = (now - lastMoveMs > (uint32_t)WIN * 1000 / FS) && n >= WIN;
  if (now - lastBreath >= 1000) {
    lastBreath = now;
    if (stillLongEnough) {
      br = analyzeBreath(n);
      breathValid = true;
    } else {
      breathValid = false;
    }
  }

  // 状態
  const char *state;
  if (pps < 20) { state = "送信機の電波が来ていない"; ledColor(30, 20, 0); }
  else if (motion > MOVE_TH) { state = "動いている"; ledColor(40, 0, 0); }
  else if (!breathValid) { state = "測定中（20 秒じっとして）"; ledColor(0, 0, 20); }
  else if (br.conf >= BREATH_MIN_CONF) { state = "呼吸あり（じっとしている人がいる）"; ledColor(0, 20, 20); }
  else { state = "呼吸も動きも見えない（無人？）"; ledColor(0, 20, 0); }

#if TEXT_MODE
  static uint32_t lastText = 0;
  if (now - lastText >= 1000) {
    lastText = now;
    int32_t waitMs = (int32_t)(WIN * 1000 / FS) - (int32_t)(now - lastMoveMs);
    uint32_t wait = waitMs > 0 ? waitMs / 1000 + 1 : 0;
    Serial.printf("CSI %3lu回/秒  電波 %4d dBm  動き %6.2f  呼吸 %5.1f回/分  確からしさ %4.2f  %s",
                  (unsigned long)pps, g_rssi, motion, breathValid ? br.bpm : 0.0f,
                  breathValid ? br.conf : 0.0f, state);
    if (!breathValid && motion <= MOVE_TH && pps >= 20) Serial.printf("（あと %lu 秒）", (unsigned long)wait);
    Serial.println();
  }
#else
  // プロッタ：呼吸の波形（呼吸のリズムが一番よく見えたサブキャリア）
  // 直近 8 秒の平均を引いて遅いずれを消し、0.5 秒ならしたもの。呼吸に合わせて上下する
  float wave = 0;
  if (n >= 10) {
    int k = br.best;
    for (int t = n - 5; t < n; t++) {
      int lo = t - 2 * HP_HALF < 0 ? 0 : t - 2 * HP_HALF;
      float m = 0;
      for (int j = lo; j <= t; j++) m += s_copy[j][k];
      m /= (t - lo + 1);
      wave += s_copy[t][k] - m;
    }
    wave /= 5;
  }
  Serial.printf("wave:%.2f,zero:0\n", wave);
#endif
}
