/*
  CSI 送信機（2 台構成の送信側）

  ルーターを使わず、ESP-NOW で 1 秒 100 回、決まった方式・速さで電波を出し続ける。
  受信側（esp32_csi_presence）はこの電波から CSI を取る。

  - どの ESP32 でも可（ESP32 / S3 / C3 など）。Arduino IDE、esp32 ボードパッケージ 3.x
  - Wi-Fi のパスワードなどは不要（家の Wi-Fi にはつながない）
  - USB 充電器かモバイルバッテリーにつなげば単体で動く
  - 受信側と CHANNEL を必ず同じにする
*/

#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_now.h"

// ===== 設定（受信側と同じにする） =====
const uint8_t CHANNEL = 6;                                   // 1〜13
const int SEND_HZ = 100;                                     // 1 秒あたりの送信回数
const uint8_t TX_MAC[6] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};  // 送信機の MAC（受信側はこれで見分ける）
// =====================================

static const uint8_t BROADCAST[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static void led(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, r, g, b);
#endif
}

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
  esp_err_t e1 = esp_wifi_set_mac(WIFI_IF_STA, TX_MAC);
  esp_err_t e2 = esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);

  esp_err_t e3 = esp_now_init();
  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_err_t e4 = esp_now_add_peer(&peer);

  // CSI が取れる方式（HT20・MCS0）に固定する
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
  esp_now_rate_config_t rate;
  memset(&rate, 0, sizeof(rate));
  rate.phymode = WIFI_PHY_MODE_HT20;
  rate.rate = WIFI_PHY_RATE_MCS0_LGI;
  esp_err_t e5 = esp_now_set_peer_rate_config(BROADCAST, &rate);
#else
  esp_err_t e5 = esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_MCS0_LGI);
#endif

  Serial.println();
  Serial.println("=== CSI 送信機 ===");
  Serial.printf("MAC 設定 %s / チャンネル設定 %s / ESP-NOW 開始 %s / 送信先登録 %s / 速度設定 %s\n",
                esp_err_to_name(e1), esp_err_to_name(e2), esp_err_to_name(e3),
                esp_err_to_name(e4), esp_err_to_name(e5));
  Serial.printf("チャンネル %d で 1 秒 %d 回送信します\n", CHANNEL, SEND_HZ);
}

void loop() {
  static uint32_t count = 0, ok = 0, ng = 0, lastReport = 0;
  static uint32_t next = millis();

  if (esp_now_send(BROADCAST, (const uint8_t *)&count, sizeof(count)) == ESP_OK) ok++; else ng++;
  count++;

  uint32_t now = millis();
  if (now - lastReport >= 1000) {
    Serial.printf("送信 成功 %lu 回 / 失敗 %lu 回（1 秒あたり）\n", (unsigned long)ok, (unsigned long)ng);
    led(0, ok > 0 ? 10 : 0, 0);  // 送れていれば緑
    ok = ng = 0;
    lastReport = now;
  }

  next += 1000 / SEND_HZ;
  int32_t wait = (int32_t)(next - millis());
  if (wait > 0) delay(wait); else next = millis();
}
