/*
  CSI 診断スケッチ
  どこで止まっているかを 1 秒ごとに表示するだけの、最小構成のスケッチ。
  シリアルモニタ 115200bps で見る。同じフォルダに secrets.h を置く。

  表示の意味：
    CSI全部     … ESP32 が受け取った CSI の数（どの機器の電波でも数える）
    CSIルーター … そのうちルーターからの電波の数
    ping成功/失敗 … ルーターへの ping の結果
    空きメモリ  … 残りのメモリ（KB）
*/

#include <WiFi.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
const char *WIFI_SSID = "YOUR_2.4GHz_SSID";
const char *WIFI_PASS = "YOUR_PASSWORD";
#endif

const int PING_HZ = 20;

static uint8_t g_bssid[6];
static volatile uint32_t g_csiAll = 0, g_csiRouter = 0;
static volatile uint32_t g_pingOk = 0, g_pingFail = 0;
static volatile int g_discReason = 0;

static void csiCb(void *, wifi_csi_info_t *info) {
  if (!info) return;
  g_csiAll = g_csiAll + 1;
  if (memcmp(info->mac, g_bssid, 6) == 0) g_csiRouter = g_csiRouter + 1;
}

static void onPingOk(esp_ping_handle_t, void *) { g_pingOk = g_pingOk + 1; }
static void onPingFail(esp_ping_handle_t, void *) { g_pingFail = g_pingFail + 1; }

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("=== CSI 診断 ===");
  Serial.printf("起動時の空きメモリ %u KB\n", (unsigned)(ESP.getFreeHeap() / 1024));

  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    g_discReason = info.wifi_sta_disconnected.reason;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Wi-Fi 接続中");
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    if (millis() - t > 20000) {
      Serial.printf("\n20 秒たってもつながらない（切断理由コード %d）\n", g_discReason);
      t = millis();
    }
  }
  Serial.println();

  wifi_ap_record_t ap;
  esp_err_t e = esp_wifi_sta_get_ap_info(&ap);
  memcpy(g_bssid, ap.bssid, 6);
  Serial.printf("接続 OK  IP %s  ルーター %s  チャンネル %d  電波 %d dBm\n",
                WiFi.localIP().toString().c_str(), WiFi.gatewayIP().toString().c_str(),
                WiFi.channel(), WiFi.RSSI());
  Serial.printf("ルーターの MAC %02X:%02X:%02X:%02X:%02X:%02X（取得結果 %s）\n",
                g_bssid[0], g_bssid[1], g_bssid[2], g_bssid[3], g_bssid[4], g_bssid[5],
                esp_err_to_name(e));

  // CSI
  wifi_csi_config_t c;
  memset(&c, 0, sizeof(c));
  c.lltf_en = true;
  c.htltf_en = false;
  c.stbc_htltf2_en = false;
  c.ltf_merge_en = true;
  c.channel_filter_en = true;
  c.manu_scale = true;
  c.shift = true;
  Serial.printf("CSI 設定 %s\n", esp_err_to_name(esp_wifi_set_csi_config(&c)));
  Serial.printf("CSI コールバック %s\n", esp_err_to_name(esp_wifi_set_csi_rx_cb(csiCb, nullptr)));
  Serial.printf("CSI 開始 %s\n", esp_err_to_name(esp_wifi_set_csi(true)));

  // ping
  esp_ping_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = 1000 / PING_HZ;
  cfg.timeout_ms = 1000;
  cfg.data_size = 32;
  cfg.ttl = 64;
  cfg.task_stack_size = 4096;
  cfg.task_prio = 2;
  IPAddress gw = WiFi.gatewayIP();
  cfg.target_addr.type = IPADDR_TYPE_V4;
  cfg.target_addr.u_addr.ip4.addr = (uint32_t)gw;
  esp_ping_callbacks_t cbs;
  memset(&cbs, 0, sizeof(cbs));
  cbs.on_ping_success = onPingOk;
  cbs.on_ping_timeout = onPingFail;
  esp_ping_handle_t h;
  esp_err_t pe = esp_ping_new_session(&cfg, &cbs, &h);
  Serial.printf("ping 準備 %s\n", esp_err_to_name(pe));
  if (pe == ESP_OK) Serial.printf("ping 開始 %s\n", esp_err_to_name(esp_ping_start(h)));
  Serial.println("--- 1 秒ごとの数 ---");
}

void loop() {
  static uint32_t a0 = 0, r0 = 0, ok0 = 0, ng0 = 0;
  delay(1000);
  uint32_t a = g_csiAll, r = g_csiRouter, ok = g_pingOk, ng = g_pingFail;
  Serial.printf("CSI全部 %3lu  CSIルーター %3lu  ping成功 %3lu  失敗 %3lu  Wi-Fi %s  電波 %d dBm  空きメモリ %u KB\n",
                (unsigned long)(a - a0), (unsigned long)(r - r0),
                (unsigned long)(ok - ok0), (unsigned long)(ng - ng0),
                WiFi.status() == WL_CONNECTED ? "接続中" : "切断",
                WiFi.RSSI(), (unsigned)(ESP.getFreeHeap() / 1024));
  a0 = a; r0 = r; ok0 = ok; ng0 = ng;
}
