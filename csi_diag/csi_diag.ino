/*
  CSI 診断スケッチ
  どこで止まっているかを 1 秒ごとに表示するだけの、最小構成のスケッチ。
  シリアルモニタ 115200bps で見る。同じフォルダに secrets.h を置く。

  表示の意味：
    CSI全部     … ESP32 が受け取った CSI の数（どの機器の電波でも数える）
    CSIルーター … そのうちルーターからの電波の数
    ARP送信     … ルーターへ送った「問い合わせ」の数（ルーターの返事から CSI を取る）
    空きメモリ  … 残りのメモリ（KB）
*/

#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
#include "lwip/etharp.h"
#include "lwip/tcpip.h"

#if __has_include("secrets.h")
#include "secrets.h"
#else
const char *WIFI_SSID = "YOUR_2.4GHz_SSID";
const char *WIFI_PASS = "YOUR_PASSWORD";
#endif

const int ARP_HZ = 50;  // ルーターへの ARP 問い合わせ回数／秒（ping はルーターが返事をしないため）

static uint8_t g_bssid[6];
static volatile uint32_t g_csiAll = 0, g_csiRouter = 0;
static volatile uint32_t g_arpSent = 0;
static volatile uint32_t g_rxAll = 0, g_rxRouter = 0;

// 無線で受け取ったパケットを全部数える（CSI とは別に、電波自体が届いているかの確認）
static void promiscCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  g_rxAll = g_rxAll + 1;
  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
  // 802.11 ヘッダの送信元アドレス（addr2）は 10 バイト目から
  if (pkt->rx_ctrl.sig_len >= 16 && memcmp(pkt->payload + 10, g_bssid, 6) == 0) g_rxRouter = g_rxRouter + 1;
}
static struct netif *g_netif = nullptr;
static ip4_addr_t g_gw;
static volatile int g_discReason = 0;

static void csiCb(void *, wifi_csi_info_t *info) {
  if (!info) return;
  g_csiAll = g_csiAll + 1;
  if (memcmp(info->mac, g_bssid, 6) == 0) g_csiRouter = g_csiRouter + 1;
}

// lwIP のスレッド上で ARP 要求を送る
static void arpRequest(void *) {
  if (g_netif && etharp_request(g_netif, &g_gw) == ERR_OK) g_arpSent = g_arpSent + 1;
}

static void arpTask(void *) {
  for (;;) {
    tcpip_callback(arpRequest, nullptr);
    vTaskDelay(pdMS_TO_TICKS(1000 / ARP_HZ));
  }
}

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

  // 診断のため、周りの電波を全部受け取るモードにする
  wifi_promiscuous_filter_t flt;
  flt.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL;
  esp_wifi_set_promiscuous_filter(&flt);
  esp_wifi_set_promiscuous_rx_cb(promiscCb);
  Serial.printf("全受信モード %s\n", esp_err_to_name(esp_wifi_set_promiscuous(true)));
  Serial.printf("Arduino ESP32 バージョン %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);

  // ARP でルーターに返事をさせる
  g_netif = (struct netif *)esp_netif_get_netif_impl(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"));
  g_gw.addr = (uint32_t)WiFi.gatewayIP();
  Serial.printf("ネットワーク取得 %s\n", g_netif ? "OK" : "失敗");
  xTaskCreate(arpTask, "arp", 3072, nullptr, 2, nullptr);
  Serial.println("--- 1 秒ごとの数 ---");
}

void loop() {
  static uint32_t a0 = 0, r0 = 0, s0 = 0, p0 = 0, q0 = 0;
  delay(1000);
  uint32_t a = g_csiAll, r = g_csiRouter, sn = g_arpSent, pa = g_rxAll, pr = g_rxRouter;
  Serial.printf("受信全部 %4lu  受信ルーター %4lu  CSI全部 %3lu  CSIルーター %3lu  ARP送信 %3lu  Wi-Fi %s  電波 %d dBm  空きメモリ %u KB\n",
                (unsigned long)(pa - p0), (unsigned long)(pr - q0),
                (unsigned long)(a - a0), (unsigned long)(r - r0), (unsigned long)(sn - s0),
                WiFi.status() == WL_CONNECTED ? "接続中" : "切断",
                WiFi.RSSI(), (unsigned)(ESP.getFreeHeap() / 1024));
  a0 = a; r0 = r; s0 = sn; p0 = pa; q0 = pr;
}
