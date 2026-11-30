# ESP32-S3 Wi-Fi CSI 人検知（Arduino IDE 版）

自宅のルーターと ESP32-S3 1 台だけで、Wi-Fi の電波（CSI）から人の動きを検知する試作。

## 準備
- Arduino IDE 2.x ＋ ボードパッケージ「esp32 by Espressif」3.x
- ボード：`ESP32S3 Dev Module`
- `USB CDC On Boot`：
  - USB 変換チップ側の USB-C 口で書き込む場合は `Disabled`
  - ESP32-S3 直結（USB OTG）側の口で書き込む場合は `Enabled`

## 使い方
1. `esp32_csi_presence.ino` の `WIFI_SSID` / `WIFI_PASS` を自宅の **2.4GHz** の Wi-Fi に書き換える
2. 書き込む
3. ツール → シリアルプロッタ（115200bps）
4. 起動後 10 秒は無人にする（基準値を取る。LED 青）
5. ルーターと ESP32 の間を歩く → `motion` が `threshold` を超え、LED が赤になる

## 線の意味
| 線 | 意味 |
|---|---|
| motion | 直近 0.5 秒の電波の「形」の変化量（%） |
| threshold | 無人時の値から決めたしきい値 |
| present | 人の動きを検知中は上がる |

## 生データ（あとで呼吸解析に使う）
`#define RAW_MODE 1` にすると 921600bps で CSV を出力する。
シリアルモニタからコピーするか、Python で保存する。

## 現時点の限界
- 「動いている人」は検知できるが、じっと座っている・寝ている人は検知しにくい（次の段階で呼吸の検知を追加）
- ESP32-S3 は 2.4GHz のみ対応
