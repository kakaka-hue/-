# RuView を試す（Windows）

確認済み：HUMAX ルーター経由でも、PC から UDP を送れば CSI が 1 秒 45〜50 回取れる（`csi_diag/csi_check.py`）。

1. Arduino のシリアルモニタを閉じ、送信機（csi_tx の ESP32）は抜く
2. `ruview_setup.bat` をダブルクリック（ファームウェア書き込み → Wi-Fi 設定。パスワードを聞かれたら入力）
3. Node.js（LTS）を入れる https://nodejs.org
4. `ruview_run.bat` をダブルクリック（UDP 送信ウィンドウ ＋ ライブ表示）

ESP32 の IP が 192.168.11.19 でなければ `ruview_run.bat` の `ESPIP` を書き換える。
