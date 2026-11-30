"""
ルーター経由で CSI が取れるかを自動で確かめるスクリプト

ESP32 に csi_diag を書き込んだ状態で実行する（Arduino のシリアルモニタは閉じておく）。
  1. ESP32 を再起動して IP アドレスを読み取る
  2. 15 秒間、何もしない状態の「CSIルーター」を測る
  3. 30 秒間、PC から ESP32 へ 1 秒 50 回 UDP を送りながら測る
  4. 結果を比べて判定を表示する

使い方（PowerShell）:
  python -m pip install pyserial
  python csi_check.py COM5
"""
import re
import socket
import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
BASE_SEC = 15
POKE_SEC = 30
POKE_HZ = 50

ip_re = re.compile(r"IP (\d+\.\d+\.\d+\.\d+)")
row_re = re.compile(r"CSI全部\s+(\d+)\s+CSIルーター\s+(\d+)")


def open_and_reset(port):
    s = serial.Serial(port, 115200, timeout=1)
    # EN ピンをリセットして最初から表示させる
    s.setDTR(False)
    s.setRTS(True)
    time.sleep(0.2)
    s.setRTS(False)
    return s


def read_line(s):
    return s.readline().decode("utf-8", errors="replace").strip()


def collect(s, seconds, label):
    vals = []
    end = time.time() + seconds
    while time.time() < end:
        line = read_line(s)
        m = row_re.search(line)
        if m:
            vals.append(int(m.group(2)))
            print(f"  [{label}] CSIルーター {m.group(2):>3} 回/秒")
    return vals


def poke(ip, seconds, stop):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    end = time.time() + seconds
    n = 0
    while time.time() < end and not stop.is_set():
        sock.sendto(n.to_bytes(4, "little"), (ip, 5501))
        n += 1
        time.sleep(1 / POKE_HZ)
    sock.close()


def main():
    print(f"{PORT} を開いて ESP32 を再起動します...")
    try:
        s = open_and_reset(PORT)
    except serial.SerialException as e:
        print(f"ポートを開けません: {e}")
        print("Arduino のシリアルモニタやプロッタを閉じてから、もう一度実行してください。")
        return

    ip = None
    end = time.time() + 40
    while time.time() < end and not ip:
        line = read_line(s)
        if line:
            print("  " + line)
        m = ip_re.search(line)
        if m:
            ip = m.group(1)
    if not ip:
        print("IP アドレスが読めませんでした。csi_diag が書き込まれているか、Wi-Fi につながっているか確認してください。")
        return
    print(f"\nESP32 の IP は {ip}")

    print(f"\n① 何もしない状態を {BASE_SEC} 秒測ります")
    base = collect(s, BASE_SEC, "通常")

    print(f"\n② PC から 1 秒 {POKE_HZ} 回送りながら {POKE_SEC} 秒測ります")
    stop = threading.Event()
    t = threading.Thread(target=poke, args=(ip, POKE_SEC + 2, stop))
    t.start()
    time.sleep(2)  # 送信が安定するまで待つ
    poked = collect(s, POKE_SEC, "送信中")
    stop.set()
    t.join()
    s.close()

    avg = lambda v: sum(v) / len(v) if v else 0
    b, p = avg(base), avg(poked)
    print("\n========== 結果 ==========")
    print(f"通常      : CSIルーター 平均 {b:5.1f} 回/秒")
    print(f"PC送信中  : CSIルーター 平均 {p:5.1f} 回/秒")
    if p >= 30:
        print("判定: ◎ ルーター経由でも十分 CSI が取れます。RuView を試す価値あり。")
    elif p >= b + 10:
        print("判定: ○ 増えましたが足りません。PC を有線にすると上がるかもしれません。")
    else:
        print("判定: ✕ 増えません。このルーターでは RuView は厳しいです（スマホのテザリングで再挑戦）。")


if __name__ == "__main__":
    main()
