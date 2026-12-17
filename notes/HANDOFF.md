# 引き継ぎ詳細メモ（2026-11-20 のセッションより）

> 開発中の調査記録です（日付は作業日）。文中の `ref/`（参考 OSS から取得したファイル）と `logs/`（実機ログ）は
> リポジトリに含まれていません。ファイルの場所は現在のもの（`app/`、`tools/`）に合わせてあります。

## 経緯
1. CardputerZero を自宅 LAN に置き、SSH で開発する環境を用意。
2. ユーザー依頼: Osmo Pocket 4P のリモコン化（ライブ映像・キーボードでジンバル・録画開始/停止）→ APPLaunch アプリ化。
3. BLE スキャンで `OsmoPocket4P-XXXX`（末尾は個体ごとの値）を発見。GATT 列挙のため接続 → 全て TimeoutError。
4. DJI公式 Osmo-GPS-Controller-Demo のドキュメントを読む → 4P は対象外と判明。
5. USB(UVC) 案を提案 → ユーザーが却下。「FrameTap のような無線動作」が要求。
6. FrameTap 調査: 4P の純正無線リモコン（ライブビュー・録画・ジンバル・ズーム）。通信方式はマニュアル非記載。
7. 方針: 先行 OSS の解析結果を参考に、FrameTap と同じく無線で Osmo を操作する方法を探る → OSS 検索 → OpenPocketCine を clone 中に OOM で再起動。

## 4P マニュアルから（cvp.com/pdf/dji-osmo-pocket-4p-user-manual.pdf）
- FrameTap: 電源ONで自動的に近くの機器を検索し、画面の指示で接続。10m以内推奨。
  - ファンクションボタン: 1回=3x, 2回=6x ズーム。ジョイスティック: 左右=パン、上下=チルト or ズーム、2回押し=リセンター、3回押し=前後反転。
  - シャッター/録画ボタン: 1回=撮影/録画開始停止。タッチ画面でダブルタップ=ActiveTrack。
- Mimo 接続前は FrameTap の電源を切る必要あり（同時接続に制限がありそう）。
- 接続トラブル時: ライブビューで上から下にスワイプ → 設定 → ワイヤレス接続 → 接続をリセット（全接続と Wi-Fi パスワードをリセット）。
- 4.5 Webcam Mode あり（USB）。ただし有線案は却下済み。
- 2026-09 FW 01.01.71.31 で FrameTap ジョイスティックの45度斜め操作追加。FrameTap FW v01.02.08.02。

## DJI R SDK フレーム（公式オープンプロトコル。4P非対応だが DUML と近縁なので参考）
- SOF 0xAA | Ver/Len(2, LE, [9:0]=全長) | CmdType(1: bit5=応答フレーム, [4:0]=応答要否) | ENC(1) | RES(3) | SEQ(2) | CRC16(2, SOF〜SEQ) | DATA(CmdSet, CmdID, payload) | CRC32(4, SOF〜DATA)
- GATT: service FFF0、notify FFF4（カメラ→リモコン）、write FFF5（リモコン→カメラ）
- 主要コマンド: 00/19 接続要求（device_id, mac, fw=0, verify_mode 0/1/2, verify_data）、1D/03 録画(0開始/1停止)、1D/04 モード切替、1D/05 状態購読、1D/02 状態push、00/11 キー報告、00/1A 電源モード、00/17 GPS
- 対応機判定: mfr data byte0,1,4 が AA 08 FA
- 4P の mfr: AA 08 | 00 00 00 a2 00 04 xx xx xx a2 da 00 00 40（byte4=0x00）
  ※ `xx xx xx` は MAC アドレスの下位 3 バイトと一致する

## 接続試験の詳細
- `bleak.BleakClient(device, timeout=15〜30)` → 毎回 TimeoutError（4回連続、RSSI -28〜-31）
- `bluetoothctl` で scan le 中に connect → "Attempting to connect" の後 [DEL] Device（失敗）
- `bluetoothctl info`: AddressType public, Paired no, UUID fff0
- 比較: 近くにあった別の BLE 機器は即接続できた
- 仮説: (a) 4P は既知/許可リストの central しか受け付けず、ペアリング画面が要る
  (b) Mimo 方式では特定の広告フラグ時のみ接続可 (c) LE接続パラメータ/PHY の問題
  → OpenPocketCine の接続手順を読んで確認する

## 検証用スクリプトの雛形（BLE）
```python
import asyncio
from bleak import BleakScanner, BleakClient
A = "AA:BB:CC:DD:EE:FF"   # 自分の Osmo の BLE アドレス
async def main():
    ev = asyncio.Event(); box = {}
    def cb(d, adv):
        if d.address == A: box['d'] = d; box['adv'] = adv; ev.set()
    s = BleakScanner(cb); await s.start(); await asyncio.wait_for(ev.wait(), 15); await s.stop()
    async with BleakClient(box['d'], timeout=20) as c:
        for sv in c.services:
            print("SVC", sv.uuid)
            for ch in sv.characteristics: print("  CH", ch.uuid, ch.properties)
asyncio.run(main())
```

## ★ BLE 接続の解決（2026-11-20 引き継ぎセッション）
- 原因: 4P の広告 Flags が `0x1a`（"BR/EDR Not Supported" ビット無し）。BlueZ 5.82 は dual-mode と判断し
  `Device1.Connect()`（bleak / bluetoothctl）が **BR/EDR でページング**しに行って必ずタイムアウトする
  （device.c `select_conn_bearer`: 同時刻なら BR/EDR 優先）。PreferredBearer/ConnectDevice は experimental 無効で使えない。
- 解決: bluetoothd を通さず **raw L2CAP ATT ソケット (CID 4, LE public)** で直接接続 → 0.3 秒で接続。root 不要。
  実装 `app/att.py`（ctypes で sockaddr_l2 を bind/connect、最小 ATT クライアント）。**bleak は使わない。**
- GATT (MTU 510): fff3 val=0x000a cccd=0x000b / **fff4 val=0x000d cccd=0x000e (notify)** / **fff5 val=0x0010 cccd=0x0011 (write w/o rsp)**
- 広告 mfr payload の byte5 bit2 = new format、productType=p[10..11]=218 → model 0x22 = Pocket 4 Pro（OpenCine BleAdvert.swift）

## プロトコル資料の所在（clone 禁止。必要ファイルだけ curl 済み）
- `ref/OpenPocketCine/handbook/protocol/*.md` … ble / wifi / duml-frame / duml-transport / live-view / commands
- `ref/OpenCine/dji/*.swift`（実装本体は別リポ erik-sutton95/OpenCine の Sources/OpenCineDJI/）… DumlFrame, DumlTransport, Commands, HevcDepacketizer
- `ref/OpenCine/android/*.kt` … BleLink ほか。ツリー一覧は各 `tree.txt`
- 要点: DUML は平文（暗号なし）。BLE は制御のみ→ `07/45` SetPairingPIN（初回はカメラ画面で承認、`07/46` を ACK）
  → `07/07` SSID, `07/0e` PW → Wi-Fi → TCP:7001 poke → UDP:9004 handshake → `00/81`,`00/88`(1Hz),`00/99` → `09/a8` で HEVC 720p(pktType 0x02)
- **STA モードあり**: `07/48 01` → `07/47 <SSID,PW>` で Osmo を自宅 AP に参加させられる（4P 実機確認済みと記載）。
  これなら wlan0 を切り替えず SSH を保ったまま開発できる。

## 実機検証の進捗（2026-11-20 引き継ぎセッション）
- `app/osmo_ble.py pair` → **アプリ層ペアリング成功**（既定 identifier で `07/45` → `00 01`=承認済み。カメラ側操作不要）。
  SoftAP SSID（BLE 名と同じ `OsmoPocket4P-XXXX`）と PW(12文字) を取得し `state/osmo.json`(0600) に保存。`07/39` の応答は `00 08`（資料の 00 00/00 01 と違う。意味未確定）。
- BLE 単独では録画 `02/02`・ジンバル `04/4C`,`04/01` とも**応答なし**（資料どおり）。制御も映像も UDP 9004 データリンクが必須。
- Osmo SoftAP は 2.4GHz ch10 / WPA2 / BSSID は BLE アドレスの末尾 -1 で本機から見える（BLE で `53/10` wake 後）。
- NetworkManager: SSH セッションからの Wi-Fi 切替は polkit auth 要。**user manager 経由（`systemd-run --user`、APPLaunch と同じ文脈）なら network-control=yes**。
  → APPLaunch から起動されるアプリは sudo なしで Wi-Fi 切替可能。
- APPLaunch は user service で `/dev/fb0` に直接描画、`/dev/input/event3` を直接読む（labwc は別画面）。tmux 無し → SSH が切れると claude も落ちる。
- 実装済み: `app/att.py`(ATT) `app/duml.py`(フレーム/コマンド) `app/osmo_ble.py`(BLE セッション, station_join/leave)
  `app/datalink.py`(UDP 9004: poke/handshake/register/subscribe/ACK 40Hz/HEVC 再構成) `tools/dl_test.py`(プローブ)。データリンクは未実機検証。
