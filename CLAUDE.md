# FakeTap — CardputerZero を Osmo Pocket 4P の無線リモコンにする

> AI コーディングエージェント（Claude Code）向けの開発メモです。作者の開発環境と方針を前提に書いています。
> 利用者向けの説明は README.md を見てください。`ref/` と `logs/` はリポジトリに含まれていません。

## ゴール
CardputerZero 上で動く APPLaunch アプリとして、Osmo Pocket 4P を**無線で**操作する。
1. ライブ映像（プレビュー）を CardputerZero の画面に表示
2. キーボードでジンバル操作（パン/チルト、リセンター等）
3. 録画開始/停止（Osmo本体のSDに記録）

作者の方針（確定済み）:
- 有線（USB/UVC）案は**却下**。「有線リモコンに価値はない」。
- 先行OSSの解析成果を参考にし、純正アプリと同じ無線プロトコルで Osmo と通信する互換方式で進める。
- ユーザーは OSS スマホアプリ（おそらく OpenPocketCine）で 4P が動くことを確認済み。

## ⚠ 最重要：メモリ制約（Pi 上で作業するとき）
- RAM 352MB、うち claude プロセスが ~125MB。空きは常に 50MB 前後。
- **`git clone` 禁止**（OpenPocketCine を clone しただけで落ちた）。
- 代わりに GitHub API でツリーを取得し、必要なファイルだけ curl で落とす:
  - `curl -s https://api.github.com/repos/OWNER/REPO/git/trees/HEAD?recursive=1 | python3 -c ...` でパス一覧
  - `curl -sL https://raw.githubusercontent.com/OWNER/REPO/HEAD/path/to/file`
- 大きいファイルは `head`/`grep`/`sed -n` で部分的に読む。サブエージェントやworkflowの多重起動もしない。
- 落としたファイルは `~/frametap/ref/<repo>/` に保存（/tmp のスクラッチは再起動で消える）。

## 現在地と次にやること（2026-11-20 更新。詳細・経緯は notes/HANDOFF.md）
- **済**: BLE 接続（raw L2CAP ATT、`app/att.py`。**bleak/bluetoothctl は使わない**＝BlueZ が BR/EDR で繋ぎに行き必ず失敗）、
  アプリ層ペアリング、SoftAP 認証情報取得（`state/osmo.json`）。プロトコルは `ref/` に必要分だけ取得済み。
- **確定**: BLE 単独では録画/ジンバル不可。制御も映像も **Wi-Fi 上の UDP 9004 データリンク**（`app/datalink.py`）。
- **方針**: Wi-Fi は **SoftAP 方式のみ**（本機 wlan0 を Osmo の AP に切替）。
  STA 方式（Osmo を自宅 Wi-Fi に参加）は**使わない**（自宅 Wi-Fi の PW を Osmo に渡さない）。
- SoftAP 検証は `systemd-run --user --wait --collect --unit frametap-test python3 ~/frametap/tools/softap_test.py`
  （BLE→AP 参加→ハンドシェイク→ライブ/録画/ジンバル→**必ず自宅 AP に自動復帰**。結果は `logs/softap_test-*.log`,
  `logs/live-*.h265`, `logs/frames-*.bin`）。切替中 40〜60 秒は本機がオフラインになる（SSH/Claude が落ちうる）。
  nmcli は user manager 文脈（systemd-run --user / APPLaunch 起動）でのみ権限あり。
- モジュールは `app/` に集約（att/duml/osmo_ble/datalink/wifi + 本体 `frametap.py`）。`tools/` は検証スクリプト。
- SoftAP 実機テスト済み: ハンドシェイク/ライブ(HEVC 720p30)/録画/ジンバル/リセンター全て OK。
- **ユーザー指示: この端末で動画の解析・計測はしない**（ffmpeg は起動だけで 30 秒超かかる）。アプリを実機起動し、
  映像はユーザーが目視、Claude は `logs/frametap.log` を見て直す、で進める。アプリにファイル保存機能は不要。
- **次**: ユーザーが `sudo cp app/frametap.desktop /usr/share/APPLaunch/applications/` で登録 → APPLaunch から起動 → ログで修正。

## 参考OSS（前回の検索結果）
- **OpenPocketCine** https://github.com/erik-sutton95/OpenPocketCine — iOS/Android フィールドモニタ。Pocket 4/4P のカメラ通信を独自解析（不完全な可能性ありと明記）。docs フォルダにプロトコル資料。**本命**。
- lib-osmo-ble https://github.com/yigitkonur/lib-osmo-ble — Pocket 3 用 Node.js、DUML over BLE。PROTOCOL.md あり。README いわく「ジンバル motor コマンドは BLE 単独では無視される」（Wi-Fi 接続後なら効く可能性）。テレメトリは fff4 notify。
- Kaze-for-DJI https://github.com/brianmerchant/Kaze-for-DJI — Pocket 3 実機検証済み。BLEペアリング→Wi-Fi自動接続→H.264ライブプレビュー、録画制御。docs/POCKET3_DUML_PROTOCOL.md（ジンバル・ライブビュー記載）。
- djictl https://github.com/xaionaro-go/djictl — Mimo なしで BLE 管理する CLI、livestreaming タグあり。
- xaionaro/reverse-engineering-dji — Mimo BLE の Wireshark キャプチャ＋dissector。
- node-osmo https://github.com/datagutt/node-osmo — Action 3/4/5, Pocket 3 用 TS。
- Osmosis https://github.com/KonradIT/Osmosis — DUML 解説、関連プロジェクト一覧。
- DJI公式 Osmo-GPS-Controller-Demo（DJI R SDK プロトコル）は **4P 非対応**（後述）。詳細は notes/HANDOFF.md。

## 確定済みの事実（詳細は notes/HANDOFF.md）
- Osmo: BLE名 `OsmoPocket4P-XXXX`（末尾は個体ごとの値）、アドレスは public タイプ、RSSI -30前後。
  アドレスは `$FAKETAP_OSMO_ADDR` → `state/osmo.json` → BLE スキャンの順に決まる（`app/osmo_ble.py` の `resolve_addr`）。
  - 広告 service UUID `0000fff0-...`、manufacturer data（company 0x08AA=DJI）= `000000a20004xxxxxxa2da000040`（`xxxxxx` は MAC の下位 3 バイト）
  - 公式オープンプロトコル対応機は mfr data の byte4 が 0xFA だが 4P は 0x00 → 公式プロトコル非対応
- 接続失敗の原因と解決: 広告 Flags=0x1a（BR/EDR 非対応ビット無し）→ BlueZ の Device1.Connect が BR/EDR を選び timeout。
  raw L2CAP ATT ソケット（CID 4, LE public）なら 0.3 秒で接続（`app/att.py`）。GATT: fff4=0x000d(notify) fff5=0x0010(write)。
- btmon は sudo 必須で、sudo はパスワードが要る（使えない）。必要ならユーザーに `! sudo btmon` を頼む。
- Wi-Fi: 開発中、wlan0 は自宅の AP に接続していて **SSH もこれ経由**。
  wlan0 を Osmo の AP に切り替えると SSH が切れる → 事前にユーザーと相談すること（eth0 は DOWN）。

## CardputerZero 環境
- Raspberry Pi CM0 (aarch64), Debian 13 trixie, Python 3.13。sudo 不可（パスワード要）。
- 画面: `/dev/fb0` 320x170, 16bpp RGB565, stride 640。pygame 2.6.1 / pillow / numpy / av(PyAV 14.2) あり。
- キーボード: `/dev/input/event3`（tca8418c, `/dev/input/cardputer-zero-internal`）。python libevdev あり。pi は input/video グループ所属。
- 映像: ffmpeg/ffplay あり、`h264_v4l2m2m` HWデコーダ（/dev/video10）。
- BT: hci0 (UART), BlueZ 5.82。`pip install --user --break-system-packages` で bleak 3.1.0 導入済み。
- アプリ化の作法: `/usr/share/APPLaunch/applications/*.desktop`（root所有の可能性→書けなければユーザーに依頼）
  形式例:
  ```
  [Desktop Entry]
  Name=IR Remote
  Exec=/usr/share/APPLaunch/bin/M5CardputerZero-IR-Remote
  Terminal=false
  Icon=share/images/ir_remote.png
  Type=Application
  ```
  アイコンは `/usr/share/APPLaunch/share/images/`。一覧 `/usr/share/APPLaunch/preinstalled-desktop-apps.tsv`。
