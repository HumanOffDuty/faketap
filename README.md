# FakeTap

> Unofficial wireless remote for the DJI Osmo Pocket 4P, running on the M5Stack CardputerZero.
> Live preview, gimbal control from the keyboard (or by tilting the CardputerZero), and record start/stop.
> **Not affiliated with or endorsed by DJI.**

M5Stack CardputerZero を DJI Osmo Pocket 4P の無線リモコンにする APPLaunch アプリ。
**非公式のプロジェクトで、DJI とは無関係です。** 動作は自分の Osmo Pocket 4P でのみ確認しています。

- ライブプレビュー（HEVC 720p を 320x170 の画面に表示）
- キーボードでジンバル操作（パン/チルト、リセンター）
- 録画の開始/停止（Osmo 本体の SD に記録。CardputerZero には保存しない）

## 仕組み

1. BLE（raw L2CAP ATT）で接続し、アプリ層のペアリングで Osmo の SoftAP 認証情報を取得
2. CardputerZero の wlan0 を Osmo の SoftAP に切り替える（終了時は自宅 AP に自動で戻る）
3. UDP 9004 の DUML データリンクで制御し、HEVC のライブ映像を受信する
4. ffmpeg（ソフトウェアデコード）で RGB565 に変換し、`/dev/fb0` に直接描画する

## 操作（CardputerZero のキー）

| キー | 機能 |
|---|---|
| Z / C | パン 左 / 右（矢印キー、`,` `/` も可） |
| F / X | チルト 上 / 下（矢印キー、`;` `.` も可） |
| 1 / 2 / 3 | キー操作の速さ |
| G | ジャイロ操作 オン / オフ（Cardputer を向けた方向にカメラが向く。右上に GYRO-A / GYRO-R） |
| A | ジャイロの方式: 絶対（既定。4P 本体を動かしてもカメラは同じ方向を向き続ける。ジンバルを Direction Lock にし、終了時に元のモードへ戻す）/ 相対（4P 本体に対する向き） |
| Backspace | リセンター（ジャイロの基準もその場で取り直す） |
| L / M | ズーム ×3 / ×1 |
| Enter / Space | 録画 開始 / 停止 |
| P | カメラを手動で起こす（起動時は自動。起きなかったとき用） |
| H | キー一覧の表示 / 非表示 |
| Esc / Q | 終了（自宅 Wi-Fi に戻る） |

4P は本体の撮影方向を［横向き撮影］にしておくこと（画面を畳んだ状態でも横で撮れる）。
4P をリモートで電源オフにする命令は見つかっていない（`0x00/0x45`、`0x00/0x1A` はどちらも拒否）。
FakeTap を終了すれば、4P はしばらくして自分でスリープに戻る。

## 構成

| パス | 内容 |
|---|---|
| `app/frametap.py` | アプリ本体（UI・デコーダ・セッション管理） |
| `app/att.py` | raw L2CAP ATT クライアント（BlueZ の BR/EDR 誤接続を回避） |
| `app/duml.py` / `app/datalink.py` | DUML フレームと UDP データリンク（OpenCine からの移植） |
| `app/osmo_ble.py` / `app/wifi.py` | BLE セッション、NetworkManager での AP 切り替え |
| `app/frametap.sh` / `app/frametap.desktop` | APPLaunch の起動スクリプトと登録用ファイル |
| `tools/` | 実機での検証スクリプト |
| `notes/` | 解析メモ・引き継ぎ・調査結果 |
| `scripts/sync-from-pi.sh` / `scripts/push-to-pi.sh` | Pi 上の作業コピーとこのリポジトリの間でコードを取り込む / 送る（PC 側で実行） |

`state/`（Osmo の Wi-Fi パスワード等）、`logs/`、`ref/`（参考 OSS から取得したファイル）は git の管理対象外です。

## インストール（CardputerZero）

前提: ユーザー `pi` で、このリポジトリを `~/frametap` に置く（起動スクリプトがこのパスを前提にしています）。
必要なもの: Python 3 と `pillow`、`ffmpeg`、NetworkManager（`nmcli`）。初回の BLE スキャンに `bleak` を使います。

```sh
git clone --depth 1 https://github.com/HumanOffDuty/faketap ~/frametap
pip install --user --break-system-packages bleak   # 未導入の場合
sudo cp ~/frametap/app/frametap.desktop /usr/share/APPLaunch/applications/
```

APPLaunch から「FakeTap」を起動します。初回はペアリングのため Osmo の電源を入れておいてください。
Osmo の BLE アドレスは初回に自動でスキャンして `state/osmo.json` に保存します。
近くに Osmo が複数あるときは、環境変数 `FAKETAP_OSMO_ADDR=AA:BB:CC:DD:EE:FF` で指定できます。
別の Osmo に変えるときは `state/osmo.json` の `addr` を消してください。

ログは `~/frametap/logs/frametap.log` に出ます。Wi-Fi のパスワードは記録しませんが、Issue などに貼るときは念のため中身を確認してください。

## 開発の流れ

CardputerZero は RAM が 352MB しかなく git の作業には向かないため、コードの編集は Pi 上で行い、
PC 側でこのリポジトリに取り込んでコミットします。

```sh
scripts/sync-from-pi.sh [ssh-host]   # 既定の ssh ホスト名は cpz（~/.ssh/config で CardputerZero を指す）
```

## クレジット

DUML とデータリンクの実装は [OpenCine](https://github.com/erik-sutton95/OpenCine)、
プロトコルの知見は [OpenPocketCine](https://github.com/erik-sutton95/OpenPocketCine) の handbook に基づいています（いずれも Apache-2.0）。詳細は `NOTICE` を参照してください。

本プロジェクトは SZ DJI Technology Co., Ltd. とは無関係で、同社の承認を受けたものではありません。
DJI の SDK や社外秘の資料は含まず、公開されている OSS の解析結果に基づいています。自己責任でお使いください。

## ライセンス

[MIT License](LICENSE)。ただし OpenCine から移植した `app/duml.py` と `app/datalink.py` は
[Apache License 2.0](LICENSE-APACHE-2.0) です（`NOTICE` を参照）。
