# 映像デコードの高速化検討（2026-11-20）

> 開発中の調査記録です（日付は作業日）。文中の `ref/`（参考 OSS から取得したファイル）と `logs/`（実機ログ）は
> リポジトリに含まれていません。ファイルの場所は現在のもの（`app/`、`tools/`）に合わせてあります。

症状: プレビューが 16〜19fps 程度。カメラ側は 30fps（`logs/live-031638.h265` で 717 フレーム / 1280x720 / HEVC Main 8bit）。
backlog が溜まって resync（IDR 待ち）が多発している（ログ例: resyncs=15）。

## 結論: ハードウェアデコードは HEVC では使えない

`/dev/video10`（bcm2835-codec-decode）の対応入力形式を VIDIOC_ENUM_FMT で列挙した結果:

- 入力（OUTPUT_MPLANE）: `MPG4`, `H264`, `MJPG`, `H263` — **HEVC なし**
- 出力（CAPTURE_MPLANE）: `YU12`, `YV12`, `NV12`, `NV21`, `NC12`, `RGBP`(RGB565), `AB24`, `BGR4`

ffmpeg に `hevc_v4l2m2m` は表示されるがラッパーがあるだけで、CM0（VideoCore IV）は HEVC をデコードできない。
Osmo Pocket 4 / 4P のライブ映像は HEVC のみ（OpenPocketCine handbook: Pocket 3 と Nano が AVC、4/4P が HEVC）。
カメラに H.264 で送らせるコマンドは見つかっていない。もし見つかれば h264_v4l2m2m で RGB565 まで HW 変換でき、CPU 負荷はほぼ消える。

## 本命: ffmpeg の `-flags low_delay` がマルチスレッドを無効にしている

ストリームのヘッダ（PC で trace_headers により確認）:

- 1 ピクチャ = 1 スライス、`entropy_coding_sync_enabled_flag=0`（WPP なし）、`tiles_enabled_flag=0`
- → **スライス並列は効かない**。HEVC で 4 コアを使えるのはフレーム並列だけ。
- ffmpeg（libavcodec）は `AV_CODEC_FLAG_LOW_DELAY`（= `-flags low_delay`）が立っているとフレーム並列を無効にする。

つまり今のコマンドは `-threads 4` を指定していても**実質 1 コアでデコードしている**。

### 修正（2026-11-20 適用済み。スレッド数は 3、環境変数 `FRAMETAP_DECODE_THREADS` で変更可。実機の fps は未確認）

元に戻すときは、この変更前の `app/frametap.py` を使う。

```diff
-               "-fflags", "nobuffer", "-flags", "low_delay", "-threads", DECODE_THREADS, "-skip_loop_filter", "all",
+               "-fflags", "nobuffer", "-threads", DECODE_THREADS, "-thread_type", "frame", "-skip_loop_filter", "all",
```

- 期待値: 2〜3 倍程度（30fps に届く見込み。ただし未計測）
- 代償: フレーム並列ぶんの遅延が増える（スレッド数 − 1 フレーム ≒ 3 スレッドで約 70ms）。
  リモコンのプレビュー用途なら許容範囲と思われる。
- メモリ: スレッドごとにデコーダの状態を持つので数 MB〜十数 MB 増える。空きが 100MB 前後なので要注意。
  `DECODE_THREADS` を 3 にすると、datalink の ACK（40Hz）や UI 用に 1 コア残せる。

## そのほかの軽量化（効果は小さめ）

- `-skip_loop_filter all` は設定済み（デブロッキングと SAO を省略）。
- 縮小: 1280x720 → 320x180 の fast_bilinear。`-vf scale` の代わりに ffmpeg 8 の `-flags2 +fast` などを試す余地はあるが効果は小さい。
- Python 側の処理は軽い（読み出し・HUD 描画のみ）。
- CPU ガバナが `ondemand` / `powersave` なら `performance` で多少上がる（要 sudo）。

## 検証方法

ユーザー方針により CardputerZero 上での映像の計測はしない。修正版を APPLaunch から起動し、
`logs/frametap.log` の `fps=` / `backlog=` / `resyncs=` を見て判断する。
