# xr_control — Quest (CloudXR) → dora テレオペ

`~/ros_for_isaaclab/xr_ws` からの移植 (2026-11-08、ROS 非依存のまま dora 化)。
Meta Quest 3/3S のコントローラで RSARM の TCP をクラッチテレオペする。
**HMD は一度も被らない**: セットアップは `--setup-oob` が USB adb 経由で全自動、
運用時はヘッドセットを首から下げ、コントローラだけ体の前で使う。

```
Quest ⇄ (Wi-Fi WebRTC) ⇄ cloudxr コンテナ (CloudXR ランタイム)
                                 │ ~/.cloudxr (OpenXR runtime 共有)
                         xr_input コンテナ (dora 動的ノード)
                                 │ tcp_command
                         rsarm_controller ─run_command→ robot_control_manager → isaac_sim / DCM(実機)
```

## 初回のみ (Quest 側)

1. 開発者モード + USB デバッグを有効化、PC を `adb devices` で authorize
2. PC と同じ Wi-Fi に接続
3. **近接センサを無効化** — 装着していないと Quest が眠り、OOB セットアップが止まるため:
   `adb shell am broadcast -a com.oculus.vrpowermanager.prox_close` (再起動で元に戻る。
   戻すには `... .automation_disable`。adb が面倒ならテープで塞いでも可)
4. CloudXR EULA に同意 (一度だけ):
   `docker compose run --rm cloudxr python -m isaacteleop.cloudxr --cloudxr-install-dir $HOME/.cloudxr --accept-eula`

ホスト再起動後は `adb devices` を一度叩いて adb サーバを立てておく。

## 起動手順

```bash
bash scripts/xr_up.bash isaac   # 実機は: bash scripts/xr_up.bash real
#   → adb 確認 + prox_close / dora dataflow / cloudxr (streaming 自動待ち) / xr_input まで一括。
#     isaac のときは最後に表示される view_rsarm.py コマンドを自分で起動する
bash scripts/xr_down.bash       # 全部停止 (dora destroy + compose down + out/ 掃除)
```

起動順は実は自由: xr_input は dataflow / cloudxr.env / XR セッションをそれぞれ待ち、
切断されても dora 接続を保ったまま再接続する (`restart: unless-stopped` 付き)。
手動でやるなら `dora up && dora start ...` → `docker compose up -d` の 2 手でよい。
**注意: xr-input コンテナを止める/再起動すると dynamic ノード切断で dataflow ごと終了する** —
xr_input を触ったら `dora start` もやり直す (xr_up.bash は毎回まとめて立てるので気にしなくてよい)。

## 操作 (右コントローラ)

| 入力 | 動作 |
|---|---|
| **グリップ (squeeze) 長押し** | クラッチ/デッドマン: 握っている間だけ TCP がコントローラ変位に追従 |
| グリップ + **B** | ファインモード (スケール 0.3 倍、切替で跳ばない) |
| 解放 | その場で停止 (web GUI のキー操作が使える) |
| **A** | デモの記録を開始。記録中に押すとゴール (保存) |
| **B** | 記録中なら破棄 |
| **スティック押し込み** | 初期姿勢へ戻す (記録中なら破棄してから) |

- A / B / スティック押し込みは `rsarm_web_input` のページの「● スタート」「✕ 破棄」「■ ゴール (保存)」「⌂ 初期姿勢」と同じ操作で、ページのボタンも
  今までどおり使える。握っていなくても効く。記録中かどうかはページに出る (コントローラ側には何も返さない)
- B はファインモードと同じボタン。記録中に押すと破棄になるので、記録中はファインモードを使えない
  (記録していないあいだは今までどおり)
- 係合時のコントローラの向き (ヨー) がロボット +x に対応。既定はヘッドセットヨー基準
  (`XR_USE_TORSO=1`) なので体ごと向きを変えてもロボットは動かない
- **高さ (z) は robot_config の `motion_task.tcp_dims` で決まる。** 2 なら握った時点の高さに固定 (XY の変位だけを
  反映。高さは web GUI のキーで操作)、3 なら手の上下も反映する。固定するのは `rsarm_controller`
  (このノードはいつも z も送る。以前の `XR_LOCK_Z` は無くなった)
- 並進スケール `XR_POS_SCALE` (コードの既定は 1.5。`docker-compose.yaml` が 0.8 を設定している)。
  到達球・z 床・肘 veto は rsarm_controller 側で常時有効
- コントローラは放置で眠る → ボタンを一度押せば起きる

## 構成 (コンテナと xr_input ノード)

1 つのイメージ (`Dockerfile`) を 2 つのサービスで使う (`docker-compose.yaml`)。

| サービス | 役目 |
|----------|------|
| `cloudxr` | CloudXR ランタイム。`--setup-oob` が USB adb (ホストの adb サーバ) 経由でヘッドセットのブラウザを開き、証明書の受理から CONNECT までを自動で行う。前提は、ホストの `adb devices` にヘッドセットが 1 台、device 状態で見えていること |
| `xr_input` | dora の動的ノード (`xr_input/xr_input.py`)。`~/.cloudxr` 経由で OpenXR クライアントとしてランタイムにつながり、クラッチテレオペの `tcp_command` を送る。dataflow は `dataflow_rsarm_xr*.yaml` |

`~/.cloudxr` は、ホストと同じ絶対パスでマウントする。`cloudxr.env` にホストのパスが書かれるため。

### xr_input の入出力

ros_for_isaaclab の xr_ros_bridge + clutch_teleop_node を dora に移したもの (位置だけを扱う版)。

| 向き | 名前 | 型 | 相手 | 内容 |
|------|------|----|------|------|
| 出力 | `tcp_command` | `TcpCommand` | `rsarm_controller` | TCP の目標位置と、係合しているかどうか |
| 出力 | `button` | `uint8` 1 個 | `rsarm_web_input` | 右コントローラの A (= 1) / B (= 2) / スティック押し込み (= 3) を押した瞬間に 1 回。何の操作に読み替えるかは受ける側が決める |
| 入力 | `tcp_state` | `TcpState` | `rsarm_controller` | 現在の TCP。係合した瞬間の初期値に使う (届くまでは係合できない) |

- 座標は OpenXR (x 右、y 上、-z 前) からロボット (x 前、y 左、z 上) に変換する。
- 係合した時点のコントローラの向き (ヨー) をロボットの +x に対応させ、以後は変位を相対的に写す。
- 構造体の形は `/workspace/skunk_data_format/*.json` (skunk-mimic の `src/data_format`) から実行時に求める。
  `docker_isaaclab` の `sim_base/skunk_format.py` と同じ考え方で、C++ 側とずれない。

### xr_input の環境変数

| 変数 | 既定 | 内容 |
|------|------|------|
| `CLOUDXR_DIR` | `~/.cloudxr` | ランタイムと共有するディレクトリ |
| `XR_NODE_ID` | `xr_input` | dora のノード id |
| `XR_RATE_HZ` | 60 | 送信の周期 [Hz] |
| `XR_POS_SCALE` | 1.5 | 並進のスケール (`docker-compose.yaml` は 0.8 を設定) |
| `XR_FINE_SCALE` | 0.3 | ファインモードのスケール。切り替えは現在の目標から続けるので跳ばない |
| `XR_USE_TORSO` | 1 | 1 = コントローラの位置をヘッドセットのヨー基準で測る (首から下げて体ごと向きを変えても、ロボットは動かない) |
| `XR_CLUTCH_TH` | 0.5 | クラッチ (グリップの握り込み) のしきい値 |

## トラブル

| 症状 | 対処 |
|---|---|
| setup-oob が「headset asleep」で止まる | 近接センサが有効のまま (再起動でリセットされる)。`prox_close` を再送 |
| `adb devices` に出ない / unauthorized | USB 接続・authorize ダイアログ (HMD 内…はミラーリング `scrcpy` か一瞬だけ装着) |
| cloudxr.env が無いと xr_input が落ちる | 先に cloudxr サービスを起動する |
| 状態確認 | `curl -k https://<hostIP>:48322/api/oob/v1/state` |

dora のコミットは skunk-mimic 本体と同一のソースビルド (Dockerfile の `DORA_COMMIT`)。
本体側を上げたらここも再ビルドする (docs/dora-upgrade.md)。
