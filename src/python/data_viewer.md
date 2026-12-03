# data_viewer.py

ロボットの上で使う、端末用のデータビューア。**dora ノードではない** (dataflow の YAML には書かない)。
ブラウザ版は `tools/gui/web_monitor.py` (`tools/gui/README.md`)。

`dora topic echo` を子プロセスとして回し、各トピックの最新値を持って、端末に毎秒 30 回描き直す。

| 表示 | トピック |
|------|----------|
| 状態 | `robot_control_manager/state_status` |
| 軸ごとの位置・速度・トルク・fault・mode・drops | `device_control_manager/motor_status` (`drops` = `silent_ticks`) |
| IMU | `device_control_manager/imu_data` |
| EKF の並進位置・速度 | `stabilizer/estimated_state` (READY 以降に更新) |
| 遅延 | `device_control_manager/latency` |

0.5 秒以上更新の無いトピックは `stale` として並べる。

## pull 型にしている理由

- YAML に書かないので、開始バリアに影響しない。起動の手順に組み込まなくてよい。
- 見たいときだけロボットの上で立て、Ctrl-C で閉じられる。dataflow が止まって再び動いたら、自分で探し直して追従する。
- WiFi を通さない (ロボットのローカルの coordinator に繋ぐ)。
- dora ノードではないので、受信で CPU を使わない。
- `rich` などは使わず、ANSI で画面を消して描き直すだけ。標準ライブラリと `lib/*_format.py` だけで動く (uv は要らない)。

## 使い方

前提: dataflow に `_unstable_debug.enable_debug_inspection: true` が要る (`dataflow_mimic.yaml` は設定済み)。`dora` CLI が要る。

```bash
cd src/python && ROBOT_CONFIG=robot_config/mimic_v2_5.json python3 data_viewer.py
```

| 環境変数 | 内容 |
|----------|------|
| `ROBOT_CONFIG` | 軸の名前と CAN ID の表示用 (任意。相対パスはリポジトリルート基準)。無ければ番号 (`#0`、`#1`、…) で出す。読めなくても落ちない |
| `DORA_DATAFLOW` | 見る dataflow の名前か UUID を固定する (既定: 実行中のものを自動で探す) |
| `DORA_BIN` | `dora` の実行ファイル (既定: PATH、無ければ `~/dora/target/release/dora`) |
