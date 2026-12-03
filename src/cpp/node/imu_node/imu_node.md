# imu_node

Spresense の IMU をシリアルで読み、tick ごとに最新の値を `raw_imu` として出す Dora ノード。
`raw_imu` は DCM が受け、`imu_data` として出し直す。

シリアルの読み取りとパケットの解釈は `SpresenseImu` ドライバが行う (`src/cpp/driver/spresense_imu.md`)。

## Dora I/O

| 方向 | ID | 型 | 内容 |
|------|----|----|------|
| 入力 | `tick` | タイマー | 出力の周期 (mimic は 3 ms)。中身は使わない |
| 出力 | `raw_imu` | `ImuData` | tick ごとに、その時点で最新の値 |

シリアルの受信は別スレッドで行っている。tick は受信と同期しておらず、手元の最新値を出すだけである。

## 設定

- `ROBOT_CONFIG` (必須) のファイルから `device.imu.mount_rpy_deg` (IMU の取り付け回転) を読む。
  **読めなければ起動しない。** 取り付けの向きが違うまま姿勢を出すと、倒立制御が逆向きに効くため。
- ポートは `/dev/ttyUSB0`、921600 bps (コードに固定)。ユーザーは `dialout` グループに入っている必要がある。
- 起動の前に `bash scripts/keep_serial_open.bash` を別の端末で動かしておく (理由はドライバの文書の「シリアル」)。

ポートを開けなかった場合はノードを止めず、ログ (`Failed to open IMU, continuing without sensor`) を出して、
すべて 0 の `raw_imu` を出し続ける。

## tick の Arrow 配列は自分で解放する

Arrow C Data Interface の決まりで、受け取った配列とスキーマを解放する責任は受け取った側にある。
他のノードは `arrow::ImportArray` が所有権ごと引き取るが、このノードは tick の中身を使わないので import せず、
`release` を直接呼ぶ。

呼ばないと 1 イベントあたり約 190 B が漏れる。333 Hz では毎分約 3.7 MB になり、長時間の運転でメモリが尽きる
(実測で特定した)。入力の中身を読まないノードを書くときは同じ処理が要る (`src/cpp/lib/dora_helpers.md`)。
