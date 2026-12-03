# dualsense_input

DualSense (PS5 のパッド) でロボットを操作する Dora ノード。ボタンで `state_command` を、スティックで `drive_command` を送る。

`robot_web_gui` と同じく、必ず RCM の状態機械を経由する (`motor_commands` は送らない)。
`dataflow_mimic.yaml` / `dataflow_mimic_sim.yaml` では `robot_web_gui` と排他で、今はこちらが配線されている。

## Dora I/O

入力は無い (出力だけ)。

| 出力 | 型 | 出すとき |
|------|----|----------|
| `state_command` | `uint8` 1 個 (`StateCommand`) | ボタンを押したとき |
| `drive_command` | `DriveCommand` | 常に約 50 Hz (20 ms ごと)。値が 0 でも送り続ける |

`drive_command` は `stabilizer` に入り、外側ループの目標速度 (前後・旋回) と、姿勢 IK の目標の重心高さになる。
フィールドの意味は `src/data_format/command_data.json` の `DriveCommand` の `doc`。

## 割り当て

物理ボタンの名前で書く (js の番号はドライバで変わる。後述)。

| 操作 | 送るもの | RCM が受理する状態 |
|------|----------|--------------------|
| ○ | SERVO_ON | OFF のみ |
| △ | READY | STOP のみ |
| □ | RUN | READY で、移動が終わった後のみ |
| × | STOP | OFF 以外 |
| L1 + L3 | SERVO_OFF | 常時 (緊急停止) |
| Create + Options | INIT_POSITION_RESET | OFF のみ (**ストッパーに押し当ててから**) |
| 左スティック上下 | `drive_command.forward` | 上 = 前進 |
| 左スティック左右 | `drive_command.yaw` | 右 = 右旋回 |
| 右スティック上下 | `drive_command.height` | 上 = 重心を上げる (変化の速さ) |

- **受理の条件は RCM 側のガード** (`robot_control_manager.cpp` の `HandleStateCommand`)。このノードは弾かずに送るだけで、
  通らなければ RCM が無視する。
- **同時押し** は「両方が押されている状態で、後から押した方の押下イベント」で 1 回だけ発火する。
  同時押しに使うボタンは単押しに割り当てていないので、誤って単押しのコマンドが出ることはない。
- **スティックの値** は −1〜1 に正規化した操作量で、デッドゾーンは 0.05。物理量への換算はこのノードでは持たず、
  制御側 (`angle_pid`) が持つ: 前後は `kMaxDriveVel` [m/s]、旋回は `kMaxYawWheelDiff` [rad/s]、
  高さは `kMaxComHeightVel` [m/s]。高さを変えても倒立点は変わらず、hip / knee が動く。
- **デッドゾーンは「切る」のではなく、閾値のぶんを引いて 0〜1 に張り直す。** 閾値をまたいだ瞬間に値が跳ぶのを避けるため。

## 設計上の約束

- **パッドの接続を起動の条件にしない。** パッドが繋がっていなくても起動し、実行中に切れても落ちない
  (1 秒ごとに開き直す)。dynamic ノードは全部が attach するまで dataflow を開始バリアで待たせるので、
  ここで落ちると dataflow ごと止まる。
- **切断したとき、`state_command` は何も送らない。** RCM の状態はそのままにする (勝手に SERVO_OFF / STOP を送らない)。
- **切断したとき、`drive_command` は 0 に戻して送り続ける。** 倒したままの値が残ると暴走するため。
  プロセスごと死んだ場合はこれも送れないので、受け側 (`stabilizer`) にも「300 ms 途絶えたら 0 とみなす」網がある。
- **送信はメインスレッドだけで行う。** パッドの読み取りは別スレッドで行い、ボタンの発火はキューに積む。
  dora のイベントループ側がそれを取り出して送る (`robot_web_gui` と同じ方式)。
- **イベントループは時間切れ付きで回す** (`node.next(timeout=0.02)`)。`for event in node` (無期限の待ち) だと、
  daemon が先に落ちるなどしてイベントが二度と来なくなったときに Python へ制御が戻らない。時間切れ付きなら、
  Ctrl-C が効き、キューも取り出せる。この 20 ms が `drive_command` の送信周期を兼ねる。
- **ボタンの初期値イベント (js の INIT) は無視する。** 押下イベントでだけ発火させる。
  軸の初期値は実際の位置なので受け取る。

## ボタン番号はドライバで変わる

| ドライバ | □ | × | ○ | △ | L1 | L3 |
|----------|---|---|---|---|----|----|
| ロボットの `hid-generic` | 0 | 1 | 2 | 3 | 4 | 10 |
| PC の `hid_playstation` | 3 | 0 | 1 | 2 | 4 | 11 |

番号はコードに書かない。接続のたびに `lib/dualsense_map` が、sysfs のドライバ名と `JSIOCGBTNMAP` から
{物理名 → 番号} を解決する (スティックの軸番号も同じ)。解決した結果は接続時のログに出る。
ioctl が失敗したときは `hid-generic` の番号を仮定して警告を出し、起動は止めない。

`hid-generic` の番号を実測した記録は `scripts/dualsense_monitor/README.md`。

## 使い方

```bash
cd src/python && uv run dualsense_input/dualsense_input.py
```

| 環境変数 | 内容 |
|----------|------|
| `DUALSENSE_DEV` | デバイス (既定 `/dev/input/js0`) |
| `DUALSENSE_SCHEME` | `generic` / `playstation`。ドライバの自動判定を上書きする (通常は不要) |
