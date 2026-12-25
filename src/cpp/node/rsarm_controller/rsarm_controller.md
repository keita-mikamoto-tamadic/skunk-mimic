# rsarm_controller

RSARM (4 軸アーム) の **RUN の中身**、READY の移動の経路、重力補償を受け持つ Dora ノード。
TCP の直交空間テレオペ (キー / XR / 方策) と、軸ごとの debug 動作 (目標への移動、サイン波) を作る。

状態 (OFF / STOP / READY / RUN)、サーボの入り切り、READY の完了の判定、フォルトの処理は RCM が持つ。
このノードはステートマシンを持たず、RCM の `state_status` に従う。`motor_commands` も出さない。

```
foctive_robot_gui ──state_command──▶ robot_control_manager ──motor_commands──▶ DCM / isaac_sim
                                           ▲ run_command  (RUN 中の指令、READY の移動)
                                           ▲ ff_torque    (重力補償トルク)
                                     rsarm_controller ◀── state_status / motor_commands (RCM)
foctive_robot_gui ──arm_command / gain_command──▶  〃   ◀── motor_status (DCM)
rsarm_web_input   ──drive_command / home_command──▶ (RUN の run mode だけ有効)
xr_input          ──tcp_command──▶                 (同上)
rsarm_policy      ──policy_command──▶              (同上。学習した方策)
```

RCM との約束 (RUN に入るときの位置、`ff_torque` の扱い、`gain_command` の配線) は
`src/cpp/node/robot_control_manager/README.md` の「外部コントローラの例」にもある。

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `motor_status` | `AxisAct[軸数]` | **計算のきっかけ** (周期 = DCM の tick)。実測位置 |
| `state_status` | `State` (1 バイト) | RCM の状態 |
| `motor_commands` | `AxisRef[軸数]` | RCM が出している指令。RUN に入るときの位置とゲイン、READY の移動の始点、RUN 以外の重力補償の基準に使う |
| `drive_command` | `DriveCommand` | キーテレオペ (正規化 −1..1 の速度)。forward → +x、yaw → +y、height → +z と読み替える |
| `tcp_command` | `TcpCommand` | XR クラッチテレオペ (TCP の絶対位置 + `engaged`) |
| `policy_command` | `TcpCommand` | 方策 (1 周期後の TCP ゴール + `engaged`) |
| `home_command` | (中身は見ない) | 初期姿勢へ戻る |
| `arm_command` | `ArmCommand` | モード、debug の目標、サイン波、重力補償の倍率 |
| `gain_command` | `AxisGain[軸数]` | RUN 中のゲイン。RCM も同じものを受ける |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `run_command` | `AxisRef[軸数]` | RUN のあいだと、READY のあいだ (`ready_by_run_command` 指定時)、`motor_status` 1 件につき 1 回 |
| `ff_torque` | `AxisFeedforward[軸数]` | 状態によらず、`motor_status` 1 件につき 1 回 |
| `arm_status` | `ArmStatus` | 中身が変わったとき + `motor_status` 15 件ごと |
| `tcp_state` | `TcpState` | run mode の RUN 中、`motor_status` 5 件ごと (GUI の描画用。幾何の正本はこのノード) |

長さの合わない入力は捨てる。

## 設定

### robot_config

`ROBOT_CONFIG` (必須) のファイルから次を読む。dora への接続より前に読む。

| 読む値 | 使い道 |
|--------|--------|
| `device.motor.axes` の名前と並び | IK の未知数にする関節 (URDF の joint 名 = 軸名) |
| 軸の `initial_position` | READY と `home_command` の行き先 |
| 軸の `mech_lim_min` / `mech_lim_max` | IK の関節リミット、debug の目標のクランプ |
| 軸の `velocity_limit` / `torque_limit` | `run_command` にそのまま載せる |
| 軸の `kp_scale` / `kd_scale` | RUN 中のゲインの初期値 (RUN に入ると RCM の値で置き換わる) |
| `model.urdf` | IK と重力補償のモデル (必須) |
| `motion_task.interpolation_time` | READY と `home_command` の所要時間 |
| `motion_task.ready_by_run_command` | `true` なら READY の移動をこのノードが作る (下の「初期姿勢への移動」) |
| `motion_task.grav_scale` | 重力補償の倍率の初期値 (0..2 に収め、0.01 刻みに丸める) |
| `motion_task.keepout_boxes` | 肘を入れない直方体 |

次の場合は起動しない: `model.urdf` が無い、軸が 8 本を超える (`ArmStatus` が 8 軸まで)、URDF に
`A100` / `A300` / `A400` のリンクが無い、IK のモデルが読めない。

### 環境変数

| 変数 | 既定 | 内容 |
|------|------|------|
| `RSARM_TCP_FRAME` | `tcp` | 目標にするフレームの名前 |
| `RSARM_MAX_VEL` | 0.25 | TCP の速度の上限 [m/s] (キーのフルスケールでもある) |
| `RSARM_MAX_ACC` | 0.5 | キーテレオペのゴール速度の加速度の上限 [m/s²] |
| `RSARM_XR_OMEGA` | 30 | XR の絶対指令をならす 2 次フィルタの角周波数 [rad/s]。大きいほど遅れが小さく、ならしが弱い |
| `RSARM_POLICY_DT` | 0.02 | `policy_command` の周期 [s] (`rsarm_policy` の tick) |
| `RSARM_ELBOW_MIN` | −0.35 | 許す肘の最伸展角 [rad] (0 = 伸び切り) |
| `RSARM_Z_MIN` | −0.265 | TCP の高さの下限 [m] (テーブル天板 −0.290 + 25 mm)。上限は robot_config の `motion_task.tcp_z_max` |
| `RSARM_Y_MAX` | 0.1 | TCP ゴールの y の上限 [m] (支柱側) |
| `RSARM_Y_MIN` | −0.25 | TCP ゴールの y の下限 [m] (支柱と反対側) |
| `RSARM_KEEPOUT_MARGIN` | 0.02 | キープアウト直方体のマージン [m] (TCP 先端球の半径 約 15 mm + 余裕) |
| `RSARM_ELBOW_RADIUS` | 0.04 | 肘の構造物の半径 [m] |
| `RSARM_DEBUG_MAX_VEL` | 1.0 | debug の軌道のピーク速度の上限 [rad/s] |

重力補償の倍率は環境変数ではなく、`robot_config` の `grav_scale` が初期値で、GUI から変える。

## RCM との関係

- **RUN のあいだだけ `run_command` を出す。** RCM がそれを `motor_commands` として通す。
  指令は `PURE_IMPEDANCE` (FOCTIVE の msg_bit 8) で、位置・速度・FF トルク・kp / kd scale をファームがそのまま使う。
  モータ側のプロファイルを通さないので、補間の軌道はすべてこのノードが作り、kd 項の基準として軌道の速度も送る。
- **RUN に入るとき**は、RCM が保持している指令位置とゲインから始める (`motor_commands` から取る)。
  指令も硬さも跳ねない。最初の `run_command` が保持位置から離れていると RCM は通さない。
  `motor_commands` を一度も受けていなければ実測位置から始め、その旨をログに出す。
- **RUN 以外**では、指令位置を RCM の `motor_commands` に合わせ続ける。サーボ OFF の軸は実測位置を使う
  (SERVO_ON した瞬間の保持位置がそこになるため)。
- **止めるのは RCM と DCM の仕事。** このノードは Stop イベントで何も送らずに終わる。

## 重力補償

基準の位置で姿勢を保つのに要るトルク (URDF の質量から計算) に倍率を掛け、FF トルクにする。
実測ではなく**指令位置**で計算するので、純粋なフィードフォワードになる (実測のノイズが乗らない)。

- `ff_torque` は状態によらず常に出す。RCM は自分で指令を作っている間 (STOP / READY / RUN で最初の `run_command` が
  通るまで) これを足す。RUN 中も出し続けるので、STOP へ戻った瞬間も途切れない。サーボ OFF の間も計算値を出すのは、
  サーボ ON の瞬間から RCM が使えるようにするため。
- RUN 中は、`run_command` の `ref_val_2` に自分で入れる (debug の FF トルクとの和)。
- `arm_status.grav_torq` は「いま足されているトルク」の表示で、サーボ OFF の間は 0 にする。

## RUN の動き方 (mode)

モードは RUN 以外のときに切り替える (`arm_command` の SET_MODE。RUN 中は受け付けない)。

| mode | 動き |
|------|------|
| run | TCP のゴールを動かし、IK (`frame_ik`、毎周期 1 反復、1 反復あたり 0.05 rad まで) で関節の目標にする |
| debug | 軸ごとの目標へ最小ジャーク (5 次多項式) の軌道で動く。FF トルクを足せる |
| debug-sin | 軸ごとのサイン波 |

### `arm_command`

| op | 名前 | 受け付ける条件 | 動作 |
|----|------|----------------|------|
| 1 | SET_MODE | RUN 以外 | モードを変える |
| 2 | SET_TARGET | debug mode の RUN 中 | `pos` へ動く (NaN なら位置は変えない)。`torq` は FF トルク (NaN なら変えない) |
| 3 | SIN_START | debug-sin mode の RUN 中。その軸が止まっていること | 今の指令位置と `pos` の間を往復する |
| 4 | SIN_STOP | いつでも | サイン波を止め、開始位置へ戻る |
| 5 | SET_GRAV_SCALE | いつでも | 重力補償の倍率 (0.01 刻み。2 を超える値は 2 にする。負は拒否、NaN は変えない) |

`axis` = 255 は全軸。受け付けなかった操作は `arm_status.error` に出る。この表示は、次に操作が通ったときと、
RCM の状態が変わったときに消す (状態の操作は RCM 宛てでこのノードを通らないので、状態の変化でも消さないと残り続ける)。

- **debug の軌道:** 目標は機械リミットに収める。所要時間は `move_time` (最短 0.2 秒)。最小ジャークのピーク速度
  1.875·|Δ|/T が `RSARM_DEBUG_MAX_VEL` を超えるなら、所要時間を延ばす。動いている途中で目標を変えると、
  そのときの位置・速度・加速度から計画し直すので、指令は連続する。
- **サイン波:** `p = p0 + amp/2 · (1 − cos(2πt/T))`。片側は開始時の指令位置、反対側は `pos` (機械リミットに収める)。
  周期は `move_time` (最短 0.2 秒) で、ピーク速度 π·|amp|/T が上限を超えるなら延ばす。
  止めるときは、今の位置・速度・加速度を引き継いで開始位置へ最小ジャークで戻す (周期の半分、最短 0.2 秒)。

### ゲイン

RUN に入るときは RCM が使っていた値。RUN 中は `gain_command` (0..2、NaN = 変えない) で変わる。
範囲外の値を含むフレームは全体を受け付けない。RUN 以外では何もしない (同じ `gain_command` を RCM が使う)。

## run mode — TCP ゴールの作り方

ゴールの入力は 3 通りあり、優先順は XR → 方策 → キー。どの経路でも、後段の作業空間の制限は同じに通る。

| 入力 | 有効な条件 | ゴールの進め方 |
|------|------------|----------------|
| XR (`tcp_command`) | `engaged` で、最後の受信から 0.3 秒以内 | 絶対位置へ、臨界減衰の 2 次フィルタで寄せる |
| 方策 (`policy_command`) | XR が無効、`engaged` で 0.3 秒以内 | 受信から `RSARM_POLICY_DT` + 1 tick 後に着くよう等速で進める |
| キー (`drive_command`) | 上のどちらも無効 | 速度指令を積分する。0.3 秒途絶えたら目標速度 0 |

- **高さ:** XR と方策の指令の高さは、ゴールを進める前に `[RSARM_Z_MIN, 上限]` へ収める (下の「高さ (z) の扱い」)。
- **XR のフィルタ:** XR の絶対指令は 60 Hz 程度でしか更新されない。そのまま追うと、数 ms の制御周期では
  「1 周期で跳んで数周期止まる」階段になり、速度指令 (kd 項の基準) が毎回跳ねる。フィルタで速度を連続にする
  (遅れは約 2/ω。既定で 60 ms 台)。
- **方策の補間:** 方策の指令は「1 周期後に TCP ゴールがある位置」。周期の間の補間はこのノードが行う。
  XR と同じフィルタには通さない。デモのゴールは XR のフィルタを通った後の値なので、通すと二重に遅れる。
- **方策の補間は 1 tick 遅く着かせる:** 毎 tick、速度を「指令までの残り ÷ (受信から `RSARM_POLICY_DT` 後までの
  残り時間 + この tick の dt)」にする。dt を足さずにちょうど 1 周期後に着かせると、指令と tick は同期していないので、
  最後の tick は残りの距離だけ進んで着ききり、次の指令が届くまで 1 tick 止まる。速度指令 (kd 項の基準) が 20 ms ごとに
  1 tick 落ち、腕が 50 Hz で揺れる (下の表)。dt を足すと、次の指令が遅れない限り着ききらないので速度が一定になる。
  足すのは固定値ではなくその tick の dt (tick の間隔がゆらいでも、周期の違う sim でも成り立つ)。ゴールは指令より
  1 tick ぶん手前を追う (方策の周期の終わりで平均 0.04 mm)。指令が遅れたら今までどおり指令位置で止まる。

  | 2026-12-25 の測定 | dt を足す前 | 足した後 |
  |---|---|---|
  | 実機、方策で動作中の実測関節速度の 50 Hz 成分 (肘、± 0.75 Hz の rms) | 0.037 rad/s (両脇の帯は 0.008。XR では 0.006 で線が無い) | 0.006 rad/s (両脇の帯は 0.007。線が消えた) |
  | 机上、実機で記録した `policy_command` 40 秒を補間の式に通したゴール速度の 50 Hz 成分 (平均 62 mm/s のとき) | 5.1 mm/s rms | 0.5 mm/s rms |
  | 同、速度の段差の 99 % 点 | 44 m/s² | 18 m/s² |
- **キーの加速度制限:** ゴール速度を `RSARM_MAX_ACC` で目標速度へ寄せる (台形の速度プロファイル)。
  キーのオン・オフで速度を階段にしないため。
- **デッドマン:** XR のクラッチを離したとき、方策が止まったときは、ゴール速度を 0 にしてその場で止める
  (速度を持ち越して惰行させない)。
- どの経路でも、ゴール速度は `RSARM_MAX_VEL` で頭打ちにする (XR では係合直後の不連続と通信の飛びへの対策)。

## 初期姿勢への移動 (READY と `home_command`)

READY と、run mode の RUN 中の `home_command` は、同じ動き (`tcp_homing.hpp`) で初期姿勢へ行く。
テレオペと同じく TCP の経路を決めて IK で関節角にする:
TCP を今の指令位置から初期姿勢の TCP 位置 (`initial_position` の順運動学) へ、直線・最小ジャーク
(始点と終点で速度・加速度 0) で `interpolation_time` かけて運び、毎周期 `frame_ik` を 1 反復する。
経路は今の TCP と初期姿勢の TCP を結ぶ線分なので、作業空間の制限 (z の下限、到達球、肘のキープアウト) は通さない。

- **関節角を直接補間しない理由:** TCP の経路が成り行きの弧になり、初期姿勢の位置によっては途中でテーブルより
  下を通る (肩の真下に近い初期姿勢へ遠くから戻ると数 cm)。
- **着いたときの関節角:** 4 軸は TCP 位置 (3 自由度) に対して 1 自由度余るので、IK だけでは着いたときの関節角
  (肘の向き) が通った経路で変わる。余った自由度は IK のヌル空間で `initial_position` へ寄せ
  (`FrameIk::Step` の `q_rest`)、全軸が 1e-3 rad 以内に入ってから到達とする (指令は `initial_position` に揃える)。
  寄せる強さは経路と同じ形で 0 から立ち上げる (始点で関節速度を跳ねさせない)。
- **到達できないとき:** 移動時間 + 2 秒たっても関節角が合わなければ (関節リミットに掛かった等)、その場で止める
  (その後は下の各項)。
- 関節速度 (4 軸のノルム) は 2 rad/s で頭打ちにする。超える分は TCP が経路に遅れて追う。

### READY

`robot_config` の `motion_task.ready_by_run_command` が `true` のとき (`rsarm_v0.json`)、READY の移動はこのノードが作り、
`run_command` として RCM へ渡す。RCM はその位置と速度参照だけを通し (ゲインと FF トルクは RCM のもの)、指令が
`initial_position` に着いたことを自分で確かめて READY 完了にする
(`src/cpp/node/robot_control_manager/README.md`「READY を run_command で動かす」)。

- `state_status` が READY になったら、RCM の保持位置 (`motor_commands`) から移動を始める。
- 着いた後も、READY の間は `initial_position` (速度参照 0) を出し続ける (フレームが落ちても RCM が完了を取りこぼさない)。
- 到達できないときは、速度参照 0 のフレームを最後に出すのをやめる。RCM が `run_command` の途絶 (`run_command_timeout`) で
  STOP へ落とす。
- `false` (既定) のときは何も出さず、RCM が関節角の最小ジャーク補間で動かす。

### `home_command`

run mode の RUN 中だけ有効。戻っている間はテレオペの指令を無視する。着いたら (到達できなかったときも)
その場の TCP をゴールにしてテレオペに戻る。

## run mode — 作業空間の制限

ゴールを進めた後、次の順で制限する。

1. **z:** `[RSARM_Z_MIN, 上限]` に収める。上限は `motion_task.tcp_z_max` と `P.z + r_max − 0.02` の低いほう。
   床に沿って滑ってよい。
2. **y:** `[RSARM_Y_MIN, RSARM_Y_MAX]` に収める。面に沿って x / z へは動ける。
3. **到達球:** `|goal − P| <= r_max`。端では滑らせず、この周期の移動を球面に当たる所で打ち切る。
4. **肘のキープアウト:** IK を 1 反復試し、肘が直方体に入るならその周期の移動を捨てる。
5. **ゴールの先行の制限:** ゴールが指令の TCP より 0.01 m を超えて先へ行かないようにする。

### 高さ (z) の扱い

robot_config の `motion_task` の 2 つのキーで決まる。

| キー | 既定 | 効き方 |
|------|------|--------|
| `tcp_dims` | 2 | 2 = 高さ一定、3 = 高さも動かす (下の表) |
| `tcp_z_max` | 0 | ゴールの高さの上限 [m]。`tcp_dims` がどちらでも、どの入力にも効く。`RSARM_Z_MIN` 以下なら起動しない |

| 入力 | `tcp_dims` 2 | `tcp_dims` 3 |
|------|--------------|--------------|
| XR (`tcp_command`) | クラッチを握った瞬間のゴールの高さを保つ (指令の z は使わない) | 指令の z へ動く |
| 方策 (`policy_command`) | 指令の z へ動く (`rsarm_policy` が高さを出さない方策だけを通し、作業高さを送る) | 指令の z へ動く (高さも出す方策だけを通す) |
| キー (`drive_command`) | z のキーで動く | 同じ |

- いまの設定は `tcp_state` の `tcp_dims` で配る。`rsarm_web_input` がデモに書き、`rsarm_policy` が方策と照らす
  (robot_config を読む Python のノードは既定値を持たないので、ファイルではなくここから受け取る)。
- 高さを固定するのはこのノードで、`xr_input` はいつも z も送る (以前は `xr_input` の `XR_LOCK_Z` で固定していた)。
- XR と方策の指令は、ゴールを進める前に高さを範囲へ収める。範囲の外を指したままにすると、その差が速度の上限
  (`RSARM_MAX_VEL`) を使い切り、水平方向の動きが遅れる (手をテーブルより下へ押し込みながら横へ動かす場合など)。
- 上限まで上げられるのは、腕が届く所だけ。肩の交点 P の近く (水平距離 約 0.09 m 以内) では肘が曲がり切って、
  高さ 0 まで届かない。

### 到達球

肩の 3 軸 (pitch = A100、roll = A200、yaw = A300) は 1 点 `P = (A100.x, A300.y, A100.z)` で交わる。
`|tcp − P|` は肘の角度だけで決まるので、「肘を `RSARM_ELBOW_MIN` 以上曲げておく」という条件は次と同じになる
(肘の伸び切りを防ぐ)。L1 (P → 肘 A400)、L2 (肘 → TCP) は URDF の実寸から取る。

```
|goal − P| <= r_max = sqrt(L1² + L2² + 2·L1·L2·cos(elbow_min)) − 0.005
```

**端で滑らせない理由:** 球面へ射影すると、ゴールは接線方向に滑る。すると、戻ってきたときに同じ TCP 位置でも関節
(yaw) の角度が変わってしまう。4 軸の冗長性のぶん、IK の解は経路に依存するためである。そこで、移動ベクトルの向きを
変えずに球面との交点で打ち切る。端で外向きに押し続けても止まるだけになる。

始点が球面上にある (前の周期に打ち切った位置。丸め誤差でわずかに外のこともある) 場合も同じ式で解ける。
外向きなら動かず、内向きならそのまま進む。始点がすでに球の外にある場合 (RUN の開始時など) だけ、保険として
その z での断面の円へ射影する。

### y の上限

これより +y 側 (テーブルの支柱側) へ行くと、肘が支柱のキープアウトに当たる。当たると避けながら進んで肘の向きが
変わってしまうので、TCP の指令の側で手前に止める。

### 肘のキープアウト

`keepout_boxes` は肘の保護専用で、TCP 自体は制限しない (TCP は作業対象に近づく必要がある)。

- 肘 (A400 の原点) は FK で出る既知の点なので、直方体を「マージン + 肘の半径」だけ膨らませて判定する
  (リンクの胴体を近似的に守る)。FK 1 回で済む。
- **入るならその周期の移動ごと捨てる** (凍結)。ゴールは「今の指令姿勢の TCP」へ戻す。前の周期のゴールへ戻すだけだと、
  ゴールが指令の TCP より先行している分 (IK の追従遅れ、関節リミット) が残り、その残差だけで毎周期、肘が箱へ向かう
  移動になって、戻りのキーを押しても永久に捨てられ続ける。
- **一度当たったら、肘が 5 mm 離れるまでは「肘が箱から離れる移動」だけを通す。** 箱の面に沿って肘を滑らせない。
  滑らせると TCP は進めるが、腕の余りの 1 自由度 (肘の向き) が変わったまま戻ってくる。

IK の関節リミットは `robot_config` の機械リミットに狭めてある。URDF のリミットは ±2π で実機のストッパーより広く、
狭めないとテレオペの指令がストッパー角を超え、肘の保護もその仮想の姿勢で判定されてしまう。

### 速度の扱い

- 関節の速度指令 (kd 項の基準) は、指令位置の時間微分にする。
- ゴール速度は、制限の後に実際に進んだ分へ合わせる (壁に当たった分を溜めない)。ただし制限は速度を減らすだけで、
  制限がゴールを押し戻した分 (RUN の開始時に初期姿勢の TCP が z の下限よりわずかに下、など) は速度として拾わない。
- 関節リミットで TCP がゴールに届かないときは、ゴールだけが先へ進まないよう 0.01 m で止める。
  溜まると、戻りのキーを押してもしばらく動かない。

## その他

- 周期は `motor_status` の到着で決まる。dt は前回からの実時間で、20 ms を上限にする (イベントが欠けたときの飛びを防ぐ)。
- run mode の RUN 中は、`motor_status` 2000 件ごとに指令の TCP とゴールをログに出す。
