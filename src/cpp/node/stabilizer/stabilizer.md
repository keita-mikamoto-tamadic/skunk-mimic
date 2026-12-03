# stabilizer

mimic のバランス制御ノード。`motor_status` と `imu_data` から `run_command` を作り、RCM に渡す。
ステートマシンは持たない。RCM の `state_status` が RUN のあいだだけ制御則を回す。

制御則は `Controller` インターフェースで差し替える (`motion_task.controller.type`)。
車体の並進速度の推定 (EKF) は制御則の外にあり、状態によらず常に動いている。

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `motor_status` | `AxisAct[軸数]` | **計算のきっかけ。** 届くたびに EKF を更新し、RUN なら `run_command` を出す |
| `imu_data` | `ImuData` | 最新の値を保持する |
| `state_status` | `State` (1 バイト) | RCM の状態。RUN に入った瞬間に制御則を `Reset()` する |
| `drive_command` | `DriveCommand` | 走行指令 (前後・旋回・重心高さ。正規化 −1..1) |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `run_command` | `AxisRef[軸数]` | RUN のあいだ、`motor_status` 1 件につき 1 回 |
| `estimated_state` | `EstimatedState` | 状態によらず、`motor_status` 1 件につき 1 回 |

## robot_config

`ROBOT_CONFIG` (必須) のファイルから次を読む。dora への接続より前に読むので、設定が不正なら dataflow の起動が失敗する。

| 読む値 | 使い道 |
|--------|--------|
| `device.motor.axes` の名前 | `wheel_r` / `wheel_l` (車輪)、`hip_pitch_r` / `hip_pitch_l` / `knee_r` / `knee_l` (姿勢 IK) を名前で探す |
| 軸の `initial_position` | 車輪以外の軸の位置指令。姿勢 IK の初期姿勢 |
| 軸の `velocity_limit` / `accel_limit` / `torque_limit` | `run_command` にそのまま載せる |
| `model.mjcf` | 姿勢 IK のモデル。無ければ姿勢 IK は無効 |
| `motion_task.controller.type` | 制御則の種類 (`angle_pid` / `lqr`) |

機体の物理量と制御の定数は、今はどれもコードの `constexpr` にある (config に出すときの置き場所は `robot_config/README.md`)。

## 動作

`motor_status` が届くたびに、次の順で処理する。

1. EKF を更新する (次節)。
2. `estimated_state` を出す。
3. RUN でなければここで終わる。
4. 走行指令が 300 ms 届いていなければ 0 にする。
5. 制御則に `SetDriveCommand` → `Update` → `Compute` を呼び、結果を `run_command` として出す。

### 走行指令の途絶

`drive_command` は、送り側が生きていれば約 50 Hz で届く。最後に受けてから 300 ms 経ったら、全成分を 0 として扱う。
パッドが切れたときは送り側が 0 を送ってくるが、送り側がプロセスごと落ちた場合 (SIGKILL など) はそれも来ないため、
受け側でも守っている。制御則の側は途絶を気にしなくてよい。

## 並進速度の推定 (EKF)

`body_state_ekf` は、車体の前後方向の位置と速度を推定するカルマンフィルタ (OpenKF)。

| | 内容 |
|---|---|
| 状態 | `[p, v]` (位置 [m]、速度 [m/s]) |
| 入力 | `ax_forward` = `ax·cos(pitch) + az·sin(pitch)` (重力を除いた前方加速度) |
| 観測 | `v_body` (重心の対地前進速度) |
| 予測 | 等加速度モデル。周期は 3 ms の固定値 (`kTickSec`) |
| ノイズ | Q = diag(0.01, 0.1)、R = 0.01、初期の P = 単位行列 |

**常に更新する。** 入力は IMU と車輪の速度で、moteus はサーボ OFF でもエンコーダの値を返す。OFF / STOP で止める理由が無く、
静止時のドリフトを見るのにも常時更新が要る。`wheel_r` の軸が無い構成では更新しない。

### 観測の式

`motor_status.velocity` はエンコーダの値で、車体に対する車輪の相対角速度 ω である。対地の速度にするには、
車体のピッチの回転 φ̇ を足す必要がある。

```
車軸の対地速度 = r·(ω + φ̇)
重心はさらに    + L·cos(φ)·φ̇     (ピッチで重心が前後に動く分)
v_body = r·ω + (r + L·cos(φ))·φ̇
```

- r = 0.07795 m (車輪の半径)、L = 0.2484 m (重心の高さ)、ω = 左右の平均。前向きが正で、PID と同じ向き。
- 以前は `r·φ̇` の項が抜けていて、ピッチ角速度 1 rad/s あたり 7.8 cm/s の系統誤差があった。
- **φ̇ = −gy。** IMU の `gy` は `d(pitch)/dt` と符号が逆である。Spresense のファームで、角速度と quaternion の
  軸の取り方が違うためで、取り付け回転は両方に同じく掛かるので config では直らない。
  実機で確認済み (2026-08-29): `+gy` のまま入れると、車体を前に倒したとき推定速度が負に振れる。
  `angle_pid` が D 項に `-pitch_rate_` を渡しているのも同じ理由と思われる。

### 壊れた入力の扱い

- **非有限値:** NaN は予測・補正を通しても消えず、推定を壊したままにする。IMU の入力が非有限ならその回は何もしない
  (ログは 333 回に 1 回)。それでも状態が非有限になったら初期化し直す。
- **車輪が無応答** (`fault = 255`、速度 0): 「止まっている」という観測ではなく「観測が無い」として扱い、補正を飛ばして
  予測だけで繋ぐ。

## 制御則 (`Controller`)

`controller.hpp` のインターフェースを実装し、`main.cpp` の `CreateController()` に分岐を足す。
知らない `type` は `angle_pid` として動く (ログに `unknown controller` が出る)。

| メソッド | 呼ばれるとき |
|----------|--------------|
| `Reset()` | RUN に入った瞬間 |
| `SetDriveCommand(cmd)` | 毎回、`Update` の前。既定の実装は何もしない (`lqr` は走行指令に対応していない) |
| `Update(motor_status, imu_data, ekf)` | 毎回 |
| `Compute(config)` | 毎回。`run_command` を返す |

### angle_pid

二重ループの PID。車輪は速度指令、それ以外の軸は位置指令を出す。

```
走行指令 ──▶ [外側: 速度 PI] ──▶ 目標ピッチのずらし量 ──▶ [内側: 角度 PID] ──▶ 車輪の速度指令
```

**外側ループ** (倒立点の自動調整と、前後の走行指令への追従)

- 偏差 = 目標の並進速度 − 帰還の速度 [m/s]。出力は目標ピッチのずらし量で、±`kMaxAngleOffset` に収める。
- 帰還は、今はエンコーダ由来の `r·ω` を使っている。EKF の速度も `est_velocity_` に入っていて、`Compute` の 1 行で
  切り替えられる。実機で比べた結果は次のとおり。
  - エンコーダ `r·ω`: 前進の立ち上がりで車輪が後ろへ下がる分 (非最小位相) が偏差を指令より大きくし、倒れ込みが強まる。
    操縦の効きが良い。
  - EKF (重心の対地速度): 物理的には正しい。ただし倒れ込みのあいだは重心が動かないので偏差が増えず、
    動き出しが穏やかで、効きが鈍く感じる。
- 単位は m/s と m。以前はエンコーダの ω [rad/s] のまま帰還していて、m/s へ移すときに r で換算した
  (コメントに残っていた換算: `kVelKi` 0.01 → 0.01 ÷ r = 0.128 rad/m、積分の上限 5.0 rad → 5.0 × r = 0.39 m)。
  今の `kVelKi` は 0.006 で、この換算値とは違う。

**内側ループ** (角度 → 車輪の速度)

- 偏差 = ピッチ − (`kTargetPitch` + ずらし量)。出力は車輪の速度指令で、±`kMaxWheelSpeed` に収める。
- **ゲインは重心の高さで変える。** 目標の重心高さを `[h0, h0 + kMaxComRise]` で 0..1 に直し、
  Kp と Ki を Min から Max へ線形に補間する。姿勢 IK が無効なら常に Min。
  振子は高いほど復元と減衰の項が 1/L で薄まるので、ゲインを高さに比例して上げるのが物理的に自然なため。
  Max の値は高さの比 (h0 ≈ 0.15 m → +0.08 m で約 1.5 倍) を出発点にしたもので、実機で調整する。
- **積分の上限は Ki に反比例させる。** I 項の出力の上限を、高さによらず `kAngleKiMin × kAngleMaxIntegral` に保つため。
  Ki だけ上げて上限を据え置くと、出力は飽和しているのに積分だけが増え続ける領域ができる。
- D 項の入力は `−gy` (上の符号の話)。`kAngleKd` は今 0 なので D 項は効いていない。

**走行指令**

- 送り側は正規化した −1..1 を送るだけで、物理量への換算はこの制御則の定数だけが持つ。
- 前後は `kMaxDriveVel` を掛けて、**外側ループの目標速度**に入れる。以前のフルスケール (車輪 1.0 rad/s) は 0.078 m/s にあたる。
- 旋回は `kMaxYawWheelDiff` を掛けて、左右の車輪の速度指令に逆符号で**直接足す**。差動は左右の平均から消えるので、
  バランス (ピッチ) にも外側ループ (平均速度) にも一次では影響しない。
  向きは、指令が正のとき右輪を減速・左輪を増速する (右旋回のつもり)。実機で逆なら `Compute` の符号を反転する。
- 重心高さは `kMaxComHeightVel` を掛けたレートとして積分する (次項)。

**姿勢 (重心高さ)**

レートを積分した目標高さに、hip / knee を IK で 1 tick に 1 反復ずつ追従させる。倒立点 (`kTargetPitch` で重心が
車軸の真上) は変えない。外側ループのずらし量は過渡の補正なので、IK の基準には使わない。
詳細は [README_PIN_IK.md](README_PIN_IK.md)。RUN に入ると、高さも脚の角度も初期姿勢に戻る
(READY で `initial_position` に来ているため)。

**出力**

| 軸 | `motor_state` | 指令 | `kp_scale` / `kv_scale` |
|----|---------------|------|-------------------------|
| 車輪 | `VELOCITY` | 内側ループの出力 ∓ 旋回の差動 | 0 / 20 |
| hip / knee (姿勢 IK が有効) | `POSITION` | IK の解 (左右同じ値) | 1 / 1 |
| その他 | `POSITION` | `initial_position` | 1 / 1 |

**定数** (`angle_pid_controller.hpp`)

| 定数 | 値 | 意味 |
|------|----|------|
| `kTargetPitch` | 0.165 rad | 倒立点のピッチ |
| `kAngleKpMin` / `Max` | 60 / 95 | 内側の Kp (重心高さで補間) |
| `kAngleKiMin` / `Max` | 400 / 555 | 内側の Ki (同上) |
| `kAngleKd` | 0 | 内側の Kd |
| `kAngleMaxIntegral` | 0.1 | 内側の積分の上限 (Min ゲインのときの値) |
| `kAngleDDeadZone` | 0.03 | D 項の入力の不感帯 |
| `kVelKp` | 0.03 rad/(m/s) | 外側の P |
| `kVelKi` | 0.006 rad/m | 外側の I (位置の帰還にあたる) |
| `kVelMaxIntegral` | 0.39 m | 外側の積分 (走行距離) の上限 |
| `kFeedbackWheelRadius` | 0.07795 m | エンコーダの ω を m/s に直す半径 (EKF と同じ値) |
| `kMaxAngleOffset` | 0.05 rad | 目標ピッチのずらし量の上限 |
| `kMaxWheelSpeed` | 30 rad/s | 車輪の速度指令の上限 |
| `kMaxDriveVel` | 0.6 m/s | 前後の走行指令のフルスケール |
| `kMaxYawWheelDiff` | 0.5 rad/s | 旋回のフルスケール (左右に ±この値) |
| `kMaxComHeightVel` | 0.015 m/s | 重心高さの指令のフルスケール |
| `kMaxComRise` | 0.08 m | 初期姿勢からの上昇量の上限。mimic_v2_5 で hip が可動域の下限 (0.6 rad) に当たるところ。IK はモデルの関節リミットでも収める |
| `kPostureMaxStep` | 0.02 rad | IK 1 反復あたりの関節角の上限 |
| `kTickSec` | 0.003 s | 制御周期 (固定値) |

### lqr

3 状態 1 入力の LQR (2 自由度モデル)。走行指令と姿勢 IK には対応していない。

- 状態 `X = [ṡ, φ, φ̇]`。`ṡ` は EKF の速度、`φ` は IMU のピッチから平衡ピッチ (`kPitchOffset` = 0.025 rad) を引いた値、
  `φ̇` は IMU の `gy`。
- トルク `T_φ = −K·X` を左右に半分ずつ配り (片輪 ±14 Nm に収める)、速度指令に直して送る:
  `v_cmd = 実測の速度 + T ÷ (kv_scale × moteus の基本 kv)`。
- ゲイン K は `scripts/calc_lqr_gain/lqrGain.csv` の 1 行目から読む (カレントディレクトリからの相対パス)。
  読めなければ K = 0 のまま動き、ログに `failed to load` が出る。

## ビルド

姿勢 IK が Pinocchio (C++) を使う。入れ方と CMake の探し方は [README_PIN_IK.md](README_PIN_IK.md) の「ビルド」。
EKF は `src/cpp/lib/vendor/OpenKF` (git submodule)。

## 関連文書

- [README_PIN_IK.md](README_PIN_IK.md) — 姿勢 IK
- `src/cpp/node/robot_control_manager/README.md` — `run_command` を受ける側の約束
- `robot_config/README.md` — 設定のキー
