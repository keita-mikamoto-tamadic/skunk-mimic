# mujoco_backend

MuJoCo でロボットを模擬する Dora ノード。`dataflow_mimic_sim.yaml` で、実機の `device_control_manager` と
`imu_node` の代わりになる (入出力の名前とバイト形式が同じ)。dynamic ノードなので、端末から手で起動する。

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `tick` | タイマー | 1 回ごとに、指令の適用 → シミュレーション → 状態の出力を行う |
| `motor_commands` | `AxisRef[軸数]` | 最新の指令。届いたら持っておき、次の tick で使う |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `motor_status` | `AxisAct[6]` | 毎 tick |
| `imu_data` | `ImuData` | 毎 tick |

## 使い方

```bash
cd src/python && MUJOCO_MODEL=scene.xml uv run mujoco_backend/mujoco_backend.py
```

| 環境変数 | 内容 |
|----------|------|
| `MUJOCO_MODEL` | モデルのファイル名。`robot_file/mimic_v2_5/` の中から読む (既定 `mimic_v2.xml`) |
| `MUJOCO_VIEWER` | `1` でビューアを開く (既定は開かない) |
| `MUJOCO_TRACK` | `0` でカメラの追従をやめる (既定 `1`) |
| `MUJOCO_TRACK_BODY` | カメラが追う body (既定 `base_link`) |

## 動作

- **軸:** アクチュエータ名 = robot_config の軸名 (`hip_pitch_r`、`knee_r`、`wheel_r`、`hip_pitch_l`、`knee_l`、`wheel_l`)。
  関節は、アクチュエータの transmission から引く。
- **初期姿勢:** モデルに keyframe `standing` があれば、それで始める。
- **ゲイン:** モデルのアクチュエータに書かれた kp / kv を基準にし、指令の `kp_scale` / `kv_scale` を掛ける
  (0 以下の scale は 1.0 として扱う)。`torque_limit` が正なら、アクチュエータの力の範囲にする。

| `motor_state` | 模擬の中での扱い |
|---------------|------------------|
| `OFF` | 出力 0 |
| `STOP` | 位置制御。目標は、直前に指令を適用したときの関節位置 |
| `POSITION` | 位置制御。目標は `ref_val` |
| `VELOCITY` | 速度制御。目標は `ref_val` |
| `TORQUE` | `ref_val` をそのままトルクにする |
| `SET_POSITION` | 関節位置を `ref_val` に書き換える (出力 0) |

- **時間を進める条件:** 物理を進める (`mj_step` を 3 回) のは、前の tick の後に新しい `motor_commands` が届いていて、
  かつ、どれかの軸が `TORQUE`、または目標が 0 でない `VELOCITY` のときだけ。それ以外の tick は `mj_forward` だけで、
  時間は進まない。
- **`motor_status`:** 位置、速度、トルク (アクチュエータの力)。シムには電流の計測が無いので `cur_d` / `cur_q` は 0、`fault` も 0。
- **`imu_data`:** モデルのセンサ `accel` / `gyro` / `imu_quat` から作る。`timestamp` はシムの時刻。
  ノイズは手で足している (MuJoCo の XML の `noise` 属性が効かないため)。標準偏差は加速度 0.1 m/s²、角速度 0.02 rad/s で、
  実機を測ったら更新する値。

## 設計上の決めごと

- **バイト形式をここに手書きしない。** `src/data_format/*.json` から生成した `lib/*_format.py` を使う。
  以前はここに形式を直接書いていて、`AxisRef` 56 B / `AxisAct` 32 B のまま取り残され、実際の 72 B / 48 B とずれていた。
- **指令のフィールドは名前で読む。** 位置で展開すると、フィールドが増えたときに黙ってずれる
  (以前、6 個の double を前提にした展開で全項目がずれていた)。
- **関節の名前を持たない。** `mimic_v2.xml` は関節名が `upper_link_R_joint` など、生成物の `mimic_v2_5.xml` は
  関節名 = 軸名で、名前が違う。アクチュエータ → 関節とたどれば、どちらでも同じコードで動く。
- **カメラの追従は、free カメラのまま毎フレーム注視点を body の位置に置く方法で行う。**
  `cam.type = TRACKING` にすると、ビューアの UI がキー操作のたびに自分のカメラ選択 (Free) を書き戻し、追従が外れる。
  今の方法なら、UI が何をしても追従は続き、マウスの回転とズームもそのまま効く
  (右ドラッグでの注視点の移動だけは、毎フレーム上書きされる)。固定カメラなどを選んでいるあいだは触らない。
- ビューアの更新は 60 Hz まで。
