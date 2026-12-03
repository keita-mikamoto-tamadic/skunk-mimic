# sysid_fit.py

flywheel のホイール軸の armature と摩擦を、実測データに `mujoco.sysid` でフィットする。ホストで実行する。

| | |
|---|---|
| 入力 | `flywheel_sysid` ノードの記録 `sysid/flywheel/data/record_*.csv` (列は `t,q1,dq1,cmd1`、1 kHz) |
| モデル | `robot_file/fly_wheel/flywheel_sysid.xml` (ベース固定 + PD アクチュエータ `<position kp="30" kv="0.2">`) |
| やること | モデルに記録と同じ入力を与えてロールアウトし、実測との残差が最小になるパラメータを求める |
| 依存 | mujoco、numpy、matplotlib だけ (isaaclab は要らない)。`src/python` の uv 環境で動かす |

## 実行

```bash
cd src/python && uv run ../../sysid/flywheel/scripts/sysid_fit.py \
    ../../sysid/flywheel/data/record_*.csv
```

| 引数 | 既定 | 内容 |
|------|------|------|
| `--model` | 上のモデル | SysID 用の MJCF |
| `--optimizer` | `mujoco` | `mujoco` / `scipy` |
| `--out` | 最初の記録と同じフォルダの `fit_result.json` | 結果の JSON |
| `--no-plot` | | 比較図を保存しない |
| `--mode` | `position` | 記録のモード。`flywheel_sysid --mode` と合わせる |
| `--tau-sensor` | | 実測トルクを残差に加える (後述) |
| `--input` | `cmd` | `measured` で、指令の代わりに実測トルクを入力にする (後述) |

## 出力

- `fit_result.json` — 記録の名前、モデル、コスト、推定したパラメータ、モード。`gain_scale` を推定したとき
  (`--mode position` かつ `--input cmd`) は実効ゲイン (`kp_eff_Nm_per_rad`、`kd_eff_Nms_per_rad`) も入る。
- `fit_<record>.jpg` — 記録ごとの、実測とロールアウトの比較図 (位置、速度、位置の誤差)。各記録と同じフォルダに出る。
- 端末には、MJCF にそのまま書ける `<joint name="wheel" armature=... damping=... frictionloss=.../>` の行も出る。

## 推定するパラメータ

`--mode position` (既定):

| 名前 | 初期値 | 範囲 | 内容 |
|------|--------|------|------|
| `gain_scale` | 0.085 | 0.01 〜 2.0 | kp と kv に同じ率で掛ける倍率 |
| `tau_max` | 0.4 | 0.05 〜 5.0 | アクチュエータの出力トルクの飽和 (`forcerange`) |
| `armature` | 2e-4 | 1e-6 〜 5e-3 | joint `wheel` |
| `damping` | 1e-3 | 0 〜 0.05 | 同上 |
| `frictionloss` | 1e-2 | 0 〜 0.5 | 同上 |

`--mode torque`、または `--input measured`:

| 名前 | 初期値 | 範囲 | 内容 |
|------|--------|------|------|
| `kt_scale` | 1.0 | 0.2 〜 2.0 | 指令 τ → 実際のトルクの倍率。firmware の `torq_const` / gear の設定の誤差を吸収する。1.0 = 設定どおり |
| `armature` | 1e-3 | 1e-6 〜 1e-2 | joint `wheel` |
| `damping` | 1e-2 | 0 〜 0.2 | 同上 |
| `frictionloss` | 0.1 | 0 〜 1.0 | 同上 |

### `gain_scale` を kp と kv で共通にしている理由

- 実効 kp は 30 × `gain_scale` [N·m/rad]。初期値 0.085 は `torq_const` で、firmware の `imp_kp` の単位が A/rad だという仮説による。
- 実測の Kd/Kp 比 (約 1/144) は、firmware の設定の比 0.2 / 30 = 1/150 とほぼ一致している。そこで、単位の換算
  (A/rad → N·m/rad。おそらく `torq_const`) が両方のゲインに同じ率で掛かっている、と仮定している。
  firmware の `imp_kp` / `imp_kd` の比は既知として保つ。
- `<position>` は内部では general アクチュエータ (`gainprm[0] = kp`、`biasprm = [0, -kp, -kv]`) なので、3 か所を書き換える。

## 記録のモード

- **`position`** (既定) — `cmd1` は位置指令。
- **`torque`** (`flywheel_sysid --mode torque` の記録) — `cmd1` は τ [N·m]。firmware 側は `kp_scale = kv_scale = 0` で
  τ の FF だけになり、台形プロファイルも通らない。それに合わせて、モデルの `<position>` を直接トルク
  (gain = 1、bias なし) に差し替える。`forcerange` は無制限にする (励起は実機のリミットよりずっと小さいため)。

## 台形プロファイルの再現

firmware は位置指令を台形プロファイルに通してから PD に渡す。記録の `record_*.meta.json` の `readbacks` に
`accel_limit` (> 0) があれば、同じ整形をしてからモデルに与える。無ければ指令をそのまま使う。

- `shape_trapezoid()` は firmware の `TrajProfile` の位置モード (`ref/foctive` の `lib/traj_profile.cc`) を移したもの。
  サンプルごとの `SetTargetPos(cmd[i])` → `UpdatePosMode(dt)` にあたり、(pos_ref, vel_ref) を返す。
- firmware は制御タスクの周期で回しているが、形は加速度と速度の制限でほぼ決まるので、1 kHz の離散化で実用上一致する
  (残差で確かめている)。
- kd 項の速度 FF は、等価な位置のオフセットにまとめる:

  ```
  τ = kp (pos_ref − q) + kd (vel_ref − dq) = kp (ctrl − q) − kd · dq
  ctrl = pos_ref + (kd / kp) · vel_ref
  ```

  kp と kd は同じ率で動かすので、比 kd / kp は固定。

## 実測トルクの使い方 (`record_*_ext.csv`)

- **`--tau-sensor`** — 実測トルクを 3 つ目のセンサ (アクチュエータの力) として残差に加える。閉ループのロールアウトのまま
  力も照合するので、飽和していない線形なデータで起きる「ゲイン・慣性・摩擦が同じ率で動いても区別できない」問題が解ける。
  飽和の無いデータではこれを勧める。
- **`--input measured`** — 指令の代わりに実測トルクを入力にする。閉ループ (`position`) の記録に使うと開ループの再生になり、
  摩擦によるドリフトで解が定まらない (`kt_scale` / `armature` が範囲の端に張り付く)。開ループの `torque` の記録にだけ使う。

## フィットそのものの確かめ方

真値の分かっているシミュレーションで確かめられる。`sysid_record.py --armature 2e-4 --friction 0.01`
(`docker_ws/docker_isaaclab/src/flywheel_sim/scripts/`) で作った CSV をフィットし、真値が戻るかを見る。
