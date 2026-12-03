# flywheel_sim

リアクションホイール倒立振子 (flywheel) のシミュレーション。立たせる RL タスクと、SysID を確かめるための道具がある。
ループ・ブリッジの共通部品は `sim_base` (`../sim_base/sim_base.md`)。

## ロボット

`flywheel_sim/robots.py`。ファイルは `robot_file/fly_wheel` (コンテナでは `/workspace/robot_file/fly_wheel`) にあり、
`flywheel.usd` は `robot_file/scripts/build_flywheel_usd.py` が部品の USD から 1 度だけ作る。

- ベースは足の丸い先端で立つ。先端は部品の原点の 62.4 mm 下にある。
- 倒れるのは X まわりだけ。足は X 方向に 43 mm の線なので、Y まわりには倒れない。
- ホイールは原点の関節 `wheel` で X まわりに回り、その反トルクでベースを支える。
- 倒れると、ベースは側面の角で約 45 度に寝る。

### ホイールのモータの定数

実機で同定した値を入れてある (2026-11-02。skunk-mimic の `sysid/flywheel/`、結果は `robot_file/fly_wheel/fit_result.json`)。
最終の当てはめは構造を実機に合わせたもので、ファームの台形プロファイルをモデルで再現し、実測のトルクを 3 つ目の
残差として使った。ロールアウトの誤差は rms で 7〜16 mrad。

- **トルクの上限は 12.75 N·m** (q 軸電流の制限 15 A × 出力軸のトルク定数 0.85 N·m/A)。
  以前のずっと小さい値 (0.38、1.29 N·m) は誤りだった。2 A のベンチ電源の定電流制限と、ファームの加速度リミッタが
  見かけの上限を作っていた。
- **位置ループのゲイン (kp 30 N·m/rad、kd 0.2 N·m·s/rad) は設計値。** 2026-11-01 の再同定 (ファームの電気角キャリブを
  直した後) で、実機のループが設計値どおりであることを確かめた (kp_eff 29.2、kd_eff 0.195)。それより前の
  8.15 / 0.054 という値は、キャリブのずれたモータでの縮退した当てはめだった。
- **まだモデルに入っていないもの:** 10 Hz を超える領域での、逆起電力に対する電流ループの遅れ。低速での摩擦の細部。
  定数を詰めるのではなく、ドメインランダム化で覆う。

## タスク

| タスク | 内容 |
|--------|------|
| `Flywheel-Balance` | ホイールのトルクで、ベースを足の先端で立たせ続ける。Newton MJWarp |
| `Flywheel-Balance-PhysX` | 同じものを PhysX で |

タスクは `flywheel_sim.tasks` を import すると登録される。Isaac Lab の RL CLI では
`--external_callback flywheel_sim.tasks.register` で登録する。学習と再生のコマンドは `../../README.md` の「学習 (例: flywheel)」。

### balance の設計

`flywheel_sim/tasks/balance/mdp.py`。

- **観測** — ロボットが自分で測れるものだけ (IMU の傾きと X まわりのジャイロ、ホイールのエンコーダの速度)。
- **アクション** — ホイールのトルク。方策は 100 Hz で出す。
- **報酬** — 生きていること、直立、静止に払う。どれも正のカーネルなので、生きているほうが必ず倒れるより得になる。
  ホイールの速度、トルク、トルクの変化率は少しだけ罰する。
- **開始と外乱** — エピソードは、傾いて足の先端まわりに回っている状態から始まる。数秒ごとに、先端まわりの押しが入る。
  どちらも、ギア付きのホイールが吸収できる角運動量の範囲に収めてある。

**アクションの上限は 1.0 N·m** (`ACTION_TORQUE`)。モータは 12.75 N·m 出せるが、1.0 N·m を 1 ステップ (10 ms) 出すだけで、
ホイールの運動量の予算 (J_total 2e-3 × 30 rad/s = 0.06 N·m·s) の約 15 % が動く。バランスに要るのは約 0.05 N·m である。
アクションの範囲をフルスケールにすると、探索のノイズがホイールの速度を飽和させるだけになる。

**傾きの観測は X まわりの角度だけ** (`tilt_x`)。重力ベクトル全体は使わない。重力の X 成分 (Y まわりの傾き) は、
足の線の上ではほぼ 0 のままなので、観測の正規化がそこに 1e-4 の標準偏差を学習した。PhysX (や実機の IMU) に出る
1 mm 未満の揺れが数 σ の外れ値になり、方策を乱した (Newton で学習した方策が、PhysX では 0.1 秒以内に倒れた)。

## スクリプト

`scripts/`。

**`view_flywheel.py`** — ロボットを床に立たせて動かし続ける (`sim_base.SimApp`)。モデルと接触を確かめるためのもの。
ホイールはトルク駆動 (位置ゲインなし) なので、ブリッジの位置目標は効かず、ロボットは横に倒れる。
立たせるのは RL タスクの役目である。

```bash
isaaclab -p /workspace/isaaclab_ws/src/flywheel_sim/scripts/view_flywheel.py --viz kit
isaaclab -p /workspace/isaaclab_ws/src/flywheel_sim/scripts/view_flywheel.py --engine newton_mjwarp --viz newton
```

**`sysid_excite.py`** — SysID 用に、ホイールの位置目標の加振を書き出す (CSV: `t` [s]、`q_cmd` [rad])。

```bash
python sysid_excite.py [--out excite.csv] [--rate 100] [--f0 0.5] [--f1 30] [--duration 20]
```

- 相手は、ベースを固定したときのモータドライバの位置ループ (kp 30 N·m/rad、kd 0.2 N·m·s/rad、10 kHz)。
- 小さなステップをいくつか (広帯域)、続けて対数チャープを出す。チャープの振幅は 1/f で小さくし、
  ホイールの速度を `--speed` 以下に保つ (無負荷速度は 30 rad/s)。
- ループの共振 (素のホイールで 42 Hz、減衰比 0.88。armature があると周波数は下がり、減衰も弱くなる) の付近の応答に、
  ホイールの慣性と armature が現れる。遅い部分には摩擦が現れる。
- `--rate` でゼロ次ホールドする。

**`sysid_record.py`** — ベースを固定した flywheel で加振を再生し、応答を記録する。実機での記録の代役である。

```bash
isaaclab -p /workspace/isaaclab_ws/src/flywheel_sim/scripts/sysid_record.py --excite excite.csv \
    --out record.csv [--armature 2e-4] [--friction 0.01] [--viscous 0.0]
```

- ベースはワールドに固定する (`flywheel_fixed.usd`)。モータドライバの PD (kp、kd) は、物理ステップごとに計算する
  explicit なアクチュエータとして入れる。ホイールの armature と摩擦は既知の値にするので、同定の結果をその値と照合できる。
- **物理ステップは、ドライバの位置ループの周期 (10 kHz、0.1 ms) にする。** PD を 2 kHz で回すと、
  `sysid_excite.py` への応答が 10 kHz のものから rms で 1.5 mrad ずれる。これは armature を 5 % 増やしたときの変化の
  4 倍にあたる。10 kHz のデータに 2 kHz のモデルを当てはめると、armature を 10 % 以上大きく見積もる。
  同定の側のロールアウトも、同じ刻みで行う必要がある。
- 出力は Isaac Sim SysID の compact CSV (`t`、`q1`、`dq1`、`cmd1`)。記録の周期は `--record_hz`。
