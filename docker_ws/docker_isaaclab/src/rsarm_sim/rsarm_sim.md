# rsarm_sim

RSARM とテーブルのシミュレーション。表示と dora ブリッジのスクリプト、箱を押す RL タスク、
実機のデモから学習した方策を動かす IL タスクがある。
ループ・ブリッジ・アクションの共通部品は `sim_base` (`../sim_base/sim_base.md`)。

## ロボットとテーブル

`rsarm_sim/robots.py`。ファイルは `robot_file/rsarm_v0` (コンテナでは `/workspace/robot_file/rsarm_v0`) にある。

- ロボットの `rsarm.usd` は、`robot_file/scripts/build_rsarm_usd.py` が部品の USD から 1 度だけ作る。
- テーブルの `table.usd` (`mesh/table_assy.usd` のコライダーを分けたもの) も、同じスクリプトが作る。
- 関節は shoulder_pitch (Y)、shoulder_roll (X)、shoulder_yaw (Z)、elbow_pitch (Y)。どれも子の部品の原点まわりに回る。

## タスク

| タスク | 内容 |
|--------|------|
| `Rsarm-Push-Box` | 青い箱を tcp の球で押し、テーブルの上の目標点まで運ぶ。アクションは tcp の目標 (Newton IK)、物理は Newton |
| `Rsarm-Push-Box-PhysX` | 同じものを PhysX で (微分 IK) |
| `Rsarm-Push-Box-Joint` | Newton。アクションは補間つきの関節目標 |
| `Rsarm-Push-Box-IL` | push のシーンとアクションに、実機のデモの観測を組み合わせたもの。デモから学習した方策を動かすためのタスク |

タスクは `rsarm_sim.tasks` を import すると登録される。Isaac Lab の RL CLI では external callback で登録する。

```bash
isaaclab train --rl_library rsl_rl --task Rsarm-Push-Box --external_callback rsarm_sim.tasks.register
isaaclab play --rl_library rsl_rl --task Rsarm-Push-Box --external_callback rsarm_sim.tasks.register --viz newton
```

### push の設計

`rsarm_sim/tasks/push/`。MDP は `mdp.py`、シーンと env は `push_env_cfg.py`。

- **成功** — テーブルの上の目標点が箱の底面の内側にあり (どの面が下でも、どの向きでもよい)、箱がそこで静止している。
- **失敗** (ペナルティを付けてエピソードを終える) — ロボットのリンクがテーブルに触れた。隣り合わない 2 つのリンクが触れた
  (自己衝突)。箱がテーブルから落ちた。
- **整形** — lift / place (`fanuc_sim`) と同じく、ポテンシャルの差だけで払う (箱から目標まで、tcp から押す点まで)。
  止まっていても稼げない。
- **接触センサ** — リンクと相手の種類ごとに 1 つずつ置く。PhysX は接触を単一のボディごとにフィルタする。また、形状を
  複数持つ相手は列を複数使う。そのため、1 つのセンサに相手の種類を混ぜない。A000 にはコライダーが無い。
  隣り合うリンクは関節の所で触れているので、自己衝突に数えるのは隣り合わない組だけ。

### il_push (IL タスク)

`rsarm_sim/tasks/il_push/`。push のシーンとアクションを、実機のデモと同じ観測で見るタスク。観測の定義は
リポジトリ共有のもの (`src/python/lib/il/tasks/push.py`) なので、実機のデモから学習した方策がそのまま動く。
観測にゴールは入らない。どのデモも同じ場所 (`GOAL_XY`) で終わるためで、成功の項がその場所を確かめる。

- **`lib.il` の import** (`shared.py`) — マウントの仕組みは `../../README.md` の「学習パイプラインの共有定義 (lib.il)」。
  `lib.il` より先に `shared` を import する。

  ```python
  from . import shared  # noqa: F401
  from lib.il.tasks import push
  ```

  この処理をパッケージの `__init__` に入れていないのは、`__init__` が rsarm_sim のどのタスクを登録するときにも
  走るため。`lib.il` を使わないタスクまでマウントに依存させない。
- **`RemoteRunner`** (`runner.py`) — 方策サーバーにチャンクを頼み、その先頭の `execute` ステップをなぞってから、
  また頼む (`execute` が 0 なら、方策が学習時に実行したステップ数)。env ごとに、チャンクの中の位置と観測の履歴を持つ。
  リセットの後は最初の観測を繰り返して履歴を埋める (方策がデモの先頭で見た形と同じ)。
  シムは応答を待つので遅れは無い。実機のノード (`src/python/rsarm_policy`) は、待つ間に過ぎたステップを捨てる。

## スクリプト

`scripts/`。コンテナの中で実行する。

**`view_rsarm.py`** — テーブルと RSARM を出して動かし続ける (`sim_base.SimApp`)。アームは初期姿勢を保つ。

```bash
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --viz kit
# Newton のビューアの右ドラッグは、物理が Newton のときだけ効く
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --engine newton_mjwarp --viz newton
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --bridge ros --viz kit
```

- `--bridge ros` — FANUC のブリッジと同じく、ROS 2 で関節の位置目標を受ける。
- `--bridge dora` — 関節のやり取りに加えて、青い箱の姿勢を `box_pose` (`BoxPose`、50 Hz、ロボットのベース座標系) として出す。
  実機の `realsense_box` ノードが推定して出すものと同じ構造体なので、dora の側はどちらから来たかを区別しない。

**`check_rsarm.py`** — 生成した RSARM の USD を CAD の CSV と照合し、続けてシミュレーションで確かめる。

```bash
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/check_rsarm.py [--engine newton_mjwarp]
```

1. 静的な照合 (pxr): ボディの原点、質量・重心・慣性テンソル、関節の軸とアンカーを CSV と比べる。
2. シミュレーション: 初期姿勢 (`RSARM_CFG.init_state`) を保持する。次に関節を 1 つずつ +0.5 rad 動かし、
   その子が、自分の原点まわりに、期待するワールド軸で回ることを確かめる。

**`il_play.py`** — 実機のデモから学習した方策を push のシムで動かす。または、実機のデモをシムで再生する。
方策を動かす手順 (方策サーバーの起動、採点の読み方) は `lerobot_ws/README.md` にある。

```bash
# 方策 (lerobot_ws/policy_server.py が配るもの) を閉ループで動かし、適当な位置に置いた箱での成功率を出す
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --starts area
# 目で見る
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --num_envs 4 --viz newton_gl
# 実機のデモの指令を、そのデモの箱の初期位置から再生する (シムが実機からどれだけ離れているかを見る)
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --replay data/demos/run_X/demo_011.npz
```

- タスク (観測、アクション、アクションから tcp の目標への変換) は、リポジトリ共有の定義 `lib.il` のものを使う。
  どのタスクの方策か、アクションがどの成分を持つかは、サーバーが伝えてくる。
- 箱の初期位置と採点は push タスクのもの。
- `--save` を付けると、全 env の tcp・目標・箱の軌跡 (ロボット座標系) を npz に書き出す。
