# fanuc_sim

FANUC CRX-5iA + Robotiq 2F-85 のシミュレーション。ROS 2 とつなぐブリッジと、箱を持ち上げる / 置く RL タスクがある。
ループ・ブリッジ・アクションの共通部品は `sim_base` (`../sim_base/sim_base.md`)。

## ロボットと物体

- **ロボット** (`fanuc_sim/robots.py`) — アセットは NVIDIA のアセットサーバーの
  `{ISAAC_NUCLEUS_DIR}/Robots/Fanuc/<model>/<model>.usd`。関節名は J1〜J6 で、fanuc_driver と同じ (接頭辞なし)。
- **グリップ力** (`robotiq_force_fraction`) — 実機のドライバは、指令の `|effort| / 235` を力のレジスタ (0〜255) に
  換算する。これがグリッパーでは約 20〜235 N にあたる。
- **物体** (`fanuc_sim/objects.py`) — つかむ赤い箱 (50 mm) と、その台になる黄色い箱。どちらもロボットの前の地面に置く
  (ベースは原点、J1 = 0 で +x を向く)。赤い箱は自由な剛体、黄色い箱は kinematic (その場に固定)。
  2F-85 は 85 mm まで開くので、赤い箱は余裕を持って指の間に入る。

## タスク

| タスク | 内容 |
|--------|------|
| `Fanuc-Lift-Cube` | 赤い箱を持ち上げる |
| `Fanuc-Place-Box` | 赤い箱を、固定の黄色い箱の上に置く |

タスクは `fanuc_sim.tasks` を import すると登録される。Isaac Lab の RL CLI では external callback で登録する。

```bash
isaaclab train --rl_library rsl_rl --task Fanuc-Lift-Cube --external_callback fanuc_sim.tasks.register
isaaclab play --rl_library rsl_rl --task Fanuc-Lift-Cube --external_callback fanuc_sim.tasks.register --viz kit
```

## lift タスク

`fanuc_sim/tasks/lift/`。MDP (項の関数と、アクション・観測・報酬・終了の設定) は `mdp.py`、シーンと env は
`lift_env_cfg.py`。重みと閾値は `mdp.py` の定数と `RewardCfg` にある。

Isaac Lab の SO-101 vial チュートリアル (IsaacLabTutorial、place_vial) に倣った形にしてある: 小さな増分の関節アクション、
ポテンシャルの差で払う接近の項、エピソードに 1 回の把持マイルストーン、エピソードを終わらせる大きな成功ボーナス、
箱を失ったときのペナルティ。箱を持っているだけで毎ステップ大きく払う項は無いので、得になるのはタスクを終えることだけ。

### 進み具合 (`LiftProgress`)

エピソードごとのマイルストーンで、一度成り立ったら立ったままにする (チュートリアルの PlacementProgress と同じ)。

| マイルストーン | 成り立つ条件 |
|----------------|--------------|
| `grasped` | 両方のパッドが箱を挟んだ状態が `grasp_steps` ステップ続いた |
| `lifted` | 持っている箱が、静止時の高さより `LIFTED_OFF` 上がった |
| `success` | 持っている箱が、静止時の高さより `LIFT_HEIGHT` 上にある状態が `SUCCESS_STEPS` ステップ続いた |

`held` は保持せず、毎ステップ判定し直す (一度つかんでいて、箱がまだ tcp のそばにある)。

- **把持の判定** (`_grasped`) — 両方のパッドが箱を閾値より強く押し、その力が反対向きで、指が閉じ切る手前で止まっている。
  後ろの 2 つの条件が無いと、閉じた手を箱に押し付けた場合 (両方のパッドが上面に当たり、力が平行) も把持に数えてしまう。
- マイルストーンを毎ステップ進めるのは終了の項 (`LiftSuccessTerm`)。終了は報酬より先に計算されるため。

### 報酬と終了の決めごと

- **接近** (`ApproachProgressReward`) — tcp と箱の距離が縮んだ分を払う (把持まで)。ポテンシャルの差なので、
  止まっていても払われず、勾配は箱から遠くても近くても同じ。
- **持ち上げ** (`LiftProgressReward`) — 持っている間、そのエピソードの最高到達点を更新した分だけ払う
  (接近の項の持ち上げ版)。更新分だけなので、箱を上下させても稼げない。単純な高さの差で払うと、上がるたびに払われる一方、
  保持の判定が 1 ステップ外れたあいだの下降は無料になった。
- **正対** (`AlignmentProgressReward`) — tcp と箱の角度が縮んだ分を払う (把持まで)。閉じる前に手を箱の面に正対させると、
  面での把持 (finger_joint 0.29 rad) になり、弱い対角での把持 (0.09 rad) を避けられる。これもポテンシャルの差にしてある。
  正対していること自体に毎ステップ払うと、把持ボーナスより「正対して止まっている」ほうが得になり、学習がそこに落ち着いた。
- **角度の測り方** (`tcp_box_angle`) — 0 (正対) 〜 0.96 rad (対角)。箱は立方体なので、tcp の各軸を最も近い箱の軸に
  対応させ、3 つのうち最悪の値を取る。
- **箱を失う** (`red_box_lost`) — 届かない所へ行った場合と、値が非有限の場合だけ。落としただけでは数えない。
  「箱が浮いてから有効になる落下ペナルティ」を入れたところ、方策がその高さのすぐ下で止まることを覚えたため。
  落とせば `held_lift` の報酬と成功ボーナスを失うので、それで足りる。
- **方策の標準偏差の上限** (`agents/rsl_rl_ppo_cfg.py` の `BoundedGaussianDistributionCfg`) — 上限が無いと、
  アクションが [-1, 1] に切られた後はエントロピーボーナスが標準偏差を膨らませる。その大きさのノイズでは
  グリッパーがランダムウォークして、接近を学習できない (チュートリアルの知見)。

## place タスク

`fanuc_sim/tasks/place/`。lift の上に作ってあり、アクション、把持の判定、保持の判定、接近の項、正対の項は lift のものを
そのまま使う。

チュートリアルの placement に倣った形: 物理的なマイルストーンに 1 回ずつ払う。ゴールへ引く密な項は、箱を運んでいて、
まだ目標の上に来ていない間だけ払う。成功には、箱が放されて静止していることが要る。
こうすると、目標の上まで来た後に得になるのは手を放すことだけになる。

### 進み具合 (`PlaceProgress`)

| マイルストーン | 成り立つ条件 |
|----------------|--------------|
| `grasped` | lift と同じ |
| `lifted` | 持っている箱の底が、黄色い箱の上面より `LIFT_CLEARANCE` 上がった |
| `over` | 持っている箱が、黄色い箱の上面の中央の低い位置にある (`OVER_RADIUS`、`OVER_MAX_GAP`) |
| `success` | 置かれた状態 (`_placed`) が `SUCCESS_STEPS` ステップ続いた |

`held` は lift と同じ。

`PlaceProgress` は lift の進み具合 (`env._lift_progress`) の位置に入る。流用している lift の項 (接近、正対) は、
こうして place のマイルストーンを読む。`PlaceSuccessTerm` はマネージャーと一緒に、どの項が走るより前に作られるので、
lift の項は最初から `PlaceProgress` を見つける。

### 報酬と終了の決めごと

- **マイルストーン** (`MilestoneReward`) — `grasped` / `lifted` / `over` に 1 回ずつ、1 / 2 / 4 の比で払う。
  エピソードの最初のステップで既に立っているものには払わない (記録済みの把持状態から始めたのは、把持したことにならない)。
- **運搬** (`TransportProgressReward`) — 持っていて、まだ目標の上に来ていない間、箱とゴールの最接近距離を
  更新した分だけ払う (接近の項の運搬版)。勾配はゴールから 36 cm でも 2 cm でも同じ。`transport_reward` の
  exp の山だけでは遠くで平らになり、箱が持ち上げられることがなかった。更新分だけなので、箱を往復させても稼げない。
- **ゴール付近** (`transport_reward`) — 同じ条件で exp(-距離 / std) を払う。目標の上に来たら止まるので、
  次に得になるのは指を開くこと。把持より前にはこういう山を置かない。まだ把持できない方策がその中で止まるため
  (チュートリアルの知見。このプロジェクトでも正対の項で起きた)。
- **落とした** (`red_box_dropped`) — 持ち上げた後に地面へ戻った (落とした、または黄色い箱から落とした) ら、
  もうやることが無いので終了する。ペナルティは付けない。lift で試した落下ペナルティは、それが有効になる高さの
  すぐ下で止まることを方策に教えた。エピソードが終われば成功ボーナスを失うので、それで足りる。
- **不安定の判定** (`unstable_robot`) — place ではアームと finger_joint だけを見る。2F-85 の受動リンクの関節は、
  指が箱を挟んでいる間に 12 rad/s を超えて震え、エピソードの 15〜56 % を (主に運搬中に) 打ち切っていた。
- **黄色い箱との接触** (`yellow_box_contact`) — 黄色い箱を押しているリンクの数を罰する。箱は kinematic で動かないので、
  方策がアームをもたせかけることができてしまう。実機ならアームか箱が壊れる。

### 途中からの開始 (`reset_states.py`)

学習のエピソードは、記録しておいた途中の状態 (つかむ直前、つかんだ後、持ち上げた後) からも始める
(チュートリアルの reset dataset と同じ)。運ぶ・置くを最初の反復から練習でき、把持が見つかるのを待たなくて済む。
状態は、学習済みの lift の方策を lift タスクで走らせて取る。どの行も、シミュレーションが実際に到達した状態である。

- 記録のコマンドは `reset_states.py` の先頭に書いてある (`reset_states.pt` が無いときのエラーメッセージが
  そこを指すので、移していない)。
- `ResetFromStates` は、リセットする env ごとに `phase_weights` で段階を選び、その段階の記録からランダムに 1 つを使う。
  `home` は、前のイベント (既定のリセット) のままにする。
- 記録したアームの目標はアームのアクションへ、把持のマイルストーンは place の進み具合へ、env の属性を通して渡す。
  アクションと終了のマネージャーは、イベントの後にリセットされるため。

## スクリプト

`scripts/`。コンテナの中で実行する。

**`sim_bridge.py`** — CRX-5iA + 2F-85 を Isaac Sim で動かし、ROS 2 につなぐ (`sim_base.SimApp`。既定で `--bridge ros`)。
`/clock` と `/isaac_joint_states` (位置・速度) を出し、`/isaac_joint_commands` (位置目標) を受ける。
Isaac の `finger_joint` は、ROS 側では `robotiq_85_left_knuckle_joint` という名前になる。その指令の effort が
把持力 [N] で、実機の Robotiq ドライバ (ros2_robotiq_gripper) と同じ扱いである。

```bash
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/sim_bridge.py
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/sim_bridge.py --engine newton_mjwarp --dt 0.01 --viz newton
# シーンに物体を足す (fanuc_sim.objects.ASSET_SETS の名前。boxes = 赤と黄色の箱)
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/sim_bridge.py --assets boxes
# ROS なし: ロボットは初期姿勢を保つ
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/sim_bridge.py --bridge none --viz kit
```

**`check_crx5ia_2f85.py`** — CRX-5iA + 2F-85 の組み立てを確かめる (グリッパーがフランジに付いて動くこと、開閉すること、
指が平行のままであること)。

```bash
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/check_crx5ia_2f85.py --engine physx
isaaclab -p /workspace/isaaclab_ws/src/fanuc_sim/scripts/check_crx5ia_2f85.py --engine newton_mjwarp
```

**`zero_agent.py`** — Isaac Lab の zero agent (アクション 0 を送り続ける) を、このパッケージのタスクを登録して動かす。
