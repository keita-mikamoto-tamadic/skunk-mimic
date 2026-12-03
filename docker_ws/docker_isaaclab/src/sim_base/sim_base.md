# sim_base

Isaac Lab でロボット 1 台を動かすための共通部品。ロボットごとのスクリプト (`rsarm_sim/scripts/view_rsarm.py`、
`fanuc_sim/scripts/sim_bridge.py` など) と RL タスクが使う。

| ファイル | 中身 |
|----------|------|
| `app.py` | `SimApp` (シミュレーションのループ) |
| `bridge.py` / `ros_bridge.py` / `dora_bridge.py` | 外とのやり取り |
| `skunk_format.py` | skunk-mimic の構造体の形 |
| `actions.py` / `newton_ik_action.py` / `diff_ik_action.py` | RL タスクのアクション |
| `control.py` / `physics.py` | ドライブの力の制限、物理エンジンの設定 |
| `usd_build.py` | ロボットの USD を組み立てる補助 |

## SimApp と Bridge

ロボットのスクリプトは `SimApp` を継承し、ロボットに固有な部分 (アーティキュレーション、追加のシーン要素、
Newton の設定、ステップごとの処理) だけを上書きして `MyApp().run()` を呼ぶ。上書きできるフックは `app.py` にある。

共通のオプションは `--engine {physx,newton_mjwarp}`、`--dt`、`--render_hz`、`--no_realtime`、
`--bridge {none,ros,dora}`。これにブリッジごとのオプションと Isaac Lab のランチャーのオプションが付く。

外とのやり取りは `Bridge` を差し替える。どれも、関節の位置目標が入り、関節の状態が出る。

| `--bridge` | クラス | 相手 |
|------------|--------|------|
| `none` | `Bridge` | 誰とも話さない。ロボットは初期姿勢を保つ。Python のコード (アプリのフック、テスト) が `target` / `effort` を直接書ける |
| `ros` | `RosBridge` | ROS 2 (rclpy。OmniGraph は使わない) |
| `dora` | `DoraBridge` | skunk-mimic の dataflow |

`RosBridge` と `DoraBridge` は `Bridge` に通信路をつないだもので、受けた指令を `set_command()` に渡す。
外側での関節名は `name_map[Isaac の名前]` (既定は Isaac の名前そのまま) に `prefix` を付けたもの。

### ROS 2 (`ros_bridge.py`)

| 向き | トピック (既定の名前) | 型 | 内容 |
|------|-----------------------|----|------|
| pub | `/clock` | `rosgraph_msgs/Clock` | シミュレーション時刻。物理ステップごと |
| pub | `/isaac_joint_states` | `sensor_msgs/JointState` | 位置・速度 |
| sub | `/isaac_joint_commands` | `sensor_msgs/JointState` | 位置目標 (名前で照合)。effort は任意 |

状態と指令のトピック名、関節名の接頭辞はオプションで変えられる
(`--joint_states_topic` / `--joint_commands_topic` / `--joint_prefix`)。

指令は executor のスレッドで受け、関節ごとの最新値だけを持つ。指令のトピックには複数の ros2_control システムが
出すことがあり (アームとグリッパーが各 500 Hz など)、物理ループの中でメッセージごとに spin すると 1 件あたり
約 1 ms かかって、指令が数秒遅れたため。

### dora (`dora_bridge.py`)

dynamic な dora ノードとして、skunk-mimic の軸の構造体をやり取りする (skunk-mimic の `mujoco_backend` と同じ)。

| 向き | 名前 | 型 | 内容 |
|------|------|----|------|
| 入力 | `motor_commands` | `AxisRef[]` | 軸ごとに 1 つ |
| 出力 | `motor_status` | `AxisAct[]` | 軸ごとに 1 つ (位置、速度、ドライブが出したトルク)。物理ステップごと |

dataflow では `device_control_manager` (または `mujoco_backend`) の位置にそのまま入る。

```yaml
  - id: isaac_sim            # --dora_node_id
    path: dynamic
    inputs:
      motor_commands: robot_control_manager/motor_commands
    outputs:
      - motor_status
```

- 先に dataflow を起動し、それから `--bridge dora` でシムを起動する。dora の daemon はコンテナと同じコミットで
  あること (`Dockerfile` の `DORA_COMMIT`)。
- 軸は関節名で指定し、その並びが軸の順になる (`--dora_axes`。既定は Isaac の順で全関節)。
- アーティキュレーションが受けるのは位置目標だけなので、`motor_state` は次のように扱う。

  | `motor_state` | 動作 |
  |---------------|------|
  | `POSITION` / `POSITION_PD` / `CASCADE_POS_PID` / `PURE_IMPEDANCE` | `ref_val` を位置目標にする |
  | `OFF` / `STOP` | そのモードに入った時点の位置を保つ |
  | それ以外 (速度、トルク、電流、電圧) | 無視して、同じく位置を保つ (モードごとに 1 回警告を出す) |

  ゲインのスケールとリミットは適用しない。
- dataflow が止まる (STOP イベント、または送信の失敗) と、最後の目標を保ったまま、以後は何も送らない。
- アプリは入出力を足せる (`input_handlers`、`send_output()`。`view_rsarm.py` の `box_pose` など)。
  足した名前は dataflow YAML にも書く。

### 構造体の形 (`skunk_format.py`)

`AxisRef` / `AxisAct` などの形は、skunk-mimic の `src/data_format/*.json` (コンテナでは `/workspace/skunk_data_format`)
から実行時に求める。規則は skunk-mimic の `tools/gen_data_format.py` がビルド時に使うものと同じ
(C の構造体、自然なアラインメント、リトルエンディアン)。配列のフィールドを持つ構造体は扱わない。

手書きの写しを持たないのは、C++ 側とずれないようにするため。`mujoco_backend` は以前、構造体が 72 / 48 バイトに
増えた後も 56 / 32 バイトの写しを持ち続けていた。

## RL タスクのアクション

`actions.py` の設定クラスから使う。どのアクションも次の 2 つの考え方で作ってある。

**目標はステップをまたいで保持する。** Isaac Lab の相対アクションは、毎回、実測値を基準に取り直す。
それだとアクションが 0 のときにドライブの偏差が無くなり、重力を支えられずにアームが垂れる
(RSARM の Newton IK で 1.5 cm/s)。ここのアクションは前回の目標に増分を足す。目標は実測値から一定の幅
(`max_lead` [rad] / `max_goal_lead` [m]) 以内に保つので、アームが何かに止められている間に目標だけが進むことはない。

**方策の 1 ステップを物理ステップで補間する。** 方策が決めるのはステップの終点で、始点は前のステップの終点。
物理ステップ (方策の 1 ステップにつき `decimation` 回) ごとにその線分の次の点を渡すので、ドライブに段差が入らない。

| クラス | 動かすもの | 動き |
|--------|------------|------|
| `IncrementalJointPositionAction` | 関節の目標 | **物理ステップごと**に `scale * clip(action, -1, 1)` を足す (補間なし)。方策の 1 ステップで `decimation` 回、段差として入る。これで学習した方策 (CRX の lift / place) のために残してある |
| `InterpolatedJointPositionAction` | 関節の目標 | 方策の 1 ステップで `scale * clip(action, -1, 1)` だけ動かし、物理ステップで線形に補間する |
| `InterpolatedNewtonIKAction` | tcp の位置の目標 | Newton IK (GPU 上の Levenberg-Marquardt)。Newton 物理が要る |
| `InterpolatedDifferentialIKAction` | tcp の位置の目標 | 微分 IK (物理ステップごとに減衰最小二乗を 1 回)。Newton IK が使えない PhysX 用 |

### InterpolatedNewtonIKAction

- 方策の 1 ステップで、各 pose objective の位置の目標を、前のステップの目標から `scale * clip(action, -1, 1)` 動かす。
  目標は実測点から `max_goal_lead` 以内、かつ (指定があれば) `goal_min`〜`goal_max` の箱 (ルート座標系) の中に保つ。
- ベースクラスは物理ステップごとに目標へ IK を解く。その前に、線分の次の点をソルバーが読む目標に書き込む。
  これで関節の目標は跳ばず、tcp のまっすぐな経路に沿う。
- 回転の目標は動かさない (`rotation_weight` を 0 にして使う)。

### InterpolatedDifferentialIKAction

- 方策の 1 ステップで、tcp の目標を前のステップの目標から `scale * clip(action, -1, 1)` [m] 動かす (ルート座標系)。
  目標は実測の tcp から `max_goal_lead` 以内に保つ。
- 物理ステップごとに、線分の次の点をコントローラの絶対指令として渡し、それからベースクラスが解く。
  コントローラは絶対位置の指令を受ける設定 (`use_relative_mode=False`) でなければならない。
- 方策のアクションは増分のままである。コントローラの設定を見て「絶対指令」と判断する道具は読み違える
  (Isaac Lab の zero agent は現在の tcp を「保持」のアクションとして送る)。ここではアクション 0 が保持になる。

## そのほか

### EffortLimitedDrive (`control.py`)

関節 1 つの implicit PD ドライブの力を、物理モデルに触れずに実行時に制限する。位置目標のほうをずらし、
ドライブの出力 `kp (target - q) - kd qd` が制限後の値になるようにする。

シミュレーション側の effort limit を書き換える方法 (`write_joint_effort_limit_to_sim_*`) を使わないのは、
全関節のリミットを書き直してしまい、PhysX で Robotiq 2F-85 の受動リンクが固まったため。

### physics_cfg (`physics.py`)

Newton では、`max_solver_dt` を与えると、1 回の `dt` をその長さ以下のサブステップに分ける。
細かい刻みで調整されたアセットのためのもので (例: MuJoCo は、時定数がソルバー 2 ステップ未満の等式拘束を
柔らかくする)、シミュレーションのループは `dt` ごとに 1 回のまま回せる。

### USD の組み立て (`usd_build.py`)

`robot_file/scripts/build_*_usd.py` が使う。Fusion 360 の書き出し (mm 単位の部品 USD と、プロパティの CSV) から
ロボットの USD を作る。

- **`read_csv`** — CSV のキーと値の区切りは、タブでも空白でもよい (書き出しに 2 通りある)。1 行に 1 項目。
- **`split_visual_colliders`** — 描画されるコライダーのメッシュを、見た目のメッシュと、guide purpose の衝突用コピー
  (隣に置く `<名前>_collision`) に分ける。Isaac Lab の Newton cloner は `hide_collision_shapes=True` で取り込み、
  見た目のメッシュも持つボディ (または静的なシーン) のコライダーをすべて隠す。そのため、描画とコライダーを兼ねる
  メッシュは Newton のビューアで消えてしまう。コピーを guide purpose にするのは、Kit でも隠すため
  (ビューポートが描くのは default と proxy だけ)。
- **`write_part_layer`** — 部品ごとに、コライダーを分けたレイヤーを作る。ロボットの USD はこのレイヤーを
  instanceable として参照するので、複製した環境が部品のメッシュを共有する。Fusion の書き出しは重く、
  インスタンス化しないと PhysX の 4096 環境でホストのメモリを 60 GB 使った。インスタンスは外から上書きできないので、
  コライダーの分割は部品自身のレイヤーで行う。
