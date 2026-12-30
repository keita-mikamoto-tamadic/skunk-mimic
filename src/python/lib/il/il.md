# lib.il — 模倣学習 (IL) パイプラインの共有定義

収録・変換・学習・配信・実行のどの段階も、ここの定義を使う。タスクの定義、デモのファイルの形式、
方策サーバーとの通信形式が 1 か所にあり、各段階はそれを import するだけで、タスク固有の値を自分では持たない。

作業の手順 (収録 → 変換 → 学習 → 配信 → 実行) は `lerobot_ws/README.md`。ここは定義と形式の説明。

| ファイル | 中身 |
|----------|------|
| `task.py` | `Task`: 1 つのタスクが決めること |
| `tasks/` | タスクの定義と登録。`tasks.get("push")` |
| `demo.py` | デモのファイルを書く・読む、方策の周期のサンプルにする |
| `image.py` | カメラ画像を方策の入力にする (縮小) |
| `protocol.py` | 方策サーバー (`lerobot_ws/policy_server.py`) との通信形式 |
| `rsarm.py` | RSARM の関節の並び・既定姿勢・TCP の順運動学 |
| `selftest.py` | 自己テスト |

## 制約

このフォルダは 3 つの Python 環境から import される: ロボット側のノード (`src/python/.venv`、Python 3.11)、
`lerobot_ws`、Isaac Lab のコンテナ (`rsarm_sim`。このフォルダだけがマウントされる)。そのため次を守る。

- numpy だけで動くこと。`cv2` は画像を扱う関数の中で import する (コンテナには無い)。
- パッケージ内は相対 import だけ。`lib` の他のモジュールは使わない。
- Python 3.11 で動く書き方にする。

## 言葉

| 言葉 | 意味 |
|------|------|
| 信号 | ロボットの生の値。デモのファイルのキー (`joint_pos`、`goal`、`box` …) と同じ名前で扱う |
| ステップ | 方策の 1 周期。`steps` は、信号ごとの (N, 次元) 配列をまとめた dict (N ステップぶん) |
| 観測 | 方策の入力。項 (`obs_terms`) を順に並べた (N, `obs_dim`) |
| 行動 | 方策の出力。成分 (`action`) を順に並べた (N, `len(action)`) |

## Task (`task.py`)

変換 (`lerobot_ws`)、方策サーバー、実行ノード (`rsarm_policy`)、シム (`rsarm_sim`) は `Task` を受け取って動く。

| 欄 | 決めること |
|----|------------|
| `name`、`hz` | タスクの名前、方策の周期 [Hz] |
| `obs_terms`、`observe`、`sources` | 観測の項と次元 (この順に並ぶ)、信号 → 観測の関数、各項が使う信号 |
| `action`、`action_source` | 行動の成分 (高さ一定のデモ)、各成分がデモのどの (信号, 列) か |
| `action_3d`、`trim_source_3d` | 高さも動かすデモ (`tcp_dims` 3) のときの行動の成分と、区間の判定に使うもの。空ならそのデモは扱わない |
| `command`、`command_default` | `policy_command` (`TcpCommand`) の欄 → 成分、方策が出さない成分の欄に入れる値 |
| `trim_source`、`lead_steps`、`tail_steps`、`move_eps` | デモから使う区間 (下の `load_demo`) |
| `state_terms`、`env_terms`、`prompt` | LeRobot のデータセットに入れる項と task 欄 |

- `sources` があるので、方策が読む項から、実行ノードが受け取るべき入力が決まる。
- `trim_source` を行動とは別に持つのは、行動の成分を後から増やしても古いデモの区間が変わらないようにするため。
- デモがどちらで記録されたか (`tcp_dims`) から、`action_of(dims)` / `trim_of(dims)` で成分と区間の判定を引く。
  高さも動かすデモは、高さだけが動く区間 (押す前に持ち上げる、など) も使うので、区間の判定に z を入れる。
- 作るときに整合を確かめる (`obs_terms` に無い項、`sources` と `obs_terms` の不一致、`action_source` に無い成分、
  既定の行動で `policy_command` が作れないこと、はエラー)。

タスクを足すときは `tasks/<名前>.py` で `Task` を作り (`push.py` が見本)、`tasks/__init__.py` の `_TASKS` に足す。
タスクの名前は `demos.json` と方策サーバーの接続時の情報に書かれ、読む側は `tasks.get(名前)` で定義を引く。

## タスク push (`tasks/push.py`)

「箱を押してゴールへ運ぶ」。push を知っているのはこのファイルだけ。

観測は方策の 1 周期 (50 Hz) ごとに 1 つで、22 次元。項はこの順に並ぶ。

| 項 | 次元 | 中身 |
|----|------|------|
| `joint_pos` | 4 | 実測の関節角 − 既定姿勢 [rad] |
| `joint_vel` | 4 | 実測の関節速度 [rad/s] (周期内の平均) |
| `arm_target` | 4 | モータが保持している関節指令角 (`joint_cmd`) − 既定姿勢 [rad] |
| `tcp_pos` | 3 | 実測の関節角から求めた TCP 位置 (順運動学)、ロボット基底座標 [m] |
| `tcp_goal` | 3 | コントローラの TCP ゴール − `tcp_pos` [m] |
| `box_xy` | 2 | 箱の中心、ロボット基底座標 [m] |
| `box_yaw4` | 2 | cos(4 yaw), sin(4 yaw)。立方体は 90° ごとに同じに見えるため |

行動は、次の周期にコントローラの TCP ゴールがある位置 (ロボット基底座標、絶対値 [m])。
高さ一定のデモ (`tcp_dims` 2) では x, y で、z はデモが保っている作業高さ (`WORK_Z`) に固定 (方策は出さない)。
高さも動かすデモ (`tcp_dims` 3) では x, y, z。観測は同じ (`tcp_pos`、`tcp_goal` はどちらも 3 次元)。

- **実測の TCP ではなくゴールを基準にしている理由:** 実機のアームは、静止時にゴールから 2〜6 mm ずれて止まる
  (摩擦・重力)。「ゴール − 実測」を行動にすると静止時もゼロにならず、そのずれの無いシムのアームが動き続けてしまう。
- **LeRobot の方策には関節の項 (`joint_pos`、`joint_vel`、`arm_target`) を入れない。** 理由と数字は
  `lerobot_ws/README.md`「データの対応」。

## デモのファイル (`demo.py`)

1 デモ = 2 ファイル。どちらも収録ノード (`src/python/rsarm_web_input`) が書く。中身はロボットの生の信号で、
タスクを知らない。書く側 (収録) も読む側 (変換・評価・シム) も `demo.py` を通す。

`demo_NNN.npz` — `motor_status` ごと (500 Hz) に 1 サンプル。

| キー | 形 | 中身 |
|------|----|------|
| `t` | (N,) | 記録開始からの時刻 [s] |
| `joint_pos` | (N, 4) | 実測の関節角 [rad] |
| `joint_vel` | (N, 4) | 実測の関節速度 [rad/s] |
| `joint_cmd` | (N, 4) | モータが保持している関節指令角 [rad] (古いデモには無い) |
| `tcp` | (N, 3) | 指令角から求めた TCP 位置 [m] |
| `goal` | (N, 3) | コントローラの TCP ゴール [m] |
| `drive` | (N, 3) | キー操作の入力 -1..1 |
| `box` | (N, 4) | 箱の x, y, z, yaw。検出できていない間は最後の値、一度も検出できていなければ nan |
| `box_valid` | (N,) | 1 = その時点で検出できている |
| `joint_names` | (4,) | 関節の並び |
| `tcp_dims` | () | 記録したときの robot_config の `motion_task.tcp_dims`。2 = 高さ一定、3 = 高さも動かす (古いデモには無い = 2) |

`demo_NNN_image.npz` — 記録中に届いたカメラ画像 (縮小して JPEG)。

| キー | 形 | 中身 |
|------|----|------|
| `t` | (M,) | 各画像の時刻 [s] (`demo_NNN.npz` の `t` と同じ原点) |
| `jpeg` | (B,) | 全画像の JPEG バイト列を連結したもの |
| `offset` | (M + 1,) | i 枚目 = `jpeg[offset[i]:offset[i + 1]]` |
| `width`、`height`、`quality` | | 保存した大きさと JPEG の品質 |
| `truncated` | | 1 = 上限に達して途中で画像の保存を打ち切った |
| `fx`、`fy`、`cx`、`cy`、`distortion` | | 保存した大きさに換算した内部パラメータ (分かっているときだけ) |

置き場所と参照:

- 収録の保存先は環境変数 `RSARM_DEMO_DIR`、無ければ `rsarm_sim/data/demos`。その下に `run_YYYYmmdd_HHMMSS/` ができる。
- デモの参照 (`demos.json` の `"demo"`) は、`rsarm_sim` のフォルダからの相対パス (`data/demos/run_X/demo_NNN.npz`)。
- `host_base()` (ホスト側での `rsarm_sim` の場所) は、このファイルの置き場所から求めている。コンテナの中では
  使えないので、コンテナ側は自分の場所を `base` として渡す。

### 方策の周期のサンプルにする (`load_demo`)

`load_demo(task, path, horizon)` は、1 デモを `task` の周期のサンプルにする。手順:

1. 記録の時刻 `t` を 1 / `task.hz` 秒ごとに拾う。
2. 押す前と後の待ち時間を落とす。`trim_source` (高さも動かすデモは `trim_source_3d`) が最初に動く `lead_steps`
   前から、最後に動いた `tail_steps` 後まで (`move_eps` [m] より離れたら「動いた」)。
3. 関節速度を 1 周期ぶんの平均にする (500 Hz の生の値はノイズが大きい)。平均するサンプル数は `VEL_WINDOW` = 10
   (500 Hz の記録 × 方策の 1 周期 20 ms)。実行ノードも同じ数を平均する。
4. `task.observe` で観測を作る。

| 返す dict のキー | 形 | 中身 |
|------------------|----|------|
| `obs` | (N, `obs_dim`) | 観測 |
| `action` | (N, A) | 各ステップでコントローラが持っていた行動 (方策が出すのは次のステップのぶん) |
| `chunk` | (N, horizon, A) | 行動のこの先 horizon ステップの動き: `chunk[k - 1] = action(t + k) - action(t)` |
| `goal`、`box` | (N, 3)、(N, 4) | |
| `tail` | (N,) bool | 行動が最後に動いた後のステップ (押し終わり) |
| `t` | (N,) | 各サンプルの記録内の時刻 [s] (画像のファイルと同じ時計) |
| `steps` | | 観測の元にした信号 (`task.observe` に渡したもの) |
| `path` | | デモのパス |
| `dims` | | デモの `tcp_dims` (`action` の成分はこれで決まる: `task.action_of(dims)`) |

- デモが終わった後、行動は最後の値のままとして `chunk` を作る。
- `joint_cmd` の無いデモ (追加前に記録したもの) は、それを使う観測の項が nan になる。

## 方策サーバーとの通信形式 (`protocol.py`)

方策のライブラリ (LeRobot) は別の Python 環境にしか入らないので、方策はサーバー (`lerobot_ws/policy_server.py`) が
動かし、ソケットで配る。相手は実行ノード (`src/python/rsarm_policy`) とシム (`rsarm_sim` の `il_play.py`)。
既定のポートは 8797。

メッセージの形はどちら向きも同じ:

1. ヘッダの長さ (4 バイト、ビッグエンディアン)
2. JSON のヘッダ
3. ヘッダに `shape` があれば float32 の本体
4. ヘッダに `image_shape` があれば、続けて uint8 の本体

| 向き | ヘッダ | 本体 |
|------|--------|------|
| サーバー → クライアント (接続時) | `n_obs_steps`、`n_action_steps`、`max_steps`、`obs_dim`、`name`、`demos`、`image` (null か `{"width", "height", "source": [width, height]}`)、`task`、`action` (成分の名前)、`state_terms`、`env_terms`、`prefix` (計画の出だしを固定できる最長のステップ数。0 か無ければ、できない方策) | なし |
| クライアント → サーバー | `shape`: [N, n_obs_steps, obs_dim]。任意で `steps` (返してほしいステップ数。`max_steps` まで、既定は `n_action_steps`) | 直近の観測、古い順 (N 環境ぶん) |
| 〃 (`image` のある方策) | 加えて `image_shape`: [N, n_obs_steps, height, width, 3] | そのステップの画像、RGB (`image.scale_image` を通したもの) |
| 〃 (計画の出だしを固定するとき) | 加えて `prefix`: [N][K + 1][len(action)] の数の並び = 観測の 1 つ前のステップの行動と、この先 K ステップの行動 (K は接続時の `prefix` まで) | なし (ヘッダに入れる) |
| サーバー → クライアント | `shape`: [N, steps, len(action)] | 次のステップからの行動 (`prefix` を付けたときは、先頭の K ステップがその値) |

- 接続時の `task` 以降は、古いサーバーには無い。無ければ push / `goal_x`、`goal_y` として扱う。
- 観測はタスクの観測ベクトルそのまま送る。方策が読む項はサーバーが抜き出す。
- 行動は絶対値。
- サーバーは要求の間に何も覚えない。どの環境が計画の何歩目にいるか、その前に何を見たかは、クライアントが持つ。

## RSARM の定数 (`rsarm.py`)

関節の並び (`JOINT_NAMES`)、既定姿勢 (`DEFAULT_JOINT_POS`)、TCP の順運動学 (`tcp_fk`) は、観測の定義の一部として
ここに定数で持つ。`robot_config` や URDF から読まない。

学習済みの方策は、この値で作った観測を見ている。そのため、`robot_config` の `initial_position` や URDF を後で
変えても、ここは学習に使ったデモを取ったときの値のままにする (変えるなら学習し直す)。
いまの `robot_config` / URDF と食い違っていないかは、自己テストが知らせる。

## 自己テスト (`selftest.py`)

```bash
cd src/python && .venv/bin/python -m lib.il.selftest
```

データも dora も要らない (合成したデモを使う)。確かめること:

- タスクの定義の整合。
- push の観測が基準値と同じこと (定義をうっかり変えていないこと)。
- デモの「書く → 読む」。
- 変換の経路と実行ノードの経路で、観測が一致すること。
- 通信形式の往復、デモの参照の解決。
- 観測の定義に入っている定数 (既定姿勢・関節の並び・TCP の鎖) が、いまの `robot_config` / URDF と食い違っていないこと。
  食い違いは警告にとどめる。学習済みの方策は `lib.il` の値で学習しているので、設定のほうを変えたのなら
  学習し直すかどうかを決める。
