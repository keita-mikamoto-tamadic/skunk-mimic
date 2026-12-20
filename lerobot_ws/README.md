# lerobot_ws — 実機デモから LeRobot の方策を学習する

RSARM の箱押しデモ (`rsarm_web_input` が書く `demo_NNN.npz`) を [LeRobot](https://github.com/huggingface/lerobot)
のデータセットに変換し、LeRobot の Diffusion Policy を学習して、Isaac Lab のシム (`il_play.py`) や実機
(dora ノード `rsarm_policy`) で動かす。

Isaac Lab のコンテナとは別の uv 環境にしてある。LeRobot 0.7.0 は numpy < 2.3 / pandas < 3.0 を要求し、
Isaac Lab の venv (numpy 2.5 / pandas 3.0) に入れると Isaac Lab 側が壊れるため。学習に Isaac Sim は要らない。

## 全体の流れと、どこに何があるか

| 段階 | 担当 | 次の段階へ渡すもの |
|---|---|---|
| 収録 | `src/python/rsarm_web_input` (dora ノード) | `demo_NNN.npz` / `demo_NNN_image.npz` (ロボットの生の信号。タスクを知らない) |
| タスク定義 | `src/python/lib/il/tasks/push.py` | 観測の項と順序、行動の成分、周期、切り詰め、`policy_command` への対応 |
| 変換・学習 | ここ (`convert_demos.py`、`train_diffusion.bash`) | LeRobot データセット + `demos.json` (その方策が何を読み、何を出すかの記録) |
| 配信 | ここ (`policy_server.py`) | ソケットの通信形式 (`src/python/lib/il/protocol.py`) |
| 実行 (実機) | `src/python/rsarm_policy` (dora ノード) | `policy_command` → `rsarm_controller` |
| 実行 (シム) | `rsarm_sim` の `scripts/il_play.py` | 同じ通信形式・同じタスク定義 |

タスクの定義・デモのファイルの形式・通信形式は `src/python/lib/il/` に 1 つだけあり、ロボット側のノード、
このワークスペース、Isaac Lab のコンテナの 3 つが同じものを import する (中身の説明は `src/python/lib/il/il.md`)。
ここに残っているのは LeRobot に固有のもの: データセットへの変換、学習、方策の読み込み (`policy.py`)、配信。

`cd src/python && .venv/bin/python -m lib.il.selftest` で共有部分の自己テストが走る (データ不要)。

## セットアップ

```bash
cd lerobot_ws && uv sync      # torch を含む (約 6 GB)
```

## 手順

```bash
cd lerobot_ws
# 1. デモ → LeRobot データセット (datasets/<run 名>/)。引数は run フォルダかデモのファイル
#    (rsarm_sim か、ここからの相対パス)。終わると学習のコマンドを表示する
uv run convert_demos.py data/demos/run_20261123_181150
# 2. 学習 (outputs/<run 名>_dp/。20000 ステップで約 30 分 / RTX 3080)
./train_diffusion.bash run_20261123_181150
# 3. シムで動かして採点する。方策はこちらの環境で配信し、Isaac Lab 側の il_play.py が取りに来る
uv run policy_server.py outputs/run_20261123_181150_dp          # 端末 A (Ctrl-C まで待ち受ける)
#    端末 B: Isaac Lab のコンテナ内 (docker compose exec isaaclab bash)
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --starts area
```

採点は `il_play.py` の出力そのまま: 適当な位置 (`--starts area` = デモの箱の初期位置の範囲内) に置いた箱を
ゴールのどれだけ近くまで押せたか (成功率、最終距離の中央値、30 mm / 60 mm 以内の割合)。
`--num_envs 4 --viz newton_gl` で目視できる。途中のチェックポイントは `outputs/<名前>/checkpoints/010000` のように指定する。

`datasets/` と `outputs/` は git で無視している。何も外部に送らない (Hugging Face への push 無し、trackio 無効)。

### git で管理している方策 (`outputs/champ/`)

残すと決めた方策だけ `outputs/champ/<名前>/` に置いて git で管理する。重み (`*.safetensors`) は 100 MB を超えるので
Git LFS (取得する側も `git lfs install` が要る。入れていないと重みの代わりに数行のテキストが置かれる)。
データセットは管理しないので、方策が読む `demos.json` (タスク・観測の項・行動の成分・画像の大きさ・使ったデモの一覧) を
隣に置いてある。

```bash
uv run policy_server.py outputs/champ/push100b_img_dp
uv run policy_server.py outputs/champ/push100b_crop_dp
```

| 名前 | 中身 |
|---|---|
| `push100b_crop_dp` | 画像の左 1/4 を捨てた版 (`--image 240x180 --crop 0.25,0,1,1`)。デモ・学習の設定は `push100b_img_dp` と同じ (`run_20261212_142825` の 100 デモ全部、40000 ステップ目の EMA の重み)。2026-12-20 に学習 |
| `push100b_img_dp` | 画像版 (`--image 320x180`)、2026-12-12 に収録した 100 デモ (`run_20261212_142825`) 全部で学習 (取り置きなし)、40000 ステップ目の EMA の重み。初期姿勢の TCP は (0.030, −0.105, −0.265) |

置き方: `checkpoints/<ステップ>/pretrained_model_ema/` と `datasets/<名前>/demos.json` を `outputs/champ/<名前>/` へコピーする。

## データの対応

デモの読み込みは `src/python/lib/il/demo.py` の `load_demo` を通す (50 Hz、押している区間に切り詰め)。
1 デモ = 1 エピソード。観測の項と行動は、タスクの定義 `src/python/lib/il/tasks/push.py` が決める。

| LeRobot のキー | 次元 | 中身 (タスクの観測の項) |
|---|---|---|
| `observation.state` | 6 | `tcp_pos` 3、`tcp_goal` 3 |
| `observation.environment_state` | 4 | `box_xy` 2、`box_yaw4` 2 |
| `action` | 2 / 3 | 次のステップの TCP 目標 x, y (ロボット基底座標、絶対値 [m])。高さも動かすデモでは x, y, z |

- **行動が 2 次元か 3 次元かは、デモが決める。** デモには記録したときの robot_config の `motion_task.tcp_dims`
  (2 = 高さ一定、3 = 高さも動かす) が書いてあり、`convert_demos.py` はそれを見て行動を `goal_x`、`goal_y` か
  `goal_x`、`goal_y`、`goal_z` にする (指定は要らない。書いていない古いデモは 2)。2 と 3 のデモは混ぜられない。
  決まった成分は `demos.json` の `action` に書かれ、実機の `rsarm_policy` は、いまの `tcp_dims` と合う方策だけを動かす。
  `eval_offline.py` は平面の距離で採点するので、高さも出す方策には使えない。
- 関節の項 (`joint_pos`、`joint_vel`、`arm_target`) は入れていない。腕は 4 軸で TCP 位置に対して冗長なので、
  同じ TCP の経路でもシムの IK と実機のコントローラで関節角が変わる (肩ヨーが平均 0.1 rad ずれ、ステップの 3 割で
  デモの範囲の外に出る)。関節角を読む方策はシムでは学習していない入力を受けることになり、成功率は関節ありで
  16 %、無しで 45 % だった (50 デモ、64 エピソード)。使った項は `datasets/<名前>/demos.json` の `state_terms` に
  記録され、配信時もそれに従う (記録の無い古いデータセットは関節ありの 18 次元として扱う)。
- 行動は絶対値で持つ。LeRobot は 1 フレームに 1 つの action を持ち、その並びがチャンクになるので、
  「チャンクの先頭からの変位」は表せない。今の目標は観測の `tcp_pos + tcp_goal` なので、変位とは引き算 1 回で
  相互に変換できる。
- 全デモを学習に使う (箱の初期位置を机全体に散らして収録しているので、抜くと穴が空く)。
  `--val-every 5` を付けると 5 本に 1 本を取り置く (`eval_offline.py` 用)。
  エピソードと元のデモの対応は `datasets/<名前>/demos.json`。
- 操作者が途中で止まっているステップは捨てていない。エピソードは 1 本の時系列なので、間を抜くと誰も実演して
  いない動きがチャンクにできるため。

### `demos.json` — 方策に付く札

`convert_demos.py` がデータセットの隣 (`datasets/<名前>/demos.json`) に書く。方策を読むとき (`policy.py`) は
これを一緒に読み、方策サーバーが接続してきた相手にそのまま伝える。そのため、下流は「どの方策と話しているか」を
知らなくてよい。データセットを残さない方策 (`outputs/champ/`) には、この札を方策のフォルダの隣にコピーしておく。

| キー | 中身 |
|---|---|
| `task` | タスクの名前 (`lib.il.tasks`) |
| `state_terms` / `env_terms` | `observation.state` / `observation.environment_state` に入れた観測の項 |
| `action` | 行動の成分の名前 |
| `image` | 画像版のとき `{"width", "height", "source"}` (`source` = 収録ノードが画像を保存した大きさ)。`--crop` を付けたときは `"crop"` (使う範囲) も入る。それ以外は null |
| `episodes` | エピソードごとの元のデモ (`demo` = 参照) とフレーム数 |
| `train` / `val` | 学習に使うエピソード / 取り置いたエピソードの番号 |

`task` / `state_terms` / `action` の無い古い札は、push・関節ありの 18 次元・`goal_x`, `goal_y` として読む。

## 箱の位置の代わりにカメラ画像を使う

`convert_demos.py` に `--image 320x180` を付けると、箱の推定位置 (`observation.environment_state`) の代わりに、
デモと一緒に記録されたカメラ画像 (`demo_NNN_image.npz`) を観測に入れる。学習・配信の手順は同じ
(`train_diffusion.bash` が `demos.json` を見て画像用の設定を足す)。

```bash
uv run convert_demos.py data/demos/run_A data/demos/run_B --name push80_img --image 320x180
./train_diffusion.bash push80_img
uv run policy_server.py outputs/push80_img_dp
```

| LeRobot のキー | 形 | 中身 |
|---|---|---|
| `observation.state` | 6 | `tcp_pos` 3、`tcp_goal` 3 (箱の位置版と同じ) |
| `observation.images.cam` | 180×320×3 | 記録された画像 (640×360) を縮小したもの。RGB |
| `action` | 2 | 箱の位置版と同じ |

- 画像は 30 Hz、ステップは 50 Hz。各ステップには、その時刻までに届いた最新の画像を入れる (同じ画像が続くことがある)。
- **画像の一部だけを使う:** `--crop left,top,right,bottom` (記録された画像の幅・高さに対する割合 0〜1) を付けると、
  その範囲を切り抜いてから `--image` の大きさに縮小する。左 1/4 を捨てるなら `--crop 0.25,0,1,1`。
  範囲は `demos.json` に書かれ、実機の `rsarm_policy` は同じ範囲を切り抜いて方策に渡す (付けずに学習した方策は
  今まで通り全体)。縦横比は `--image` で合わせる: 640×360 の左 1/4 を捨てると 480×360 なので、同じ縮尺なら
  `--image 240x180`。デモは全体を保存しているので、記録済みのデモもこの指定で変換し直せる。
  ページの表示の範囲 (robot_config の `device.camera.crop`) とは別の指定で、揃えるなら同じ数を書く。

  ```bash
  uv run convert_demos.py data/demos/run_A --name push_crop --image 240x180 --crop 0.25,0,1,1
  ```
- 動画ではなく画像のまま保存する (80 デモで 1.8 GB)。動画の圧縮を挟むと、学習した画像と実行時にカメラから来る
  画像が違ってしまうため。学習中に任意のフレームをすぐ読めるようにするためでもある。
- 実行時の縮小 (`rsarm_policy`) は変換と同じ関数 (`lib.il.image.scale_image`) を通す。
- **シムでは動かせない。** `il_play.py` と `dataflow_rsarm_policy_isaac.yaml` は箱の位置を渡すだけで、カメラ画像が
  無い。確認できるのは `eval_offline.py` (取り置いたデモでの誤差) と実機だけ。
- 画像には AprilCube のタグが写っている。タグの無い箱にはそのまま使えない。

## 学習の設定

```bash
./train_diffusion.bash run_20261123_181150                         # → outputs/run_20261123_181150_dp/
./train_diffusion.bash run_20261123_181150 dp_long --steps=60000   # 出力名と lerobot-train の追加引数
```

- 学習に使うのは `datasets/<名前>/demos.json` の `train` のエピソードだけ (取り置いたものは `eval_offline.py` が使う)。
- 出力先が既にあると `lerobot-train` が止まる。
- 下の設定は `train_diffusion.bash` が固定している。後ろに同じ引数を足せば上書きできる。

| 設定 | 理由 |
|---|---|
| `normalization_mapping` に `ENV` を足す | **LeRobot の Diffusion Policy は既定で `observation.environment_state` を正規化しない** (正規化の対応表に `ENV` が無い)。そのままだと箱の位置がメートルのまま入る |
| `horizon` 24 / `n_action_steps` 8 | 50 Hz で 0.48 秒先まで出し、0.16 秒ごとに出し直す。`horizon` は 8 の倍数で、`eval_offline.py` が見る 20 ステップ先を含む長さ |
| `down_dims` [256, 512, 1024] | 低次元入力向けの小さい U-Net (既定は画像向けで、この 4 倍) |
| DDIM 10 ステップ | 推論を 50 Hz の実行に間に合わせる (学習は DDPM と同じ) |
| `ema.type=warmup` | 重みの移動平均。`pretrained_model_ema/` に出る。評価はこちらを使う |

画像のデータセット (`convert_demos.py --image`) のときは、次も足す。

| 設定 | 理由 |
|---|---|
| `crop_shape` | 画像の 15/16 を切り出す (学習中はランダムな位置、実行時は中央)。カメラのわずかなずれに強くする。ゴール付近の箱が画像の端にあるので、切りすぎない |
| `batch_size` 64 / `steps` 40000 | 画像は 1 ステップが重い。バッチを小さくして回数を増やす |
| `use_amp` / `num_workers` 8 | 半精度で計算し、画像の読み込みを 8 プロセスで行う |

画像の特徴抽出は LeRobot の既定のまま (ImageNet で学習済みの ResNet18。初回に重みをダウンロードする)。

方策の種類は Diffusion Policy だけ (`policy.py` の読み込みと `train_diffusion.bash` はそれ専用)。

## 実機で動かす

`dora_dataflow/dataflow_rsarm_policy.yaml` (= `dataflow_rsarm.yaml` + `src/python/rsarm_policy`)。起動の順番は
`dora_dataflow/dataflow_rsarm.md`「方策」に書いてある。方策サーバーは上の手順 3 と同じものを使う。

```bash
uv run policy_server.py outputs/champ/push100b_img_dp          # 端末 A
dora up && dora start dora_dataflow/dataflow_rsarm_policy.yaml  # 端末 B (リポジトリのルートで)
# foctive_robot_gui (:8790) で RUN (run mode) にしてから、http://<host>:8798/ の 開始 / 停止
```

- `rsarm_policy` は 20 ms ごとにデモと同じ観測を組み立て、方策が出した「1 周期後の TCP ゴール」を
  `policy_command` で `rsarm_controller` へ送る。周期の間の補間・クランプ・IK はコントローラが行う。
  どのタスクの方策か・何を読むかはサーバーが言うので、ノード側に方策ごとの設定は無い。
- 推論は 1 回 30 ms 前後で 1 周期を超えるので、別スレッドで問い合わせ、応答が届くまでに過ぎたステップ
  (2〜3 個) は計画の先頭から捨てる。シムの `il_play.py` は遅れ無しで先頭から使うので、ここだけ条件が違う。
- 実機に繋ぐ前の確認は `dataflow_rsarm_policy_isaac.yaml` (デバイス側だけシム。同じコントローラと
  `rsarm_policy` を通る)。

### 学習したときと実行するときで違う点 (分かっているもの)

観測を作る関数は変換と実行で同じだが、その入力には次の違いがある。

- 関節速度の平均と、各信号を取る時刻: 学習は記録の時刻の 1/50 s ごと、実行は dora の tick。tick は 1 個しか
  溜めないので、落ちると観測の履歴の間隔が広がる。
- 画像: 学習は JPEG (品質 85) を通ったもの、実行は生フレーム。
- 箱: 学習は検出前が nan・見失い中は最後の値、実行は検出前が 0・`RSARM_POLICY_BOX_TIMEOUT` 秒見失うと停止。
- `arm_target` (関節の項を読む古い方策だけ): RCM を入れる前に取ったデモは `rsarm_controller` の指令、
  今は RCM を通った指令 (1 tick 後)。
- シムの観測は Isaac の値から作る (速度は瞬時値、TCP は剛体の位置)。

## 別プロセスで動かす仕組み

LeRobot は Isaac Lab の venv に入らないので、方策は `policy_server.py` がこちらの環境で動かし、ソケットで配る。
通信の形式は `src/python/lib/il/protocol.py`、シム側のクライアント (`RemoteRunner`) は
`rsarm_sim/tasks/il_push/runner.py`、実機側は `src/python/rsarm_policy/client.py`。
サーバーは接続時に方策のこと (タスク、読む観測の項、行動の成分、画像の大きさ、使ったデモ) を伝え、あとは
「直近の観測 → 次の 8 ステップ (要求に `steps` があればその数) の行動」を返すだけで状態を持たない。どの環境が
チャンクの何歩目かはクライアントが持つので、環境ごとにリセットの時刻がずれていてよい。

デノイズのステップ数は方策に記録された値 (学習時の指定、既定 10) を使う。`--inference-steps 20` のように
起動時に変えられる (再学習は不要。推論時間はほぼステップ数に比例する)。

サーバーが相手にするクライアントは同時に 1 つ。切れたら次の接続を待ち、Ctrl-C まで動き続ける。
待ち受けるのは既定で 127.0.0.1 だけ (`--host` で変える)。Isaac Lab のコンテナはホストのネットワークを
共有しているので、これで届く。

## 取り置いたデモでの誤差 (補助)

`convert_demos.py --val-every N` で取り置いたデモがあるときは、`eval_offline.py <出力フォルダ>` で予測の誤差を
見られる: 予測した目標とデモの目標の距離 [mm] (次のステップ / 20 ステップ = 0.4 秒先)。全ステップと、操作者が途中で
止まっているステップを除いたものの 2 列を出す。

```bash
uv run eval_offline.py outputs/run_20261123_181150_dp40                      # 最後のチェックポイント
uv run eval_offline.py outputs/run_20261123_181150_dp40/checkpoints/005000   # チェックポイントを指定
```

EMA の重みがあればそちらを使う。

Diffusion Policy は「ありそうな続き」の 1 つを引くので、1 回引いたときの平均誤差と、8 回 (`--samples`) 引いたうち
最も近いものの誤差の 2 つを出す。最も近いものの誤差は、デモが実際にたどった続きが、方策の考える続きの中に
入っているかを示す。右からも左からも押せるような場面では、平均誤差が大きくても方策は正しいことがある。
実際の良し悪しは動かして成功率で比べる (上のシムでの採点)。

## タスクを足す・行動の成分を増やす

- **別のタスク**: `src/python/lib/il/tasks/<名前>.py` に `Task` を作り (`push.py` が見本。`task.py` の一覧を埋める)、
  `tasks/__init__.py` に登録する。`convert_demos.py --task <名前>` で変換すると `demos.json` にタスクが書かれ、
  サーバーと実行ノードはそれに従う。シムで動かすには、そのタスクの Isaac の環境 (`rsarm_sim/tasks/`) が別に要る
  (`il_play.py` の箱の初期位置と採点は push のもの)。
- **行動の成分**: `push.py` の `action` (高さも動かすデモ用は `action_3d`) に成分を足す。データセットの列・
  通信の次元・`policy_command` への対応は成分の名前から決まる。xy だけで学習した方策は、`demos.json` に成分が
  記録されているのでそのまま動く (出さない z は作業高さ)。グリッパなど `TcpCommand` に無いものは、データ形式と
  `rsarm_controller` の変更が先に要る。

## MLP 版について

以前あった MLP の方策 (`il_train.py`、`il_play.py <名前>`、`eval_offline.py --mlp`) は削除した。学習済みの結果
(`rsarm_sim/data/il_push/*/policy.pt`) は残してあるが、今のコードでは動かせない。最後に動くコミットは `b6520da`。
