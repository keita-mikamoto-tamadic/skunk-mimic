# lerobot_ws — 実機デモから LeRobot の方策を学習する

RSARM の箱押しデモ (`rsarm_web_input` が書く `demo_NNN.npz`) を [LeRobot](https://github.com/huggingface/lerobot)
のデータセットに変換し、LeRobot の Diffusion Policy を学習して、Isaac Lab のシム (`il_play.py`) で動かす。
実機で動かす部分はまだ無い。

Isaac Lab のコンテナとは別の uv 環境にしてある。LeRobot 0.7.0 は numpy < 2.3 / pandas < 3.0 を要求し、
Isaac Lab の venv (numpy 2.5 / pandas 3.0) に入れると Isaac Lab 側が壊れるため。学習に Isaac Sim は要らない。

## セットアップ

```bash
cd lerobot_ws && uv sync      # torch を含む (約 6 GB)
```

## 手順

```bash
cd lerobot_ws
# 1. デモ → LeRobot データセット (datasets/<run 名>/)。引数は il_train.py と同じ (rsarm_sim からの相対パス)
uv run convert_demos.py data/demos/run_20261123_181150
# 2. 学習 (outputs/<run 名>_dp/。20000 ステップで約 30 分 / RTX 3080)
./train_diffusion.bash run_20261123_181150
# 3. シムで動かして採点する。方策はこちらの環境で配信し、Isaac Lab 側の il_play.py が取りに来る
uv run policy_server.py outputs/run_20261123_181150_dp          # 端末 A (Ctrl-C まで待ち受ける)
#    端末 B: Isaac Lab のコンテナ内 (docker compose exec isaaclab bash)
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --starts area
```

採点は `il_play.py` の出力そのまま: 適当な位置 (`--starts area` = デモの箱の初期位置の範囲内) に置いた箱を
ゴールのどれだけ近くまで押せたか (成功率、最終距離の中央値、30 mm / 60 mm 以内の割合)。MLP の方策
(`il_play.py real50_all --starts area`) と同じ条件で比べられる。`--num_envs 4 --viz newton_gl` で目視できる。
途中のチェックポイントは `outputs/<名前>/checkpoints/010000` のように指定する。

`datasets/` と `outputs/` は git で無視している。何も外部に送らない (Hugging Face への push 無し、trackio 無効)。

## データの対応

デモの読み込みは MLP 版と同じ `rsarm_sim/tasks/il_push/data.py` の `load_demo` を通す (50 Hz、押している区間に
切り詰め)。1 デモ = 1 エピソード。`il_push.py` が `data.py` を Isaac Lab 無しで読み込む。

| LeRobot のキー | 次元 | 中身 (`data.py` の観測の項) |
|---|---|---|
| `observation.state` | 18 | `joint_pos` 4、`joint_vel` 4、`arm_target` 4、`tcp_pos` 3、`tcp_goal` 3 |
| `observation.environment_state` | 4 | `box_xy` 2、`box_yaw4` 2 |
| `action` | 2 | 次のステップの TCP 目標 x, y (ロボット基底座標、絶対値 [m]) |

- MLP 版の出力は「今の目標からの変位」だが、LeRobot は 1 フレームに 1 つの action を持ち、その並びがチャンクに
  なるので、絶対値で持っている。今の目標は観測の `tcp_pos + tcp_goal` なので、引き算 1 回で相互に変換できる。
- 全デモを学習に使う (箱の初期位置を机全体に散らして収録しているので、抜くと穴が空く)。
  `--val-every 5` を付けると `il_train.py` と同じ 5 本に 1 本を取り置く (`eval_offline.py` 用)。
  エピソードと元のデモの対応は `datasets/<名前>/demos.json`。
- 操作者が途中で止まっているステップは捨てていない (`il_train.py` は既定で捨てる)。エピソードは 1 本の時系列
  なので、間を抜くと誰も実演していない動きがチャンクにできるため。

## 学習の設定

`train_diffusion.bash` の冒頭に、LeRobot の既定から変えている点と理由を書いてある。知らないと踏むのは 1 つ:
**LeRobot の Diffusion Policy は既定で `observation.environment_state` を正規化しない** (正規化の対応表に
`ENV` が無い)。箱の位置がメートルのまま入るので、対応表に `ENV` を足している。

## 別プロセスで動かす仕組み

LeRobot は Isaac Lab の venv に入らないので、方策は `policy_server.py` がこちらの環境で動かし、ソケットで配る。
通信の形式とシム側のクライアント (`RemoteRunner`) は `rsarm_sim/tasks/il_push/remote.py` (numpy と torch だけ)。
サーバーは「直近の観測 → 次の 8 ステップの TCP 目標」を返すだけで状態を持たない。どの環境がチャンクの何歩目
かはクライアントが持つので、環境ごとにリセットの時刻がずれていてよい。

## 取り置いたデモでの誤差 (補助)

`convert_demos.py --val-every N` で取り置いたデモがあるときは、`eval_offline.py <出力フォルダ> --mlp <名前>` で
予測の誤差を見られる。`il_train.py` と同じ尺度 (予測した目標とデモの目標の距離 [mm]、次のステップ / 20 ステップ先) を
出す。`--mlp` を付けたときの MLP の「without pauses」の列は、その方策の `train.json` の `val_mm` と一致する
(採点が同じであることの確認になる)。

Diffusion Policy は「ありそうな続き」の 1 つを引くので、1 回引いたときの平均誤差と、8 回引いたうち最も近い
ものの誤差の 2 つを出す。MLP は続きの真ん中を答えるので平均誤差では有利だが、真ん中を通るデモが無い場面
(右からも左からも押せる等) ではそれが悪い答えになる。この違いはここでの誤差では測れず、実際に動かして
成功率で比べる必要がある (上のシムでの採点)。
