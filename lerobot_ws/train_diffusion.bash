#!/usr/bin/env bash
# LeRobot の Diffusion Policy を、convert_demos.py が作ったデータセットで学習する。
#
#   cd lerobot_ws
#   ./train_diffusion.bash run_20261123_181150                      # → outputs/run_20261123_181150_dp/
#   ./train_diffusion.bash run_20261123_181150 dp_long --steps=60000   # 出力名と lerobot-train の追加引数
#
# 学習に使うのは datasets/<name>/demos.json の train のエピソードだけ (検証用は eval_offline.py が使う)。
# 何も外に送らない (push_to_hub=false、trackio 無効)。出力先が既にあると lerobot-train が止まる。
#
# ここで固定している設定 (後ろに同じ引数を足せば上書きできる):
#   normalization_mapping  LeRobot の既定には ENV が無く、observation.environment_state (箱の位置) が
#                          正規化されないまま入る。ENV を足している
#   horizon 24 / n_action_steps 8   50 Hz で 0.48 秒先まで出し、0.16 秒ごとに出し直す
#                                   (horizon は 8 の倍数。eval_offline.py が見る 20 ステップ先を含む長さ)
#   down_dims [256,512,1024]        低次元入力向けの小さい U-Net (既定は画像向けでこの 4 倍)
#   DDIM 10 ステップ               推論を 50 Hz の実行に間に合わせる (学習は DDPM と同じ)
#   ema warmup                      重みの移動平均 (pretrained_model_ema/ に出る。評価はこちらを使う)
# 画像のデータセット (convert_demos.py --image) のときに足す設定:
#   crop_shape                      画像の 15/16 を切り出す (学習中はランダムな位置、実行時は中央)。カメラの
#                                   わずかなずれに強くする。ゴール付近の箱が画像の端にあるので、切りすぎない
#   batch_size 64 / steps 40000     画像は 1 ステップが重い。バッチを小さくして回数を増やす
#   use_amp / num_workers 8         半精度で計算し、画像の読み込みを 8 プロセスで行う
#   画像の特徴抽出は LeRobot の既定 (ImageNet で学習済みの ResNet18。初回に重みをダウンロードする)
set -euo pipefail
cd "$(dirname "$0")"
unset VIRTUAL_ENV

name="${1:?usage: train_diffusion.bash <dataset name> [output name] [lerobot-train args...]}"
shift
out="${name}_dp"
if [[ $# -gt 0 && "$1" != --* ]]; then
    out="$1"
    shift
fi
episodes=$(python3 -c "import json; print(json.dumps(json.load(open('datasets/${name}/demos.json'))['train']).replace(' ', ''))")
image=()
crop=$(python3 -c "import json; i = json.load(open('datasets/${name}/demos.json')).get('image'); print(f\"[{i['height'] * 15 // 16},{i['width'] * 15 // 16}]\" if i else '')")
if [[ -n "$crop" ]]; then
    image=(--policy.crop_shape="$crop" --batch_size=64 --steps=40000 --policy.use_amp=true --num_workers=8)
fi

exec uv run lerobot-train \
    --dataset.repo_id="local/${name}" --dataset.root="datasets/${name}" --dataset.episodes="${episodes}" \
    --policy.type=diffusion --policy.push_to_hub=false --policy.device=cuda \
    --policy.normalization_mapping='{"VISUAL":"MEAN_STD","STATE":"MIN_MAX","ENV":"MIN_MAX","ACTION":"MIN_MAX"}' \
    --policy.horizon=24 --policy.n_action_steps=8 --policy.down_dims='[256,512,1024]' \
    --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
    --ema.type=warmup \
    --batch_size=256 --steps=20000 --save_freq=5000 --log_freq=500 \
    --output_dir="outputs/${out}" --job_name="${out}" \
    "${image[@]}" "$@"
