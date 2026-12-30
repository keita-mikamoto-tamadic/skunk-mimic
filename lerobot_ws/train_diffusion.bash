#!/usr/bin/env bash
# LeRobot の Diffusion Policy を、convert_demos.py が作ったデータセットで学習する。
#
#   ./train_diffusion.bash <データセット名> [出力名] [lerobot-train の追加引数...]
#   → outputs/<出力名>/ (出力名の既定は <データセット名>_dp)
#   PLAN_PREFIX=8 を付けると、計画の出だしを固定して続きを作れる方策になる (plan_prefix.py、README.md「計画の出だしを固定する」)
#
# 固定している設定とその理由は README.md「学習の設定」(後ろに同じ引数を足せば上書きできる)。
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

train=(lerobot-train)
if [[ "${PLAN_PREFIX:-0}" != 0 ]]; then
    train=(python plan_prefix.py "$PLAN_PREFIX")
fi

exec uv run "${train[@]}" \
    --dataset.repo_id="local/${name}" --dataset.root="datasets/${name}" --dataset.episodes="${episodes}" \
    --policy.type=diffusion --policy.push_to_hub=false --policy.device=cuda \
    --policy.normalization_mapping='{"VISUAL":"MEAN_STD","STATE":"MIN_MAX","ENV":"MIN_MAX","ACTION":"MIN_MAX"}' \
    --policy.horizon=24 --policy.n_action_steps=8 --policy.down_dims='[256,512,1024]' \
    --policy.noise_scheduler_type=DDIM --policy.num_inference_steps=10 \
    --ema.type=warmup \
    --batch_size=256 --steps=20000 --save_freq=5000 --log_freq=500 \
    --output_dir="outputs/${out}" --job_name="${out}" \
    "${image[@]}" "$@"
