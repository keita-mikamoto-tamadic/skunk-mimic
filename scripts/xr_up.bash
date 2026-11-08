#!/usr/bin/env bash
# XR テレオペ一括起動: Quest 準備 (adb) → dora dataflow → cloudxr → xr_input
#
#   bash scripts/xr_up.bash [isaac|real]     # 既定 isaac
#
# isaacsim 本体 (view_rsarm.py) はユーザーが自分で起動する — 最後に案内を表示する。
# xr_input は dataflow / cloudxr.env / XR セッションをそれぞれ待つので起動順は気にしなくてよい。
# 全部落とすのは scripts/xr_down.bash。初回の Quest セットアップは docker_ws/xr_control/README.md。
set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-isaac}"
case "$MODE" in
  isaac) YAML="dora_dataflow/dataflow_rsarm_xr_isaac.yaml" ;;
  real)  YAML="dora_dataflow/dataflow_rsarm_xr.yaml" ;;
  *) echo "usage: $0 [isaac|real]" >&2; exit 1 ;;
esac
DORA="$(command -v dora || echo "$HOME/dora/target/release/dora")"
ok()   { echo "  [ok] $*"; }
fail() { echo "  [NG] $*" >&2; exit 1; }

echo "== Quest (adb) =="
adb start-server >/dev/null 2>&1
n_dev=$(adb devices 2>/dev/null | awk 'NR>1 && $2=="device"{c++} END{print c+0}')
if [ "$n_dev" -ne 1 ]; then
  adb devices
  fail "Quest が adb に 1 台 'device' 状態で見えていません (USB 接続 / authorize を確認)"
fi
adb shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null 2>&1
ok "近接センサ無効化 (prox_close — Quest 再起動ごとに必要なので毎回送っている)"

echo "== dora =="
if "$DORA" list 2>/dev/null | grep -q " Running "; then
  "$DORA" list
  fail "既に Running の dataflow があります。先に scripts/xr_down.bash を実行してください"
fi
"$DORA" list >/dev/null 2>&1 || "$DORA" up
"$DORA" start "$REPO/$YAML" --detach >/dev/null || fail "dora start に失敗"
ok "dataflow 起動 ($YAML)"

echo "== XR コンテナ =="
cd "$REPO/docker_ws/xr_control"
START="$(date -u +%Y-%m-%dT%H:%M:%S)"   # これ以降のログだけを見る (過去の streaming confirmed を拾わない)
docker compose up -d cloudxr xr_input >/dev/null || fail "docker compose up に失敗"
ok "cloudxr / xr_input 起動"

echo -n "  streaming 確立待ち (~30 秒。Quest が眠っていると失敗します) "
restarted=0
streaming=0
for _ in $(seq 1 36); do
  sleep 5; echo -n "."
  log="$(docker compose logs --since "$START" cloudxr 2>&1)"
  if grep -q "streaming confirmed" <<<"$log"; then streaming=1; break; fi
  if grep -q "Teleop client error" <<<"$log"; then
    if [ "$restarted" -eq 0 ]; then
      echo; echo "  [..] client error 検出 — cloudxr を再起動してリトライ"
      restarted=1
      START="$(date -u +%Y-%m-%dT%H:%M:%S)"
      docker compose restart cloudxr >/dev/null
      echo -n "  再試行中 "
    else
      echo
      grep "Teleop client error" <<<"$log" | tail -1
      fail "streaming 確立に 2 回失敗。Quest の Wi-Fi / スリープ / README のトラブル表を確認"
    fi
  fi
done
echo
[ "$streaming" -eq 1 ] || fail "streaming confirmed が出ません (docker compose logs cloudxr を確認)"
ok "streaming confirmed ($(grep -o 'headset [0-9a-f]*' <<<"$log" | tail -1))"

echo -n "  xr_input 接続待ち "
for _ in $(seq 1 24); do
  if docker compose logs --since "$START" xr_input 2>&1 | grep -q "右グリップでクラッチ係合"; then
    echo; ok "xr_input 接続 (クラッチ待ち)"; break
  fi
  sleep 5; echo -n "."
done

echo
echo "== 準備完了 =="
if [ "$MODE" = isaac ]; then
  cat <<EOF
あとは isaacsim を自分で起動してください (attach すると全ノードが動き出します):

  cd $REPO/docker_ws/docker_isaaclab && docker compose exec isaaclab bash
  isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py \\
      --bridge dora --engine newton_mjwarp --viz newton_gl \\
      --dora_axes shoulder_pitch,shoulder_roll,shoulder_yaw,elbow_pitch
EOF
else
  echo "実機モード: DCM は dataflow が spawn 済み (前提: FOCTIVE キャリブ / imp ゲイン / can0 UP)"
fi
echo "操作: 右グリップ=クラッチ、+B=ファイン。web GUI: http://localhost:8795/"
echo "終了: bash scripts/xr_down.bash"
