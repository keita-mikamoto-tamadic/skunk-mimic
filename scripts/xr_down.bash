#!/usr/bin/env bash
# XR テレオペ一括停止: dora (全 dataflow + daemon) と XR コンテナを落とし、out/ を掃除する。
# isaacsim (view_rsarm) には触らない — 必要なら自分で閉じる。
#
#   bash scripts/xr_down.bash
set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DORA="$(command -v dora || echo "$HOME/dora/target/release/dora")"

echo "== dora =="
"$DORA" destroy 2>/dev/null && echo "  [ok] coordinator/daemon destroy" \
  || echo "  [ok] dora は起動していない"

echo "== XR コンテナ =="
( cd "$REPO/docker_ws/xr_control" && docker compose down ) 2>&1 | sed 's/^/  /'

rm -rf "$REPO/dora_dataflow/out"
echo "  [ok] dora_dataflow/out/ 削除"

left="$(pgrep -af 'target/release/dora' 2>/dev/null | grep -v 'bash -c' || true)"
if [ -n "$left" ]; then
  echo "  [!!] dora プロセスが残っています:"; echo "$left" | sed 's/^/       /'
else
  echo "  [ok] dora プロセス残なし"
fi
echo "isaacsim は触っていません。近接センサを戻すなら:"
echo "  adb shell am broadcast -a com.oculus.vrpowermanager.automation_disable"
