DORA="$HOME/dora/target/release/dora"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # このスクリプトは scripts/ にある
# ZENOH_CONFIG が残っていると RCM 往復 (ctrl_avg) が約 2 倍になるので外す (scripts/dora_rt_damon.md)
unset ZENOH_CONFIG
# UP 済みの CAN が ERROR-PASSIVE / BUS-OFF に落ちていないかを表示する (表示だけで、起動は止めない)
for dev in $(ip -br link show type can 2>/dev/null | awk '$2=="UP"{print $1}'); do
  st=$(ip -details link show "$dev" | grep -E "^\s*can " | grep -oE "state [A-Z-]+" | awk '{print $2}')
  berr=$(ip -details link show "$dev" | grep -oE "berr-counter tx [0-9]+ rx [0-9]+" | head -1)
  case "$st" in
    ERROR-ACTIVE) echo "CAN $dev: OK ($st, $berr)";;
    *)            echo "!!! CAN $dev: $st ($berr) -> pcan_setup.bash $dev down して上げ直しを推奨";;
  esac
done
pkill -f "dora (coordinator|daemon)"; sleep 1
# 前回の daemon が起動した C++ ノードは、daemon を kill しても残って次の動作を乱すので止める
pkill -f "$REPO_DIR/src/cpp/node/.*/build/" 2>/dev/null
# Python ノード (run_node.bash 経由の spawn / 手動起動の dynamic) も同様に残る。
pkill -f "robot_web_gui/robot_web_gui.py" 2>/dev/null
sleep 1
$DORA coordinator --interface 0.0.0.0 &
sleep 2
$DORA daemon --rt
