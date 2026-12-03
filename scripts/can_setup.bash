# 0. カーネルモジュールをリロード（エラーカウンターをリセット）
sudo modprobe -r mttcan && sudo modprobe mttcan

# 1. インターフェースをダウン
sudo ip link set can0 down

# 2. 再設定 (CAN FD)。mttcan (50 MHz) で取れるサンプルポイントは 0.7 か 0.8 だけ (0.666 は不可)。
#    moteus との 5 Mbps は dsample-point 0.8 が必須 (0.7 では BUS-OFF。HowToSocketcan.md)
sudo ip link set can0 type can \
  bitrate 1000000 dbitrate 5000000 \
  sample-point 0.8 dsample-point 0.8 \
  restart-ms 100 fd on

# 3. txqueuelenを設定
sudo ip link set can0 txqueuelen 1000

# 4. インターフェースをアップ
sudo ip link set can0 up

# 5. 状態確認
ip -details link show can0
