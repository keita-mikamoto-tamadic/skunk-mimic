# pcan_setup.bash

PEAK-System PCAN-M.2 (CAN-FD) のチャンネルを SocketCAN として UP / DOWN するスクリプト。
ドライバ (`pcan.ko`、NETDEV モード) の導入と、カーネル更新後の作り直しは `docs/pcan_socketcan_driver.md`。

## 使い方

```bash
bash scripts/pcan_setup.bash can2             # UP して待機。Ctrl-C / 終了で DOWN (既定)
bash scripts/pcan_setup.bash can0 can1        # 複数チャンネルを UP、Ctrl-C で全部 DOWN
bash scripts/pcan_setup.bash can0 can1 keep   # UP したまま終了 (ロボットで常用するとき)
bash scripts/pcan_setup.bash can0 can1 down   # DOWN するだけ
bash scripts/pcan_setup.bash all down         # PEAK の全チャンネルを DOWN (テスト後の掃除)
```

チャンネルは複数並べられる。最後の引数がモードになる。

| 最後の引数 | 動作 |
|------------|------|
| なし / `hold` | UP して待機し、Ctrl-C か終了で DOWN する |
| `keep` | UP したまま終了する |
| `down` | DOWN だけ行う |

- チャンネルを省くと `can1` が対象になる。
- `all` は `down` と組み合わせ、単独で指定する。対象は `/proc/pcan` に並ぶ全チャンネル。
- 既定を `hold` にしている理由 (UP のまま残したチャンネルを tview などが拾う) は `docs/pcan_socketcan_driver.md` §5。
- `hold` の終了時の DOWN にも sudo を使う。sudo の有効時間が切れていれば、パスワードを聞かれる。

## チャンネル対応 (この機体)

| netdev | 実体 |
|--------|------|
| `can0` 〜 `can3` | PEAK PCAN-M.2 4ch (pcifd hw 0〜3) |
| `can4` | Tegra 内蔵 CAN (`c310000.mttcan`) |

- 確認は `/proc/pcan`。
- D-Sub コネクタのラベルと hw ch の対応は SUR ケーブルの配線しだいなので、分からなければ `candump` で実際に
  フレームが流れるチャンネルを確かめる。
- 番号は `pcan.ko` の入れ方で変わる。`insmod` しただけだと内蔵 CAN が `can0` を取り、PEAK が `can1` 〜 `can4` にずれる
  (`docs/rt-enable.md` §0)。

## やっていること

1. `pcan` モジュールが無ければ読み込む。`modprobe pcan` を試し、だめなら `~/peak-linux-driver-*/driver/pcan.ko` の
   いちばん新しいものを `insmod` する。
   - 読み込み済みかどうかは `/sys/module/pcan` で見る。`lsmod | grep -q` は `pipefail` + SIGPIPE で誤判定するため。
2. チャンネルごとに、DOWN → CAN-FD の設定 → `txqueuelen 1000` → UP → 状態の表示。

## ビットタイミング

```
bitrate 1000000 sample-point 0.8 sjw 16   dbitrate 5000000 dsample-point 0.82 dsjw 3   restart-ms 100 fd on
```

FOCTIVE のファーム (STM32G4 FDCAN、170 MHz) に合わせている。

| | FOCTIVE のファーム | このスクリプト (PEAK PCIe-FD、80 MHz) |
|---|---|---|
| 名目 1 Mbps | presc 5、tseg1 26、tseg2 7、sjw 7 → サンプルポイント 0.794、SJW 0.21 bit | 80 tq/bit → サンプルポイント 0.8、`sjw 16` (0.2 bit) |
| データ 5 Mbps | presc 1、tseg1 26、tseg2 7、sjw 7 → サンプルポイント 0.794、SJW 0.21 bit | 16 tq/bit → サンプルポイント 0.8125、`dsjw 3` (約 0.19 bit) |

- データ側は 16 tq/bit しか取れず、サンプルポイントは 0.75 か 0.8125 の二択になる。カーネルは「要求値以下でいちばん近い値」を
  選ぶので、0.8 を指定すると 0.75 に落ちる。そのため 0.82 を指定して 0.8125 を得ている。
- 以前の設定 `sample-point 0.65` は mttcan のころの流用で、FOCTIVE と名目のサンプルポイントが 0.14 ずれていた。
- 起動後の確認のしかたは `docs/pcan_socketcan_driver.md` §5。
