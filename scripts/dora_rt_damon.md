# dora_rt_damon.bash

coordinator と RT の daemon (`dora daemon --rt`) を立ち上げるスクリプト。実機の起動手順の中での位置は
`docs/robot_start.md`、RT の権限 (limits が効いた新しいログインシェルから起動すること) は `docs/rt-enable.md`。

```bash
bash scripts/dora_rt_damon.bash      # 専用の端末で。Ctrl-C で coordinator と daemon が終わる
```

## やっていること

1. `ZENOH_CONFIG` を外す。
2. UP している CAN の状態を表示する。
3. 前回の coordinator / daemon と、残っているノードを止める。
4. `dora coordinator --interface 0.0.0.0` を裏で起動し、2 秒後に `dora daemon --rt` を起動する。

## 理由

### `ZENOH_CONFIG` を外す

全ノードをロボットの中で動かす (分散構成はやめた) ので、dora の既定の zenoh 設定で足りる。
シェルに `ZENOH_CONFIG` が残っていると、RCM との往復 (`latency` の `ctrl_avg`) が約 2 倍 (595 → 1090 us) になり、
GUI の受信の CPU 使用も約 2 倍になる (実測)。比較の全体は `docs/rt_meas.md` §2。

### CAN の状態を表示する

UP している CAN インターフェースが ERROR-PASSIVE / BUS-OFF に落ちていないかを、起動時に表示する。
表示するだけで、起動は止めない。

- 落ちていると `motor_status` が途切れたり全ゼロになったりするが、症状からは電源断・配線・ID の不一致と区別がつかない。
  そのため、ここで先に見つける。
- `ERROR-ACTIVE` なら `CAN canX: OK`、それ以外は `!!! CAN canX: <状態>` と出る。
- 復旧は `bash scripts/pcan_setup.bash <canX> down` のあと上げ直す (エラーカウンタも戻る)。

### 残っているノードを止める

daemon を kill すると、その daemon が起動した C++ ノードは親を失ったまま残る。イベント待ちで止まったまま生き続け、
次の起動の動作を乱す。そこで、`src/cpp/node/*/build/` の実行ファイルを起動前に止める。

Python のノード (`run_node.bash` 経由で起動されたもの、手で起動した dynamic ノード) も同じように残る。
止めているのは `robot_web_gui` だけ。
