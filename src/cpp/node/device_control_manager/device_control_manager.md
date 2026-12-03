# device_control_manager

モータとの通信を受け持つ Dora ノード (DCM)。tick ごとに指令を送り、応答を `motor_status` として出す。
IMU の中継 (`raw_imu` → `imu_data`) と、FOCTIVE の設定・キャプチャ要求の実行も行う。

制御則もステートマシンも持たない。`motor_commands` を作るのは RCM で、DCM は届いた指令をそのまま送る。
例外は通信途絶のときだけで、そのあいだは指令を全軸 OFF に置き換える (後述)。

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `tick` | タイマー | 制御周期。mimic 3 ms、rsarm 2 ms、flywheel 1 ms (dataflow YAML で決める) |
| `motor_commands` | `AxisRef[軸数]` | 最新の指令。届いたら保持し、次の tick で送る |
| `raw_imu` | `ImuData` | `imu_node` の出力。届いたらすぐ `imu_data` として出す |
| `settings_request` | `SettingsRequest` | FOCTIVE の設定要求 (後述) |
| `capture_request` | `CaptureRequest` | FOCTIVE の RAM キャプチャ要求 (後述) |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `motor_status` | `AxisAct[軸数]` | 毎 tick |
| `latency` | `LatencyData` | 毎 tick |
| `imu_data` | `ImuData` | `raw_imu` が届いたとき |
| `settings_result` | `SettingsResult` | 設定要求 1 件につき 1 回 |
| `param_dump` | `ParamScalars` | 全パラメータの読み出し・初期値ロードが成功したとき |
| `capture_result` | `CaptureResult` | キャプチャ要求 1 件につき 1 回 |

構造体は `src/data_format/*.json` から生成される (`axis_data_format.hpp` / `sensor_data_format.hpp`)。

## robot_config

`ROBOT_CONFIG` (必須) のファイルから `device.bus` と `device.motor` を読む。

| `transport` | `protocol` | ドライバ |
|-------------|------------|----------|
| `dummy` | (問わない) | `DummyDriver` (ハードなし) |
| `socketcan` | `foctive` | `FoctiveCanDriver` |
| `socketcan` | それ以外 (`moteus`) | `MoteusCanDriver` |

ドライバを足すときは `MotorDriver` (`src/cpp/interface/motor_driver.hpp`) を実装し、`main.cpp` の
`CreateDriver()` に分岐を足す。

## 起動の順序

1. 設定ファイルを読む。
2. `init_dora_node()`
3. メインスレッドを `SCHED_FIFO` (優先度 80) にする。
4. `comm_ch` ごとにドライバを開く。

設定を dora への接続より前に読むのは、設定の誤り (パス、形) で dataflow の起動そのものを失敗させるため。
dora なしで単体起動して設定の読み込みだけを確かめることもできる。

### リアルタイム設定

- CPU の割り当ては dataflow YAML の `cpu_affinity` で行う (dora が全スレッドに適用する)。
- `SCHED_FIFO` は dora が配らない設計なので、ノードが自分で付ける (dora リポジトリの `docs/realtime-tuning.md`)。
- **`SCHED_FIFO` は `init_dora_node()` の後で、メインスレッドにだけ付ける。** 前に付けると dora ランタイム
  (zenoh の送受信ワーカー) も FIFO を引き継ぎ、同じ CPU でメインループと競合する。その結果、起動時のピア接続が
  完了せず、`motor_status` が daemon 中継になって数 ms 遅れる (実測)。
- 権限は `limits.conf` の `rtprio` で与える。`setcap` は使わない (secure-exec になるため)。手順は `docs/rt-enable.md`。

## 1 tick の流れ

1. **送信。** 全チャンネルに先に送る (バスの往復を重ねるため)。新しい指令があれば指令を、無ければ問い合わせを送る。
2. **受信。** 締め切りは全チャンネル共通で tick の先頭から 2 ms。ただし各チャンネルに最低 1 ms は与える。
   ドライバは全軸の応答が揃うとすぐ戻るので、正常なときの所要時間は 1 チャンネルの場合と変わらない。
   応答しない軸があるときだけ、最悪で約 2 + (チャンネル数 − 1) ms まで延びる。
3. **通信途絶の判定** (次節)。
4. `latency` と `motor_status` を出す。

### 指令の再送 (moteus)

moteus は `watchdog_timeout` (既定 100 ms) のあいだ指令フレームが来ないと `kPositionTimeout` で止まる。
そこで moteus では、一度でも指令を受けたら、以後は毎 tick 最新の指令を送り直す。

- 指令を出す側は、値が変わったときに送るだけでよい。
- 指令の経路が一瞬途切れても (WiFi 越しなど) モータは止まらない。
- moteus の指令フレームは問い合わせを兼ねるので、`motor_status` は変わらず流れる。

FOCTIVE では DCM は再送しない (新しい指令が届いた tick だけ指令を送り、他は問い合わせを送る)。
ただし FOCTIVE には問い合わせ専用のフレームが無いので、ドライバ (`FoctiveCanDriver::SendQueries`) が直前の指令フレームを
送り直して応答を得る (まだ指令を送っていなければ OFF)。バスの上では、どちらのプロトコルでも直前の指令が毎 tick 流れる。

## 通信途絶の判定

応答の無かった軸には、ドライバが `fault = 255` (`MotorDriver::kFaultNoResponse`) を立てて返す。
DCM はこれを軸ごとに数え、次のように扱う。

| 連続して無応答の回数 | `motor_status` に出すもの |
|----------------------|---------------------------|
| `kNoResponseTicks` (33) 未満 | 直前の正常値 (fault は立てない) |
| 33 以上 | `fault = 255` |

**全軸が 33 以上になったら「バス途絶」** とみなす (モータの電源断、断線、ERROR-PASSIVE)。
33 は tick の回数で、3 ms 周期なら約 100 ms にあたる。

- **閾値を置く理由:** 1〜数 tick の取りこぼし (2 ms の受信窓に間に合わなかった等) は正常な運転でも起きる。
  RCM は `fault = 255` を見た瞬間に OFF へ落とすので、1 回で立てると READY / RUN の最中に誤って止まる。
- **途絶中は指令を全軸 OFF に置き換える。** 保持している指令も、途絶中に届いた指令も OFF にする。
  電源が戻ったときの最初のフレームを必ず OFF にするためで、RUN 中の速度指令を持ったまま復帰すると暴走する。
- **上位への伝わり方:** `fault = 255` が `motor_status` に載るので、RCM が OFF に遷移し、GUI にも OFF が出る。
- **復帰:** 全軸が応答すると途絶を解く。指令は、新しい `motor_commands` が届くまで OFF のまま。

`AxisAct.silent_ticks` には、軸ごとの無応答の**累積**回数を載せる (255 で止まる)。観測用で、安全の判定には使わない。
連続回数ではなく累積にしているのは、1〜2 tick の散発的な取りこぼしが表示に映らないため。
「増えているか」「どの軸か」を `data_viewer` で見る。

## 複数チャンネル

ドライバは 1 インスタンスが 1 本のバスを持つ。DCM は `device.bus.comm_ch` の要素ごとにドライバを作り、
各軸を自分の `comm_ch` (番号) のドライバに割り当てる。`motor_status` は `device.motor.axes` の順に組み直す。

ドライバは、最初に渡された軸の並びで内部の表 (待つ ID、直前のフレーム) を決める。
そのため、各ドライバには毎回同じ並びを渡す必要がある (`ChannelBundle::axes`)。

## IMU の中継

`raw_imu` は、受け取ってすぐコピーし、自前のバッファから `imu_data` として送る。
受信した Arrow 配列をそのまま出力に戻すと、受け側に長さだけ正しい全ゼロのデータが届く
(経緯は `src/cpp/lib/dora_helpers.md`「`ForwardOutput` は使わない」)。

## 計測 (`latency`)

| フィールド | 測っている区間 | 集計 |
|------------|----------------|------|
| `can_avg_us` / `can_max_us` | tick の先頭から、送信・受信・途絶判定の終わりまで | 起動からの累積 |
| `ctrl_avg_us` / `ctrl_max_us` | `motor_status` を送ってから、次の `motor_commands` が届くまで | 起動からの累積 |
| `send_avg_us` / `send_max_us` | `motor_status` の `send_output` の呼び出しから戻りまで | 直前の 1 秒間 |

`send_*` は、RCM 側で見える遅延の跳ねが送信側で起きているのか、経路・受信側で起きているのかを切り分けるためのもの。
測り方の全体と、これまでに分かったことは `docs/rt_meas.md`。

## ログ

- `recv motor_commands: states=[...]` — 指令が届いていることの確認用で、「送ったのに動かない」ときに見る。
  各軸の `motor_state` が変わったときだけ出す。`ref_val` は STOP / READY のあいだ毎 tick わずかに変わるので、
  指令全体を比べると毎 tick 出てしまう。
- `CAN bus lost ...` / `CAN bus recovered ...` — 通信途絶の開始と復帰。

## 設定・キャプチャ要求 (FOCTIVE)

どちらもサーボ OFF が前提で、**処理が終わるまで制御ループは止まる**。moteus とダミーのドライバは対応せず、`ok = 0` を返す。

普段の設定作業は dora の外の `scripts/foctive_checker_gui` で行う。dataflow でこの口をつないでいるのは
`dataflow_flywheel_sysid.yaml` (`flywheel_sysid` → `settings_request`) だけ。

| `cmd` | 内容 | 待ち時間 | 応答 |
|-------|------|----------|------|
| 1 | 電気角キャリブ (モータが回る)。`value` に `volt_d` (float のビット) | 30 s | `value` = 完了時の機械角 |
| 3 | 摩擦キャリブ (無負荷・自由回転で約 40 秒) | 60 s | 推定値は載らない。完了後に 102 で読み直す |
| 100 | 全パラメータを EEPROM に保存 | 200 ms | |
| 101 | 全パラメータを初期値に戻す | 100 ms | `param_dump` に初期値 |
| 102 | 全パラメータの読み出し | 100 ms | `param_dump` |
| 103 | パラメータ 1 個の書き込み | 10 ms | `value` = 書いた後、`old_value` = 書く前 |
| 104 | パラメータ 1 個の読み出し | 10 ms | `value` |
| 110 | 現在位置を `value` (float のビット) として設定 | 50 ms | `value` = 適用したオフセット |
| 111 / 112 | 現在位置を `pos_out_mx` / `pos_out_mn` (上端 / 下端のストッパー) として設定 | 50 ms | `value` = 適用したオフセット |

- **電気角キャリブの待ち時間:** 所要時間は (1500 + 4000 × 極対数) サンプル ÷ 12.5 kHz。バーニアが有効なら
  さらに 4000 × 極対数サンプル (ファームの `elecangle_calib.cc`)。極対数 14 + バーニアで約 9.1 秒かかるので、
  10 秒では足りず 30 秒待つ。
- **摩擦キャリブの待ち時間:** ファームに打ち切りが無く、動き出しの探索しだいで延びるので長めに待つ。

**RAM キャプチャ** (`capture_request`): 電流ステップを掛けて実測電流を記録し、全点を読み出して `capture_result` で返す
(待ち時間 2 s)。400 点なら記録が 10 ms、読み出しが約 30 往復。終わると、失敗した場合も含めてドライバが Idle を送り、
その軸はサーボ OFF になる。DCM も保持している指令をその軸だけ OFF に揃える。

## 終了

Stop イベントを受けるか、すべての入力が閉じたら、全軸に OFF を送って終わる。

## 関連文書

- `docs/rt-enable.md` — リアルタイム権限とカーネル
- `docs/rt_meas.md` — 遅延とジッタの測り方
- `src/cpp/node/robot_control_manager/README.md` — `motor_commands` を作る側
- `robot_config/README.md` — `device.bus` / `device.motor` のキー
