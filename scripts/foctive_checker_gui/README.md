# foctive_checker_gui (FOCTIVE Studio)

FOCTIVE をロボット (dora) の外から直接確かめるブラウザ GUI。画面の名前は **FOCTIVE Studio**
(コマンドとフォルダの名前は `foctive_checker_gui`)。tview と同じ位置づけで、dataflow は起動しない。

```bash
cd scripts && uv run foctive_checker_gui can0          # 1 チャンネル
cd scripts && uv run foctive_checker_gui can0 can1     # 複数チャンネルを同時に
# → ブラウザで http://<このマシン>:8780/   (ポートは --port で変更)
```

以前の `dataflow_foctive_control.yaml` + `foctive_web_gui` の役割を移したもの (どちらも廃止)。
「`motor_commands` を出すのは RCM だけ」「ロボット側はモータのパラメータに触らない」ので、
パラメータ・キャリブ・生モード駆動はすべてここで行う。

## 前提

- CAN が UP していること (`bash scripts/can_setup.bash` / `usbcan_setup.bash` / `pcan_setup.bash`)。
- C++ の実行ファイルがビルド済みであること (ノードと一緒にビルドされる):
  `cd src/cpp && mkdir -p build && cd build && cmake .. && make foctive_checker`
- **同じバスを使う dataflow を止めておくこと。** 起動時に 100 ms バスを聞き、フレームが流れていれば
  起動を断る (起動した後に dataflow を立ち上げた場合は検出できない)。
- Python は標準ライブラリだけで動く (`scripts` の環境に追加の依存は無い)。

## 使い方

1. **ノードの指定** — ノード数と各ノードのデバイス ID を入れて「Auto alloc device ID」。指定した ID を全チャンネルに
   問い合わせ、応答のあったチャンネルに割り当てる。問い合わせは Idle を送るので、**そのデバイスはサーボ OFF になる**
   (FOCTIVE は指令への応答しか返さないため、他に手段が無い)。応答の無い ID は「応答なし」として残り、指令は送れない。
2. **操作タブ** — 軸ごとに 1 行の表。左から device ID、mode (プルダウン)、値のセル 6 つ
   (value 1〜3、kp scale、kd scale、accel limit)。打てるセルはモードで決まり、value 1〜3 の意味はセルの上に出る:

   | mode | value 1 | value 2 | value 3 | kp scale | kd scale | accel limit |
   |---|---|---|---|---|---|---|
   | `OFF` | | | | | | |
   | `VOLTAGE` (キャリブ不要) | volt_d | volt_q | vir_ang_freq | | | |
   | `CURRENT` | cur_d | cur_q | | | | |
   | `VELOCITY` (インピーダンス系) | vel | | | ○ | ○ | ○ |
   | `POSITION` (インピーダンス系) | pos | | | ○ | ○ | ○ |
   | `IMPEDANCE` | pos | vel | torq FF | ○ | ○ | |
   | `CASCADE_POS` | pos | | | | | ○ |
   | `CASCADE_VEL` | vel | | | | | ○ |

   行の Send でその軸に送る。Send all は全部の行を表示どおりにまとめて送る。自動送信はしない。
   モードを変えると値は既定値 (0、scale は 1) になり、前のモードで打った値は引き継がない (戻すと復元される)。
   上の赤い「OFF (全軸)」はいつでも全軸 OFF。
3. **パラメータタブ** — 相手は上の「対象軸」で選ぶ。全読み出し、1 行ずつ / 変更分の書き込み、EEPROM 保存、初期値ロード、電気角キャリブ、
   摩擦キャリブ、現在位置の設定。
4. **電流ステップタブ** — ファームの RAM キャプチャ (d 軸 / q 軸のステップ、最大 400 点)。立ち上がり時間・
   オーバーシュートの表示と CSV 保存。

終了は端末で Ctrl-C (全軸 OFF を送ってから終わる)。

## 動作の決まり

- 設定モード (読み出しを含む) と電流ステップは **全軸 OFF のときだけ**、**1 件ずつ**。FOCTIVE は設定フレームを
  サーボ OFF として扱い、処理中は周期送信が止まる。
- 処理中 (キャリブなど) の「OFF」は、処理が終わりしだい送られる。**処理そのものを途中で止めたいときは端末で
  Ctrl-C** (完了待ちを打ち切って全軸 OFF を送り、終了する)。
- 制御モードを切り替えるときは、自動で OFF (Idle) を 50 ms 挟む (FOCTIVE は制御モード同士の直接遷移を無視する)。
- 100 ms 応答の無い軸は、指令を OFF に戻す (復帰した瞬間に前の指令で動き出さないように)。
- ストッパー位置のセット (max / min にセット、cmd=111 / 112) は、ファームのパラメータ `pos_out_mx` / `pos_out_mn` の
  値を現在位置にする。`robot_config` は見ないので、ストッパーの角度は先にパラメータ表で書いておく
  (ボタンには読み出した値が出る。読み出すまで押せない)。
- GUI が落ちても (kill を含む)、実行ファイルは標準入力が閉じたのを見て全軸 OFF を送って終了する。

## 構成

```
ブラウザ ⇄ HTTP/SSE ⇄ __main__.py ⇄ 標準入出力の JSON (1 行 1 メッセージ) ⇄ foctive_checker (C++) ⇄ CAN
```

| | 場所 | 役割 |
|---|---|---|
| GUI | `scripts/foctive_checker_gui/__main__.py`、`foctive_checker_gui.html` | 画面、指令の組み立て、モード切り替え時の OFF 挿入、設定の直列化。共通の GUI ライブラリ `src/python/lib/webgui` と `tools/gui` の uPlot を使う |
| 実行ファイル | `src/cpp/tool/foctive_checker/` | 10 ms 周期の送受信、設定モード、キャプチャ、ノードの問い合わせ。DCM と同じ `FoctiveCanDriver` をリンクする (dora / arrow には依存しない) |

プロトコルはどちらにも書き写していない: CAN のフレームは `FoctiveCanDriver` / `foctive_protocol.hpp`、指令は `AxisRef`、パラメータの
名前・番号・型は `src/data_format/axis_data.json` から生成された `axis_data_format.{hpp,py}` を使う。ファームの
パラメータが増減したら `axis_data.json` を直して再生成するだけでよい。

JSON のメッセージ一覧は `src/cpp/tool/foctive_checker/foctive_checker.md`。実行ファイルの場所は環境変数
`FOCTIVE_CHECKER_BIN` で差し替えられる。

## 確認できている範囲

仮想 CAN (vcan) の上で、通信仕様 (`ref/foctive/README.md`) どおりに応答する代役に対して全操作を確認した
(実行ファイル単体、HTTP 越し、ヘッドレスのブラウザでの画面操作)。**実機の FOCTIVE・実 CAN では未確認。**
