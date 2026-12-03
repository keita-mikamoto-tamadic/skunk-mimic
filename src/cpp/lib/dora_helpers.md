# dora_helpers

dora の C++ ノードで、構造体のバイト列を Arrow (`UInt8Array`) として送受信するヘルパー (`dora_helpers.hpp`、ヘッダのみ)。
ノード間のメッセージはすべて「生成された構造体のバイト列」なので、どのノードもこれを使う。

## 関数

| 関数 | コピー | 内容 |
|------|--------|------|
| `ZeroCopySendStruct` / `ZeroCopySendStructArray` | なし | 手元のメモリを Arrow バッファとして包んで送る |
| `SendStruct` / `SendStructArray` / `SendValue` | あり | Arrow のバッファへコピーして送る。`SendValue` は 1 バイトの値 (状態など) |
| `ReceiveStructArray(arr, count)` | あり | `count` 個ぶんをコピーして返す。**長さが足りないとゼロ埋めの配列を返す** |
| `ReceiveStructArrayExact(arr, count)` | あり | 長さが `count` 個ぶんと厳密に一致しなければ `nullopt` |
| `ReceiveValue<T>(arr)` | あり | 先頭の 1 バイトを `T` として返す。スカラ (enum など) 用 |
| `ZeroCopyReceiveStruct` / `ZeroCopyReceiveStructArray` | なし | 受信バッファを直接参照する。`arr` が生きている間だけ使える。**長さは見ない** |
| `ForwardOutput` | — | **使用禁止** (下記) |

## 落とし穴

### `ForwardOutput` は使わない

受信したイベントの Arrow 配列を、そのまま `send_arrow_output` に戻して別の出力へ転送する関数。
これは dora の C++ API が想定していない使い方で、1.0.0-rc1 (fd1f050b) では、受け側に**長さだけ正しい全ゼロのデータ**が届く。
以前の DCM の IMU 中継で実際に起きた。

- 仕組みは特定できていない。#2149 で export が copy から borrow に変わった影響が疑わしいが、確定はしていない。
  rc.4 にも、この経路を直すコミットは無い。
- dora が想定している形は「受信 → 読み取り / コピー → 破棄」。中継が要るときは、`ReceiveStructArray` で
  すぐコピーしてから `ZeroCopySendStruct(Array)` で送り直す。

### 安全に関わる入力は `ReceiveStructArrayExact` で受ける

`ReceiveStructArray` は、長さが足りないとゼロ埋めの配列を返す。ゼロは「位置 0・フォルト 0 の実測」や
「`motor_state` が OFF の指令」に見えてしまう。安全に関わる入力では `ReceiveStructArrayExact` を使い、
長さの合わないメッセージは捨てる。軸数の違う config を読んだノード同士をつないだ場合も、これで分かる。

### `ReceiveValue` はスカラ専用

`ReceiveValue<T>` は先頭の 1 バイトを `T` に変換するだけである。C++20 の括弧による集成体の初期化のせいで、
`T` に構造体を渡してもコンパイルが通ってしまい、先頭のバイト以外がゼロの構造体が返る。
構造体は `ReceiveStructArray(Exact)` か `ZeroCopyReceiveStruct` で受ける。

### `ZeroCopyReceiveStruct` を使う前に長さを確かめる

長さを見ずにポインタを読み替えるだけなので、短いメッセージを渡すとバッファの外を読む。
呼ぶ側で `arr->length() == sizeof(T)` を確かめる (例: `rsarm_controller` の `IsOne<T>()`)。

### 入力の中身を使わないときは、自分で `release` を呼ぶ

Arrow C Data Interface の決まりで、受け取った配列とスキーマを解放する責任は受け取った側にある。
`arrow::ImportArray` を呼べば所有権ごと引き取られるが、中身を使わない入力 (タイマーの tick など) を import せずに
捨てると、イベントごとに漏れる。`imu_node` で約 190 B / イベント (333 Hz で毎分約 3.7 MB) の漏れとして見つかった。
import しないなら `c_array.release` / `c_schema.release` を直接呼ぶ。
