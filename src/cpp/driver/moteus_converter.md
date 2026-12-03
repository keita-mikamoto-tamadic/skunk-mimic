# moteus_converter

`AxisRef` を moteus の CAN-FD フレームに、応答を `AxisAct` に変換する (`MoteusConverter`)。`MoteusCanDriver` が使う。
フレームの組み立て自体は mjbots の `moteus_protocol.h` (`src/cpp/lib/vendor/mjbots/`) に任せている。

## 単位と向き

上位は rad / rad/s / Nm、moteus は回転数 (rev) で話す。

| | 変換 |
|---|---|
| 指令の位置・速度 (`ref_val`) | ÷ 2π × `motdir` |
| `velocity_limit` / `accel_limit` | ÷ 2π |
| トルク指令 (`TORQUE` の `ref_val`) | × `motdir` (Nm のまま) |
| 応答の位置・速度 | × 2π × `motdir` |
| 応答のトルク | そのまま |

応答の `fault` は `AxisAct.fault` に、moteus の Mode は `AxisAct.mode` に入れる (11 = PositionTimeout など)。

## MotorState と moteus のコマンド

| `motor_state` | moteus | 中身 |
|---------------|--------|------|
| `SET_POSITION` | OutputExact | エンコーダ位置を `ref_val` にセットする (サーボ OFF のときだけ使う) |
| `OFF` | StopMode | 電流を切る |
| `STOP` | PositionMode | 位置 = NaN (現在位置を保持してブレーキ)、速度 0 |
| `POSITION` | PositionMode | 位置 = `ref_val`、速度 0。`velocity_limit` / `accel_limit` を付ける |
| `VELOCITY` | PositionMode | 位置 = NaN、速度 = `ref_val`。`velocity_limit` / `accel_limit` を付ける |
| `TORQUE` | PositionMode | kp = kd = 0、`feedforward_torque` = `ref_val` |
| それ以外 (`CURRENT` / `VOLTAGE` / `POSITION_PD` / `CASCADE_*` / `PURE_IMPEDANCE`) | StopMode | moteus は対応しない。誤って送られても動かさない |

- PositionMode では `kp_scale` / `kd_scale` (`AxisRef.kv_scale`) と `maximum_torque` (`torque_limit`) も送る。
- どのフレームにも Query (fault は int8) を付けるので、指令フレームが問い合わせを兼ねる。
  指令なしの問い合わせだけのフレームも作れる。
- arbitration ID は `0x8000 | device_id` (0x8000 = 応答を要求するビット)。

## Format — どのレジスタを送るか

PositionMode の `Format` は「どのレジスタを実際にフレームへ載せるか」を決める。既定では、位置と速度以外はすべて
`kIgnore` (送らない) である。

moteus 側のコマンドレジスタは sticky で、前回書いた値が残る。つまり、送らないレジスタは「既定値になる」のではなく
「前回の値のまま」になる。`cmd` に値を代入しただけで `Format` を指定しないと、次のことが起きる。

- RCM が計算した velocity / accel / torque のリミットが一切効かない。
- `TORQUE` で書いた `feedforward_torque` が、`POSITION` に戻っても残る。

そのため、**`cmd` に値を入れるレジスタは、必ず `Format` で解像度を指定する。** 今は `feedforward_torque`、
`kp_scale`、`kd_scale`、`maximum_torque`、`velocity_limit`、`accel_limit` を float で送っている
(`kp_scale` を float にしているのは、kp = 0 を正確に送るため)。

`stop_position` と `watchdog_timeout` は、どのモードでも NaN のままで一度も書かない。送らなくてもサーボの既定と
同じなので、フレームを短く保つために `kIgnore` のままにしている。ウォッチドッグは moteus の
`servo.default_timeout_s` (100 ms) が効く。
