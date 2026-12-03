# dualsense_map — DualSense のボタン・軸を物理名で引く

DualSense (PS5) の joystick API (`/dev/input/jsN`) のボタン番号・軸番号を、HID ドライバに依らず物理的な名前
(`cross`、`L1`、`RX` …) で引けるようにする。標準ライブラリだけで動く。
`dualsense_input` (dora ノード) と `scripts/dualsense_monitor` が使う。

## なぜ要るか

同じ DualSense でも、掴む HID ドライバで js の番号が変わる。

| ドライバ | キーコードの振り方 | js のボタン番号 |
|----------|--------------------|-----------------|
| `hid-generic` (ロボットの JetPack RT カーネル。`CONFIG_HID_PLAYSTATION` 無し) | 意味を知らないので、HID usage の並び順に `BTN_GAMEPAD` (0x130) + n を機械的に振る | □0 ×1 ○2 △3 L1 4 R1 5 L2 6 R2 7 Create 8 Options 9 L3 10 R3 11 PS 12 (= usage − 1) |
| `hid_playstation` (一般的なデスクトップ Linux) | 物理的な意味どおり (× = `BTN_SOUTH`、○ = `BTN_EAST`、□ = `BTN_WEST` …) | ×0 ○1 △2 □3 L1 4 R1 5 L2 6 R2 7 Create 8 Options 9 PS 10 L3 11 R3 12 |

キーコードの名前だけでは区別できない。`BTN_SOUTH` は、`hid-generic` では □、`hid_playstation` では × を指す。

`hid-generic` の番号の実測と、ロボットのカーネルに専用ドライバが無い経緯は `scripts/dualsense_monitor/README.md`。

## 解決の手順

1. **どのドライバかを決める** (scheme = `generic` / `playstation`)。
   - 環境変数 `DUALSENSE_SCHEME=generic|playstation` があればそれに従う。
   - sysfs の `/sys/class/input/jsN/device/device/driver` の実体名 (`playstation` / `hid-generic`) を見る。
   - 読めなければ `JSIOCGBTNMAP` の中身で推定する。`BTN_C` (0x132) があれば generic、
     `BTN_THUMBR` (0x13e) があって `BTN_C` が無ければ playstation。どちらでもなければロボットの既定 (generic)。
2. **ボタン:** ドライバごとの {キーコード → 物理名} の表を `JSIOCGBTNMAP` (js 番号 → キーコード) に当てて、
   {物理名 → js 番号} を得る。generic は、キーコードの基点 (`BTN_GAMEPAD` / `BTN_JOYSTICK`) に依らないよう、
   番号順 (= usage 順) で引く。
3. **軸:** ドライバごとの {ABS コード → 役割} の表を `JSIOCGAXMAP` に当てる。

`ioctl` が使えないとき (js でないデバイスなど) は、`hid-generic` の番号を既定として使う (`default_generic()`)。
どうやって決めたかは `DualSenseMap.reason` に入り、`describe()` で表示できる。

## 軸の割り当て

左スティックは両ドライバとも `ABS_X` / `ABS_Y` (js 0 / 1)。右スティックとトリガは割り当てが違う。

| ドライバ | 右スティック | L2 / R2 | js の番号 |
|----------|--------------|---------|-----------|
| `hid-generic` | HID usage Z / Rz (ディスクリプタの並びそのまま) | Rx / Ry | 右スティック 2 / 5、L2 3、R2 4 |
| `hid_playstation` | `ABS_RX` / `ABS_RY` (意味どおり) | `ABS_Z` / `ABS_RZ` | 右スティック 3 / 4、L2 2、R2 5 |

joydev は ABS コードの昇順に js の軸番号を振るので、どちらも js 0..7 = X Y Z RX RY RZ HAT0X HAT0Y になる。
