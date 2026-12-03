# calc_lqr_gain

A / B 行列 (`scripts/calc_ab_matrix` の出力) から LQR ゲインを計算し、`lqrGain.csv` に書く。

```bash
cd scripts && uv sync
uv run calc_lqr_gain/main.py                 # 3dof (既定)
uv run calc_lqr_gain/main.py --model 2dof
```

## 流れ

1. `calc_ab_matrix` の対応するスクリプトを実行して、A / B の CSV を作り直す。
2. A、B を読み、開ループの固有値と可制御性行列のランクを表示する。
3. 連続時間のリカッチ方程式を解き、K = R⁻¹ Bᵀ P を求める。
4. 閉ループ (A − BK) の固有値と、安定かどうか (OK / NG) を表示する。
5. K を `lqrGain.csv` に書く (入力の数だけの行 × 状態の数だけの列)。

## モデルと重み

| `--model` | 状態 | 入力 | 読む CSV | Q (対角) | R (対角) |
|-----------|------|------|----------|----------|----------|
| `2dof` | [ṡ, φ, φ̇] | T_φ | `A.csv`、`B.csv` | 50、0.01、10 | 10 |
| `3dof` (既定) | [ṡ, φ, φ̇, α̇] | T_φ、T_α | `A_3dof.csv`、`B_3dof.csv` | 300、0.01、15、40 | 50、50 |

`--model` が決めるのは、実行するスクリプトと読む CSV。Q と R は、読んだ A、B の大きさ (3 状態 1 入力 / 4 状態 2 入力) で選ぶ。
それ以外の大きさはエラーで終わる。

モデルの定義 (座標、状態、入力) は `scripts/calc_ab_matrix/README.md`。

## 使う側

`stabilizer` の LQR コントローラ (`src/cpp/node/stabilizer/lqr_controller.cpp`) が `scripts/calc_lqr_gain/lqrGain.csv` を読む。
読むのは 1 行目の先頭 3 つの値。
リポジトリに入っている `lqrGain.csv` は `--model 2dof` の結果 (1 行 3 列)。
