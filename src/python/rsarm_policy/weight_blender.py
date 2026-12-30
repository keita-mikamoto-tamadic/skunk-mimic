"""方策の計画を持ち、作り直しのつなぎ目を、重みを少しずつ変えながら混ぜる (numpy だけ。dora も通信も知らない)。

方式は rsarm_policy.md「計画のつなぎ目をならす」「計画の出だしを固定する」、経緯と測定は docs/weight_blender.md。
単体テスト: python weight_blender.py
"""

import numpy as np


class WeightBlender:
    """いまの計画。計画の i 番目は、問い合わせた tick + i に送る行動。"""

    def __init__(self, blend: int = 0):
        self.blend = blend      # 混ぜるステップ数 (0 = 混ぜない)
        self.reset()

    def reset(self):
        self._plan = None       # いまの tick 以降の行動 (混ぜた後)
        self._tick = 0          # _plan[0] を送る tick

    @property
    def started(self) -> bool:
        """計画が一度でも届いた。"""
        return self._plan is not None

    def ahead(self, tick: int, count: int):
        """いまの計画の tick から count ステップぶんの行動 (count, 成分の数)。足りなければ None。"""
        if self._plan is None or tick < self._tick or tick - self._tick + count > len(self._plan):
            return None
        return self._plan[tick - self._tick:tick - self._tick + count].copy()

    def update(self, tick: int, plan_tick: int, plan: np.ndarray, fixed: int = 0):
        """tick に届いた、plan_tick の観測からの計画 (steps, 成分の数) に入れ替える。
        fixed: その計画の先頭の何ステップが、いまの計画と同じ値になるよう作られたか (0 = 自由に作った計画)。"""
        if fixed and tick - plan_tick <= fixed:             # 同じ値の区間のうちに届いた: 混ぜずに乗り換える
            if self.blend and 2 <= fixed < len(plan):
                # 方策は固定した区間の直後で 1 mm ほど飛ぶ。直前の速さのまま続く位置との差を、blend + 1 ステップかけて消す
                plan = plan.copy()
                jump = plan[fixed] - (2 * plan[fixed - 1] - plan[fixed - 2])
                plan[fixed:] -= jump * np.clip(1 - np.arange(len(plan) - fixed) / (self.blend + 1), 0, 1)[:, None]
            new = plan[tick - plan_tick:]
        elif self._plan is not None and self.blend:
            new = plan[tick - plan_tick:]                   # 遅れたぶんの先頭は捨てる
            old = self._plan[tick - self._tick:]            # 古い計画の、同じ tick からの残り
            m = min(self.blend, len(old), len(new))
            w = ((np.arange(m) + 1) / (m + 1))[:, None]     # 段差を m + 1 等分する重み
            new = new.copy()
            new[:m] = (1 - w) * old[:m] + w * new[:m]
        else:
            new = plan[tick - plan_tick:]
        self._plan, self._tick = new, tick

    def action(self, tick: int):
        """tick に送る行動。計画が無い、または尽きたら None。"""
        if self._plan is None or not 0 <= tick - self._tick < len(self._plan):
            return None
        return self._plan[tick - self._tick]


def _selftest():
    rng = np.random.default_rng(0)
    plans = [rng.normal(size=(20, 2)).astype(np.float32) for _ in range(4)]

    # blend = 0: 今までの添字の取り方 (plan[tick - plan_tick]) と同じ値
    b = WeightBlender(0)
    assert not b.started and b.action(0) is None
    plan = plan_tick = None
    for tick in range(40):
        if tick % 8 == 2:                                   # 8 ステップごとの問い合わせが 2 ステップ遅れて届く
            plan_tick, plan = tick - 2, plans[tick // 8 % 4]
            b.update(tick, plan_tick, plan)
        if plan is not None:
            assert np.array_equal(b.action(tick), plan[tick - plan_tick])

    # 重み: 届いた tick から k / 7 (k = 1..6)、そのあとは新しい計画そのもの
    b = WeightBlender(6)
    old, new = np.zeros((20, 2), np.float32), np.ones((20, 2), np.float32)
    b.update(2, 0, old)
    b.update(10, 8, new)
    got = np.array([b.action(t)[0] for t in range(10, 18)])
    assert np.allclose(got, [1 / 7, 2 / 7, 3 / 7, 4 / 7, 5 / 7, 6 / 7, 1, 1]), got
    assert b.action(9) is None                                     # 届く前の tick は、もう持っていない
    assert b.action(27) is not None and b.action(28) is None       # 新しい計画は tick 8..27 のぶん

    # 混ぜた結果が次の古い計画になる (2 回続けて入れ替えても、段差は等分された増分だけ)
    b = WeightBlender(6)
    b.update(0, 0, np.zeros((20, 1), np.float32))
    seq = []
    for t in range(8, 17):
        if t in (8, 10):
            b.update(t, t, np.full((20, 1), 7.0 if t == 8 else 14.0, np.float32))
        seq.append(b.action(t)[0])
    seq = np.array(seq)
    assert np.all(np.diff(seq) >= 0) and np.diff(seq).max() <= 3.0 + 1e-6, seq

    # 重なりが blend より短い: 重なったぶんだけ混ぜる
    b = WeightBlender(6)
    b.update(0, 0, np.zeros((10, 1), np.float32))
    b.update(8, 8, np.ones((20, 1), np.float32))            # 古い計画の残りは tick 8, 9 の 2 つ
    assert np.allclose([b.action(t)[0] for t in range(8, 12)], [1 / 3, 2 / 3, 1, 1])

    # 古い計画が尽きてから届いた: 混ぜない。届いた計画が遅れより短い: 送るものが無い
    b = WeightBlender(6)
    b.update(0, 0, np.zeros((4, 1), np.float32))
    assert b.action(4) is None
    b.update(9, 8, np.ones((20, 1), np.float32))
    assert b.action(9)[0] == 1.0
    b.update(40, 8, np.ones((20, 1), np.float32))
    assert b.started and b.action(40) is None

    # 出だしを固定した計画 (fixed): 固定した区間のうちに届けば混ぜない。それより遅れたら今までどおり混ぜる
    b = WeightBlender(6)
    old = np.arange(20, dtype=np.float32)[:, None]
    b.update(0, 0, old)
    assert b.ahead(7, 9)[:, 0].tolist() == list(range(7, 16)) and b.ahead(12, 9) is None
    new = np.concatenate([old[8:16], np.full((12, 1), 100.0, np.float32)])     # tick 8..15 は古い計画と同じ値
    b.update(10, 8, new, fixed=8)
    # 固定した区間の直後の段差 (100 − 16 = 84) は 7 ステップかけて消す: tick 16 は速さが続く位置、tick 23 から計画そのもの
    assert np.allclose([b.action(t)[0] for t in range(10, 18)], [10, 11, 12, 13, 14, 15, 16, 100 - 84 * 6 / 7])
    assert np.allclose([b.action(t)[0] for t in (22, 23, 27)], [100 - 84 / 7, 100, 100])
    assert b.ahead(9, 1) is None                                               # 届く前の tick はもう持っていない
    b = WeightBlender(0)                                                       # 混ぜない設定なら段差もそのまま
    b.update(0, 0, old)
    b.update(10, 8, new, fixed=8)
    assert [b.action(t)[0] for t in range(14, 18)] == [14, 15, 100, 100]
    b = WeightBlender(6)
    b.update(0, 0, old)
    b.update(11, 8, new, fixed=2)                                              # 3 ステップ遅れ > 2: 混ぜる
    assert np.allclose([b.action(t)[0] for t in range(16, 18)], [16 + (100 - 16) * 6 / 7, 100])
    b = WeightBlender(0)
    assert b.ahead(0, 1) is None

    # 入力の配列は書き換えない
    old, new = np.zeros((20, 2), np.float32), np.ones((20, 2), np.float32)
    b = WeightBlender(6)
    b.update(0, 0, old)
    b.update(8, 8, new)
    assert not old.any() and new.all()
    print("weight_blender: OK")


if __name__ == "__main__":
    _selftest()
