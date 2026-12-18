"""並列リンク足首の逆運動学 (足首角 -> モータ角) / 順運動学 (モータ角 -> 足首角)

機構の寸法や形は使わず、実測 (legs.py ankle_meas) に当てはめた式で変換する。
  測定点 (out, in, pitch, roll) に ankle_fit.py で「足首角 = モータ角の多項式」を当てはめる
  順運動学: その式をそのまま計算
  逆運動学: 足首角が近い測定点のモータ角から始めて、式をニュートン法で逆に解く
次数は 1点抜きの誤差で自動で選ぶ (ankle_fit.choose_order)。測った範囲から大きく外れる姿勢は ValueError。

角度の約束:
  pitch + : つま先が上がる
  roll  + : 足裏の左端が上がる
  モータ角 は legs.py の SERVOS 表の向き/オフセットで換算した角度 (out = 外側, in = 内側のモータ)
"""
import ankle_fit


class FittedAnkle:
    MOTOR_MARGIN = 10.0  # 逆運動学の答えが、測ったモータ角の範囲からこれ以上外れたら失敗にする [deg]

    def __init__(self, points, order=None):
        """points: [(out, in, pitch, roll), ...] [deg]。order を省略すると 1点抜きの誤差で選ぶ
        点が足りない / pitch と roll の両方に散らばっていないときは ValueError"""
        self.points = list(points)
        fits = ankle_fit.fit_all(self.points)
        if order is None and fits:
            order = ankle_fit.choose_order(fits)
        if order not in fits:
            raise ValueError(f"{len(self.points)} 点では式を当てはめられません "
                             "(10 点以上、pitch だけ / roll だけ / 両方 を混ぜて測る)")
        self.order = order
        self.fit = fits[order]
        self.pc, self.rc = self.fit["pitch"]["coef"], self.fit["roll"]["coef"]
        outs, ins = [p[0] for p in self.points], [p[1] for p in self.points]
        self.motor_range = ((min(outs), max(outs)), (min(ins), max(ins)))

    def describe(self):
        f = self.fit
        return (f"実測 {len(self.points)} 点の {self.order} 次式 "
                f"(1点抜きの誤差 pitch {f['pitch']['loo']:.1f} / roll {f['roll']['loo']:.1f} deg)")

    def fk(self, m_out, m_in):
        """モータ角 [deg] -> (pitch, roll) [deg]"""
        o = self.order
        return ankle_fit.evaluate(self.pc, m_out, m_in, o), ankle_fit.evaluate(self.rc, m_out, m_in, o)

    def ik(self, pitch, roll, tol=1e-4, max_iter=50):
        """足首角 [deg] -> (out, in) モータ角 [deg]。測った範囲から外れる / 解けないときは ValueError"""
        o = self.order
        # 足首角がいちばん近い測定点のモータ角から始める (式が曲がっていても、そこからなら正しい解に向かう)
        a, b = min(self.points, key=lambda pt: (pt[2] - pitch) ** 2 + (pt[3] - roll) ** 2)[:2]
        for _ in range(max_iter):
            ep, er = self.fk(a, b)
            ep, er = ep - pitch, er - roll
            if abs(ep) < tol and abs(er) < tol:
                break
            (pa, pb), (ra, rb) = ankle_fit.gradient(self.pc, a, b, o), ankle_fit.gradient(self.rc, a, b, o)
            det = pa * rb - pb * ra
            if abs(det) < 1e-9:
                raise ValueError(f"足首 pitch={pitch:.1f} roll={roll:.1f}: 式が特異で解けません")
            da, db = (rb * ep - pb * er) / det, (-ra * ep + pa * er) / det
            step = max(abs(da), abs(db))
            if step > 20.0:  # 1 回に大きく飛ばない
                da, db = da * 20.0 / step, db * 20.0 / step
            a, b = a - da, b - db
        else:
            raise ValueError(f"足首 pitch={pitch:.1f} roll={roll:.1f}: 逆運動学が収束しません")
        for v, (lo, hi), name in ((a, self.motor_range[0], "out"), (b, self.motor_range[1], "in")):
            if not lo - self.MOTOR_MARGIN <= v <= hi + self.MOTOR_MARGIN:
                raise ValueError(f"足首 pitch={pitch:.1f} roll={roll:.1f}: モータ {name} = {v:.1f}deg は"
                                 f"測った範囲 ({lo:.0f}~{hi:.0f}) から外れます")
        return a, b
