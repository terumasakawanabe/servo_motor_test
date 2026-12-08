"""並列リンク足首 (2モータ + クランク + ロッド) の逆運動学 / 順運動学

構造 (Unitree H1/G1 などと同じタイプ):
  すねに 2 つのモータ。それぞれクランク(腕)を回し、ロッドで足の後ろ側を押し引きする。
  足首はユニバーサルジョイント (すね側にピッチ軸、その先にロール軸)。
  2 つのモータを同じ向きに回す -> ピッチ、逆向き -> ロール (近似的には)。

座標系 (すねに固定, 原点 = 足首の十字軸の中心) [mm]
  x: 前, y: 左, z: 上
  pitch + : つま先が上がる
  roll  + : x 軸まわり右ねじ (足裏の左端が上がる)
  motor + : 「つま先を上げる向き」と同じ向きにクランクが回る方向 (y 軸まわり負回転)
            実際のサーボの向きとの違いは legs.py の sign で吸収する

各モータのパラメータ (すべて足首 0,0 / モータ 0deg のときの値):
  axis  : モータ軸(クランク回転中心)の位置。軸の向きは y 軸と平行とする
  crank : axis から見たクランク先端(ロッド上端のボールジョイント)のベクトル
  foot  : ロッド下端(足側のボールジョイント)の位置 (足に固定された点)
ロッド長は 0 姿勢での距離から自動計算する -> 足首 (0,0) のときモータ角は (0,0)。
"""
import math


def _ry(t, v):  # y 軸まわり回転 (右ねじ, t>0 で x が下を向く)
    c, s = math.cos(t), math.sin(t)
    return (c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2])


def _rx(t, v):  # x 軸まわり回転 (右ねじ)
    c, s = math.cos(t), math.sin(t)
    return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def mirror_y(geom):
    """左脚の幾何を y 反転して右脚用にする"""
    return [{k: (v[0], -v[1], v[2]) for k, v in m.items()} for m in geom]


class ParallelAnkle:
    def __init__(self, geom):
        """geom: [motor0, motor1], 各 {"axis": (x,y,z), "crank": (x,y,z), "foot": (x,y,z)}"""
        self.motors = []
        for m in geom:
            axis, crank, foot = m["axis"], m["crank"], m["foot"]
            tip = tuple(a + c for a, c in zip(axis, crank))
            rod = math.dist(foot, tip)
            self.motors.append((axis, crank, foot, rod))

    @staticmethod
    def _foot_point(foot, pitch, roll):
        # すね -> (ピッチ) -> (ロール) -> 足 の順。つま先上げ = y 軸まわり負回転
        return _ry(-pitch, _rx(roll, foot))

    def ik_rad(self, pitch, roll):
        """足首角 [rad] -> モータ角 [rad] のタプル。届かない姿勢なら ValueError"""
        out = []
        for axis, c, foot, rod in self.motors:
            d = _sub(self._foot_point(foot, pitch, roll), axis)
            # |d - Ry(phi) c|^2 = rod^2  ->  P cos(phi) + Q sin(phi) = K
            P = d[0] * c[0] + d[2] * c[2]
            Q = d[0] * c[2] - d[2] * c[0]
            K = (_dot(d, d) + _dot(c, c) - rod * rod) / 2 - d[1] * c[1]
            R = math.hypot(P, Q)
            if R < 1e-9 or abs(K) > R:
                raise ValueError(f"足首 pitch={math.degrees(pitch):.1f} roll={math.degrees(roll):.1f} には届きません")
            base, delta = math.atan2(Q, P), math.acos(K / R)
            # 2 つの解のうち 0 に近い方 (= 組み立てた姿勢に近い方) を採用
            phi = min((base + delta, base - delta),
                      key=lambda a: abs(math.atan2(math.sin(a), math.cos(a))))
            phi = math.atan2(math.sin(phi), math.cos(phi))
            out.append(-phi)  # motor + = つま先上げ方向 = y 軸まわり負回転
        return tuple(out)

    def ik(self, pitch_deg, roll_deg):
        """足首角 [deg] -> (motor0, motor1) [deg]"""
        t = self.ik_rad(math.radians(pitch_deg), math.radians(roll_deg))
        return tuple(math.degrees(a) for a in t)

    def fk(self, m0_deg, m1_deg, guess=(0.0, 0.0), tol=1e-6, max_iter=30):
        """モータ角 [deg] -> (pitch, roll) [deg]。ヤコビアンの逆行列でニュートン法"""
        target = (math.radians(m0_deg), math.radians(m1_deg))
        x = [math.radians(guess[0]), math.radians(guess[1])]
        h = 1e-6
        for _ in range(max_iter):
            f = self.ik_rad(*x)
            e = (f[0] - target[0], f[1] - target[1])
            if max(abs(e[0]), abs(e[1])) < tol:
                # ニュートン法は 1 周ずれた解などにも収束しうる。実機では取りえない角度は失敗扱い
                if max(abs(x[0]), abs(x[1])) > math.pi / 2:
                    raise ValueError("順運動学が ±90deg を超える解に収束 (寸法かモータ角がおかしい)")
                return math.degrees(x[0]), math.degrees(x[1])
            fp = self.ik_rad(x[0] + h, x[1])
            fr = self.ik_rad(x[0], x[1] + h)
            # J = d(motor)/d(pitch, roll)
            a, b = (fp[0] - f[0]) / h, (fr[0] - f[0]) / h
            c, d = (fp[1] - f[1]) / h, (fr[1] - f[1]) / h
            det = a * d - b * c
            if abs(det) < 1e-12:
                raise ValueError("特異姿勢付近で順運動学が解けません")
            x[0] -= (d * e[0] - b * e[1]) / det
            x[1] -= (-c * e[0] + a * e[1]) / det
        raise ValueError("順運動学が収束しません")


# ---------------------------------------------------------------------------
# 寸法 [mm]  ※ 仮の値。実機の CAD から測って書き換える
#   motor0 = 外側(左脚なら +y 側)のモータ, motor1 = 内側のモータ
# ---------------------------------------------------------------------------
LEFT_ANKLE_GEOM = [
    {"axis": (0.0, +25.0, 100.0), "crank": (-30.0, 0.0, 0.0), "foot": (-30.0, +25.0, -15.0)},
    {"axis": (0.0, -25.0, 100.0), "crank": (-30.0, 0.0, 0.0), "foot": (-30.0, -25.0, -15.0)},
]
RIGHT_ANKLE_GEOM = mirror_y(LEFT_ANKLE_GEOM)


if __name__ == "__main__":
    # 実機なしで寸法の確認: 足首角 -> モータ角 -> 足首角 (戻るか)
    ank = ParallelAnkle(LEFT_ANKLE_GEOM)
    print(" pitch   roll | motor0  motor1 | FK pitch  roll")
    for p, r in [(0, 0), (20, 0), (-20, 0), (0, 15), (0, -15), (20, 10), (-30, -10)]:
        m = ank.ik(p, r)
        fp, fr = ank.fk(*m)
        print(f"{p:6.1f} {r:6.1f} | {m[0]:6.1f}  {m[1]:6.1f} | {fp:7.2f} {fr:6.2f}")
