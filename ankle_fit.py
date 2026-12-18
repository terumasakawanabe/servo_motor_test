"""足首の測定データ (モータ角 <-> 足首角) に多項式を当てはめる。機構の寸法や形が分からなくても使える

測定では、モータ角はサーボから正確に (0.03deg 刻みで) 読めるが、足首角はスマホで測るので誤差がある。
なので誤差のある足首角を「モータ角の多項式」で表す向き (順運動学の向き) に最小二乗で当てはめる。
逆運動学 (足首角 -> モータ角) は、この式をニュートン法で逆に解けばよい。
1 次式のときは、ただの 2x2 の行列 + 定数になる。

points: [(out, in, pitch, roll), ...]  外側/内側のモータ角と、そのとき測った足首角 [deg]
"""
import math

SCALE = 100.0  # モータ角を 1/100 にしてから掛け合わせる (3 次の項が大きくなって計算が不安定になるのを防ぐ)
ORDERS = (1, 2, 3)


def terms(a, b, order):
    """モータ角 a, b の order 次までの項 [1, a, b, a^2, ab, b^2, ...] (SCALE で割った値)"""
    a, b = a / SCALE, b / SCALE
    return [a ** (d - j) * b ** j for d in range(order + 1) for j in range(d + 1)]


def evaluate(coef, a, b, order):
    return sum(c * t for c, t in zip(coef, terms(a, b, order)))


def gradient(coef, a, b, order):
    """evaluate の a, b での偏微分 (モータ角 1deg あたりの足首角 [deg])"""
    x, y = a / SCALE, b / SCALE
    ga = gb = 0.0
    for c, (i, j) in zip(coef, ((d - j, j) for d in range(order + 1) for j in range(d + 1))):
        if i:
            ga += c * i * x ** (i - 1) * y ** j
        if j:
            gb += c * j * x ** i * y ** (j - 1)
    return ga / SCALE, gb / SCALE


def _inverse(m):
    """正方行列の逆行列 (ガウス・ジョルダン法)。ほぼ特異なら None"""
    n = len(m)
    tol = 1e-10 * max(abs(v) for row in m for v in row)
    aug = [list(row) + [float(i == j) for j in range(n)] for i, row in enumerate(m)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(aug[r][c]))
        if abs(aug[p][c]) <= tol:
            return None
        aug[c], aug[p] = aug[p], aug[c]
        piv = aug[c][c]
        aug[c] = [v / piv for v in aug[c]]
        for r in range(n):
            if r != c and aug[r][c]:
                f = aug[r][c]
                aug[r] = [v - f * w for v, w in zip(aug[r], aug[c])]
    return [row[n:] for row in aug]


def _rms(xs):
    return math.sqrt(sum(x * x for x in xs) / len(xs))


def fit(points, order):
    """最小二乗で当てはめる。点が足りない / 散らばりが足りない (例: pitch しか動かしていない) ときは None
    返り値: {"pitch": {...}, "roll": {...}}  各 coef=係数, rms/max=誤差, loo=1点抜き検証の誤差 (RMS) [deg]"""
    X = [terms(a, b, order) for a, b, _, _ in points]
    k = len(X[0])
    if len(points) <= k:
        return None
    inv = _inverse([[sum(x[i] * x[j] for x in X) for j in range(k)] for i in range(k)])
    if inv is None:
        return None
    # 各点が自分自身の当てはめにどれだけ効いているか (てこ比)。1 点抜き検証の誤差を計算し直さずに出すのに使う
    lev = [sum(x[i] * inv[i][j] * x[j] for i in range(k) for j in range(k)) for x in X]
    out = {}
    for col, name in ((2, "pitch"), (3, "roll")):
        y = [pt[col] for pt in points]
        xty = [sum(x[i] * v for x, v in zip(X, y)) for i in range(k)]
        coef = [sum(inv[i][j] * xty[j] for j in range(k)) for i in range(k)]
        res = [v - sum(c * t for c, t in zip(coef, x)) for x, v in zip(X, y)]
        loo = [r / (1 - h) if h < 1 - 1e-9 else math.inf for r, h in zip(res, lev)]
        out[name] = {"coef": coef, "rms": _rms(res), "max": max(map(abs, res)), "loo": _rms(loo)}
    return out


def fit_all(points):
    """当てはめられる次数すべて {次数: fit の結果}"""
    fits = {order: fit(points, order) for order in ORDERS}
    return {o: f for o, f in fits.items() if f is not None}


def choose_order(fits):
    """1点抜きの誤差 (pitch と roll の悪い方) が一番よいものの 1 割増し以内で、いちばん低い次数"""
    worst = {o: max(f["pitch"]["loo"], f["roll"]["loo"]) for o, f in fits.items()}
    best = min(worst.values())
    return min(o for o in fits if worst[o] <= best * 1.1)


def report(points, label):
    n = len(points)
    if n == 0:
        print("データがありません")
        return

    def span(i):
        return f"{min(p[i] for p in points):+.1f}~{max(p[i] for p in points):+.1f}"

    print(f"\n=== {label}: {n} 点   足首 pitch {span(2)}, roll {span(3)} / モータ out {span(0)}, in {span(1)} ===")
    print("  式        係数    pitch の誤差 [deg]           roll の誤差 [deg]")
    print("                      RMS /  最大 / 1点抜き        RMS /  最大 / 1点抜き")
    fits = fit_all(points)
    for order in ORDERS:
        k = len(terms(0, 0, order))
        f = fits.get(order)
        if f is None:
            print(f"  {order} 次       {k:3d}    当てはめられない ({k + 1} 点以上、pitch と roll の両方に散らばった点が必要)")
            continue
        cells = "      ".join(f"{f[a]['rms']:5.2f} / {f[a]['max']:5.2f} / {f[a]['loo']:7.2f}"
                              for a in ("pitch", "roll"))
        print(f"  {order} 次{'(行列)' if order == 1 else '      '} {k:3d}    {cells}")
    if not fits:
        return
    print("  ※ 誤差 = スマホで測った足首角 - 式で計算した足首角。「1点抜き」はその点を使わずに当てはめたときの誤差で、")
    print("    測っていない姿勢での誤差の目安。次数を上げても 1点抜き が下がらなければ、それ以上はばらつきを拾っているだけ")
    pick = choose_order(fits)
    loo = max(fits[pick]["pitch"]["loo"], fits[pick]["roll"]["loo"])
    print(f"  -> おすすめ: {pick} 次 (1点抜きの誤差 約 {loo:.2f} deg)。ankle_IK.py の FittedAnkle はこの次数を使う")
    if n < 15:
        print(f"  ※ まだ {n} 点。2 次・3 次の式を信用するには 20 点くらい、端の近くや pitch と roll を両方傾けた点も欲しい")

    if 1 in fits:
        (pc, pa, pb), (rc, ra, rb) = fits[1]["pitch"]["coef"], fits[1]["roll"]["coef"]
        pa, pb, ra, rb = pa / SCALE, pb / SCALE, ra / SCALE, rb / SCALE  # deg あたりの値に戻す
        print("\n  1 次 (行列) の式:")
        print(f"    pitch = {pa:+.4f}*out {pb:+.4f}*in {pc:+.2f}")
        print(f"    roll  = {ra:+.4f}*out {rb:+.4f}*in {rc:+.2f}")
        det = pa * rb - pb * ra
        if abs(det) > 1e-9:
            ia, ib, ic, id_ = rb / det, -pb / det, -ra / det, pa / det
            print("    逆に解くと (逆運動学 = 足首角 -> モータ角):")
            print(f"    out   = {ia:+.4f}*pitch {ib:+.4f}*roll {-(ia * pc + ib * rc):+.2f}")
            print(f"    in    = {ic:+.4f}*pitch {id_:+.4f}*roll {-(ic * pc + id_ * rc):+.2f}")
        print("  ※ 定数 = モータ角 (0, 0) のときの足首角。0 から離れているなら足首モータのオフセットがずれている")
