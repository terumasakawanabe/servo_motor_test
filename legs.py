"""人型ロボット下半身 13 軸 テスト用スクリプト (足首は並列リンク)

使い方 (必ずロボットを吊るす/台に載せた状態で):
  python legs.py scan            つながっているサーボの ID を探す
  python legs.py calib           手で直立姿勢にして offset を測る
  python legs.py check           サーボを 1 個ずつ +10deg 動かして ID と向きを確認
  python legs.py ankle           足首だけ: ピッチ/ロールを逆運動学で動かして確認
  python legs.py squat           ホーム姿勢 -> 屈伸 -> ホーム -> 脱力
  オプション: --port COM5  --baud 1250000  --amp 15 (屈伸の深さ[deg])  --keep (終了時に脱力しない)

2 つの層に分けている:
  関節空間 (pose)   : hip_pitch, knee, ankle_pitch, ankle_roll ... 人が考える角度
  サーボ空間 (servo): 実際の 13 個のモータの角度
  足首以外は 関節角 = モータ角。足首は ankle_IK.py の逆運動学で 2 モータ角に変換する。

関節角の向きの約束:
  hip_pitch  + : 太ももが前に上がる
  knee       + : 膝が曲がる
  ankle_pitch+ : つま先が上がる
  ankle_roll + : 足裏の左端が上がる
  hip_roll   + : ロボットから見て右に倒れる方向
  yaw  系    + : 上から見て左回り
足首モータの + は「つま先を上げる向きにクランクが回る方向」(ankle_IK.py 参照)。
"""
import argparse
import time

from ankle_IK import LEFT_ANKLE_GEOM, RIGHT_ANKLE_GEOM, ParallelAnkle
from ics import ICSBus

# ---------------------------------------------------------------------------
# サーボ設定  ※ ID / 向き / オフセット / 可動範囲は実機に合わせて書き換える
#   servo_deg = sign * motor_deg + offset
# ---------------------------------------------------------------------------
#  名前              ID  向き  オフセット  最小   最大   [deg]
SERVOS = [
    ("waist_yaw",       0, +1,  0.0,      -30,   30),
    ("L_hip_yaw",       1, +1,  0.0,      -30,   30),
    ("L_hip_roll",      2, +1,  0.0,      -20,   20),
    ("L_hip_pitch",     3, +1,  0.0,      -60,   90),
    ("L_knee",          4, +1,  0.0,        0,  120),
    ("L_ankle_out",     5, +1,  0.0,      -45,   45),   # 左足首 外側モータ
    ("L_ankle_in",      6, +1,  0.0,      -45,   45),   # 左足首 内側モータ
    ("R_hip_yaw",       7, +1,  0.0,      -30,   30),
    ("R_hip_roll",      8, +1,  0.0,      -20,   20),
    ("R_hip_pitch",     9, +1,  0.0,      -60,   90),
    ("R_knee",         10, +1,  0.0,        0,  120),
    ("R_ankle_out",    11, +1,  0.0,      -45,   45),   # 右足首 外側モータ
    ("R_ankle_in",     12, +1,  0.0,      -45,   45),   # 右足首 内側モータ
]
SERVO_NAMES = [s[0] for s in SERVOS]

# 足首 (関節空間) の可動範囲 [deg]
ANKLE_LIMITS = {"pitch": (-40, 30), "roll": (-20, 20)}
ANKLES = {"L": ParallelAnkle(LEFT_ANKLE_GEOM), "R": ParallelAnkle(RIGHT_ANKLE_GEOM)}

# 関節空間の名前一覧 (足首モータ 2 個 -> ankle_pitch, ankle_roll)
JOINT_NAMES = [n for n in SERVO_NAMES if "_ankle_" not in n]
for side in ANKLES:
    JOINT_NAMES += [f"{side}_ankle_pitch", f"{side}_ankle_roll"]

HOME = {name: 0.0 for name in JOINT_NAMES}  # 直立姿勢 (全関節 0deg)

RATE_HZ = 50  # 指令周期の目標
MAX_SPEED = 90.0  # モータ角の速度上限 [deg/s] (安全装置。慣れたら上げる)

# サーボ名 -> (最後に送った or 読んだモータ角, 時刻)。速度リミッタ用
_last = {}
_limited = 0  # 速度リミッタが効いた回数


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


# ---------------------------------------------------------------------------
# 関節空間 <-> サーボ空間
# ---------------------------------------------------------------------------
def pose_to_motors(pose):
    """関節角 {名前: deg} -> モータ角 {サーボ名: deg}。足首はピッチとロールの両方が必要"""
    motors = {n: v for n, v in pose.items() if n in SERVO_NAMES}
    for side, ank in ANKLES.items():
        p, r = pose.get(f"{side}_ankle_pitch"), pose.get(f"{side}_ankle_roll")
        if p is None and r is None:
            continue
        if p is None or r is None:
            raise ValueError(f"{side} 足首はピッチとロールを両方指定してください")
        p = clamp(p, *ANKLE_LIMITS["pitch"])
        r = clamp(r, *ANKLE_LIMITS["roll"])
        motors[f"{side}_ankle_out"], motors[f"{side}_ankle_in"] = ank.ik(p, r)
    return motors


def motors_to_pose(motors):
    """モータ角 -> 関節角。読めなかったものは None"""
    pose = {n: motors.get(n) for n in JOINT_NAMES if n in SERVO_NAMES}
    for side, ank in ANKLES.items():
        a, b = motors.get(f"{side}_ankle_out"), motors.get(f"{side}_ankle_in")
        p = r = None
        if a is not None and b is not None:
            try:
                p, r = ank.fk(a, b)
            except ValueError as e:
                print(f"  {side} 足首の順運動学失敗: {e}")
        pose[f"{side}_ankle_pitch"], pose[f"{side}_ankle_roll"] = p, r
    return pose


# ---------------------------------------------------------------------------
# 送受信
# ---------------------------------------------------------------------------
def send_motors(bus, motors):
    """モータ角 {サーボ名: deg} を送信。返り値: 応答しなかったサーボ名のリスト
    前回の指令から MAX_SPEED を超える変化は切り詰める (目標が飛んでも急に動かない)"""
    global _limited
    missing = []
    now = time.perf_counter()
    for name, sid, sign, offset, lo, hi in SERVOS:
        if name not in motors:
            continue
        if name not in _last:
            raise RuntimeError(f"{name} の現在角度が不明なので動かしません (先に free_all で読む)")
        target = clamp(motors[name], lo, hi)
        prev, t = _last[name]
        step = MAX_SPEED * min(now - t, 2.0 / RATE_HZ)  # 間が空いても 2 周期分まで
        if abs(target - prev) > step:
            target = prev + (step if target > prev else -step)
            _limited += 1
        _last[name] = (target, now)
        if bus.set_angle(sid, sign * target + offset) is None:
            missing.append(name)
    return missing


def send_pose(bus, pose):
    return send_motors(bus, pose_to_motors(pose))


def free_servo(bus, name):
    """1 個脱力して現在のモータ角を返す (応答なしは None)"""
    _, sid, sign, offset, _, _ = SERVOS[SERVO_NAMES.index(name)]
    deg = bus.free(sid)
    if deg is None:
        _last.pop(name, None)
        return None
    motor = (deg - offset) * sign
    _last[name] = (motor, time.perf_counter())
    return motor


def free_all(bus):
    """全サーボ脱力してモータ角 {サーボ名: deg or None} を返す"""
    return {name: free_servo(bus, name) for name in SERVO_NAMES}


def move(bus, start, goal, duration, send=send_pose):
    """start -> goal へ duration 秒かけて滑らかに補間しながら動かす
    send=send_pose なら関節空間、send=send_motors ならサーボ空間で補間"""
    global _limited
    _limited = 0
    period = 1.0 / RATE_HZ
    t0 = time.perf_counter()
    frames, worst = 0, 0.0
    while True:
        tf = time.perf_counter()
        s = min(1.0, (tf - t0) / duration) if duration > 0 else 1.0
        s = s * s * (3 - 2 * s)  # smoothstep (始めと終わりがゆっくり)
        target = {n: start[n] + (goal[n] - start[n]) * s for n in goal}
        missing = send(bus, target)
        if missing:
            print("  応答なし:", ", ".join(missing))
        frames += 1
        worst = max(worst, time.perf_counter() - tf)
        if s >= 1.0 and _limited_done(goal, send):
            break
        time.sleep(max(0.0, period - (time.perf_counter() - tf)))
    print(f"  {frames} フレーム, 1フレームの送受信 最大 {worst * 1000:.1f} ms")
    if _limited:
        print(f"  ※ 速度リミッタが {_limited} 回効きました (動きが速すぎる or 開始位置が範囲外)")


def _limited_done(goal, send):
    """速度リミッタで遅れていたモータが目標に追いついたか"""
    motors = pose_to_motors(goal) if send is send_pose else goal
    for name, _, _, _, lo, hi in SERVOS:
        if name in motors and abs(_last[name][0] - clamp(motors[name], lo, hi)) > 1e-6:
            return False
    return True


def squat_pose(amp):
    pose = dict(HOME)
    for side in ("L", "R"):
        pose[f"{side}_hip_pitch"] = amp
        pose[f"{side}_knee"] = 2 * amp
        pose[f"{side}_ankle_pitch"] = amp
    return pose


# ---------------------------------------------------------------------------
def cmd_scan(bus, args):
    print("ID 0~31 をスキャン (見つかったサーボは脱力します)")
    for sid in range(32):
        deg = bus.free(sid)
        if deg is not None:
            print(f"  ID {sid:2d}: {deg:+7.1f} deg")


def cmd_calib(bus, args):
    """全脱力 -> 手で 0 姿勢(直立・足首水平)にする -> 各サーボの角度 = offset として表示"""
    for name in SERVO_NAMES:
        free_servo(bus, name)
    input("全軸脱力しました。手で直立姿勢 (全関節 0deg, 足首水平) にして Enter")
    print("この値を SERVOS の「オフセット」欄にコピーしてください:")
    for name, sid, sign, _, lo, hi in SERVOS:
        deg = bus.free(sid)
        val = "応答なし" if deg is None else f"{deg:+6.1f}"
        quoted = f'"{name}",'
        print(f"    ({quoted:<18} {sid:2d}, {sign:+d},  {val},  {lo:5}, {hi:5}),")


def cmd_check(bus, args):
    """サーボ空間で 1 個ずつ動かす (足首もモータ単体で)"""
    cur = free_all(bus)
    for name, sid, *_ in SERVOS:
        if cur[name] is None:
            print(f"{name} (ID {sid}): 応答なし -> スキップ")
            continue
        input(f"{name} (ID {sid}) を + 方向に 10deg 動かします。Enter で実行")
        here, there = {name: cur[name]}, {name: cur[name] + 10}
        move(bus, here, there, 1.0, send=send_motors)
        time.sleep(0.5)
        move(bus, there, here, 1.0, send=send_motors)
        free_servo(bus, name)


def cmd_ankle(bus, args):
    """足首だけ関節空間で動かす (逆運動学と寸法・向きの確認用)"""
    pose = motors_to_pose(free_all(bus))
    for side in ANKLES:
        P, R = f"{side}_ankle_pitch", f"{side}_ankle_roll"
        if pose[P] is None:
            print(f"{side} 足首: 読めないのでスキップ")
            continue
        print(f"{side} 足首 現在: pitch {pose[P]:+.1f}, roll {pose[R]:+.1f}")
        input(f"{side} 足首を 0 -> つま先上げ/下げ -> 左端上げ/下げ の順に動かします。Enter で実行")
        cur = {P: pose[P], R: pose[R]}
        seq = [(0, 0), (args.amp, 0), (-args.amp, 0), (0, 0), (0, args.amp), (0, -args.amp), (0, 0)]
        for p, r in seq:
            nxt = {P: p, R: r}
            print(f"  -> pitch {p:+.0f}, roll {r:+.0f}  (モータ {ANKLES[side].ik(p, r)[0]:+.1f}, "
                  f"{ANKLES[side].ik(p, r)[1]:+.1f})")
            move(bus, cur, nxt, 1.0)
            cur = nxt
        for s in (f"{side}_ankle_out", f"{side}_ankle_in"):
            free_servo(bus, s)


def cmd_squat(bus, args):
    cur = motors_to_pose(free_all(bus))
    missing = [n for n, v in cur.items() if v is None]
    if missing:
        print("読めない関節があるので中止:", ", ".join(missing))
        return
    print("ホーム姿勢へ (3秒)")
    move(bus, cur, HOME, 3.0)
    down = squat_pose(args.amp)
    for i in range(args.repeat):
        print(f"屈伸 {i + 1}/{args.repeat}")
        move(bus, HOME, down, 1.5)
        move(bus, down, HOME, 1.5)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("command", choices=["scan", "calib", "check", "ankle", "squat"])
    p.add_argument("--port", default="COM5")
    p.add_argument("--baud", type=int, default=1250000)
    p.add_argument("--amp", type=float, default=15.0, help="屈伸/足首テストの角度 [deg]")
    p.add_argument("--repeat", type=int, default=3)
    p.add_argument("--keep", action="store_true", help="終了時に脱力しない")
    args = p.parse_args()

    commands = {"scan": cmd_scan, "calib": cmd_calib, "check": cmd_check, "ankle": cmd_ankle, "squat": cmd_squat}
    bus = ICSBus(args.port, args.baud)
    try:
        commands[args.command](bus, args)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        if not args.keep:
            free_all(bus)
            print("全軸脱力しました")
        bus.close()


if __name__ == "__main__":
    main()
