"""人型ロボット下半身 13 軸 テスト用スクリプト (足首は並列リンク)

使い方 (必ずロボットを吊るす/台に載せた状態で):
  python legs.py scan            R/L 両方のポートでサーボの ID を探し、SERVOS 表と食い違いがないか確認
  python legs.py calib           手で直立姿勢にして offset を測る
  python legs.py check           サーボを 1 個ずつ +10deg 動かして ID と向きを確認 (--id 4 で ID 4 だけ)
  python legs.py ankle          足首だけ: ピッチ/ロールを逆運動学で動かして確認
  python legs.py squat           ホーム姿勢 -> 屈伸 -> ホーム -> 脱力 <-ひとまずいらないのでコメントアウト
  python legs.py pose            HOME (股 5 / 膝 10 / 足首 5deg) と ZERO (脚まっすぐ) を h / z で切り替える
  python legs.py record          全軸脱力してすぐ記録開始 -> 手で動かした関節角を CSV に記録し、可動域を表示 (Ctrl+C で終了)
  python legs.py report FILE     記録した CSV から可動域を計算し直す (サーボ不要。向き/オフセットを直した後に)
  python legs.py ankle_meas --side L   足首を脱力 -> 手で傾けてスマホで測った角度とモータ角を組で記録 -> 式を当てはめる
  python legs.py ankle_fit FILE  ankle_meas の CSV から式を当てはめ直す (サーボ不要)
  python legs.py ankle_fit FILE --use   その測定を足首の逆運動学に使う (ankle_data/ にコピー)
  オプション: --port-r COM5 --port-l COM6 (none でその側を使わない)  --baud 1250000
             --amp 15 (屈伸の深さ[deg])  --keep (終了時に脱力しない)

右半身と左半身は電源基板が別なので、USB アダプタ (= COM ポート) も別になっている。
どのサーボがどちらのポートにつながっているかは SERVOS 表の「系統」欄 (R / L) で決める。

2 つの層に分けている:
  関節空間 (pose)   : hip_pitch, knee, ankle_pitch, ankle_roll ... 人が考える角度
  サーボ空間 (servo): 実際の 13 個のモータの角度
  足首以外は 関節角 = モータ角。足首は ankle_IK.py の逆運動学で 2 モータ角に変換する。
  足首の式は ankle_data/ankle_{L,R}.csv の実測から起動時に作る (ない側の足首は関節空間で動かせない)。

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
import csv
import math
import os
import shutil
import sys
import time
from collections import namedtuple
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import serial
from serial.tools import list_ports

import ankle_fit
from ankle_IK import FittedAnkle
from ics import POS_MAX, ICSBus, pos_to_deg

# ---------------------------------------------------------------------------
# 系統 (右半身 / 左半身) ごとの COM ポート。`python legs.py scan` で確認して書き換える
# ---------------------------------------------------------------------------
PORTS = {"R": "COM7", "L": "COM5"}  # R = FTDI S/N D30GO95W, L = D30GO95G (右を抜くと COM7 が消えるのを確認)

# ---------------------------------------------------------------------------
# サーボ設定  ※ 系統 / ID / 向き / オフセット / 可動範囲は実機に合わせて書き換える
#   servo_deg = sign * motor_deg + offset
#   系統: R = 右半身のポート, L = 左半身のポート。系統が違えば ID は重なってもよい
# ---------------------------------------------------------------------------
Servo = namedtuple("Servo", "name side sid sign offset lo hi")

#  オフセット: logs/rom_20261210_185249.csv の HOME 姿勢 (股 5 / 膝 10 / 足首 5deg) から、0deg = まっすぐになるように決めた。
#             足首モータだけは HOME 姿勢 = モータ角 0 とした (足首角との関係は ankle_IK.py で決める)
#             そのあと実機を見て L_hip_pitch (前に 3deg)、L_hip_roll (外に 3deg)、R_hip_roll (外に 2deg)、
#             L_knee (伸ばす向きに 3deg)、両 hip_yaw (上から見て時計回りに 2deg)、
#             足首モータ 4 個 (つま先を伸ばす向きにモータ角で 左 10deg / 右 9deg) を補正した
#  最小/最大: logs/rom_20261210_181810.csv の実測 (端から 3deg 内側) を、オフセットに合わせてずらした値。
#             report で出し直すと手で決めた値 (hip_roll の衝突よけなど) が消えるので注意 (腰は上半身なしで未測定)
#  向き: pitch 系と足首は logs/rom_20261210_183247.csv (しゃがむ向き = +)、
#        hip_roll / hip_yaw は logs/rom_20261210_183856.csv で決定。腰は上半身なしで未確認
#  名前              系統  ID  向き オフセット   最小   最大   [deg]
_SERVO_TABLE = [
    ("waist_yaw",       "L",  0, +1,  +0.0,      -30,   30),   # 腰       Yaw   (上半身を左右にひねる)  左の基板につながっている
    ("L_hip_yaw",       "L",  1, +1,  -3.3,      -88,   86),   # 左股関節 Yaw   (脚を内股/外股にひねる)  0deg を上から見て時計回りに 2deg 補正 (オフセット -1.3 -> -3.3)
    ("L_hip_roll",      "L",  2, +1,  -1.9,      -38,    4),   # 左股関節 Roll  (脚を横に開く/閉じる)  0deg を外側に 3deg 補正 (オフセット +1.1 -> -1.9)。最大 4 は脚どうしの衝突よけ (機構的には +12 くらいまで動く)
    ("L_hip_pitch",     "L",  3, +1,  +3.1,      -83,   95),   # 左股関節 Pitch (太ももを前後に振る)  0deg を前側に 3deg 補正 (オフセット +0.1 -> +3.1)
    ("L_knee",          "L",  4, +1,  +5.6,      -23,  129),   # 左膝     Pitch (膝を曲げ伸ばし)  0deg を伸ばす向きに 3deg 補正 (オフセット +8.6 -> +5.6)
    ("L_ankle_out",     "L",  5, -1,  +6.1,      -80,  103),   # 左足首   外側モータ (並列リンク: Pitch/Roll を内側と協調)  0 をつま先を伸ばす向きに 10deg (モータ角) 補正 (オフセット -3.9 -> +6.1)
    ("L_ankle_in",      "L",  6, +1,  -6.2,     -102,  104),   # 左足首   内側モータ (並列リンク: Pitch/Roll を外側と協調)  0 をつま先を伸ばす向きに 10deg (モータ角) 補正 (オフセット +3.8 -> -6.2)
    ("R_hip_yaw",       "R",  7, +1,  +1.8,      -90,   89),   # 右股関節 Yaw   (脚を内股/外股にひねる)  0deg を上から見て時計回りに 2deg 補正 (オフセット +3.8 -> +1.8)
    ("R_hip_roll",      "R",  8, +1,  +2.8,       -3,   38),   # 右股関節 Roll  (脚を横に開く/閉じる)  0deg を外側に 2deg 補正 (オフセット +0.8 -> +2.8)。最大は左に合わせて 44deg を端とした (測定では 66 まで動く)
    ("R_hip_pitch",     "R",  9, -1,  -4.2,      -91,   93),   # 右股関節 Pitch (太ももを前後に振る)
    ("R_knee",          "R", 10, -1,  +5.3,      -16,  140),   # 右膝     Pitch (膝を曲げ伸ばし)
    ("R_ankle_out",     "R", 11, +1,  -14.8,      -84,  125),   # 右足首   外側モータ (並列リンク: Pitch/Roll を内側と協調)  0 をつま先を伸ばす向きに 9deg (モータ角) 補正 (オフセット -5.8 -> -14.8)
    ("R_ankle_in",      "R", 12, -1,  +2.7,      -95,   84),   # 右足首   内側モータ (並列リンク: Pitch/Roll を外側と協調)  0 をつま先を伸ばす向きに 9deg (モータ角) 補正 (オフセット -6.3 -> +2.7)
]
SERVOS = [Servo(*row) for row in _SERVO_TABLE]
SERVO_NAMES = [s.name for s in SERVOS]
SERVO_BY_NAME = {s.name: s for s in SERVOS}


def _check_table():
    seen = {}
    for s in SERVOS:
        if s.side not in PORTS:
            raise ValueError(f"{s.name}: 系統は {'/'.join(PORTS)} のどれか ({s.side!r} になっている)")
        if (s.side, s.sid) in seen:
            raise ValueError(f"{seen[s.side, s.sid]} と {s.name} が同じ系統 {s.side} の同じ ID {s.sid}")
        seen[s.side, s.sid] = s.name


_check_table()

# 足首 (関節空間) の可動範囲 [deg]
ANKLE_LIMITS = {"pitch": (-40, 30), "roll": (-20, 20)}
# 足首の逆運動学 (ankle_IK.FittedAnkle)。main() で ankle_data/ の実測から作る。実測がない側は None
ANKLES = {"L": None, "R": None}

# 関節空間の名前一覧 (足首モータ 2 個 -> ankle_pitch, ankle_roll)
JOINT_NAMES = [n for n in SERVO_NAMES if "_ankle_" not in n]
for side in ANKLES:
    JOINT_NAMES += [f"{side}_ankle_pitch", f"{side}_ankle_roll"]

ZERO = {name: 0.0 for name in JOINT_NAMES}  # 全関節 0deg = 各サーボがオフセット (基準値) の位置。脚がまっすぐ
# 初期姿勢: 少しかがんだ姿勢。SERVOS 表のオフセットはこの姿勢を基準に取った (logs/rom_20261210_185249.csv)
HOME = dict(ZERO)
for side in ANKLES:
    HOME[f"{side}_hip_pitch"], HOME[f"{side}_knee"], HOME[f"{side}_ankle_pitch"] = 5.0, 10.0, 5.0
POSES = {"home": HOME, "zero": ZERO}
NOT_MOVED = {"waist_yaw"}  # pose で動かさないサーボ (腰は上半身がないので。上半身を付けたら外す)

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
        if ank is None:
            raise ValueError(f"{side} 足首の式がありません (ankle_meas で測って ankle_fit FILE --use)")
        p = clamp(p, *ANKLE_LIMITS["pitch"])
        r = clamp(r, *ANKLE_LIMITS["roll"])
        motors[f"{side}_ankle_out"], motors[f"{side}_ankle_in"] = ank.ik(p, r)
    return motors


def motors_to_pose(motors, quiet=False):
    """モータ角 -> 関節角。読めなかったものは None (quiet=True なら順運動学の失敗を表示しない)"""
    pose = {n: motors.get(n) for n in JOINT_NAMES if n in SERVO_NAMES}
    for side, ank in ANKLES.items():
        a, b = motors.get(f"{side}_ankle_out"), motors.get(f"{side}_ankle_in")
        p = r = None
        if ank is not None and a is not None and b is not None:
            try:
                p, r = ank.fk(a, b)
            except ValueError as e:
                if not quiet:
                    print(f"  {side} 足首の順運動学失敗: {e}")
        pose[f"{side}_ankle_pitch"], pose[f"{side}_ankle_roll"] = p, r
    return pose


# ---------------------------------------------------------------------------
# 送受信  (buses = {"R": ICSBus, "L": ICSBus}。使わない側はキーごと無い)
# ---------------------------------------------------------------------------
def send_motors(buses, motors):
    """モータ角 {サーボ名: deg} を送信。返り値: 応答しなかったサーボ名のリスト
    前回の指令から MAX_SPEED を超える変化は切り詰める (目標が飛んでも急に動かない)"""
    global _limited
    missing = []
    now = time.perf_counter()
    for s in SERVOS:
        if s.name not in motors:
            continue
        if s.name not in _last:
            raise RuntimeError(f"{s.name} の現在角度が不明なので動かしません (先に free_all で読む)")
        target = clamp(motors[s.name], s.lo, s.hi)
        prev, t = _last[s.name]
        step = MAX_SPEED * min(now - t, 2.0 / RATE_HZ)  # 間が空いても 2 周期分まで
        if abs(target - prev) > step:
            target = prev + (step if target > prev else -step)
            _limited += 1
        _last[s.name] = (target, now)
        bus = buses.get(s.side)
        if bus is None or bus.set_angle(s.sid, s.sign * target + s.offset) is None:
            missing.append(s.name)
    return missing


def send_pose(buses, pose):
    return send_motors(buses, pose_to_motors(pose))


def read_raw(buses, s):
    """1 個脱力して、サーボが返す生の角度 [deg] (向き/オフセット適用前) を返す。応答なしは None"""
    bus = buses.get(s.side)
    return None if bus is None else bus.free(s.sid)


def raw_to_motor(s, raw):
    return None if raw is None else (raw - s.offset) * s.sign


def read_all_raw(buses):
    """全サーボを脱力して生の角度 {サーボ名: deg or None} を読む。
    R と L は別のポートなので、系統ごとにスレッドを分けて同時に読む"""
    groups = {}
    for s in SERVOS:
        groups.setdefault(s.side, []).append(s)

    def read_group(group):
        return {s.name: read_raw(buses, s) for s in group}

    raw = {}
    # with を抜けるときに全スレッドの終了を待つので、Ctrl+C で抜けても通信途中のポートは残らない
    with ThreadPoolExecutor(len(groups)) as ex:
        for part in ex.map(read_group, groups.values()):
            raw.update(part)
    return {n: raw[n] for n in SERVO_NAMES}


def _remember(name, motor):
    if motor is None:
        _last.pop(name, None)
    else:
        _last[name] = (motor, time.perf_counter())


def free_servo(buses, name):
    """1 個脱力して現在のモータ角を返す (応答なしは None)"""
    s = SERVO_BY_NAME[name]
    motor = raw_to_motor(s, read_raw(buses, s))
    _remember(name, motor)
    return motor


def free_all(buses):
    """全サーボ脱力してモータ角 {サーボ名: deg or None} を返す"""
    raw = read_all_raw(buses)
    motors = {s.name: raw_to_motor(s, raw[s.name]) for s in SERVOS}
    for name, motor in motors.items():
        _remember(name, motor)
    return motors


def move(buses, start, goal, duration, send=send_pose):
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
        missing = send(buses, target)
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
    for s in SERVOS:
        if s.name in motors and abs(_last[s.name][0] - clamp(motors[s.name], s.lo, s.hi)) > 1e-6:
            return False
    return True


def squat_pose(amp):
    pose = dict(HOME)
    for side in ("L", "R"):
        pose[f"{side}_hip_pitch"] = amp
        pose[f"{side}_knee"] = 2 * amp
        pose[f"{side}_ankle_pitch"] = amp
    return pose


def table_row(s, offset, lo, hi):
    """SERVOS 表にそのまま貼れる 1 行 (offset は表示用の文字列)"""
    quoted = f'"{s.name}",'
    return f'    ({quoted:<18} "{s.side}", {s.sid:2d}, {s.sign:+d},  {offset},  {lo:5}, {hi:5}),'


# ---------------------------------------------------------------------------
# 可動域の記録 (record / report)
#   CSV の各列は「サーボが返した生の角度」(向き/オフセット適用前)。
#   なので後で SERVOS 表の向きやオフセットを直しても、report で計算し直せる。
# ---------------------------------------------------------------------------
ANKLE_JOINTS = [f"{side}_ankle_{axis}" for side in ANKLES for axis in ("pitch", "roll")]
ROM_KEYS = SERVO_NAMES + ANKLE_JOINTS
ROM_MARGIN = 3.0  # 提案する可動範囲は、測った端からこれだけ内側にする [deg]
LOG_DIR = Path(__file__).resolve().parent / "logs"


class RomTracker:
    """生の角度を 1 サンプルずつ受け取り、各関節の 現在値 / 最小 / 最大 を更新する。
    サーボはモータ角 (今の表の向き/オフセットで換算)、足首は順運動学で pitch/roll も出す"""

    def __init__(self):
        self.n = 0
        self.now = dict.fromkeys(ROM_KEYS)
        self.lo, self.hi = {}, {}
        self.lost = dict.fromkeys(ROM_KEYS, 0)  # 値が取れなかったサンプル数

    def add(self, raw):
        self.n += 1
        vals = {s.name: raw_to_motor(s, raw[s.name]) for s in SERVOS}
        pose = motors_to_pose(vals, quiet=True)
        vals.update({k: pose[k] for k in ANKLE_JOINTS})
        for k, v in vals.items():
            self.now[k] = v
            if v is None:
                self.lost[k] += 1
            else:
                self.lo[k] = min(v, self.lo.get(k, v))
                self.hi[k] = max(v, self.hi.get(k, v))

    def width(self, k):
        return self.hi[k] - self.lo[k] if k in self.lo else None


def _f(v):
    return "    ---" if v is None else f"{v:+7.1f}"


def _live_lines(tr):
    lines = ["  名前               現在    最小    最大      幅"]
    for k in ROM_KEYS:
        w = tr.width(k)
        lines.append(f"  {k:<15} {_f(tr.now[k])} {_f(tr.lo.get(k))} {_f(tr.hi.get(k))} "
                     f"{'    ---' if w is None else f'{w:7.1f}'}")
    return lines


def _inner(lo, hi):
    """測った範囲を ROM_MARGIN だけ内側にした整数の範囲。狭すぎれば None"""
    a, b = math.ceil(lo + ROM_MARGIN), math.floor(hi - ROM_MARGIN)
    return (a, b) if a <= b else None


def print_rom_report(tr, duration):
    if tr.n == 0:
        print("サンプルがありません")
        return
    print(f"\n=== 可動域  {tr.n} サンプル / {duration:.1f} 秒 "
          f"(モータ角は今の SERVOS 表の向き/オフセットで換算) ===")
    print("  名前               最小     最大       幅    今の表の範囲  取れず")
    for k in ROM_KEYS:
        if k in SERVO_BY_NAME:
            s = SERVO_BY_NAME[k]
            cur_lo, cur_hi = s.lo, s.hi
        else:
            cur_lo, cur_hi = ANKLE_LIMITS[k.rsplit("_", 1)[1]]
        note = ""
        if k not in tr.lo:
            note = "データなし"
        elif tr.width(k) < 5:
            note = "ほとんど動いていない?"
        elif cur_lo < tr.lo[k] or cur_hi > tr.hi[k]:
            note = "!! 今の表が測った範囲より広い"
        w = tr.width(k)
        print(f"  {k:<15} {_f(tr.lo.get(k))}  {_f(tr.hi.get(k))}  {'    ---' if w is None else f'{w:7.1f}'}"
              f"    {cur_lo:5} ~ {cur_hi:<5}  {tr.lost[k]:5d}   {note}")
    print("  ※ 足首の pitch/roll は実測の式 (ankle_data/) から計算。式がない側は ---")
    print("  ※ 「!!」は各関節を端まで動かした前提。表の範囲が機構の限界を超えていると当たって止まる")

    print(f"\nSERVOS 表用 (測った端から {ROM_MARGIN:g}deg 内側。系統/ID/向き/オフセットは今の表のまま):")
    for s in SERVOS:
        rng = _inner(tr.lo[s.name], tr.hi[s.name]) if s.name in tr.lo else None
        if rng is None:
            print(f"    # {s.name}: データなし or 範囲が狭すぎる -> 今の値のまま")
            print(table_row(s, f"{s.offset:+.1f}", s.lo, s.hi))
        else:
            # 脱力中は手で ±135deg の外まで回せても、指令はそこまでしか出せない (ics.py が切り詰める)
            lim = pos_to_deg(POS_MAX)
            a, b = sorted(((-lim - s.offset) * s.sign, (lim - s.offset) * s.sign))
            lo, hi = max(rng[0], math.ceil(a)), min(rng[1], math.floor(b))
            note = f"   # サーボの指令範囲 ±{lim:g}deg で頭打ち (測った範囲 {rng[0]}~{rng[1]})" if (lo, hi) != rng else ""
            print(table_row(s, f"{s.offset:+.1f}", lo, hi) + note)

    limits = {}
    for axis in ("pitch", "roll"):
        keys = [f"{side}_ankle_{axis}" for side in ANKLES if f"{side}_ankle_{axis}" in tr.lo]
        if keys:  # 左右で共通の値なので狭い方に合わせる
            limits[axis] = _inner(max(tr.lo[k] for k in keys), min(tr.hi[k] for k in keys))
    if limits and all(limits.get(a) for a in ("pitch", "roll")):
        print(f"\nANKLE_LIMITS 用 (左右の狭い方, {ROM_MARGIN:g}deg 内側): "
              f'ANKLE_LIMITS = {{"pitch": {limits["pitch"]}, "roll": {limits["roll"]}}}')
        print("  ※ pitch と roll は連動するので、四角の範囲の隅までは届かないことがある")


def cmd_record(buses, args):
    """全軸脱力 -> 手で各関節を端から端まで動かす -> 生の角度を CSV に記録し、可動域をまとめる"""
    path = Path(args.out) if args.out else LOG_DIR / time.strftime("rom_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(parents=True, exist_ok=True)
    first = free_all(buses)
    silent = [n for n, v in first.items() if v is None and SERVO_BY_NAME[n].side in buses]
    if silent:
        print("応答なし:", ", ".join(silent))
        print("  (つながっていない側があると 1 周が遅くなる。その側は --port-r none / --port-l none で外せる)")
    print(f"全軸脱力して記録を始めました ({path.name})。"
          "各関節を手でゆっくり端から端まで動かし、終わったら Ctrl+C で保存して終了")
    if os.name == "nt":
        os.system("")  # Windows のコンソールで ANSI エスケープ (表の上書き表示) を有効にする

    ports = "  ".join(f"{side}: {bus.ser.port}" for side, bus in buses.items())
    tr = RomTracker()
    period = 1.0 / RATE_HZ
    shown = 0  # 前回表示した行数 (その分カーソルを戻して上書きする)
    t0 = t_draw = time.perf_counter()
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["t"] + SERVO_NAMES)
        try:
            while True:
                tf = time.perf_counter()
                raw = read_all_raw(buses)
                t = tf - t0
                writer.writerow([f"{t:.3f}"] + ["" if raw[n] is None else f"{raw[n]:.2f}" for n in SERVO_NAMES])
                tr.add(raw)
                if tf - t_draw >= 0.1 or shown == 0:  # 表示は 10Hz まで (サンプリングはもっと速い)
                    t_draw = tf
                    hz = (tr.n - 1) / t if t > 0 else 0.0
                    lines = [f"{ports}   {t:6.1f} s  {tr.n:6d} サンプル  {hz:5.1f} Hz   Ctrl+C で終了"]
                    lines += _live_lines(tr)
                    if shown:
                        sys.stdout.write(f"\x1b[{shown}F")
                    sys.stdout.write("".join(line + "\x1b[K\n" for line in lines))
                    sys.stdout.flush()
                    shown = len(lines)
                time.sleep(max(0.0, period - (time.perf_counter() - tf)))
        except KeyboardInterrupt:
            pass
    duration = time.perf_counter() - t0
    print(f"\n{tr.n} サンプルを保存しました: {path}")
    print_rom_report(tr, duration)


def cmd_report(args):
    """record で保存した CSV から可動域を計算し直す (サーボにはつながない)"""
    tr = RomTracker()
    duration = 0.0
    with open(args.file, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        absent = [n for n in SERVO_NAMES if n not in (reader.fieldnames or [])]
        if absent:
            print("CSV に列がないサーボ (データなし扱い):", ", ".join(absent))
        for row in reader:
            tr.add({n: float(row[n]) if row.get(n) else None for n in SERVO_NAMES})
            duration = float(row["t"])
    print_rom_report(tr, duration)


# ---------------------------------------------------------------------------
# 足首の対応を測る (ankle_meas / ankle_fit)
#   脱力した足首を手で傾け、スマホで測った足首角と、そのときのモータ角を組にして記録する。
#   CSV の列: pitch, roll (スマホで測った値), {side}_ankle_out, {side}_ankle_in (サーボの生の角度)
# ---------------------------------------------------------------------------
def ankle_servos(side):
    return SERVO_BY_NAME[f"{side}_ankle_out"], SERVO_BY_NAME[f"{side}_ankle_in"]


def _read_ankle(buses, side, n=10):
    """足首モータ 2 個の生の角度を n 回読んで平均。返り値 (out, in, 読んでいる間に動いた幅) or None"""
    so, si = ankle_servos(side)
    a, b = [], []
    for _ in range(n):
        ra, rb = read_raw(buses, so), read_raw(buses, si)
        if ra is None or rb is None:
            return None
        a.append(ra)
        b.append(rb)
    return sum(a) / n, sum(b) / n, max(max(a) - min(a), max(b) - min(b))


def _wait_key(show):
    """キーを待つ。返り値 "" (Enter) / "u" / "q"
    Windows では待っている間 show() の文字列 (今のモータ角) を表示し続ける"""
    if os.name != "nt":
        print(show())
        while True:
            key = input("  Enter: 記録 / u: 1 つ取り消し / q: 終了 > ").strip().lower()
            if key in ("", "u", "q"):
                return key
    import msvcrt
    while True:
        sys.stdout.write("\r" + show() + "\x1b[K")
        sys.stdout.flush()
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch == "\x03":
                raise KeyboardInterrupt
            if ch in "\r\n":
                print()
                return ""
            if ch.lower() in ("u", "q"):
                print()
                return ch.lower()
        time.sleep(0.05)


def _ask_angles():
    """スマホで測った pitch roll を入力させる。空 Enter なら None (この点は捨てる)"""
    while True:
        s = input("  スマホの pitch roll [deg] (例: 12.5 -3 / 空 Enter でこの点を捨てる): ").strip()
        if not s:
            return None
        try:
            p, r = (float(v) for v in s.replace(",", " ").split())
            return p, r
        except ValueError:
            print("  数を 2 つ、空白で区切って入力してください")


def save_ankle_csv(path, side, rows):
    so, si = ankle_servos(side)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["pitch", "roll", so.name, si.name])
        w.writerows([f"{v:.2f}" for v in row] for row in rows)


def load_ankle_csv(path):
    """返り値 (side, rows)。rows = [(pitch, roll, out の生の角度, in の生の角度), ...]"""
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        sides = [side for side in ANKLES if f"{side}_ankle_out" in (reader.fieldnames or [])]
        if len(sides) != 1:
            sys.exit(f"{path} は ankle_meas の CSV ではありません (列: {reader.fieldnames})")
        so, si = ankle_servos(sides[0])
        rows = [(float(r["pitch"]), float(r["roll"]), float(r[so.name]), float(r[si.name])) for r in reader]
    return sides[0], rows


def ankle_points(side, rows):
    """CSV の行 -> ankle_fit 用の点 (out, in, pitch, roll)。モータ角は今の SERVOS 表の向き/オフセットで換算"""
    so, si = ankle_servos(side)
    return [(raw_to_motor(so, a), raw_to_motor(si, b), p, r) for p, r, a, b in rows]


# 足首の逆運動学に使う測定 (ankle_fit FILE --use でここにコピーする。logs/ と違って git で管理する)
ANKLE_DATA_DIR = Path(__file__).resolve().parent / "ankle_data"


def ankle_data_path(side):
    return ANKLE_DATA_DIR / f"ankle_{side}.csv"


def load_ankle_models():
    """ankle_data/ の測定から足首の式を作って ANKLES に入れる。測定がない側は None のまま
    CSV はサーボの生の角度なので、足首モータのオフセットを後で変えても測り直さなくてよい
    (オフセットは名前を付け替えるだけで、足首の実際の角度は式が決める)"""
    for side in ANKLES:
        path = ankle_data_path(side)
        if not path.exists():
            continue
        file_side, rows = load_ankle_csv(path)
        try:
            if file_side != side:
                raise ValueError(f"{file_side} 足首の測定が入っている")
            ANKLES[side] = FittedAnkle(ankle_points(side, rows))
        except ValueError as e:
            print(f"!! {path} を {side} 足首の式に使えません: {e}")


def print_ankle_models(motor0_note=False):
    for side, ank in ANKLES.items():
        if ank is None:
            print(f"  {side} 足首: 式なし (ankle_meas で測って ankle_fit FILE --use で作る)"
                  + (" -> モータ角 0 (オフセットの位置) のまま" if motor0_note else ""))
        else:
            print(f"  {side} 足首: {ank.describe()}")


def cmd_ankle_meas(buses, args):
    """足首を脱力 -> 手で傾けて Enter -> スマホの値を入力 を繰り返し、最後に式を当てはめる"""
    side = args.side
    if side not in buses:
        sys.exit(f"{side} 側のポートを開いていないので測れません")
    so, si = ankle_servos(side)
    path = Path(args.out) if args.out else LOG_DIR / time.strftime(f"ankle_{side}_%Y%m%d_%H%M%S.csv")
    rows = []
    if path.exists():  # --out で前回のファイルを指定したら続きから
        old_side, rows = load_ankle_csv(path)
        if old_side != side:
            sys.exit(f"{path} は {old_side} 足首の測定です (--side {side} と合わない)")
        print(f"{path} の続きから測ります (今 {len(rows)} 点)")
    path.parent.mkdir(parents=True, exist_ok=True)

    # 測る足首のモータだけ脱力する。ほかの関節はそのまま (pose --keep で ZERO にしておけば、すねがまっすぐ固定される)
    a, b = free_servo(buses, so.name), free_servo(buses, si.name)
    if a is None or b is None:
        sys.exit(f"{side} 足首のモータが応答しません ({so.name}: {a}, {si.name}: {b})")
    print(f"""{side} 足首のモータ角と足首角の対応を測ります ({side} 足首のモータ 2 個だけ脱力。ほかの関節はそのまま)
  1. すねを鉛直にする (スマホで確認)。足が水平 (足首 0, 0) のときにスマホのアプリを 0 合わせしておくとよい
  2. 足首を手で傾けて押さえたまま Enter -> そのときのモータ角を記録
  3. 手を離してよいので、スマホの pitch と roll を入力 (つま先が上がる = pitch +, 足裏の左端が上がる = roll +)
  4. pitch だけ / roll だけ / 両方 を混ぜて、端の近くまで 20 点くらい。毎回同じアプリ・同じ置き方で
  u で 1 つ取り消し、q (か Ctrl+C) で終了 -> 式の当てはめ結果を表示""")
    if os.name == "nt":
        os.system("")  # ANSI エスケープを有効にする (表示の上書き用)

    def show():
        a, b = raw_to_motor(so, read_raw(buses, so)), raw_to_motor(si, read_raw(buses, si))
        return f"  [{len(rows):2d} 点]  モータ out {_f(a)}  in {_f(b)}   Enter: 記録 / u: 取り消し / q: 終了"

    try:
        while True:
            key = _wait_key(show)
            if key == "q":
                break
            if key == "u":
                if rows:
                    p, r, *_ = rows.pop()
                    save_ankle_csv(path, side, rows)
                    print(f"  取り消しました (pitch {p:+.1f}, roll {r:+.1f})。残り {len(rows)} 点")
                continue
            cap = _read_ankle(buses, side)
            if cap is None:
                print("  モータが応答しませんでした。もう一度")
                continue
            a, b, moved = cap
            print(f"  モータ out {raw_to_motor(so, a):+.1f}  in {raw_to_motor(si, b):+.1f} を読みました")
            if moved > 1.0:
                print(f"  ※ 読んでいる間に {moved:.1f}deg 動きました。押さえ直すなら空 Enter でこの点を捨てる")
            ang = _ask_angles()
            if ang is None:
                print("  この点は捨てました")
                continue
            rows.append((*ang, a, b))
            save_ankle_csv(path, side, rows)
            print(f"  {len(rows)} 点目を記録。ここまでの範囲: pitch {min(r[0] for r in rows):+.1f}~"
                  f"{max(r[0] for r in rows):+.1f}, roll {min(r[1] for r in rows):+.1f}~{max(r[1] for r in rows):+.1f}")
    except KeyboardInterrupt:
        print()
    if rows:
        print(f"\n{len(rows)} 点を保存しました: {path}")
    ankle_fit.report(ankle_points(side, rows), f"{side} 足首")
    if rows:
        print(f"\nこの測定を足首の逆運動学に使うなら: python legs.py ankle_fit {path} --use")


def cmd_ankle_fit(args):
    """ankle_meas の CSV から式を当てはめ直す (サーボにはつながない)"""
    side, rows = load_ankle_csv(args.file)
    points = ankle_points(side, rows)
    ankle_fit.report(points, f"{side} 足首 ({args.file})")
    if not args.use:
        return
    try:
        ank = FittedAnkle(points)
    except ValueError as e:
        sys.exit(f"\nこの測定は使えません: {e}")
    dst = ankle_data_path(side)
    if dst.exists() and dst.resolve() == Path(args.file).resolve():
        print(f"\n{dst} はすでに使われています")
    else:
        replaced = dst.exists()
        dst.parent.mkdir(exist_ok=True)
        shutil.copyfile(args.file, dst)
        print(f"\n{dst} にコピーしました{' (前の測定と置き換え)' if replaced else ''}")
    print(f"これから pose / ankle / record の {side} 足首はこの式を使います: {ank.describe()}")
    for name, pose in POSES.items():
        p, r = pose[f"{side}_ankle_pitch"], pose[f"{side}_ankle_roll"]
        try:
            mo, mi = ank.ik(p, r)
            print(f"  {name.upper():4} (足首 pitch {p:+g}, roll {r:+g}) -> モータ out {mo:+.1f}, in {mi:+.1f}")
        except ValueError as e:
            print(f"  {name.upper():4}: {e}")


# ---------------------------------------------------------------------------
def cmd_scan(buses, args):
    """各ポートで ID 0~31 を探し、SERVOS 表 (系統と ID) と合っているか確認する"""
    where = {(s.side, s.sid): s.name for s in SERVOS}
    found = set()
    for side in PORTS:
        if side not in buses:
            print(f"[{side}] ポート指定なし -> スキップ")
            continue
        bus = buses[side]
        print(f"[{side}] {bus.ser.port}: ID 0~31 をスキャン (見つかったサーボは脱力します)")
        for sid in range(32):
            deg = bus.free(sid)
            if deg is None:
                continue
            found.add((side, sid))
            name = where.get((side, sid))
            if name is None:
                others = [f"{n} ({sd} 系統)" for (sd, i), n in where.items() if i == sid]
                name = "!! 表では " + ", ".join(others) if others else "!! 表にない ID"
            print(f"  ID {sid:2d}: {deg:+7.1f} deg  {name}")
    missing = [f"{s.name} ({s.side} ID {s.sid})" for s in SERVOS
               if s.side in buses and (s.side, s.sid) not in found]
    if missing:
        print("見つからなかった:", ", ".join(missing))


def cmd_calib(buses, args):
    """全脱力 -> 手で 0 姿勢(直立・足首水平)にする -> 各サーボの角度 = offset として表示"""
    free_all(buses)
    input("全軸脱力しました。手で直立姿勢 (全関節 0deg, 足首水平) にして Enter")
    print("SERVOS 表に貼る行 (最小/最大は、今と同じ実際の角度を指すようにオフセットの分ずらしてある):")
    for s in SERVOS:
        deg = read_raw(buses, s)
        if deg is None:
            print(table_row(s, "応答なし", s.lo, s.hi))
            continue
        off = round(deg, 1)
        # モータ角 = (生の角度 - オフセット) * 向き なので、オフセットを変えると 0 の位置がずれる。
        # 最小/最大も同じだけずらす (整数に丸めるときは内側へ)
        d = -(off - s.offset) * s.sign
        print(table_row(s, f"{off:+6.1f}", math.ceil(s.lo + d - 1e-9), math.floor(s.hi + d + 1e-9)))


def cmd_check(buses, args):
    """サーボ空間で 1 個ずつ動かす (足首もモータ単体で)"""
    cur = free_all(buses)
    for s in SERVOS:
        if args.id is not None and s.sid not in args.id:
            continue
        if cur[s.name] is None:
            print(f"{s.name} ({s.side} ID {s.sid}): 応答なし -> スキップ")
            continue
        input(f"{s.name} ({s.side} ID {s.sid}) を + 方向に 10deg 動かします。Enter で実行")
        here, there = {s.name: cur[s.name]}, {s.name: cur[s.name] + 10}
        move(buses, here, there, 1.0, send=send_motors)
        time.sleep(0.5)
        move(buses, there, here, 1.0, send=send_motors)
        free_servo(buses, s.name)


def cmd_ankle(buses, args):
    """足首だけ関節空間で動かす (逆運動学と寸法・向きの確認用)"""
    print_ankle_models()
    pose = motors_to_pose(free_all(buses))
    for side, ank in ANKLES.items():
        P, R = f"{side}_ankle_pitch", f"{side}_ankle_roll"
        if ank is None:
            print(f"{side} 足首: 式がないのでスキップ")
            continue
        if pose[P] is None:
            print(f"{side} 足首: 読めないのでスキップ")
            continue
        print(f"{side} 足首 現在: pitch {pose[P]:+.1f}, roll {pose[R]:+.1f}")
        seq = [(0, 0), (args.amp, 0), (-args.amp, 0), (0, 0), (0, args.amp), (0, -args.amp), (0, 0)]
        try:  # 動かす前に全部モータ角に直せるか確かめる
            targets = [pose_to_motors({P: p, R: r}) for p, r in seq]
        except ValueError as e:
            print(f"  {e} -> スキップ (--amp を小さくする)")
            continue
        input(f"{side} 足首を 0 -> つま先上げ/下げ -> 左端上げ/下げ の順に動かします。Enter で実行")
        cur = {P: pose[P], R: pose[R]}
        try:
            for (p, r), m in zip(seq, targets):
                nxt = {P: p, R: r}
                print(f"  -> pitch {p:+.0f}, roll {r:+.0f}  (モータ out {m[f'{side}_ankle_out']:+.1f}, "
                      f"in {m[f'{side}_ankle_in']:+.1f})")
                move(buses, cur, nxt, 1.0)
                cur = nxt
        except ValueError as e:  # 脱力中の足首が測った範囲の外にあったときなど
            print(f"  {e} -> 中止")
        for s in (f"{side}_ankle_out", f"{side}_ankle_in"):
            free_servo(buses, s)


def pose_targets(pose):
    """姿勢 (関節角) -> pose で動かすサーボのモータ角。
    足首は実測の式 (ANKLES) があれば逆運動学で、なければモータ角 0 (= オフセットの位置) にする"""
    motors = {s.name: pose[s.name] for s in SERVOS if s.name in pose and s.name not in NOT_MOVED}
    for side, ank in ANKLES.items():
        if ank is None:
            motors[f"{side}_ankle_out"] = motors[f"{side}_ankle_in"] = 0.0
        else:
            motors.update(pose_to_motors({k: pose[k] for k in (f"{side}_ankle_pitch", f"{side}_ankle_roll")}))
    return motors


def cmd_pose(buses, args):
    """HOME (少しかがんだ初期姿勢) と ZERO (脚まっすぐ) をキー入力で切り替える。姿勢はトルクで保持する"""
    try:
        goals = {name: pose_targets(pose) for name, pose in POSES.items()}
    except ValueError as e:
        sys.exit(f"姿勢をモータ角に直せません: {e}")
    names = list(goals["home"])
    free_all(buses)
    cur = None  # None = 脱力中 (次に動かすときに今の角度を読む)
    print("全軸脱力しました。ロボットは吊るすか台に載せておくこと")
    print_ankle_models(motor0_note=True)
    while True:
        key = input("  h: HOME (股 5 / 膝 10 / 足首 5deg)  z: ZERO (脚まっすぐ)  f: 脱力  q: 終了 > ").strip().lower()
        if key == "q":
            break
        if key == "f":
            free_all(buses)
            cur = None
            print("  脱力しました")
            continue
        if key not in ("h", "z"):
            print("  h / z / f / q のどれかを入力してください")
            continue
        duration = 2.0
        if cur is None:  # 脱力中からは、今の角度を読んでから少しゆっくり動かす
            now = free_all(buses)
            missing = [n for n in names if now[n] is None]
            if missing:
                print("  応答しないサーボがあるので動かしません:", ", ".join(missing))
                continue
            cur, duration = {n: now[n] for n in names}, 3.0
        name = "home" if key == "h" else "zero"
        goal = goals[name]
        print(f"  {name.upper()} へ ({duration:g} 秒)")
        move(buses, cur, goal, duration, send=send_motors)
        cur = goal


def cmd_squat(buses, args):
    if None in ANKLES.values():
        print_ankle_models()
        print("足首の式がない側があるので中止")
        return
    cur = motors_to_pose(free_all(buses))
    missing = [n for n, v in cur.items() if v is None]
    if missing:
        print("読めない関節があるので中止:", ", ".join(missing))
        return
    print("ホーム姿勢へ (3秒)")
    move(buses, cur, HOME, 3.0)
    down = squat_pose(args.amp)
    for i in range(args.repeat):
        print(f"屈伸 {i + 1}/{args.repeat}")
        move(buses, HOME, down, 1.5)
        move(buses, down, HOME, 1.5)


def open_buses(p, args):
    """R / L のポートを開く。none の側は開かない"""
    ports = {"R": args.port_r, "L": args.port_l}
    use = {side: port for side, port in ports.items() if port.lower() != "none"}
    if not use:
        p.error("--port-r と --port-l が両方 none です")
    if len({port.upper() for port in use.values()}) < len(use):
        p.error(f"R と L に同じポートが指定されています: {ports}")
    buses = {}
    for side, port in use.items():
        try:
            buses[side] = ICSBus(port, args.baud)
        except serial.SerialException as e:
            for bus in buses.values():
                bus.close()
            found = "\n".join(f"  {c.device}: {c.description}  (S/N {c.serial_number})"
                              for c in list_ports.comports())
            sys.exit(f"{side} 側のポート {port} を開けません: {e}\n見つかったポート:\n{found or '  なし'}")
    return buses


def main():
    commands = {"scan": cmd_scan, "calib": cmd_calib, "check": cmd_check, "ankle": cmd_ankle,
                "squat": cmd_squat, "record": cmd_record, "ankle_meas": cmd_ankle_meas, "pose": cmd_pose}
    offline = {"report": cmd_report, "ankle_fit": cmd_ankle_fit}  # サーボにつながないコマンド
    p = argparse.ArgumentParser()
    p.add_argument("command", choices=list(commands) + list(offline))
    p.add_argument("file", nargs="?", help="report / ankle_fit で読む CSV")
    p.add_argument("--port-r", default=PORTS["R"], help=f"右半身の COM ポート (既定 {PORTS['R']}, none で使わない)")
    p.add_argument("--port-l", default=PORTS["L"], help=f"左半身の COM ポート (既定 {PORTS['L']}, none で使わない)")
    p.add_argument("--baud", type=int, default=1250000)
    p.add_argument("--amp", type=float, default=15.0, help="屈伸/足首テストの角度 [deg]")
    p.add_argument("--repeat", type=int, default=3)
    p.add_argument("--keep", action="store_true", help="終了時に脱力しない")
    p.add_argument("--id", type=int, nargs="+", help="check で動かすサーボ ID (省略時は全部)")
    p.add_argument("--out", help="record / ankle_meas の保存先 CSV (省略時は logs/ に日時の名前で。"
                                 "ankle_meas で既存のファイルを指定すると続きから)")
    p.add_argument("--side", choices=list(ANKLES), help="ankle_meas で測る足首")
    p.add_argument("--use", action="store_true", help="ankle_fit: その CSV を足首の逆運動学に使う (ankle_data/ にコピー)")
    args = p.parse_args()
    if args.id is not None:
        unknown = set(args.id) - {s.sid for s in SERVOS}
        if unknown:
            p.error(f"SERVOS 表にない ID: {sorted(unknown)}")
    if (args.command in offline) != (args.file is not None):
        p.error(f"CSV ファイルの指定は {' / '.join(offline)} のときだけ (そのときは必須)")
    if args.command == "ankle_meas" and args.side is None:
        p.error("ankle_meas には --side L か --side R を指定してください")
    if args.use and args.command != "ankle_fit":
        p.error("--use は ankle_fit のときだけ")

    load_ankle_models()

    if args.command in offline:
        offline[args.command](args)
        return

    buses = open_buses(p, args)
    try:
        commands[args.command](buses, args)
    except KeyboardInterrupt:
        print("\n中断")
    finally:
        if not args.keep:
            free_all(buses)
            print("全軸脱力しました")
        for bus in buses.values():
            bus.close()


if __name__ == "__main__":
    main()
