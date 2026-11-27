"""近藤科学 ICS (3.0 / 3.5) サーボ用の最小ドライバ (pyserial のみ使用)

位置指令:  送信 [0x80|ID, POS_H, POS_L]  -> 返信 [ID, TCH_H, TCH_L] (TCH = 現在位置)
POS = 0 を送るとトルクOFF(フリー)になり、現在位置だけ返ってくる。

近藤の USB アダプタ(Dual USB Adapter HS など)は1線式なので、送ったバイトが
そのまま受信側にも返ってくる(エコー)。echo=True はその分を読み捨てる設定。
"""
import serial

POS_MIN, POS_CENTER, POS_MAX = 3500, 7500, 11500  # KRS 標準: 3500~11500 = -135~+135deg
UNIT_PER_DEG = (POS_MAX - POS_MIN) / 270.0


def deg_to_pos(deg):
    pos = int(round(POS_CENTER + deg * UNIT_PER_DEG))
    return max(POS_MIN, min(POS_MAX, pos))


def pos_to_deg(pos):
    return (pos - POS_CENTER) / UNIT_PER_DEG


class ICSBus:
    def __init__(self, port, baudrate=115200, timeout=0.02, echo=True):
        # ICS は 8bit / 偶数パリティ / 1 stop bit
        self.ser = serial.serial_for_url(
            port, baudrate=baudrate, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_EVEN, stopbits=serial.STOPBITS_ONE, timeout=timeout)
        self.echo = echo

    def _transact(self, tx, rx_len):
        self.ser.reset_input_buffer()
        self.ser.write(tx)
        n = rx_len + (len(tx) if self.echo else 0)
        rx = self.ser.read(n)
        if len(rx) < n:
            return None
        return rx[-rx_len:]

    def set_pos_raw(self, sid, pos):
        """生の位置値を送る。返り値は現在位置(生値)、応答なしなら None"""
        if not 0 <= sid <= 31:
            raise ValueError(f"ICS の ID は 0~31: {sid}")
        pos = int(pos)
        tx = bytes([0x80 | sid, (pos >> 7) & 0x7F, pos & 0x7F])
        rx = self._transact(tx, 3)
        if rx is None or (rx[0] & 0x1F) != sid:
            return None
        return (rx[1] << 7) | rx[2]

    def set_angle(self, sid, deg):
        """角度[deg]を指令。返り値は現在角度[deg]、応答なしなら None"""
        cur = self.set_pos_raw(sid, deg_to_pos(deg))
        return None if cur is None else pos_to_deg(cur)

    def free(self, sid):
        """トルクOFF。返り値は現在角度[deg]、応答なしなら None"""
        cur = self.set_pos_raw(sid, 0)
        return None if cur is None else pos_to_deg(cur)

    def close(self):
        self.ser.close()
