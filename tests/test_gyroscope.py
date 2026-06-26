"""
ICM-42688 姿態估計 — Mahony AHRS 濾波器（動態 kp 版）
支援 SPI，輸出 roll, pitch, yaw（弧度 & 角度）

roll / pitch：高精度，快速轉動仍可追蹤，靜止後回歸水平
yaw        ：6軸版本，長時間會漂移，僅供參考

使用範例：
    from icm42688_ahrs import ICM42688_AHRS
    imu = ICM42688_AHRS()
    imu.begin()
    while True:
        imu.update()
        roll, pitch, yaw = imu.get_euler_deg()
        print(f"roll={roll:.1f}  pitch={pitch:.1f}  yaw={yaw:.1f}")
"""

import time
import math
import struct

# ──────────────────────────────────────────────
# ICM-42688-P 暫存器位址
# ──────────────────────────────────────────────
_REG_DEVICE_CONFIG      = 0x11
_REG_ACCEL_DATA_X1      = 0x1F
_REG_GYRO_DATA_X1       = 0x25
_REG_PWR_MGMT0          = 0x4E
_REG_GYRO_CONFIG0       = 0x4F
_REG_ACCEL_CONFIG0      = 0x50
_REG_WHO_AM_I           = 0x75

_WHO_AM_I_VALUE         = 0x47   # ICM-42688-P
_SPI_READ               = 0x80


class ICM42688_AHRS:
    """
    ICM-42688-P 驅動 + Mahony AHRS 姿態估計（動態 kp）。

    Parameters
    ----------
    bus : int
        SPI bus 編號（預設 0）
    cs_pin : int
        spi.open() 的第二個參數，CE index（預設 0）
    freq : int
        SPI 時脈頻率，Hz（預設 10 MHz）
    gyro_fsr : int
        陀螺儀量程 dps，可選 250 / 500 / 1000 / 2000（預設 2000）
    accel_fsr : int
        加速度計量程 g，可選 2 / 4 / 8 / 16（預設 16）
    kp : float
        Mahony 基礎比例增益，運動中使用（預設 2.0）
    kp_max : float
        靜止時的最大比例增益，用來快速修正過衝（預設 20.0）
    ki : float
        Mahony 積分增益，消除陀螺儀穩態偏差（預設 0.01）

    動態 kp 說明
    ------------
    快速回正時，陀螺儀積分容易衝過頭產生反向角度。
    解法：偵測加速度計合力是否接近 1g（靜止特徵），
    接近 1g 代表運動結束、加速度計可信，自動將 kp 拉高到 kp_max，
    讓加速度計快速把過衝角度拉回來。
    運動中合力偏離 1g，kp 降回基礎值，避免線加速度干擾姿態。
    """

    # ── Mahony 積分誤差狀態 ──────────────────────
    _ex_int: float = 0.0
    _ey_int: float = 0.0
    _ez_int: float = 0.0

    # ── 四元數（w, x, y, z）初始為單位四元數 ────
    _q0: float = 1.0
    _q1: float = 0.0
    _q2: float = 0.0
    _q3: float = 0.0

    def __init__(
        self,
        bus: int = 0,
        cs_pin: int = 0,        # spi.open(bus, cs_pin)，對應你的 spi.open(0, 0)
        freq: int = 10_000_000,
        gyro_fsr: int = 2000,
        accel_fsr: int = 16,
        kp: float = 2.0,        # 運動中的基礎增益（低，避免震動干擾）
        kp_max: float = 20.0,   # 靜止時的最大增益（高，快速修正過衝）
        ki: float = 0.01,
    ):
        self._bus     = bus
        self._cs_pin  = cs_pin
        self._freq    = freq
        self._kp      = kp
        self._kp_max  = kp_max
        self._ki      = ki
        self._last_t  = None
        self._spi     = None

        # ── 量程 → LSB 轉換係數 ──────────────────
        _gyro_scale  = {250: 131.072, 500: 65.536, 1000: 32.768, 2000: 16.384}
        _accel_scale = {2: 16384.0, 4: 8192.0, 8: 4096.0, 16: 2048.0}

        if gyro_fsr not in _gyro_scale:
            raise ValueError(f"gyro_fsr 必須為 250/500/1000/2000，收到 {gyro_fsr}")
        if accel_fsr not in _accel_scale:
            raise ValueError(f"accel_fsr 必須為 2/4/8/16，收到 {accel_fsr}")

        self._gyro_scale  = _gyro_scale[gyro_fsr]
        self._accel_scale = _accel_scale[accel_fsr]

        # 暫存器設定值
        _gyro_fs_sel  = {250: 0b111, 500: 0b110, 1000: 0b101, 2000: 0b100}
        _accel_fs_sel = {2: 0b011, 4: 0b010, 8: 0b001, 16: 0b000}
        self._gyro_config_val  = (_gyro_fs_sel[gyro_fsr]  << 5) | 0x06  # ODR 1kHz
        self._accel_config_val = (_accel_fs_sel[accel_fsr] << 5) | 0x06  # ODR 1kHz

    # ════════════════════════════════════════════
    # 初始化
    # ════════════════════════════════════════════

    def begin(self) -> None:
        """初始化 SPI 並設定 ICM-42688-P。"""
        try:
            import spidev
        except ImportError as e:
            raise ImportError("請先安裝 spidev：pip install spidev") from e

        self._spi = spidev.SpiDev()
        self._spi.open(self._bus, self._cs_pin)
        self._spi.max_speed_hz = self._freq
        self._spi.mode = 0b00  # CPOL=0, CPHA=0

        # 軟體重置
        self._write_reg(_REG_DEVICE_CONFIG, 0x01)
        time.sleep(0.002)

        # 確認 WHO_AM_I
        who = self._read_reg(_REG_WHO_AM_I)
        if who != _WHO_AM_I_VALUE:
            raise RuntimeError(
                f"WHO_AM_I 不符，期望 0x{_WHO_AM_I_VALUE:02X}，讀到 0x{who:02X}"
            )

        # 啟用陀螺儀（低噪聲）& 加速度計（低噪聲）
        self._write_reg(_REG_PWR_MGMT0, 0x0F)
        time.sleep(0.001)

        # 設定量程 & ODR
        self._write_reg(_REG_GYRO_CONFIG0,  self._gyro_config_val)
        self._write_reg(_REG_ACCEL_CONFIG0, self._accel_config_val)
        time.sleep(0.001)

        self._last_t = time.monotonic()

    # ════════════════════════════════════════════
    # 核心更新
    # ════════════════════════════════════════════

    def update(self) -> None:
        """
        讀取一次感測器並更新姿態四元數。
        建議在主迴圈中以 ≥200 Hz 呼叫；頻率越高，濾波越穩定。
        """
        now = time.monotonic()
        dt  = now - self._last_t
        self._last_t = now
        if dt <= 0:
            return

        ax, ay, az, gx, gy, gz = self._read_imu()
        self._mahony_update(ax, ay, az, gx, gy, gz, dt)

    # ════════════════════════════════════════════
    # 取得姿態
    # ════════════════════════════════════════════

    def get_euler_rad(self) -> tuple[float, float, float]:
        """
        回傳 (roll, pitch, yaw)，單位：弧度。
        roll  ：繞 X 軸，左右傾斜
        pitch ：繞 Y 軸，前後俯仰
        yaw   ：繞 Z 軸（6軸版本，有漂移）
        """
        q0, q1, q2, q3 = self._q0, self._q1, self._q2, self._q3

        roll  = math.atan2(2.0*(q0*q1 + q2*q3),
                           1.0 - 2.0*(q1*q1 + q2*q2))
        pitch = math.asin( max(-1.0, min(1.0, 2.0*(q0*q2 - q3*q1))) )
        yaw   = math.atan2(2.0*(q0*q3 + q1*q2),
                           1.0 - 2.0*(q2*q2 + q3*q3))
        return roll, pitch, yaw

    def get_euler_deg(self) -> tuple[float, float, float]:
        """回傳 (roll, pitch, yaw)，單位：度。"""
        r, p, y = self.get_euler_rad()
        return math.degrees(r), math.degrees(p), math.degrees(y)

    def get_quaternion(self) -> tuple[float, float, float, float]:
        """回傳內部四元數 (w, x, y, z)。"""
        return self._q0, self._q1, self._q2, self._q3

    # ════════════════════════════════════════════
    # Mahony AHRS 濾波器核心（動態 kp）
    # ════════════════════════════════════════════

    def _mahony_update(
        self,
        ax: float, ay: float, az: float,
        gx: float, gy: float, gz: float,
        dt: float,
    ) -> None:
        """
        Mahony 互補濾波器（動態 kp 版）。

        動態 kp 邏輯：
          加速度計合力 = 1g  → 靜止/勻速，讀數完全可信 → 用 kp_max 快速修正過衝
          加速度計合力 ≠ 1g  → 有線加速度（機器狗在動） → 用 kp 基礎值，避免干擾
          允許範圍：0.85g ~ 1.15g 視為靜止，超出則線性降低信任度
        """
        q0, q1, q2, q3 = self._q0, self._q1, self._q2, self._q3

        # ── 加速度計合力 & 動態 kp 計算 ──────────
        acc_mag = math.sqrt(ax*ax + ay*ay + az*az)

        if acc_mag < 1e-6:
            # 自由落體，完全不信任加速度計
            ex = ey = ez = 0.0
            kp_eff = 0.0
        else:
            # 偏離 1g 的程度，0.15g 以內視為靜止（trust=1），超過則降低
            deviation = abs(acc_mag - 1.0)
            trust = max(0.0, 1.0 - deviation / 0.15)

            # 動態 kp：靜止 → kp_max，運動 → kp（基礎值）
            kp_eff = self._kp + (self._kp_max - self._kp) * trust

            # 正規化加速度
            inv = 1.0 / acc_mag
            ax *= inv; ay *= inv; az *= inv

            # 由目前四元數估計重力方向（機體座標系）
            vx = 2.0*(q1*q3 - q0*q2)
            vy = 2.0*(q0*q1 + q2*q3)
            vz = q0*q0 - q1*q1 - q2*q2 + q3*q3

            # 交叉乘積誤差 = 測量重力 × 估計重力
            ex = ay*vz - az*vy
            ey = az*vx - ax*vz
            ez = ax*vy - ay*vx

        # ── 積分項（消除陀螺儀穩態偏差）────────
        if self._ki > 0.0:
            self._ex_int += self._ki * ex * dt
            self._ey_int += self._ki * ey * dt
            self._ez_int += self._ki * ez * dt
            gx += self._ex_int
            gy += self._ey_int
            gz += self._ez_int

        # ── 比例修正（動態強度）──────────────────
        gx += kp_eff * ex
        gy += kp_eff * ey
        gz += kp_eff * ez

        # ── 四元數積分（一階龍格-庫塔）───────────
        half_dt = 0.5 * dt
        dq0 = (-q1*gx - q2*gy - q3*gz) * half_dt
        dq1 = ( q0*gx + q2*gz - q3*gy) * half_dt
        dq2 = ( q0*gy - q1*gz + q3*gx) * half_dt
        dq3 = ( q0*gz + q1*gy - q2*gx) * half_dt

        q0 += dq0; q1 += dq1; q2 += dq2; q3 += dq3

        # ── 四元數正規化 ─────────────────────────
        norm = 1.0 / math.sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3)
        self._q0 = q0 * norm
        self._q1 = q1 * norm
        self._q2 = q2 * norm
        self._q3 = q3 * norm

    # ════════════════════════════════════════════
    # 感測器讀取
    # ════════════════════════════════════════════

    def _read_imu(self) -> tuple[float, float, float, float, float, float]:
        """
        一次讀取 accel (ax,ay,az) 與 gyro (gx,gy,gz)。
        回傳加速度 (g)，角速度 (rad/s)。
        """
        raw = self._read_bytes(_REG_ACCEL_DATA_X1, 12)

        ax_raw, ay_raw, az_raw = struct.unpack_from(">hhh", raw, 0)
        gx_raw, gy_raw, gz_raw = struct.unpack_from(">hhh", raw, 6)

        ax = ax_raw / self._accel_scale
        ay = ay_raw / self._accel_scale
        az = az_raw / self._accel_scale

        DEG2RAD = math.pi / 180.0
        gx = gx_raw / self._gyro_scale * DEG2RAD
        gy = gy_raw / self._gyro_scale * DEG2RAD
        gz = gz_raw / self._gyro_scale * DEG2RAD

        return ax, ay, az, gx, gy, gz

    # ════════════════════════════════════════════
    # SPI 底層
    # ════════════════════════════════════════════

    def _write_reg(self, reg: int, value: int) -> None:
        self._spi.xfer2([reg & 0x7F, value])

    def _read_reg(self, reg: int) -> int:
        return self._spi.xfer2([reg | _SPI_READ, 0x00])[1]

    def _read_bytes(self, reg: int, length: int) -> bytes:
        buf = [0x00] * (length + 1)
        buf[0] = reg | _SPI_READ
        resp = self._spi.xfer2(buf)
        return bytes(resp[1:])

    # ════════════════════════════════════════════
    # 工具
    # ════════════════════════════════════════════

    def reset_heading(self) -> None:
        """
        將四元數重設為目前加速度計姿態（roll/pitch 對齊重力，yaw 歸零）。
        若機器狗需要「重新定義水平」可呼叫此函式。
        """
        ax, ay, az, _, _, _ = self._read_imu()
        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm < 1e-6:
            return
        ax /= norm; ay /= norm; az /= norm

        pitch = math.asin(-ax)
        roll  = math.atan2(ay, az)

        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cr, sr = math.cos(roll /2), math.sin(roll /2)

        self._q0 = cr*cp
        self._q1 = sr*cp
        self._q2 = cr*sp
        self._q3 = -sr*sp
        self._ex_int = self._ey_int = self._ez_int = 0.0

    def close(self) -> None:
        """釋放 SPI 資源。"""
        if self._spi:
            self._spi.close()
            self._spi = None

    def __enter__(self):
        self.begin()
        return self

    def __exit__(self, *_):
        self.close()


# ══════════════════════════════════════════════════════════════════════════════
# 直接執行測試
#   python icm42688_ahrs.py              ← 預設 500 Hz，Ctrl+C 結束
#   python icm42688_ahrs.py --rate 1000  ← 指定更新頻率
#   python icm42688_ahrs.py --bus 1 --cs 0  ← 指定 SPI bus/CS
# ══════════════════════════════════════════════════════════════════════════════

def _angle_bar(angle: float, limit: float = 90, width: int = 20) -> str:
    """將角度轉成文字進度條，方便在終端機快速判讀傾斜方向。"""
    clamped = max(-limit, min(limit, angle))
    pos = int((clamped / limit + 1.0) / 2.0 * (width - 1))
    bar = ["─"] * width
    bar[pos] = "●"
    return "[" + "".join(bar) + "]"


if __name__ == "__main__":
    import argparse
    import signal
    import sys

    parser = argparse.ArgumentParser(description="ICM-42688 AHRS 即時姿態顯示")
    parser.add_argument("--bus",    type=int,   default=0,          help="SPI bus 編號（預設 0）")
    parser.add_argument("--cs",     type=int,   default=0,          help="spi.open() CE index（預設 0）")
    parser.add_argument("--freq",   type=int,   default=10_000_000, help="SPI 頻率 Hz（預設 10M）")
    parser.add_argument("--rate",   type=int,   default=500,        help="更新頻率 Hz（預設 500）")
    parser.add_argument("--kp",     type=float, default=2.0,        help="Mahony Kp 基礎值（預設 2.0）")
    parser.add_argument("--kp-max", type=float, default=20.0,       help="Mahony Kp 靜止最大值（預設 20.0）")
    parser.add_argument("--ki",     type=float, default=0.01,       help="Mahony Ki（預設 0.01）")
    parser.add_argument("--no-clear", action="store_true",          help="不清除終端機（適合 pipe 輸出）")
    args = parser.parse_args()

    loop_dt = 1.0 / args.rate

    print(f"[ICM-42688] 初始化... bus={args.bus}, cs={args.cs}, "
          f"freq={args.freq/1e6:.1f} MHz, rate={args.rate} Hz, "
          f"kp={args.kp}, kp_max={args.kp_max}")

    imu = ICM42688_AHRS(
        bus=args.bus, cs_pin=args.cs, freq=args.freq,
        kp=args.kp, kp_max=args.kp_max, ki=args.ki,
    )

    try:
        imu.begin()
    except Exception as e:
        print(f"[錯誤] 初始化失敗：{e}")
        sys.exit(1)

    print("[ICM-42688] 初始化成功！按 Ctrl+C 結束\n")

    _running      = True
    loop_count    = 0
    actual_hz     = 0.0
    t_stat        = time.monotonic()

    def _on_sigint(sig, frame):
        global _running
        _running = False

    signal.signal(signal.SIGINT, _on_sigint)

    t_next = time.monotonic()

    while _running:
        imu.update()
        roll, pitch, yaw = imu.get_euler_deg()
        q = imu.get_quaternion()
        loop_count += 1

        now = time.monotonic()
        if now - t_stat >= 0.2:
            actual_hz  = loop_count / (now - t_stat)
            loop_count = 0
            t_stat     = now

            bar_roll  = _angle_bar(roll,  limit=90)
            bar_pitch = _angle_bar(pitch, limit=90)

            if args.no_clear:
                print(
                    f"roll={roll:+7.2f}°  pitch={pitch:+7.2f}°  yaw={yaw:+7.2f}°"
                    f"  |  q=({q[0]:+.4f}, {q[1]:+.4f}, {q[2]:+.4f}, {q[3]:+.4f})"
                    f"  |  {actual_hz:.0f} Hz"
                )
            else:
                lines = [
                    "\033[2J\033[H",
                    "╔══════════════════════════════════════════════════╗",
                    "║         ICM-42688  姿態即時監測                  ║",
                    "╚══════════════════════════════════════════════════╝",
                    "",
                    f"  Roll  (X) : {roll:+8.2f}°   {bar_roll}",
                    f"  Pitch (Y) : {pitch:+8.2f}°   {bar_pitch}",
                    f"  Yaw   (Z) : {yaw:+8.2f}°   (6軸，有漂移)",
                    "",
                    f"  四元數 w={q[0]:+.4f}  x={q[1]:+.4f}  y={q[2]:+.4f}  z={q[3]:+.4f}",
                    "",
                    f"  更新頻率：{actual_hz:5.0f} Hz      Ctrl+C 結束",
                ]
                sys.stdout.write("\n".join(lines) + "\n")
                sys.stdout.flush()

        t_next += loop_dt
        sleep_t = t_next - time.monotonic()
        if sleep_t > 0:
            time.sleep(sleep_t)
        else:
            t_next = time.monotonic()

    imu.close()
    print("\n[ICM-42688] 已結束。")