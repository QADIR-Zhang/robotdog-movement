"""UWB Dual UART->USB reader and combined 1s aggregator.

此版本預設讀取 /dev/ttyUSB0 (左) 與 /dev/ttyUSB1 (右)，並將兩者數值相加。
使用 Threading 確保雙側同時採樣，總耗時仍維持在 timeout 設定值。
"""
from __future__ import annotations

import struct
import statistics
import time
import logging
import threading
from typing import Optional, List

import serial

LOG = logging.getLogger(__name__)

HEADER = b"\xFF\xFF\xFF\xFF"
HEADER_LEN = 4


class UwbReader:
    """單一 UWB 讀取驅動類別"""
    def __init__(self, device, baud: int = 115200, read_timeout: float = 0.1):
        self.device = device
        self.baud = baud
        self.read_timeout = read_timeout
        self.ser: Optional[serial.Serial] = None

    def open(self) -> None:
        if self.ser and self.ser.is_open:
            return

        self.ser = serial.Serial(self.device, self.baud, timeout=self.read_timeout)

        # 🔥 重點：清掉舊資料
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        time.sleep(0.1)

    def close(self) -> None:
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    @staticmethod
    def _frame_valid(frame: bytes) -> bool:
        if len(frame) < 2:
            return False
        xor = 0
        for b in frame[:-1]:
            xor ^= b
        return xor == frame[-1]

    @staticmethod
    def _extract_azimuth_from_frame(frame: bytes) -> Optional[int]:
        try:
            az_bytes = frame[26:28]
            (az,) = struct.unpack(">h", az_bytes)
            return int(az)
        except Exception:
            return None

    @staticmethod
    def _extract_azimuth_dis_from_frame(frame: bytes):
        try:
            az_bytes = frame[26:28]
            dis_bytes = frame[20:24]
            (az,) = struct.unpack(">h", az_bytes)
            (dis,) = struct.unpack(">i", dis_bytes)
            return float(az), float(dis)
        except Exception as e:
            print(f"解析 UWB frame 時發生錯誤: {e}")
            return None, None

    def get_azimuth_dis_once(self, timeout: float = 1.0, trim_count: int = 5):
        """
        Return:
            Optional[tuple[float, float]] -> (azimuth, distance)
        """

        if not self.ser or not self.ser.is_open:
            self.open()

        samples: list[tuple[float, float]] = []
        buffer = bytearray()
        t0 = time.time()

        try:
            while time.time() - t0 < timeout:
                data = self.ser.read(1024)
                if data:
                    buffer.extend(data)

                while True:
                    idx = buffer.find(b'\xFF\xFF\xFF\xFF')
                    if idx == -1:
                        buffer.clear()
                        break

                    if len(buffer) < idx + 6:
                        break

                    packet_len = int.from_bytes(buffer[idx + 4:idx + 6], "big")
                    total_len = 4 + 2 + packet_len + 1

                    if len(buffer) < idx + total_len:
                        break

                    frame = bytes(buffer[idx:idx + total_len])
                    buffer = buffer[idx + total_len:]

                    az, dis = self._extract_azimuth_dis_from_frame(frame)

                    if az is not None and dis is not None:
                        samples.append((az, dis))

        except Exception as e:
            print(f"讀取 UWB 時發生錯誤: {e}")

        # -----------------------------
        # 沒資料直接返回
        # -----------------------------
        if not samples:
            return None

        # -----------------------------
        # 拆開但不破壞關聯（統計用）
        # -----------------------------
        az_list = [s[0] for s in samples]
        dis_list = [s[1] for s in samples]

        # -----------------------------
        # 基本穩定性檢查（角度抖動）
        # -----------------------------
        if len(az_list) >= 3:
            if statistics.pstdev(az_list) > 40:
                return None

        # -----------------------------
        # 用 robust filter（保留 pairing）
        # -----------------------------
        az_mean = statistics.mean(az_list)
        dis_mean = statistics.mean(dis_list)

        az_std = statistics.pstdev(az_list) if len(az_list) > 1 else 0
        dis_std = statistics.pstdev(dis_list) if len(dis_list) > 1 else 0

        filtered: list[tuple[float, float]] = []

        for az, dis in samples:
            if (
                abs(az - az_mean) <= 2 * az_std and
                abs(dis - dis_mean) <= 2 * dis_std
            ):
                filtered.append((az, dis))

        if not filtered:
            return None

        # -----------------------------
        # optional trim（只作用在 filtered 後）
        # -----------------------------
        filtered.sort(key=lambda x: x[1])  # 用 distance 當排序基準

        if len(filtered) >= (trim_count * 2 + 1):
            filtered = filtered[trim_count:-trim_count]

        # -----------------------------
        # 最終平均（保持 pairing）
        # -----------------------------
        az_avg = sum(s[0] for s in filtered) / len(filtered)
        dis_avg = sum(s[1] for s in filtered) / len(filtered)

        return az_avg, dis_avg


class DualUwbReader:
    """管理雙路 UWB 並自動合併數值"""
    def __init__(self, port_l: str = "/dev/ttyUSB0", port_r: str = "/dev/ttyUSB1", baud: int = 115200):
        self.reader_l = UwbReader(device=port_l, baud=baud)
        self.reader_r = UwbReader(device=port_r, baud=baud)

    def __enter__(self) -> "DualUwbReader":
        self.reader_l.open()
        self.reader_r.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.reader_l.close()
        self.reader_r.close()

    def get_direction(self, timeout: float = 1.0, trim_count: int = 5, front_tolerance_deg: float = 25.0) -> str:
        try:
            """同時讀取左、右 UWB 並回傳兩者之和"""
            results = {"L": None, "R": None}

            def fetch_l():
                results["L"] = self.reader_l.get_azimuth_dis_once(timeout, trim_count)

            def fetch_r():
                results["R"] = self.reader_r.get_azimuth_dis_once(timeout, trim_count)

            # 啟動執行緒同步工作
            t_l = threading.Thread(target=fetch_l)
            t_r = threading.Thread(target=fetch_r)
            
            t_l.start()
            t_r.start()
            t_l.join()
            t_r.join()
            az_l, dis_l = None, None
            az_r, dis_r = None, None
            if results["R"] is not None:
                az_r, dis_r = results["R"]
            if results["L"] is not None:
                az_l, dis_l = results["L"]
            print(f"左 UWB: az={az_l}, dis={dis_l} | 右 UWB: az={az_r}, dis={dis_r}")
            if az_l is not None and az_r is not None:
                if dis_r < dis_l:
                    if az_r < -front_tolerance_deg:
                        return "Forward"
                    else:
                        return "Right"
                else:
                    if az_l < -front_tolerance_deg:
                        return "Forward"
                    else:
                        return "Left"
            elif az_l is not None:  
                if az_l < -front_tolerance_deg:
                    return "Forward"
                else:
                    return "Right"
            elif az_r is not None:
                if az_r > front_tolerance_deg:
                    return "Forward"
                else:
                    return "Left"
            else:
                return None
        except Exception as e:
            print(f"讀取雙路 UWB 時發生錯誤: {e}")
        return None

# --- 快速測試 ---
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    
    # 預設即為 USB0 與 USB1
    with DualUwbReader() as dual:
        while True:
            try:
                print("正在採樣雙路 UWB 數據（1秒）...")
                direction = dual.get_direction(timeout=1.0)
                
                if direction is not None:
                    print(f"判定方向: {direction}")
                    print("-" * 30)
                else:
                    print("未能獲取有效的 UWB 數據。")
                    pass
            except Exception as e:
                print(f"測試過程中發生錯誤: {e}")