import serial
import struct
import time
import statistics


class UwbReader:

    HEADER = b'\xFF\xFF\xFF\xFF'

    def __init__(self, port='/dev/serial0', baud=115200):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.buffer = bytearray()

    @staticmethod
    def _parse_frame(frame: bytes):
        try:
            distance = struct.unpack('>I', frame[20:24])[0]
            azimuth = float(struct.unpack('>h', frame[24:26])[0])
            return distance, azimuth
        except:
            return None, None

    def _parse_buffer(self, distance_list, az_list):

        while True:
            idx = self.buffer.find(self.HEADER)

            if idx == -1:
                self.buffer.clear()
                return

            if idx > 0:
                self.buffer = self.buffer[idx:]
                continue

            if len(self.buffer) < 6:
                return

            packet_len = struct.unpack('>H', self.buffer[4:6])[0]

            if packet_len < 0 or packet_len > 2048:
                self.buffer = self.buffer[4:]
                continue

            total_len = 4 + 2 + packet_len + 1

            if len(self.buffer) < total_len:
                return

            frame = self.buffer[:total_len]
            self.buffer = self.buffer[total_len:]

            distance, az = self._parse_frame(frame)

            if distance is not None:
                distance_list.append(distance)

            if az is not None:
                az_list.append(az)

    def _filter(self, lst, trim=5):

        if not lst:
            return None

        if len(lst) >= 3 and statistics.pstdev(lst) > 160:
            return None

        lst = sorted(lst)

        if len(lst) > 2 * trim:
            lst = lst[trim:-trim]

        return sum(lst) / len(lst)

    @staticmethod
    def _classify(az, distance, tolerance):

        if az is None or distance is None:
            return None
        print(f"Distance: {distance} cm, Azimuth: {az} deg")
        if distance < 120:
            return None

        diff = az % 360 - 180

        if abs(diff) <= tolerance:
            return "Forward"
        elif diff < 0:
            return "Right"
        else:
            return "Left"

    def get_direction(self, timeout=1.0, trim_count=5, front_tolerance_deg=20.0):

        start = time.time()

        distance_list = []
        az_list = []

        while time.time() - start < timeout:

            data = self.ser.read(1024)

            if data:
                self.buffer.extend(data)

            self._parse_buffer(distance_list, az_list)

        distance_avg = self._filter(distance_list, trim_count)
        az_avg = self._filter(az_list, trim_count)

        return self._classify(
            az_avg,
            distance_avg,
            front_tolerance_deg
        )