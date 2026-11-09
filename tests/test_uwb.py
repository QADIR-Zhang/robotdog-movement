import serial
import struct
import time

# =========================
# UART 設定
# =========================
SERIAL_PORT = '/dev/serial0'
BAUDRATE = 115200

ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)

buffer = bytearray()
azimuth_list = []

# =========================
# 參數
# =========================
FRONT = 180.0
TOLERANCE = 25.0
TRIM = 5


# =========================
# trimmed mean
# =========================
def trimmed_mean(lst, trim=5):
    if not lst:
        return None

    if len(lst) <= 2 * trim:
        return sum(lst) / len(lst)

    lst = sorted(lst)
    lst = lst[trim:-trim]
    return sum(lst) / len(lst)


# =========================
# parse azimuth
# =========================
def parse_azimuth(frame: bytes):
    if len(frame) < 26:
        return None

    try:
        return float(struct.unpack('>h', frame[24:26])[0])
    except:
        return None


# =========================
# direction classifier
# =========================
def classify_direction(az):
    if az is None:
        return None

    diff = (az - FRONT + 180) % 360 - 180

    if abs(diff) <= TOLERANCE:
        return "Forward"
    elif diff < 0:
        return "Left"
    else:
        return "Right"


# =========================
# 工業級 parser（重點修正）
# =========================
def parse_buffer():
    global buffer

    while True:
        idx = buffer.find(b'\xFF\xFF\xFF\xFF')

        # 沒 header → 清掉避免無限累積
        if idx == -1:
            buffer.clear()
            return

        # resync：丟掉 header 前雜訊
        if idx > 0:
            buffer = buffer[idx:]
            continue

        # 至少要能讀 length
        if len(buffer) < 6:
            return

        packet_len = struct.unpack('>H', buffer[4:6])[0]

        # 防呆（避免錯 length 造成卡死）
        if packet_len < 0 or packet_len > 2048:
            buffer = buffer[4:]  # skip header
            continue

        total_len = 4 + 2 + packet_len + 1

        # 等資料補齊
        if len(buffer) < total_len:
            return

        frame = buffer[:total_len]
        buffer = buffer[total_len:]

        az = parse_azimuth(frame)
        if az is not None:
            azimuth_list.append(az)


# =========================
# main loop
# =========================
start_time = time.time()

print("UWB Stable Azimuth + Direction System Start")

try:
    while True:
        data = ser.read(1024)
        if data:
            buffer.extend(data)

        # parse all available frames
        parse_buffer()

        # 每 1 秒輸出一次
        if time.time() - start_time >= 1.0:

            az_avg = trimmed_mean(azimuth_list, TRIM)
            direction = classify_direction(az_avg)

            if az_avg is not None:
                print(f"Azimuth: {az_avg:.2f}° | Direction: {direction}")
            else:
                print("No valid data")

            azimuth_list.clear()
            start_time = time.time()

except KeyboardInterrupt:
    print("Stopped by user")

finally:
    ser.close()