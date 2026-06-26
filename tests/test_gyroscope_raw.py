#!/usr/bin/env python3
"""Read ICM-42688 gyroscope data over SPI on Raspberry Pi.

Expected WHO_AM_I value:
- 0x47 (ICM-42688-P)
"""

from __future__ import annotations

import argparse
import signal
import sys
import time
from dataclasses import dataclass

import spidev


# ICM-42688 bank 0 registers
REG_DEVICE_CONFIG = 0x11
REG_GYRO_DATA_X1 = 0x25
REG_PWR_MGMT0 = 0x4E
REG_GYRO_CONFIG0 = 0x4F
REG_WHO_AM_I = 0x75


@dataclass
class GyroSample:
	x_dps: float
	y_dps: float
	z_dps: float


class GyroSPI:
	def __init__(self, bus: int, device: int, speed_hz: int, mode: int) -> None:
		self.spi = spidev.SpiDev()
		self.spi.open(bus, device)
		self.spi.max_speed_hz = speed_hz
		self.spi.mode = mode

	def close(self) -> None:
		self.spi.close()

	def read_register(self, reg_addr: int) -> int:
		# SPI read: bit7=1
		tx = [reg_addr | 0x80, 0x00]
		rx = self.spi.xfer2(tx)
		return rx[1]

	def write_register(self, reg_addr: int, value: int) -> None:
		self.spi.xfer2([reg_addr & 0x7F, value & 0xFF])

	def read_multi(self, start_reg: int, length: int) -> list[int]:
		tx = [start_reg | 0x80] + [0x00] * length
		rx = self.spi.xfer2(tx)
		return rx[1:]

	def setup(self) -> int:
		# Soft reset then wait for device to boot.
		self.write_register(REG_DEVICE_CONFIG, 0x01)
		time.sleep(0.01)

		who_am_i = self.read_register(REG_WHO_AM_I)

		# PWR_MGMT0: gyro + accel in low-noise mode for stable gyro output.
		self.write_register(REG_PWR_MGMT0, 0x0F)
		time.sleep(0.02)

		# GYRO_CONFIG0:
		# FS_SEL = 000 (+/-2000 dps), ODR = 0110 (1 kHz)
		self.write_register(REG_GYRO_CONFIG0, 0x06)

		return who_am_i

	def _sensitivity_dps_per_lsb(self) -> float:
		# FS_SEL bits in GYRO_CONFIG0[7:5]
		cfg = self.read_register(REG_GYRO_CONFIG0)
		fs_sel = (cfg >> 5) & 0b111

		# dps/LSB from ICM-42688-P datasheet.
		# 0:2000, 1:1000, 2:500, 3:250, 4:125, 5:62.5, 6:31.25, 7:15.625
		dps_per_lsb = {
			0: 1.0 / 16.4,
			1: 1.0 / 32.8,
			2: 1.0 / 65.5,
			3: 1.0 / 131.0,
			4: 1.0 / 262.0,
			5: 1.0 / 524.3,
			6: 1.0 / 1048.6,
			7: 1.0 / 2097.2,
		}
		return dps_per_lsb[fs_sel]

	@staticmethod
	def _to_signed_16(high_byte: int, low_byte: int) -> int:
		value = (high_byte << 8) | low_byte
		if value & 0x8000:
			value -= 0x10000
		return value

	def read_gyro_dps(self) -> GyroSample:
		raw = self.read_multi(REG_GYRO_DATA_X1, 6)
		x_raw = self._to_signed_16(raw[0], raw[1])
		y_raw = self._to_signed_16(raw[2], raw[3])
		z_raw = self._to_signed_16(raw[4], raw[5])

		sensitivity = self._sensitivity_dps_per_lsb()

		return GyroSample(
			x_dps=x_raw * sensitivity,
			y_dps=y_raw * sensitivity,
			z_dps=z_raw * sensitivity,
		)


def parse_args() -> argparse.Namespace:
	parser = argparse.ArgumentParser(description="Read gyroscope data via SPI")
	parser.add_argument("--bus", type=int, default=0, help="SPI bus number (default: 0)")
	parser.add_argument("--device", type=int, default=0, help="SPI CS device (default: 0)")
	parser.add_argument(
		"--speed",
		type=int,
		default=5_000_000,
		help="SPI clock in Hz (default: 5000000)",
	)
	parser.add_argument("--mode", type=int, default=0, choices=[0, 1, 2, 3], help="SPI mode")
	parser.add_argument(
		"--interval",
		type=float,
		default=0.1,
		help="Read interval in seconds (default: 0.1)",
	)
	return parser.parse_args()


def main() -> int:
	args = parse_args()
	gyro = GyroSPI(args.bus, args.device, args.speed, args.mode)
	running = True

	def handle_sigint(_sig: int, _frame: object) -> None:
		nonlocal running
		running = False

	signal.signal(signal.SIGINT, handle_sigint)

	try:
		who_am_i = gyro.setup()
		print(f"WHO_AM_I = 0x{who_am_i:02X}")
		if who_am_i != 0x47:
			print(
				"Warning: unexpected WHO_AM_I. Check sensor model, SPI mode, wiring, and CS pin.",
				file=sys.stderr,
			)

		print("Press Ctrl+C to stop")
		while running:
			sample = gyro.read_gyro_dps()
			print(
				f"X: {sample.x_dps:8.2f} dps | "
				f"Y: {sample.y_dps:8.2f} dps | "
				f"Z: {sample.z_dps:8.2f} dps"
			)
			time.sleep(args.interval)

	except FileNotFoundError:
		print("/dev/spidev* not found. Enable SPI first.", file=sys.stderr)
		return 1
	except PermissionError:
		print("Permission denied for /dev/spidev*. Try sudo or add user to spi group.", file=sys.stderr)
		return 1
	finally:
		gyro.close()

	return 0


if __name__ == "__main__":
	raise SystemExit(main())
