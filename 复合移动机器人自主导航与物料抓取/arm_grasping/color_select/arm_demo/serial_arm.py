from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Iterable

import serial
from serial.tools import list_ports


CH340_VID = 0x1A86
CH340_PID = 0x7523
DEFAULT_BAUD = 115200


@dataclass(frozen=True)
class SerialDevice:
    port: str
    description: str
    hwid: str
    vid: int | None
    pid: int | None


def list_serial_devices() -> list[SerialDevice]:
    devices: list[SerialDevice] = []
    for item in list_ports.comports():
        devices.append(
            SerialDevice(
                port=item.device,
                description=item.description,
                hwid=item.hwid,
                vid=item.vid,
                pid=item.pid,
            )
        )
    return devices


def find_ch340_port() -> str:
    matches = [
        item
        for item in list_serial_devices()
        if item.vid == CH340_VID and item.pid == CH340_PID
    ]
    if len(matches) == 1:
        return matches[0].port
    if len(matches) > 1:
        ports = ", ".join(item.port for item in matches)
        raise RuntimeError(f"Multiple CH340 devices found: {ports}. Pass --port explicitly.")

    known = "\n".join(
        f"- {item.port}: {item.description} [{item.hwid}]" for item in list_serial_devices()
    )
    raise RuntimeError(
        "No CH340 device found with VID_1A86&PID_7523.\n"
        f"Detected serial devices:\n{known if known else '<none>'}"
    )


def validate_channel(channel: int) -> None:
    if channel < 0 or channel > 254:
        raise ValueError(f"channel must be 0..254, got {channel}")


def validate_pwm(pwm: int) -> None:
    if pwm < 500 or pwm > 2500:
        raise ValueError(f"pwm must be 500..2500, got {pwm}")


def validate_time_ms(time_ms: int) -> None:
    if time_ms < 0 or time_ms > 9999:
        raise ValueError(f"time_ms must be 0..9999, got {time_ms}")


def servo_command(channel: int, pwm: int, time_ms: int) -> str:
    validate_channel(channel)
    validate_pwm(pwm)
    validate_time_ms(time_ms)
    return f"#{channel:03d}P{pwm:04d}T{time_ms:04d}!"


def multi_servo_command(moves: dict[int, int], time_ms: int) -> str:
    if not moves:
        raise ValueError("moves must not be empty")
    parts = [servo_command(channel, pwm, time_ms) for channel, pwm in sorted(moves.items())]
    if len(parts) == 1:
        return parts[0]
    return "{" + "".join(parts) + "}"


class SerialArm:
    def __init__(
        self,
        port: str | None = None,
        baud: int = DEFAULT_BAUD,
        dtr: bool = False,
        rts: bool = False,
        dry_run: bool = True,
    ) -> None:
        self.port = port or find_ch340_port()
        self.baud = baud
        self.dtr = dtr
        self.rts = rts
        self.dry_run = dry_run

    def _open_serial(self) -> serial.Serial:
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baud
        ser.bytesize = serial.EIGHTBITS
        ser.parity = serial.PARITY_NONE
        ser.stopbits = serial.STOPBITS_ONE
        ser.timeout = 1
        ser.write_timeout = 3
        ser.dsrdtr = False
        ser.rtscts = False
        ser.dtr = self.dtr
        ser.rts = self.rts
        ser.open()
        return ser

    def _write_open_serial(self, ser: serial.Serial, text: str) -> None:
        ser.write(text.encode("ascii"))
        ser.flush()

    def send_text(self, text: str) -> None:
        print(f"ARM port={self.port} baud={self.baud} dry_run={self.dry_run} command={text}")
        if self.dry_run:
            return

        with self._open_serial() as ser:
            self._write_open_serial(ser, text)

    def stop(self) -> None:
        self.send_text("$DST!")

    def move(self, moves: dict[int, int], time_ms: int) -> None:
        self.send_text(multi_servo_command(moves, time_ms))

    def run_steps(self, steps: Iterable[tuple[str, dict[int, int], int]]) -> None:
        prepared_steps = [
            (label, multi_servo_command(moves, time_ms), time_ms)
            for label, moves, time_ms in steps
        ]

        if self.dry_run:
            for label, command, _ in prepared_steps:
                print(f"STEP {label}")
                print(f"ARM port={self.port} baud={self.baud} dry_run=True command={command}")
            return

        with self._open_serial() as ser:
            for label, command, time_ms in prepared_steps:
                print(f"STEP {label}")
                print(f"ARM port={self.port} baud={self.baud} dry_run=False command={command}")
                self._write_open_serial(ser, command)
                time.sleep(max(time_ms / 1000.0, 0.05))
