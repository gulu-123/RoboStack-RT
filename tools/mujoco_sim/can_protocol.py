"""RoboStack-RT little-endian CAN FD payloads and nonblocking Linux transport."""

import errno
import math
import socket
import struct
import zlib
from enum import IntEnum
from typing import Iterator

RPDO, TPDO, HEARTBEAT, EMCY = 0x101, 0x201, 0x701, 0x081
MASK = 0xFFFFFFFF
FRAME = struct.Struct("=IBB2x64s")
LAYOUT = {
    RPDO: struct.Struct("<IffB3x"),
    TPDO: struct.Struct("<IffffB3x"),
    HEARTBEAT: struct.Struct("<BI"),
    EMCY: struct.Struct("<HB"),
}
LENGTH = {RPDO: 20, TPDO: 32, HEARTBEAT: 5, EMCY: 3}


class Control(IntEnum):
    DISABLE = 0
    ENABLE = 1
    ESTOP = 2


class Status(IntEnum):
    READY = 0
    RUNNING = 1
    FAULT = 2


class Node(IntEnum):
    BOOT = 0
    PREOP = 1
    OPERATIONAL = 2
    STOPPED = 3


class Error(IntEnum):
    NONE = 0
    WATCHDOG = 0x1001
    CRC = 0x1002
    BUS_OFF = 0x2001


class CrcError(ValueError):
    """Correct length, incorrect checksum."""


def validate(ident: int, fields: tuple[int | float, ...]) -> None:
    if ident in (RPDO, TPDO):
        (Control if ident == RPDO else Status)(fields[-1])
        if not all(map(math.isfinite, fields[1:-1])):
            raise ValueError("Non-finite wheel data")
    else:
        (Node if ident == HEARTBEAT else Error)(fields[0])


def encode(ident: int, *fields: int | float) -> bytes:
    data = LAYOUT[ident].pack(*fields)
    validate(ident, fields)
    if ident in (RPDO, TPDO):
        data += struct.pack("<I", zlib.crc32(data))
    return data.ljust(LENGTH[ident], b"\0")


def decode(ident: int, data: bytes) -> tuple[int | float, ...]:
    if len(data) != LENGTH[ident]:
        raise ValueError("Invalid wire length")
    layout = LAYOUT[ident]
    if ident in (RPDO, TPDO):
        if (
            zlib.crc32(data[: layout.size])
            != struct.unpack_from("<I", data, layout.size)[0]
        ):
            raise CrcError("PDO checksum mismatch")
    fields = layout.unpack_from(data)
    validate(ident, fields)
    return fields


class Bus:
    """Receive only standard data frames. The caller owns close()."""

    def __init__(self, interface: str, ids: tuple[int, ...] = (RPDO,)) -> None:
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.drops = 0
        try:
            self.sock.setblocking(False)
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            self.sock.setsockopt(
                socket.SOL_CAN_RAW,
                socket.CAN_RAW_FILTER,
                b"".join(struct.pack("=II", i, 0xC00007FF) for i in ids),
            )
            self.sock.bind((interface,))
        except BaseException:
            self.close()
            raise

    def receive(self) -> Iterator[tuple[int, bytes]]:
        for _ in range(64):
            try:
                raw = self.sock.recv(FRAME.size)
            except BlockingIOError:
                break
            if len(raw) == FRAME.size:
                ident, length, flags, data = FRAME.unpack(raw)
                if length <= 64 and flags & 4:
                    yield ident, data[:length]

    def send(self, ident: int, data: bytes) -> None:
        if len(data) != LENGTH[ident]:
            raise ValueError("Invalid CAN FD length")
        try:
            if self.sock.send(FRAME.pack(ident, len(data), 4, data)) != FRAME.size:
                raise OSError("Short CAN FD write")
        except OSError as exc:
            if exc.errno not in (errno.EAGAIN, errno.ENOBUFS):
                raise
            self.drops += 1

    def close(self) -> None:
        self.sock.close()
