"""Run as root on an idle wbcan interface configured by setup_wbcan.sh."""

import errno
import os
from pathlib import Path
import socket
import struct
import time
from typing import Iterator
import zlib

import pytest


IFACE = os.getenv("WBCAN_TEST_IFACE", "")
pytestmark = pytest.mark.skipif(not IFACE, reason="set WBCAN_TEST_IFACE")
DEBUG = Path("/sys/kernel/debug/wbcan") / IFACE
FD = struct.Struct("=IBB2x64s")
CAN_RAW_ERR_FILTER = 2
CAN_ERR_BUSOFF = 0x40


def configure(**values: int) -> None:
    for name, value in values.items():
        (DEBUG / name).write_text(f"{value}\n")


def channel() -> socket.socket:
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 0)
    sock.settimeout(0.25)
    sock.bind((IFACE,))
    return sock


def frame(seq: int, can_id: int = 0x201) -> bytes:
    data = struct.pack("<IffffB3x", seq, 1.0, 2.0, 3.0, 4.0, 1)
    return FD.pack(can_id, 32, 4, data + struct.pack("<I", zlib.crc32(data)))


Pair = tuple[socket.socket, socket.socket]


@pytest.fixture
def bus() -> Iterator[Pair]:
    configure(reset=1)
    try:
        with channel() as tx, channel() as rx:
            yield tx, rx
    finally:
        configure(reset=1)


def test_fd_echo(bus: Pair) -> None:
    tx, rx = bus
    tx.send(frame(1))
    assert rx.recv(72) == frame(1)
    tx.settimeout(0.02)
    with pytest.raises(TimeoutError):
        tx.recv(72)


def test_drop_matching_only(bus: Pair) -> None:
    tx, rx = bus
    configure(filter_can_id=0x201, drop_next_n=5, enable=1)
    for i in range(5):
        tx.send(frame(i))
        tx.send(frame(i, 0x321))
        assert rx.recv(72) == frame(i, 0x321)
    tx.send(frame(5))
    assert rx.recv(72) == frame(5)
    assert dict(line.split() for line in (DEBUG / "stats").read_text().splitlines())[
        "dropped_frames"
    ] == "5"


def test_three_bad_crcs_then_clean(bus: Pair) -> None:
    tx, rx = bus
    configure(corrupt_next_n=3, enable=1)
    for i in range(4):
        tx.send(frame(i))
        data = FD.unpack(rx.recv(72))[3]
        valid = zlib.crc32(data[:24]) == struct.unpack_from("<I", data, 24)[0]
        assert valid == (i == 3)


def test_delayed_close(bus: Pair) -> None:
    tx, rx = bus
    configure(delay_us=5000, jitter_us=1000, enable=1)
    start = time.monotonic_ns()
    tx.send(frame(1))
    tx.close()
    assert rx.recv(72) == frame(1)
    elapsed_us = (time.monotonic_ns() - start) / 1000
    # 4..6 ms plus 2 ms dispatch tolerance in the VM.
    assert 4000 <= elapsed_us <= 8000


def test_tx_pause(bus: Pair) -> None:
    tx, rx = bus
    tx.setblocking(False)
    configure(tx_pause=1)
    with pytest.raises(OSError) as error:
        for i in range(128):
            tx.send(frame(i))
    assert error.value.errno == errno.ENOBUFS
    configure(tx_pause=0)
    assert rx.recv(72) == frame(0)
    tx.send(frame(999))
    assert any(rx.recv(72) == frame(999) for _ in range(128))


def test_bus_off(bus: Pair) -> None:
    _, rx = bus
    rx.setsockopt(socket.SOL_CAN_RAW, CAN_RAW_ERR_FILTER, CAN_ERR_BUSOFF)
    configure(inject_bus_off=1)
    assert struct.unpack_from("=I", rx.recv(72))[0] == socket.CAN_ERR_FLAG | CAN_ERR_BUSOFF
