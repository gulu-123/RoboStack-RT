"""Run from the workspace root. Set MUJOCO_TEST_VCAN to test an idle vcan."""

import os
from pathlib import Path
import re
import select
import struct
import zlib

import mujoco as mj
import pytest
import can_protocol as c
from mujoco_motor_sim import Drive, MODEL


@pytest.mark.parametrize(
    "ident,fields,name",
    [
        (c.RPDO, (0x12345678, 1.5, -2.5, c.Control.ENABLE), "kCommandWire"),
        (c.TPDO, (0xFEDCBA98, -1.25, 2.5, 0.0, -4.0, c.Status.FAULT), "kFeedbackWire"),
        (c.HEARTBEAT, (c.Node.STOPPED, 0x89ABCDEF), "kHeartbeatWire"),
        (c.EMCY, (c.Error.BUS_OFF, 0xA5), "kEmcyWire"),
    ],
)
def test_cpp_golden(ident: int, fields: tuple[int | float, ...], name: str) -> None:
    path = (
        Path(__file__).resolve().parents[2]
        / "src/robostack_protocol/test/test_codec.cpp"
    )
    body = path.read_text().split(name + "{", 1)[1].split("};", 1)[0]
    wire = bytes(int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", body))
    assert c.encode(ident, *fields) == wire
    assert c.decode(ident, wire) == fields
    with pytest.raises(ValueError):
        c.decode(ident, wire[:-1])


def cmd(word: c.Control = c.Control.ENABLE) -> bytes:
    return c.encode(c.RPDO, 123, 25.0, -21.0, word)


def test_crc_and_padding() -> None:
    assert zlib.crc32(b"123456789") == 0xCBF43926
    data = bytearray(c.encode(c.TPDO, 2, 0.0, 0.0, 0.0, 0.0, 0))
    data[31] = 255
    assert c.decode(c.TPDO, data)[0] == 2
    data[23] = 1
    with pytest.raises(c.CrcError):
        c.decode(c.TPDO, data)
    with pytest.raises(ValueError):
        c.encode(c.RPDO, 1, float("nan"), 1.0, 1)
    with pytest.raises(ValueError):
        c.decode(c.EMCY, b"\xff\xff\0")
    bad = struct.pack("<IffB3x", 0, 1.0, 1.0, 3)
    with pytest.raises(ValueError, match="Control"):
        c.decode(c.RPDO, bad + struct.pack("<I", zlib.crc32(bad)))


def test_watchdog_handshake_and_heartbeat() -> None:
    drive = Drive()
    drive.command(cmd(), 0)
    assert drive.target == (20.0, -20.0)
    assert drive.tick(50) == [(c.HEARTBEAT, c.encode(c.HEARTBEAT, 2, 50))]
    assert drive.tick(51) == [(c.EMCY, b"\x01\x10\x01")]
    drive.command(cmd(), 52)
    assert drive.state == c.Status.FAULT and drive.target == (0.0, 0.0)
    assert drive.tick(100) == [(c.HEARTBEAT, c.encode(c.HEARTBEAT, 3, 100))]
    drive.command(cmd(c.Control.DISABLE), 101)
    assert drive.state == c.Status.READY
    drive.command(cmd(), 102)
    assert drive.state == c.Status.RUNNING
    drive.command(cmd(c.Control.ESTOP), 103)
    assert drive.state == c.Status.FAULT
    assert not drive.tick(104)


def test_crc_latch_and_wrap() -> None:
    drive = Drive()
    drive.seq = c.MASK
    drive.command(b"", 0)
    assert drive.state == c.Status.READY
    corrupt = bytes(20)
    drive.command(corrupt, 1)
    assert drive.tick(1) == [(c.EMCY, b"\x02\x10\x02")]
    assert drive.seq == 0
    drive.command(corrupt, 2)
    assert drive.tick(2) == []
    drive.command(cmd(c.Control.DISABLE), 3)
    drive.command(corrupt, 4)
    assert drive.tick(4) == [(c.EMCY, b"\x02\x10\x02")]


def test_fault_hold_requires_new_disable() -> None:
    drive = Drive()
    drive.inject(100, 100)
    drive.command(cmd(c.Control.DISABLE), 115)
    drive.tick(201)
    drive.command(cmd(), 202)
    assert drive.state == c.Status.FAULT
    drive.command(cmd(c.Control.DISABLE), 203)
    drive.command(cmd(), 204)
    assert drive.state == c.Status.RUNNING


def test_motion_turn_brake() -> None:
    model = mj.MjModel.from_xml_path(str(MODEL))
    assert model.opt.timestep == 0.002
    data = mj.MjData(model)
    data.ctrl[:] = 4, 4
    mj.mj_step(model, data, nstep=500)
    assert 0.17 < data.qpos[0] < 0.21 and abs(data.qpos[1]) < 0.002
    data.ctrl[:] = 1, 7
    mj.mj_step(model, data, nstep=500)
    assert data.qvel[5] > 0.4
    data.ctrl[:] = 0
    mj.mj_step(model, data, nstep=250)
    assert max(abs(data.qvel[-2:])) < 0.08


@pytest.mark.skipif(
    not os.getenv("MUJOCO_TEST_VCAN"), reason="requires idle virtual bus"
)
def test_vcan_filter() -> None:
    name = os.environ["MUJOCO_TEST_VCAN"]
    assert name.startswith("vcan")
    rx = c.Bus(name)
    tx = c.Bus(name)
    try:
        assert not select.select([rx.sock], [], [], 0.15)[0]
        tx.send(c.HEARTBEAT, c.encode(c.HEARTBEAT, 1, 0))
        tx.send(c.RPDO, cmd(c.Control.DISABLE))
        assert select.select([rx.sock], [], [], 0.2)[0]
        assert list(rx.receive()) == [(c.RPDO, cmd(c.Control.DISABLE))]
    finally:
        tx.close()
        rx.close()
