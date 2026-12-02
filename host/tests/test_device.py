"""End-to-end: calibration tools against FakeSuit over real UDP sockets."""
import socket

import numpy as np
import pytest

from kinesis import protocol as P
from kinesis.calibrate import calibrate_accel, calibrate_mag
from kinesis.device import DeviceLink, FakeSuit


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@pytest.fixture
def suit_and_link():
    dp, cp = free_port(), free_port()
    suit = FakeSuit(data_port=dp, cmd_port=cp, nodes=3).start()
    link = DeviceLink(None, cmd_port=cp, data_port=dp, bind="127.0.0.1")
    yield suit, link
    link.close()
    suit.stop()


def test_discovery_and_commands(suit_and_link):
    suit, link = suit_and_link
    assert link.device == "127.0.0.1"
    info = link.command("INFO")
    assert info[-1] == "OK INFO" and sum(l.startswith("NODE") for l in info) == 3
    assert link.command("MODE RAW9") == ["OK MODE 2"]
    frames = link.collect(0.3, P.TYPE_RAW9)
    assert frames and set(frames[-1].mag) == {0, 1, 2}
    assert link.command("BOGUS")[0].startswith("ERR")


def test_mag_calibration_end_to_end(suit_and_link):
    suit, link = suit_and_link
    suit.motion = "tumble"
    before = [suit.calibrated_mag_error_deg(i) for i in range(3)]
    cals = calibrate_mag(link, start=lambda: None, seconds=12.0, log=lambda *a: None)
    assert set(cals) == {0, 1, 2}
    errs = []
    for _ in range(50):          # sample the error over the ongoing tumble
        errs.append([suit.calibrated_mag_error_deg(i) for i in range(3)])
        suit._step_motion()
    errs = np.array(errs)
    assert max(before) > 5
    assert np.median(errs) < 1.5, errs.max(axis=0)
    assert suit.mode == P.TYPE_QUAT          # tool leaves the suit streaming orientations


def test_accel_calibration_end_to_end(suit_and_link):
    suit, link = suit_and_link
    suit.motion = "face"

    def prompt(k, text):
        suit.face = k
    cals = calibrate_accel(link, prompt, seconds=0.6, log=lambda *a: None)
    for i, c in cals.items():
        assert np.allclose(c.bias, suit.acc_bias[i], atol=0.05)
        assert np.allclose(c.scale, suit.acc_scale[i], atol=0.01)   # raw = true / scale + bias
        assert c.rms_error < 0.1
    assert all(suit.cal[i].acc_valid for i in cals)


def test_choose_accel_explains_and_respects_choice():
    from kinesis.calibrate import ACCEL_TRADEOFF, choose_accel

    out = []
    assert choose_accel(lambda q: "y", log=out.append) is True
    assert out[0] == ACCEL_TRADEOFF and "skip" in ACCEL_TRADEOFF.lower()
    assert choose_accel(lambda q: "", log=lambda *a: None) is False
    assert choose_accel(None, log=lambda *a: None) is False
    assert choose_accel(lambda q: "n", assume=True, log=lambda *a: None) is True
    assert choose_accel(lambda q: "y", assume=False, log=lambda *a: None) is False
