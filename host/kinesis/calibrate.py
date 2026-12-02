"""`kinesis calibrate setup|accel|mag`: guided calibration against a live suit (or FakeSuit)."""
from __future__ import annotations

from typing import Callable

import numpy as np

from . import protocol as P
from .calib import AccelCal, MagCal, face_instructions, fit_accel, fit_mag
from .device import DeviceLink

Prompt = Callable[[int, str], None]

ACCEL_TRADEOFF = """\
Accelerometer calibration is optional (about 2 minutes per sensor: six still poses).

  If you run it:
    + each sensor's bias and scale error is measured and removed, so "down" is exact;
    + roll and pitch (tilt) of every segment are steadier and more accurate;
    + worth it for clinic angle measurements, slow precise moves and long takes.

  If you skip it:
    - the factory values are used; every 0.01 g of uncorrected bias tilts "down" by about 0.6 deg;
    - modern chips (ICM-45686, ICM-42688-P) are usually close enough for animation and live avatars;
    - older MPU-6050 boards gain the most from it.

  You can run it later at any time with `kinesis calibrate accel`; it is saved on the suit.
"""


def choose_accel(ask: Callable[[str], str] | None, assume: bool | None = None,
                 log=print) -> bool:
    """Explain the accelerometer trade-off, then return whether to run it.

    `assume` (from --with-accel / --skip-accel) wins; with no way to ask, it is skipped."""
    log(ACCEL_TRADEOFF)
    if assume is not None:
        log("  Running accelerometer calibration." if assume else "  Skipping accelerometer calibration.")
        return assume
    if ask is None:
        log("  No terminal to ask: skipping accelerometer calibration.")
        return False
    answer = ask("  Run accelerometer calibration now? [y/N] ").strip().lower()
    return answer in ("y", "yes")


def _ok(lines: list[str]) -> None:
    if not lines or not lines[-1].startswith("OK"):
        raise RuntimeError(f"suit replied: {lines}")


def _node_ids(frames: list[P.Frame], ok_only: bool = True) -> list[int]:
    ids = set()
    for f in frames:
        for i in f.raw:
            if not ok_only or f.status.get(i, 0) == P.STATUS_OK:
                ids.add(i)
    return sorted(ids)


def calibrate_accel(link: DeviceLink, prompt: Prompt, nodes: list[int] | None = None,
                    seconds: float = 2.0, save: bool = True, log=print) -> dict[int, AccelCal]:
    """Six static poses -> per-axis bias and scale for every node in `nodes` (default: all)."""
    ids = nodes
    if ids is None:
        _ok(link.command("MODE RAW"))
        ids = _node_ids(link.collect(0.5, P.TYPE_RAW))
    for i in ids:
        _ok(link.command(f"CLEARACC {i}"))
    _ok(link.command("MODE RAW"))
    means: dict[int, list[np.ndarray]] = {i: [] for i in ids}
    for k, text in enumerate(face_instructions()):
        prompt(k, text)
        link.flush(0.4)                                   # let the sensor settle
        frames = link.collect(seconds, P.TYPE_RAW)
        for i in ids:
            acc = np.array([f.raw[i][0] for f in frames if i in f.raw])
            if len(acc) < 10:
                raise RuntimeError(f"node {i}: no data during pose {k + 1}")
            if acc.std(axis=0).max() > 0.3:
                log(f"  node {i}: moved during pose {k + 1} (std {acc.std(axis=0).max():.2f} m/s^2)")
            means[i].append(acc.mean(axis=0))
    out = {}
    for i in ids:
        cal = fit_accel(np.array(means[i]))
        _ok(link.command(cal.command(i)))
        out[i] = cal
        log(f"  node {i}: bias {np.round(cal.bias, 3)} scale {np.round(cal.scale, 4)} "
            f"residual {cal.rms_error:.3f} m/s^2")
    if save:
        _ok(link.command("SAVE"))
    _ok(link.command("MODE QUAT"))
    return out


def calibrate_mag(link: DeviceLink, start: Callable[[], None], seconds: float = 40.0,
                  nodes: list[int] | None = None, save: bool = True, log=print) -> dict[int, MagCal]:
    """Tumble the sensors through every direction; fit offset, soft iron and alignment."""
    _ok(link.command("MODE RAW9"))
    ids = nodes if nodes is not None else _node_ids(link.collect(0.5, P.TYPE_RAW9))
    for i in ids:
        _ok(link.command(f"CLEARMAG {i}"))
    start()
    link.flush(0.2)
    frames = link.collect(seconds, P.TYPE_RAW9)
    out = {}
    for i in ids:
        rows = [(f.t_us, f.raw[i][1], f.mag[i]) for f in frames if i in f.mag]
        if len(rows) < 300:
            log(f"  node {i}: only {len(rows)} samples, skipped")
            continue
        t = np.array([r[0] for r in rows], float) / 1e6
        dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.01
        gyr = np.array([r[1] for r in rows])
        mag = np.array([r[2] for r in rows])
        if np.linalg.norm(mag, axis=1).max() < 1e-6:
            log(f"  node {i}: no magnetometer, skipped")
            continue
        cal = fit_mag(mag, gyr, dt)
        _ok(link.command(cal.command(i)))
        out[i] = cal
        log(f"  node {i}: {cal.method} fit, field spread {cal.spread * 100:.1f}% "
            f"({'good' if cal.spread < 0.03 else 'check for metal nearby and repeat'})")
    if save:
        _ok(link.command("SAVE"))
    _ok(link.command("MODE QUAT"))
    return out
