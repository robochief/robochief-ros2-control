#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""
motor_check.py — detect and spin-test all three VESC motors one by one.

Topology (from README / robochief.ros2_control.xacro):
  /dev/vesc0 ──USB─→ VESC index 0 (direct)  ──CAN─→ VESC index 1 (can_id=2)
                                                   └→ VESC index 2 (can_id=3)

No ROS required. Talks the raw VESC wire protocol directly.
Safe to run before bringing up ros2_control.

Usage:
  python3 scripts/motor_check.py [options]

  --device /dev/vesc0   serial port (default: /dev/vesc0)
  --baud 115200         baud rate (default: 115200)
  --can-ids 1 2 3       CAN IDs for each VESC index (default: 1 2 3)
                        Index 0 is the USB-direct VESC; its CAN ID is stored
                        but never used for CAN forwarding.
  --pole-pairs 7        motor pole pairs (default: 7)
  --gear-ratio 1.0      gear ratio (default: 1.0)
  --test-erpm 3000      peak eRPM for spin test (default: 3000)
                        3000 eRPM ≈ 71 mechanical RPM with 7 pole pairs
  --ramp-steps 20       number of steps in each ramp (default: 20)
  --ramp-step-ms 150    milliseconds between ramp steps (default: 150)
  --hold-s 3.0          seconds to hold at peak RPM (default: 3.0)
  --probe-timeout-ms 500  milliseconds to wait for telemetry reply (default: 500)
"""

import argparse
import math
import select
import signal
import struct
import sys
import termios
import time
import tty


# ---------------------------------------------------------------------------
# VESC wire protocol (matches vesc_packet.cpp exactly)
# ---------------------------------------------------------------------------

COMM_GET_VALUES  = 4
COMM_SET_CURRENT = 6
COMM_SET_RPM     = 8
COMM_FORWARD_CAN = 34


def _crc16(data: bytes) -> int:
    """CRC-16/XMODEM: poly=0x1021, init=0x0000, no reflect, no final XOR."""
    crc = 0x0000
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = (crc << 1) ^ 0x1021
            else:
                crc <<= 1
            crc &= 0xFFFF
    return crc


def _frame(payload: bytes) -> bytes:
    n = len(payload)
    crc = _crc16(payload)
    crc_bytes = bytes([(crc >> 8) & 0xFF, crc & 0xFF])
    if n <= 255:
        return bytes([0x02, n]) + payload + crc_bytes + bytes([0x03])
    else:
        return bytes([0x03, (n >> 8) & 0xFF, n & 0xFF]) + payload + crc_bytes + bytes([0x03])


def _wrap_can(can_id: int, inner: bytes) -> bytes:
    return bytes([COMM_FORWARD_CAN, can_id]) + inner


def _make_set_rpm(erpm: int) -> bytes:
    return bytes([COMM_SET_RPM]) + struct.pack(">i", erpm)


def _make_get_values() -> bytes:
    return bytes([COMM_GET_VALUES])


def _make_set_current_zero() -> bytes:
    """Release motor (coast) by setting current to 0 A."""
    return bytes([COMM_SET_CURRENT]) + struct.pack(">i", 0)


def _build_packet(vesc_index: int, can_ids: list, payload: bytes) -> bytes:
    if vesc_index == 0:
        return _frame(payload)
    return _frame(_wrap_can(can_ids[vesc_index], payload))


def _defragment(buf: bytearray) -> tuple[list[bytes], bytearray]:
    """Extract complete valid frames from a rolling byte buffer.
    Returns (list_of_payloads, remaining_buf)."""
    results = []
    pos = 0
    while pos < len(buf):
        if buf[pos] not in (0x02, 0x03):
            pos += 1
            continue

        start = buf[pos]
        if start == 0x02:
            if pos + 2 > len(buf):
                break
            payload_len = buf[pos + 1]
            header_len = 2
        else:
            if pos + 3 > len(buf):
                break
            payload_len = (buf[pos + 1] << 8) | buf[pos + 2]
            header_len = 3

        frame_size = header_len + payload_len + 3
        if pos + frame_size > len(buf):
            break

        end_pos = pos + header_len + payload_len + 2
        if buf[end_pos] != 0x03:
            pos += 1
            continue

        payload_bytes = bytes(buf[pos + header_len: pos + header_len + payload_len])
        crc_hi = buf[pos + header_len + payload_len]
        crc_lo = buf[pos + header_len + payload_len + 1]
        actual_crc = (crc_hi << 8) | crc_lo
        if _crc16(payload_bytes) == actual_crc:
            results.append(payload_bytes)
        pos += frame_size

    return results, buf[pos:]


def _parse_get_values(payload: bytes) -> dict | None:
    """Parse COMM_GET_VALUES reply. Returns dict or None on failure."""
    if len(payload) < 54:
        return None
    if payload[0] != COMM_GET_VALUES:
        return None

    offset = 1

    def ri16():
        nonlocal offset
        v = struct.unpack_from(">h", payload, offset)[0]
        offset += 2
        return v

    def ri32():
        nonlocal offset
        v = struct.unpack_from(">i", payload, offset)[0]
        offset += 4
        return v

    def ru8():
        nonlocal offset
        v = payload[offset]
        offset += 1
        return v

    temp_mos      = ri16() / 10.0
    temp_motor    = ri16() / 10.0
    current_motor = ri32() / 100.0
    ri32()  # current_in
    ri32()  # id
    ri32()  # iq
    duty_cycle    = ri16() / 1000.0
    erpm          = float(ri32())
    v_in          = ri16() / 10.0
    ri32()  # amp_hours
    ri32()  # amp_hours_charged
    ri32()  # watt_hours
    ri32()  # watt_hours_charged
    tachometer     = ri32()
    tachometer_abs = ri32()
    fault_code     = ru8()

    return {
        "temp_mos":      temp_mos,
        "temp_motor":    temp_motor,
        "current_motor": current_motor,
        "duty_cycle":    duty_cycle,
        "erpm":          erpm,
        "v_in":          v_in,
        "tachometer":    tachometer,
        "tachometer_abs": tachometer_abs,
        "fault_code":    fault_code,
    }



# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------

def _open_serial(device: str, baud: int):
    import os
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    # Set baud rate. Meaningless if this is actually a USB CDC-ACM virtual
    # port (check `udevadm info -a -n <device> | grep idVendor`) rather than
    # a real UART -- most MCU CDC-ACM firmware ignores SET_LINE_CODING for
    # throughput purposes. Still harmless to set either way.
    b = getattr(termios, f"B{baud}", None)
    if b is None:
        raise ValueError(f"Unsupported baud rate {baud} (no termios.B{baud} on this system)")
    attrs[4] = b   # ispeed
    attrs[5] = b   # ospeed
    attrs[6][termios.VMIN]  = 0
    attrs[6][termios.VTIME] = 1   # 0.1 s read timeout
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    import io
    return io.FileIO(fd, "r+b", closefd=True)


def _read_available(serial_file, timeout_s: float) -> bytes:
    """Read all bytes available within timeout_s, return raw bytes."""
    data = bytearray()
    deadline = time.monotonic() + timeout_s
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        ready, _, _ = select.select([serial_file], [], [], remaining)
        if not ready:
            break
        chunk = serial_file.read(256)
        if chunk:
            data.extend(chunk)
    return bytes(data)


def _write_packet(serial_file, packet: bytes):
    serial_file.write(packet)
    serial_file.flush()


# ---------------------------------------------------------------------------
# Motor probe and spin test
# ---------------------------------------------------------------------------

def probe_motor(serial_file, vesc_index: int, can_ids: list, timeout_ms: int) -> dict | None:
    """Send GET_VALUES and wait for a reply. Returns parsed vals or None."""
    pkt = _build_packet(vesc_index, can_ids, _make_get_values())
    _write_packet(serial_file, pkt)

    # Flush any stale bytes before sending
    while True:
        r, _, _ = select.select([serial_file], [], [], 0)
        if not r:
            break
        serial_file.read(256)

    rx_buf = bytearray()
    deadline = time.monotonic() + timeout_ms / 1000.0
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        ready, _, _ = select.select([serial_file], [], [], max(remaining, 0))
        if not ready:
            break
        chunk = serial_file.read(256)
        if chunk:
            rx_buf.extend(chunk)

    frames, _ = _defragment(rx_buf)
    for payload in frames:
        vals = _parse_get_values(payload)
        if vals is not None:
            return vals
    return None


def send_rpm(serial_file, vesc_index: int, can_ids: list, erpm: int):
    pkt = _build_packet(vesc_index, can_ids, _make_set_rpm(erpm))
    _write_packet(serial_file, pkt)


def send_zero_all(serial_file, can_ids: list):
    for i in range(3):
        pkt = _build_packet(i, can_ids, _make_set_rpm(0))
        _write_packet(serial_file, pkt)


def erpm_to_rpm(erpm: float, pole_pairs: int, gear_ratio: float) -> float:
    return erpm / (pole_pairs * gear_ratio)


def spin_test(serial_file, vesc_index: int, can_ids: list,
              test_erpm: int, ramp_steps: int, ramp_step_ms: int, hold_s: float,
              pole_pairs: int, gear_ratio: float):
    """Ramp up, hold, ramp down, collect telemetry along the way."""
    name = f"VESC {vesc_index + 1} (index {vesc_index})"
    print(f"\n  Ramp UP  →  {test_erpm} eRPM "
          f"({erpm_to_rpm(test_erpm, pole_pairs, gear_ratio):.0f} mech RPM)")

    rx_buf = bytearray()

    def drain_and_print(label: str):
        ready, _, _ = select.select([serial_file], [], [], 0.05)
        if ready:
            chunk = serial_file.read(512)
            if chunk:
                rx_buf.extend(chunk)
        frames, remaining = _defragment(rx_buf)
        rx_buf.clear()
        rx_buf.extend(remaining)
        for payload in frames:
            vals = _parse_get_values(payload)
            if vals:
                print(f"    [{label}] eRPM={vals['erpm']:+8.0f}  "
                      f"I={vals['current_motor']:+5.1f}A  "
                      f"V={vals['v_in']:.1f}V  "
                      f"T_mos={vals['temp_mos']:.1f}°C  "
                      f"fault={vals['fault_code']}")

    # Ramp up
    for step in range(1, ramp_steps + 1):
        target = int(test_erpm * step / ramp_steps)
        send_rpm(serial_file, vesc_index, can_ids, target)
        # Request telemetry from this VESC so we get feedback
        pkt = _build_packet(vesc_index, can_ids, _make_get_values())
        _write_packet(serial_file, pkt)
        time.sleep(ramp_step_ms / 1000.0)
        drain_and_print(f"ramp {step:2d}/{ramp_steps}")

    # Hold
    print(f"  Holding at {test_erpm} eRPM for {hold_s:.1f} s ...")
    deadline = time.monotonic() + hold_s
    while time.monotonic() < deadline:
        send_rpm(serial_file, vesc_index, can_ids, test_erpm)
        pkt = _build_packet(vesc_index, can_ids, _make_get_values())
        _write_packet(serial_file, pkt)
        time.sleep(0.1)
        drain_and_print("hold")

    # Ramp down
    print(f"  Ramp DOWN →  0 eRPM")
    for step in range(ramp_steps, -1, -1):
        target = int(test_erpm * step / ramp_steps)
        send_rpm(serial_file, vesc_index, can_ids, target)
        pkt = _build_packet(vesc_index, can_ids, _make_get_values())
        _write_packet(serial_file, pkt)
        time.sleep(ramp_step_ms / 1000.0)
        drain_and_print(f"ramp {ramp_steps - step:2d}/{ramp_steps}")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Detect and spin-test all three VESC motors one by one.")
    parser.add_argument("--device",          default="/dev/vesc0",
                        help="Serial device (default: /dev/vesc0)")
    parser.add_argument("--baud",            type=int, default=115200,
                        help="Baud rate (default: 115200)")
    parser.add_argument("--can-ids",         type=int, nargs=3, default=[1, 2, 3],
                        metavar=("ID1", "ID2", "ID3"),
                        help="CAN IDs for VESC indices 0/1/2 (default: 1 2 3). "
                             "Index 0 is USB-direct; ID1 is stored but not used for forwarding.")
    parser.add_argument("--pole-pairs",      type=int, default=7,
                        help="Motor pole pairs (default: 7)")
    parser.add_argument("--gear-ratio",      type=float, default=1.0,
                        help="Gear ratio (default: 1.0)")
    parser.add_argument("--test-erpm",       type=int, default=3000,
                        help="Peak eRPM for spin test (default: 3000 ≈ 71 mech RPM @ 7pp)")
    parser.add_argument("--ramp-steps",      type=int, default=20,
                        help="Number of steps in each ramp (default: 20)")
    parser.add_argument("--ramp-step-ms",    type=int, default=150,
                        help="Milliseconds between ramp steps (default: 150)")
    parser.add_argument("--hold-s",          type=float, default=3.0,
                        help="Seconds to hold at peak RPM (default: 3.0)")
    parser.add_argument("--probe-timeout-ms", type=int, default=500,
                        help="ms to wait for telemetry reply during probe (default: 500)")
    parser.add_argument("--skip-spin",       action="store_true",
                        help="Only probe motors, do not run spin test")
    args = parser.parse_args()

    print("=" * 60)
    print("robochief motor_check.py")
    print("=" * 60)
    print(f"Device   : {args.device}  @{args.baud} baud")
    print(f"CAN IDs  : index 0 → {args.can_ids[0]} (USB-direct, ID unused)")
    print(f"           index 1 → CAN {args.can_ids[1]}")
    print(f"           index 2 → CAN {args.can_ids[2]}")
    print(f"Pole pairs: {args.pole_pairs}   Gear ratio: {args.gear_ratio}")
    print(f"Test eRPM : {args.test_erpm} "
          f"({erpm_to_rpm(args.test_erpm, args.pole_pairs, args.gear_ratio):.0f} mech RPM)")
    print()

    # Open serial port
    try:
        serial_file = _open_serial(args.device, args.baud)
    except Exception as e:
        print(f"ERROR: Cannot open {args.device}: {e}")
        print("  • Check the USB cable is plugged in")
        print("  • Run: ls /dev/ttyACM* /dev/vesc*")
        print("  • Check udev rule: sudo udevadm control --reload && sudo udevadm trigger")
        sys.exit(1)

    # Ensure motors stop on exit
    def emergency_stop(signum=None, frame=None):
        print("\n[!] Stopping all motors ...")
        try:
            send_zero_all(serial_file, args.can_ids)
            time.sleep(0.1)
            send_zero_all(serial_file, args.can_ids)
        except Exception:
            pass
        serial_file.close()
        sys.exit(0)

    signal.signal(signal.SIGINT, emergency_stop)
    signal.signal(signal.SIGTERM, emergency_stop)

    # -----------------------------------------------------------------------
    # Phase 1: Detect motors
    # -----------------------------------------------------------------------
    print("Phase 1: Probing motors (GET_VALUES) ...")
    print(f"  Probe timeout: {args.probe_timeout_ms} ms per VESC\n")

    detected = []
    labels = [
        "VESC 1  [USB-direct, index 0]",
        f"VESC 2  [CAN ID {args.can_ids[1]}, index 1]",
        f"VESC 3  [CAN ID {args.can_ids[2]}, index 2]",
    ]
    for idx in range(3):
        print(f"  Probing {labels[idx]} ...", end="", flush=True)
        vals = probe_motor(serial_file, idx, args.can_ids, args.probe_timeout_ms)
        if vals is not None:
            detected.append(idx)
            print(f" OK  "
                  f"V_in={vals['v_in']:.1f}V  "
                  f"eRPM={vals['erpm']:+.0f}  "
                  f"T_mos={vals['temp_mos']:.1f}°C  "
                  f"fault={vals['fault_code']}")
        else:
            print(f" NO REPLY  (not detected)")

    print()
    if not detected:
        print("No VESCs responded. Aborting.")
        print("Tips:")
        print("  • Ensure VESC #1 is powered and connected via USB")
        print("  • Check baud rate matches VESC Tool setting (usually 115200)")
        print("  • CAN slaves (#2 and #3) require VESC #1 to be powered first")
        emergency_stop()

    print(f"Detected {len(detected)}/3 VESCs: indices {detected}")

    missing = [i for i in range(3) if i not in detected]
    if missing:
        print(f"WARNING: VESCs at indices {missing} did not respond.")
        print("  • Verify CAN wiring and 120-ohm termination resistors")
        print("  • Confirm CAN IDs are set correctly in VESC Tool")
        print()

    if args.skip_spin:
        print("--skip-spin: not running spin test.")
        emergency_stop()
        return

    # -----------------------------------------------------------------------
    # Phase 2: Spin test — one motor at a time
    # -----------------------------------------------------------------------
    print("Phase 2: Spin test — one motor at a time")
    print(f"  Peak eRPM    : {args.test_erpm}")
    print(f"  Ramp profile : {args.ramp_steps} steps × {args.ramp_step_ms} ms "
          f"= {args.ramp_steps * args.ramp_step_ms / 1000:.1f} s up/down")
    print(f"  Hold time    : {args.hold_s} s")
    print()
    print("  WARNING: wheels will turn! Lift the robot clear of the floor,")
    print("           or press Ctrl-C at any time to emergency-stop.")
    print()
    input("  Press Enter to begin spin test (Ctrl-C to abort) ...")

    for idx in detected:
        print(f"\n{'─' * 50}")
        print(f"Testing {labels[idx]}")
        print(f"{'─' * 50}")
        try:
            spin_test(
                serial_file, idx, args.can_ids,
                args.test_erpm, args.ramp_steps, args.ramp_step_ms, args.hold_s,
                args.pole_pairs, args.gear_ratio,
            )
        except Exception as e:
            print(f"  ERROR during spin test: {e}")
            send_zero_all(serial_file, args.can_ids)
            time.sleep(0.2)
            continue

        # Final probe after spin
        print("  Final telemetry after spin ...")
        vals = probe_motor(serial_file, idx, args.can_ids, 600)
        if vals:
            print(f"    V_in={vals['v_in']:.1f}V  "
                  f"eRPM={vals['erpm']:+.0f}  "
                  f"T_mos={vals['temp_mos']:.1f}°C  "
                  f"fault={vals['fault_code']}")
        else:
            print("    (no reply)")

        # Pause between motors
        if idx != detected[-1]:
            print("\n  Pausing 2 s before next motor ...")
            send_zero_all(serial_file, args.can_ids)
            time.sleep(2.0)

    print(f"\n{'=' * 60}")
    print("Spin test complete.")
    emergency_stop()


if __name__ == "__main__":
    main()
