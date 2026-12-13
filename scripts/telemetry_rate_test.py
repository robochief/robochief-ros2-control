#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""
telemetry_rate_test.py — measure the real achievable GET_VALUES (rpm/eRPM +
the rest of the telemetry bundle) rate over /dev/vesc0, definitively, instead
of reasoning about it from the configured baud rate.

Why this exists: /dev/vesc0 is a USB CDC-ACM virtual serial port (VESC's own
STM32 Virtual COM Port, idVendor 0483 idProduct 5740 -- see udev/99-vesc.rules),
not a real UART. The configured termios baud rate is very likely IGNORED by
the actual USB transfer -- most MCU CDC-ACM firmware accepts SET_LINE_CODING
but doesn't throttle bulk-endpoint throughput to match it. So the "115200
baud -> ~5ms per 59-byte reply" math used to justify VescTransport's request
pipelining (see vesc_transport.cpp) may not describe the real bottleneck at
all. This script measures it directly instead of assuming.

Sends ONLY GET_VALUES requests -- never a SET_RPM/SET_CURRENT command -- so
it is safe to run with the wheels on the ground.

Reuses the wire protocol from motor_check.py (same directory, no ROS needed).

Usage:
  python3 scripts/telemetry_rate_test.py [--duration 5] [--in-flight 2]
                                          [--baud-sweep 115200 230400 921600 1000000]

Modes (run in sequence, each for --duration seconds):
  single-usb    : hammer VESC index 0 (USB-direct) alone, 1 request in flight.
                  Isolates the raw single-exchange floor with no CAN hop.
  single-can    : same, but VESC index 1 (CAN-forwarded). Isolates the CAN
                  hop's contribution by comparison with single-usb.
  round-robin-1 : all 3 wheels, round-robin, 1 request in flight (the OLD
                  strict wait-for-reply-then-send-next behavior).
  round-robin-N : all 3 wheels, round-robin, --in-flight requests in flight
                  (the CURRENT VescTransport design, default N=2).

For each mode this reports, per wheel: replies/sec actually achieved, and
both the round-trip latency (send -> matching reply) and the inter-arrival
period (successive updates to the same wheel's cache) -- the second number
is the one that answers "how fast can I actually pull rpm telemetry."
With --baud-sweep, the whole thing repeats once per baud value so you can
see directly whether raising the baud rate changes anything.
"""

import argparse
import os
import select
import statistics
import sys
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from motor_check import (  # noqa: E402
    _build_packet, _defragment, _make_get_values, _open_serial, _parse_get_values,
    _write_packet,
)

# Generous vs. VescTransport's production 5ms timeout: here we want to
# *measure* the real round trip, not assume it's short and discard everything
# slower than a guess.
REQUEST_TIMEOUT_S = 0.5


def run_round_robin(serial_file, can_ids, wheel_sequence, max_in_flight, duration_s):
    """Round-robin GET_VALUES over wheel_sequence, up to max_in_flight requests
    outstanding at once (matches VescTransport's pipelined design when >1,
    the old strict wait-per-reply design when ==1).

    Returns {wheel: [(arrival_monotonic, round_trip_latency_s), ...]}.
    """
    fd = serial_file.fileno()
    pending = deque()  # [wheel, sent_monotonic]
    next_i = 0
    rx_buf = bytearray()
    per_wheel = {w: [] for w in set(wheel_sequence)}

    def send_next():
        nonlocal next_i
        w = wheel_sequence[next_i % len(wheel_sequence)]
        next_i += 1
        _write_packet(serial_file, _build_packet(w, can_ids, _make_get_values()))
        pending.append([w, time.monotonic()])

    deadline = time.monotonic() + duration_s
    while time.monotonic() < deadline:
        while len(pending) < max_in_flight:
            send_next()

        ready, _, _ = select.select([fd], [], [], 0.02)
        if ready:
            chunk = serial_file.read(4096)
            if chunk:
                rx_buf.extend(chunk)

        frames, remaining = _defragment(rx_buf)
        rx_buf = bytearray(remaining)
        now = time.monotonic()
        for payload in frames:
            vals = _parse_get_values(payload)
            if vals is not None and pending:
                w, sent_t = pending.popleft()
                per_wheel[w].append((now, now - sent_t))

        if pending and (time.monotonic() - pending[0][1]) > REQUEST_TIMEOUT_S:
            pending.popleft()  # dead/slow reply -- don't stall the others

    return per_wheel


def summarize(per_wheel: dict, duration_s: float) -> str:
    lines = []
    for w in sorted(per_wheel):
        samples = per_wheel[w]
        n = len(samples)
        hz = n / duration_s
        lines.append(f"    wheel {w}: {n:5d} replies  ({hz:6.1f} Hz achieved)")
        if n == 0:
            continue
        latencies_ms = [lat * 1000.0 for _, lat in samples]
        lines.append(
            f"              round-trip latency (ms): "
            f"min={min(latencies_ms):5.1f} mean={statistics.mean(latencies_ms):5.1f} "
            f"median={statistics.median(latencies_ms):5.1f} max={max(latencies_ms):5.1f}"
        )
        if n > 1:
            arrivals = [t for t, _ in samples]
            periods_ms = [(b - a) * 1000.0 for a, b in zip(arrivals, arrivals[1:])]
            lines.append(
                f"              inter-arrival period (ms), i.e. actual refresh rate: "
                f"min={min(periods_ms):5.1f} mean={statistics.mean(periods_ms):5.1f} "
                f"median={statistics.median(periods_ms):5.1f} max={max(periods_ms):5.1f}"
            )
    return "\n".join(lines)


def run_all_modes(device, baud, can_ids, duration_s, in_flight):
    print(f"\n{'=' * 70}")
    print(f"Baud: {baud}")
    print(f"{'=' * 70}")

    try:
        serial_file = _open_serial(device, baud)
    except Exception as e:
        print(f"  ERROR opening {device} @ {baud}: {e}")
        return

    try:
        modes = [
            ("single-usb (index 0, 1 in flight)", [0], 1),
            ("single-can (index 1, 1 in flight)", [1], 1),
            ("round-robin-1 (3 wheels, old strict wait)", [0, 1, 2], 1),
            (f"round-robin-{in_flight} (3 wheels, pipelined)", [0, 1, 2], in_flight),
        ]
        for label, sequence, n_in_flight in modes:
            print(f"\n  --- {label} for {duration_s:.1f}s ---")
            per_wheel = run_round_robin(serial_file, can_ids, sequence, n_in_flight, duration_s)
            print(summarize(per_wheel, duration_s))
    finally:
        serial_file.close()


def main():
    parser = argparse.ArgumentParser(
        description="Measure the real achievable VESC GET_VALUES telemetry rate.")
    parser.add_argument("--device", default="/dev/vesc0")
    parser.add_argument("--baud", type=int, default=115200,
                        help="Baud rate to test (ignored if --baud-sweep is given)")
    parser.add_argument("--baud-sweep", type=int, nargs="+", default=None,
                        metavar="BAUD",
                        help="Run the full test once per baud value, e.g. "
                             "--baud-sweep 115200 230400 460800 921600 1000000")
    parser.add_argument("--can-ids", type=int, nargs=3, default=[1, 2, 3],
                        metavar=("ID1", "ID2", "ID3"))
    parser.add_argument("--duration", type=float, default=5.0,
                        help="Seconds per mode (default: 5)")
    parser.add_argument("--in-flight", type=int, default=2,
                        help="Requests kept in flight for the pipelined round-robin "
                             "mode -- matches VescTransport's kMaxInFlight (default: 2)")
    args = parser.parse_args()

    print("=" * 70)
    print("robochief telemetry_rate_test.py")
    print("Sends GET_VALUES only -- no motor commands. Safe with wheels down.")
    print("=" * 70)

    bauds = args.baud_sweep if args.baud_sweep else [args.baud]
    for baud in bauds:
        run_all_modes(args.device, baud, args.can_ids, args.duration, args.in_flight)

    print(f"\n{'=' * 70}")
    print("Done. Compare 'inter-arrival period' across modes/bauds above --")
    print("that's the number that answers how fast rpm telemetry can actually")
    print("be pulled per wheel, not the requested/nominal rate.")
    print("=" * 70)


if __name__ == "__main__":
    main()
