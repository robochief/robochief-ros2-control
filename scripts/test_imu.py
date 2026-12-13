#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Log accel+gyro off crazyflie_imu_bridge.py's loopback ZMQ link and report rate.

    scripts/test_imu.py [duration_s] [--port PORT] [--csv PATH]

Default duration 10 s, port 5560 (crazyflie_imu_bridge.py's default). Run the
bridge script first -- this only subscribes, it doesn't touch the Crazyflie.

Validates the actual link CrazyflieImuHardware consumes (loopback ZMQ, 7
little-endian doubles: ax,ay,az,gx,gy,gz, then the bridge's time.monotonic()
receipt stamp), independent of building/running the C++ node -- useful
for hardware bring-up before ros2_control is even in the loop. For the raw
USB/CRTP link itself (no bridge, no ZMQ), see crazyflie-firmware's own
tools/pose_viz/pose_viz.py.
"""
import argparse
import csv
import struct
import sys
import time

import zmq


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('duration_s', nargs='?', type=float, default=10.0)
    ap.add_argument('--port', type=int, default=5560)
    ap.add_argument('--csv', default=None, help='optional path to log every sample to')
    args = ap.parse_args()

    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.connect(f"tcp://127.0.0.1:{args.port}")
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    sub.setsockopt(zmq.RCVTIMEO, 1000)

    csv_writer = None
    csv_file = None
    if args.csv:
        csv_file = open(args.csv, 'w', newline='')
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(['t', 'ax', 'ay', 'az', 'gx', 'gy', 'gz'])

    print(f"listening on tcp://127.0.0.1:{args.port} for {args.duration_s:.0f}s "
          f"(run scripts/crazyflie_imu_bridge.py first if nothing arrives)")

    samples = []  # (t, ax, ay, az, gx, gy, gz)
    ages = []     # seconds from bridge receipt to here
    t0 = time.time()
    last_report = t0
    n_bad = 0

    try:
        while time.time() - t0 < args.duration_s:
            try:
                raw = sub.recv()
            except zmq.Again:
                continue
            if len(raw) != 8 * 7:
                n_bad += 1
                continue
            *vals, stamp = struct.unpack('<7d', raw)
            # The bridge stamps with time.monotonic() and this runs on the same
            # host, so the two clocks are directly comparable.
            ages.append(time.monotonic() - stamp)
            t = time.time() - t0
            samples.append((t, *vals))
            if csv_writer:
                csv_writer.writerow([t, *vals, stamp])

            now = time.time()
            if now - last_report >= 1.0:
                recent = [s for s in samples if s[0] > t - 1.0]
                print(f"  t={t:5.1f}s  n={len(samples):5d}  "
                      f"~{len(recent):4d} Hz  "
                      f"accel=({vals[0]:+.2f},{vals[1]:+.2f},{vals[2]:+.2f}) m/s^2  "
                      f"gyro=({vals[3]:+.3f},{vals[4]:+.3f},{vals[5]:+.3f}) rad/s")
                last_report = now
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()

    if not samples:
        print("\nNo samples received -- is crazyflie_imu_bridge.py running "
              f"and publishing on port {args.port}?")
        sys.exit(1)

    duration = samples[-1][0] - samples[0][0]
    hz = (len(samples) - 1) / duration if duration > 0 else 0.0
    dts = [samples[i][0] - samples[i - 1][0] for i in range(1, len(samples))]
    jitter = (sum((d - 1 / hz) ** 2 for d in dts) / len(dts)) ** 0.5 if dts and hz > 0 else 0.0

    def stats(idx, name):
        col = [s[idx] for s in samples]
        return f"{name}: min={min(col):+.4f} max={max(col):+.4f} mean={sum(col)/len(col):+.4f}"

    print(f"\n=== {len(samples)} samples over {duration:.2f}s ===")
    print(f"measured rate: {hz:.1f} Hz  (inter-sample jitter std: {jitter*1000:.2f} ms)")
    a = sorted(ages)
    print(f"sample age, bridge receipt -> here: median {a[len(a)//2]*1000:.2f} ms  "
          f"p99 {a[min(int(0.99*len(a)), len(a)-1)]*1000:.2f} ms  max {a[-1]*1000:.2f} ms")
    if n_bad:
        print(f"WARNING: {n_bad} malformed messages ignored (wrong size -- bridge "
              f"script version mismatch?)")
    print(stats(1, "accel.x"))
    print(stats(2, "accel.y"))
    print(stats(3, "accel.z"))
    print(stats(4, "gyro.x "))
    print(stats(5, "gyro.y "))
    print(stats(6, "gyro.z "))
    if args.csv:
        print(f"\nlogged to {args.csv}")


if __name__ == '__main__':
    main()
