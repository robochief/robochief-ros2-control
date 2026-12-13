#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Bridge a Crazyflie/Bolt's onboard gyro+accel to CrazyflieImuHardware.

    scripts/crazyflie_imu_bridge.py [uri] [period_ms]

Default uri usb://0, period 2 ms (500 Hz). cflib is the only available CRTP/USB
client (Python-only, no C++ port), so this process owns the actual USB link
and republishes samples over a loopback-only ZMQ PUB socket that
CrazyflieImuHardware (C++, inside the ros2_control node) subscribes to. This
never touches the network -- it's a private, single-consumer, same-machine
channel, which is also why the wire format is 7 raw little-endian doubles
(ax,ay,az,gx,gy,gz in m/s^2, rad/s, then a CLOCK_MONOTONIC stamp in seconds)
rather than protobuf: there's no second consumer or cross-repo schema to
justify one.

The stamp is this process's own receipt time (time.monotonic(), same clock
domain as clock_gettime(CLOCK_MONOTONIC) on the C++ side -- both processes
run on the same host, so the two are directly comparable), not the
Crazyflie's onboard log timestamp (a free-running ms counter in the packet
header, cflib's `on_data(timestamp, ...)` arg): that clock isn't
synchronized to the host's, so it can't be compared against VESC telemetry
timestamps or anything else off-board. Needed so slip estimation can line up
an IMU sample against a wheel-odometry sample by when they were actually
true, not by when ros2_control's read() happened to observe each.

Logs gyro.{x,y,z} [deg/s] and acc.{x,y,z} [Gs] -- see stabilizer.c -- and
converts to SI (rad/s, m/s^2) before publishing, so nothing downstream has to
know these came from a Crazyflie rather than any other IMU.

gyro.{x,y,z} is a direct, per-sample-filtered sensor read (not gated by the
complementary estimator's 250 Hz fusion cycle the way stateEstimate.q was in
pose_viz.py) -- measured up to 500-1000 Hz, comfortably above any ros2_control
update_rate this project runs.

Same CONTROL_START_BLOCK_V2 trick as pose_viz.py: cflib's own LogConfig.start()
sends CONTROL_START_BLOCK (uint8 x 10 ms), capping at 100 Hz; V2 (=8, uint16 ms,
log.c:427) has always been accepted by the firmware and gets us below that.
"""
import struct
import sys
import time

import cflib.crtp
import zmq
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crtp.crtpstack import CRTPPacket, CRTPPort

_args = [a for a in sys.argv[1:] if not a.startswith('--')]
URI = _args[0] if _args else 'usb://0'
PERIOD_MS = int(_args[1]) if len(_args) > 1 else 2
ZMQ_PORT = 5560

CONTROL_START_BLOCK_V2, CONTROL_STOP_BLOCK, CONTROL_CH = 8, 4, 1
G_TO_MPS2 = 9.80665
DEG_TO_RAD = 3.141592653589793 / 180.0

_pub = None


def on_data(_ts, data, _logconf):
    stamp = time.monotonic()
    ax = data['acc.x'] * G_TO_MPS2
    ay = data['acc.y'] * G_TO_MPS2
    az = data['acc.z'] * G_TO_MPS2
    gx = data['gyro.x'] * DEG_TO_RAD
    gy = data['gyro.y'] * DEG_TO_RAD
    gz = data['gyro.z'] * DEG_TO_RAD
    _pub.send(struct.pack('<7d', ax, ay, az, gx, gy, gz, stamp))


def _ctrl(cf, *payload):
    pk = CRTPPacket()
    pk.set_header(CRTPPort.LOGGING, CONTROL_CH)
    pk.data = bytes(payload)
    cf.send_packet(pk)


def start_v2(cf, block_id, period_ms):
    """Start a log block at a uint16 ms period -- cflib itself can't go below 10 ms."""
    _ctrl(cf, CONTROL_START_BLOCK_V2, block_id, period_ms & 0xFF, (period_ms >> 8) & 0xFF)


def main():
    global _pub
    ctx = zmq.Context()
    _pub = ctx.socket(zmq.PUB)
    # Bind (not connect): this process is the stable endpoint the C++ hardware
    # interface's Subscriber connects to, same PUB-binds/SUB-connects shape as
    # every other ZMQ pairing in this codebase.
    _pub.bind(f"tcp://127.0.0.1:{ZMQ_PORT}")
    print(f"publishing on tcp://127.0.0.1:{ZMQ_PORT}")

    cflib.crtp.init_drivers()
    # cflib validates period/10 as a nonzero uint8 (log.py:497), so a sub-10 ms
    # period here is rejected outright. Build at 10 ms, then V2-start at PERIOD_MS.
    lg = LogConfig(name='imu', period_in_ms=10)
    for v in ('acc.x', 'acc.y', 'acc.z', 'gyro.x', 'gyro.y', 'gyro.z'):
        lg.add_variable(v, 'float')
    lg.data_received_cb.add_callback(on_data)

    with SyncCrazyflie(URI) as scf:
        scf.cf.log.add_config(lg)
        lg.start()
        time.sleep(0.3)
        lg.stop()
        time.sleep(0.2)
        start_v2(scf.cf, lg.id, PERIOD_MS)
        print(f"streaming gyro+accel at {1000/PERIOD_MS:.0f} Hz requested "
              f"(period {PERIOD_MS} ms, V2 start). Ctrl-C to stop.")
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        finally:
            _ctrl(scf.cf, CONTROL_STOP_BLOCK, lg.id)


if __name__ == '__main__':
    main()
