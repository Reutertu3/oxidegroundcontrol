#!/usr/bin/env python3
"""Read-only report of a MAVLink vehicle: message rates, GPS, sensor health, version and some parameters.

It sends only requests (heartbeat, PARAM_REQUEST_READ, MAV_CMD_REQUEST_MESSAGE). It never sets a parameter, never
arms and never sends a command that moves the vehicle. Close Oxide first: a serial port has one user.

usage: .tools/venv/bin/python testing/vehicle_report.py [DEVICE] [--seconds N] [--params NAME,NAME,...]
"""

import argparse
import collections
import glob
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")  # MAVLink 2 fields, for example GPS_RAW_INT.h_acc
from pymavlink import mavutil  # noqa: E402

PARAMS = [
    # ArduPilot 4.6 and later: GPS1_*, GPS2_*. Before: GPS_TYPE, GPS_TYPE2, GPS_GNSS_MODE, GPS_RATE_MS.
    "GPS1_TYPE", "GPS2_TYPE", "GPS_TYPE", "GPS_TYPE2", "GPS1_GNSS_MODE", "GPS_GNSS_MODE", "GPS1_RATE_MS",
    "GPS_AUTO_CONFIG", "GPS_INJECT_TO", "SERIAL0_PROTOCOL", "SERVO_BLH_AUTO", "SERVO_BLH_MASK",
    "SERVO_BLH_TMOUT", "MOT_PWM_TYPE", "FRAME_CLASS", "FRAME_TYPE",
]

FIX = ["No GPS", "No fix", "2D fix", "3D fix", "DGPS", "RTK float", "RTK fixed", "Static", "PPP"]


def device(arg):
    if arg:
        return arg
    found = sorted(glob.glob("/dev/serial/by-id/*ArduPilot*") + glob.glob("/dev/serial/by-id/*PX4*"))
    if not found:
        sys.exit("no flight controller in /dev/serial/by-id; give the device")
    return found[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("device", nargs="?")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--params", default=",".join(PARAMS))
    a = ap.parse_args()

    dev = device(a.device)
    m = mavutil.mavlink_connection(dev, baud=115200, source_system=255, source_component=190)
    hb = m.wait_heartbeat(timeout=10)
    if hb is None:
        sys.exit(f"{dev}: no heartbeat in 10 s")
    print(f"device     {dev}")
    print(f"vehicle    sys {m.target_system} comp {m.target_component} "
          f"type {mavutil.mavlink.enums['MAV_TYPE'][hb.type].name} "
          f"autopilot {mavutil.mavlink.enums['MAV_AUTOPILOT'][hb.autopilot].name} "
          f"armed {bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)}")

    m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                            mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)

    counts = collections.Counter()
    last = {}
    end = time.time() + a.seconds
    next_hb = 0.0
    while time.time() < end:
        if time.time() > next_hb:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            next_hb = time.time() + 1.0
        msg = m.recv_match(blocking=True, timeout=0.2)
        if msg is None or msg.get_type() == "BAD_DATA":
            continue
        counts[msg.get_type()] += 1
        last[msg.get_type()] = msg

    print(f"\nmessages in {a.seconds:.0f} s (rate in Hz)")
    for name, n in sorted(counts.items()):
        print(f"  {name:28} {n / a.seconds:6.1f}")

    v = last.get("AUTOPILOT_VERSION")
    if v:
        sw = v.flight_sw_version
        print(f"\nfirmware   {sw >> 24}.{(sw >> 16) & 0xff}.{(sw >> 8) & 0xff} "
              f"git {bytes(v.flight_custom_version).hex()[:8]} board {v.board_version:#x}")

    g = last.get("GPS_RAW_INT")
    print("\nGPS_RAW_INT", "missing" if g is None else
          f"fix {FIX[g.fix_type] if g.fix_type < len(FIX) else g.fix_type}, {g.satellites_visible} satellites, "
          f"HDOP {g.eph / 100 if g.eph != 65535 else '-'}, "
          f"h_acc {g.h_acc / 1000:.2f} m{' (unknown)' if g.h_acc in (0, 0xFFFFFFFF) else ''}, "
          f"position {'yes' if g.lat or g.lon else 'no'}")
    for name in ("GPS2_RAW", "GPS_STATUS", "GPS_RTK", "GPS2_RTK"):
        print(f"{name:11}", "sent" if name in last else "not sent")

    s = last.get("SYS_STATUS")
    if s:
        bad = s.onboard_control_sensors_enabled & ~s.onboard_control_sensors_health
        names = [f.name.removeprefix("MAV_SYS_STATUS_SENSOR_")
                 for bit, f in mavutil.mavlink.enums["MAV_SYS_STATUS_SENSOR"].items()
                 if bit and bad & bit and f.name != "MAV_SYS_STATUS_SENSOR_ENUM_END"]
        print(f"\nsensors    enabled but unhealthy: {', '.join(names) or 'none'}")
        print(f"battery    {s.voltage_battery / 1000:.2f} V, {s.battery_remaining} %")

    texts = [msg for name, msg in last.items() if name == "STATUSTEXT"]
    for t in texts:
        print(f"statustext {t.text}")

    print("\nparameters")
    for name in [p for p in a.params.split(",") if p]:
        m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.5)
        while p is not None and p.param_id != name:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1.5)
        print(f"  {name:18} {'(none)' if p is None else f'{p.param_value:g}'}")


if __name__ == "__main__":
    main()
