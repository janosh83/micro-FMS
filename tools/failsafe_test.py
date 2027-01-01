"""Failsafe tests in SITL with the FMS steering: does ArduPlane still leave GUIDED?

    gcs [ACTION]   the ground station's heartbeats stop
    rc [ACTION]    the RC link is lost (SIM_RC_FAIL = 1, no pulses)

ACTION is FS_LONG_ACTN for the test, default 1 (RTL); 0 (continue) shows what the default does.
The script is the ground station (system 255 on SERIAL1, port 5762) and the pilot: it turns on the
GCS failsafe (gcs), takes off, selects GUIDED, causes the failure, reports what the mode does, then
ends it. The FMS must be connected on SERIAL0 (5760). Parameters are set back at the end: SITL
keeps them between runs.

    docker compose up -d sitl
    cargo run -- tcpout:127.0.0.1:5760                                  # in another terminal
    docker compose exec -T sitl python3 - rc < tools/failsafe_test.py
    docker compose exec -T sitl python3 - rc 0 < tools/failsafe_test.py

Expected with ACTION 1: RTL about FS_LONG_TIMEOUT (5 s) after the failure. Results are in
docs/testing.md.
"""
import sys
import threading
import time

from pymavlink import mavutil

GUIDED, TAKEOFF = 15, 13
MODES = {0: "MANUAL", 5: "FBWA", 10: "AUTO", 11: "RTL", 12: "LOITER", 13: "TAKEOFF", 15: "GUIDED",
         1: "CIRCLE"}
WATCH_S = 30

test = sys.argv[1] if len(sys.argv) > 1 else ""
if test not in ("gcs", "rc"):
    sys.exit("usage: failsafe_test.py gcs|rc [FS_LONG_ACTN]")
long_action = int(sys.argv[2]) if len(sys.argv) > 2 else 1

m = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=255, source_component=190)
m.wait_heartbeat()
t0 = time.time()


def log(text):
    print(f"{time.time() - t0:6.1f}s  {text}", flush=True)


beating = threading.Event()
beating.set()


def heartbeats():
    while True:
        if beating.is_set():
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        time.sleep(1)


threading.Thread(target=heartbeats, daemon=True).start()
state = {"mode": None, "alt": 0.0}


def pump(seconds):
    """Reads messages for `seconds`, logging mode changes and ArduPilot's texts."""
    end = time.time() + seconds
    while time.time() < end:
        msg = m.recv_match(blocking=True, timeout=0.2)
        if msg is None:
            continue
        kind = msg.get_type()
        if kind == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.get_srcComponent() == 1:
            if msg.custom_mode != state["mode"]:
                state["mode"] = msg.custom_mode
                log(f"mode {MODES.get(msg.custom_mode, msg.custom_mode)}")
        elif kind == "GLOBAL_POSITION_INT":
            state["alt"] = msg.relative_alt / 1000
        elif kind == "STATUSTEXT" and "EKF" not in msg.text:
            log(f"text: {msg.text}")


def get_param(name):
    m.mav.param_request_read_send(1, 1, name.encode(), -1)
    while True:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
        if msg is None:
            raise RuntimeError(f"no reply for {name}")
        if msg.param_id == name:
            return msg.param_value


def set_param(name, value):
    m.mav.param_set_send(1, 1, name.encode(), value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.3)
    log(f"{name} = {get_param(name):g}")


def set_mode(mode):
    m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, mode, 0, 0, 0, 0, 0)


def fail(on):
    if test == "gcs":
        if on:
            beating.clear()
        else:
            beating.set()
    else:
        set_param("SIM_RC_FAIL", 1 if on else 0)


names = ["FS_GCS_ENABL", "FS_LONG_ACTN", "FS_SHORT_ACTN", "FS_LONG_TIMEOUT", "THR_FAILSAFE",
         "SIM_RC_FAIL"]
saved = {n: get_param(n) for n in names}
log(f"before: {saved}")
try:
    if test == "gcs":
        set_param("FS_GCS_ENABL", 1)
    set_param("FS_LONG_ACTN", long_action)
    m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_POSITION, 4, 1)

    set_mode(TAKEOFF)
    pump(2)
    while not m.motors_armed():
        m.arducopter_arm()
        pump(3)
    log("armed")
    deadline = time.time() + 90
    while state["alt"] < 40 and time.time() < deadline:
        pump(1)
    log(f"altitude {state['alt']:.0f} m")
    set_mode(GUIDED)
    pump(20)
    if state["mode"] != GUIDED:
        raise RuntimeError("not in GUIDED: test void")

    what = "GCS heartbeats stop" if test == "gcs" else "RC link lost"
    log(f">>> {what} (FMS still connected and steering)")
    fail(True)
    lost_at = time.time()
    while state["mode"] == GUIDED and time.time() - lost_at < WATCH_S:
        pump(0.5)
    if state["mode"] != GUIDED:
        log(f">>> left GUIDED {time.time() - lost_at:.1f} s after the failure")
        pump(5)
    else:
        log(f">>> still GUIDED {WATCH_S} s after the failure: the FMS keeps steering")
    log(">>> failure ends")
    fail(False)
    pump(10)
finally:
    beating.set()
    for n in ["FS_GCS_ENABL", "FS_LONG_ACTN", "SIM_RC_FAIL"]:
        set_param(n, saved[n])
