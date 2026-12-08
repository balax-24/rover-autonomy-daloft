#!/usr/bin/env python3
"""Automated end-to-end verification suite for Daloft PX4 + Gazebo Harmonic SITL."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parent
LAUNCH_SH = ROOT / "launch_all.sh"
TRUTH_PATH = Path("/tmp/daloft_sim_truth.json")
BASE_URL = "http://127.0.0.1:8080"
HEADERS = {"Content-Type": "application/json", "X-Daloft-Token": "daloft_aero"}


def api_get(path: str) -> bytes:
    with urllib.request.urlopen(BASE_URL + path, timeout=8.0) as resp:
        return resp.read()


def api_post(path: str, body: dict) -> tuple[int, dict]:
    req = urllib.request.Request(
        BASE_URL + path,
        data=json.dumps(body).encode("utf-8"),
        headers=HEADERS,
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=3.0) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as err:
        return err.code, json.loads(err.read())


def read_truth() -> dict:
    if not TRUTH_PATH.exists():
        return {}
    try:
        return json.loads(TRUTH_PATH.read_text())
    except Exception:
        return {}


class SimSession:
    def __init__(self, *args: str):
        self.args = list(args)
        self.proc = None

    def __enter__(self):
        cmd = ["bash", str(LAUNCH_SH), "--headless", *self.args]
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        return self

    def __exit__(self, *_exc):
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
                self.proc.wait(timeout=8.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        time.sleep(1.5)


def wait_preflight_ready(timeout_s: float = 150.0, require_vio: bool = False) -> dict:
    deadline = time.monotonic() + timeout_s
    req_gates = (
        "flight_controller", "fc_sensors", "ekf_gnss", "battery_reserve",
        "rc_link", "geofence_ok", "obstacle_ok", "camera",
    )
    while time.monotonic() < deadline:
        try:
            st = json.loads(api_get("/api/status"))
            gates = st.get("gates", {})
            px4_log = Path("/tmp/daloft_px4_run/px4.log")
            px4_txt = px4_log.read_text(errors="ignore") if px4_log.exists() else ""
            px4_ready = ("Ready for takeoff!" in px4_txt) and (not require_vio or ("New NED origin" in px4_txt))
            if px4_ready and all(gates.get(k) for k in req_gates) and st.get("gimbal", {}).get("connected"):
                jpg = api_get("/api/preview.jpg")
                if jpg[:2] == b"\xff\xd8":
                    hb0 = int(st.get("fc_hb_count") or 0)
                    while time.monotonic() < deadline:
                        cur = json.loads(api_get("/api/status"))
                        if int(cur.get("fc_hb_count") or 0) >= hb0 + 2:
                            return cur
                        time.sleep(0.5)
                    return json.loads(api_get("/api/status"))
        except Exception:
            pass
        time.sleep(1.0)
    raise RuntimeError("Timed out waiting for PX4 + Gazebo preflight gates & preview")


def run_sortie_test(
    name: str,
    extra_args: tuple[str, ...],
    max_err_m: float,
    min_deck_z: float,
    require_vio: bool = False,
    min_wind_n: float = 0.0,
) -> None:
    print(f"\n=== E2E TEST [{name}] ===")
    with SimSession(*extra_args):
        ready = wait_preflight_ready(timeout_s=150.0, require_vio=require_vio)
        print(
            f"[{name}] Preflight green: mode={ready['mode']} gps={ready['gps_fix']} "
            f"nav={ready.get('nav_mode')} ext_ok={ready.get('ext_nav_ok')} "
            f"rf={ready['rangefinder_m']} fps={ready['camera_fps']}"
        )
        if require_vio:
            if ready.get("nav_mode") != "vio_external" or not ready.get("ext_nav_ok"):
                raise AssertionError(
                    f"[{name}] Expected nav_mode='vio_external' and ext_nav_ok=True, "
                    f"got nav_mode={ready.get('nav_mode')}, ext_nav_ok={ready.get('ext_nav_ok')}"
                )
        code, resp = api_post("/api/mission", {"action": "auto_launch"})
        if code != 200 or not resp.get("ok"):
            raise AssertionError(f"[{name}] auto_launch failed: {code} {resp}")

        seen_phases = []
        t0 = time.monotonic()
        final_st = None
        final_truth = {}
        max_wind_force_n = 0.0
        while time.monotonic() - t0 < 300.0:
            st = json.loads(api_get("/api/status"))
            truth = read_truth()
            wf_raw = truth.get("wind_force_n") or 0.0
            if isinstance(wf_raw, (list, tuple)):
                wf = math.sqrt(sum(float(v) * float(v) for v in wf_raw))
            else:
                wf = float(wf_raw)
            if wf > max_wind_force_n:
                max_wind_force_n = wf
            if require_vio and not st.get("ext_nav_ok"):
                raise AssertionError(f"[{name}] External VIO nav dropped during flight (phase={st.get('phase')})")
            ph = st["phase"]
            if not seen_phases or seen_phases[-1] != ph:
                seen_phases.append(ph)
                print(
                    f"[{name}] t={time.monotonic()-t0:5.1f}s -> {ph:14s} "
                    f"(mode={st['mode']}, rf={st['rangefinder_m']}, err={st['tracking_err_m']}, "
                    f"truth_err={truth.get('horiz_error_m')}, wind={truth.get('wind_force_n')})"
                )
            if ph == "landed":
                final_st = st
                final_truth = truth
                break
            if ph in ("aborted", "manual_takeover"):
                raise AssertionError(f"[{name}] Unexpected abort/takeover: {ph} - {st['reason']}")
            time.sleep(0.4)

        if final_st is None:
            raise AssertionError(f"[{name}] Timed out waiting for 'landed' (seen={seen_phases})")
        for req_phase in ("arming", "taking_off", "following", "align", "descend", "landing_native", "landed"):
            if req_phase not in seen_phases:
                raise AssertionError(f"[{name}] Missing expected phase '{req_phase}' in {seen_phases}")

        dz = (final_truth.get("drone_enu") or [0, 0, 0])[2]
        herr = final_truth.get("horiz_error_m")
        if final_st.get("armed") is not False:
            raise AssertionError(f"[{name}] Expected disarmed after landing, got armed={final_st.get('armed')}")
        if herr is None or herr > max_err_m:
            raise AssertionError(f"[{name}] Touchdown horizontal error {herr} m > limit {max_err_m} m")
        if dz < min_deck_z:
            raise AssertionError(f"[{name}] Drone landed off deck (dz={dz:.3f} m < {min_deck_z} m)")
        if min_wind_n > 0.0 and max_wind_force_n < min_wind_n:
            raise AssertionError(
                f"[{name}] Expected wind disturbance >= {min_wind_n} N, got peak {max_wind_force_n:.3f} N"
            )

        print(
            f"[{name}] PASS: landed on deck (dz={dz:.3f}m, horiz_err={herr:.3f}m, "
            f"peak_wind={max_wind_force_n:.2f}N, phases={' -> '.join(seen_phases)})"
        )


def run_failsafe_test() -> None:
    print("\n=== E2E TEST [manual_takeover_failsafe] ===")
    with SimSession("--rover-mode", "stationary"):
        wait_preflight_ready(timeout_s=150.0)
        code, resp = api_post("/api/mission", {"action": "auto_launch"})
        if code != 200 or not resp.get("ok"):
            raise AssertionError(f"[failsafe] auto_launch failed: {code} {resp}")

        t0 = time.monotonic()
        entered_follow = False
        while time.monotonic() - t0 < 150.0:
            st = json.loads(api_get("/api/status"))
            if st["phase"] == "following" and st["mode"] == "OFFBOARD":
                entered_follow = True
                break
            if st["phase"] in ("aborted", "manual_takeover"):
                raise AssertionError(f"[failsafe] Unexpected early exit: {st['phase']} - {st['reason']}")
            time.sleep(0.4)
        if not entered_follow:
            raise AssertionError("[failsafe] Never reached OFFBOARD following")

        code, resp = api_post("/api/mission", {"action": "manual_takeover"})
        if code != 200 or not resp.get("ok"):
            raise AssertionError(f"[failsafe] manual_takeover failed: {code} {resp}")

        # Verify PX4 exits OFFBOARD and companion latches out
        deadline = time.monotonic() + 5.0
        st = {}
        while time.monotonic() < deadline:
            st = json.loads(api_get("/api/status"))
            if st["mode"] != "OFFBOARD" and st["authority_latched_out"] and not st["setpoint"]["active"]:
                break
            time.sleep(0.25)

        if st.get("phase") != "manual_takeover":
            raise AssertionError(f"[failsafe] Expected manual_takeover phase, got {st.get('phase')}")
        if not st.get("authority_latched_out"):
            raise AssertionError("[failsafe] Expected authority_latched_out=True")
        if st.get("mode") == "OFFBOARD":
            raise AssertionError(f"[failsafe] PX4 remained in OFFBOARD after manual_takeover")
        if st.get("setpoint", {}).get("active"):
            raise AssertionError("[failsafe] Setpoints still active after manual_takeover")

        print(f"[failsafe] PASS: latched out cleanly (phase={st['phase']}, fc_mode={st['mode']}, setpoint_active={st['setpoint']['active']})")


def main() -> int:
    only = sys.argv[1] if len(sys.argv) > 1 else None
    tests = {
        "stationary_rover": lambda: run_sortie_test(
            "stationary_rover", ("--rover-mode", "stationary"), max_err_m=0.50, min_deck_z=0.35
        ),
        "moving_rover_0.5mps": lambda: run_sortie_test(
            "moving_rover_0.5mps", ("--rover-mode", "linear", "--rover-speed", "0.5"), max_err_m=0.75, min_deck_z=0.35
        ),
        "gps_denied_wind_moving_rover": lambda: run_sortie_test(
            "gps_denied_wind_moving_rover",
            ("--rover-mode", "linear", "--rover-speed", "0.5", "--gps-denied", "--wind", "4.0"),
            max_err_m=0.75,
            min_deck_z=0.35,
            require_vio=True,
            min_wind_n=0.5,
        ),
        "manual_takeover_failsafe": run_failsafe_test,
    }
    if only:
        if only not in tests:
            raise SystemExit(f"Unknown test '{only}'. Available: {', '.join(tests)}")
        tests[only]()
        print(f"\nE2E TEST '{only}' PASSED!")
        return 0
    for fn in tests.values():
        fn()
    print("\nALL 4 LIVE PX4 + GAZEBO E2E TESTS PASSED!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
