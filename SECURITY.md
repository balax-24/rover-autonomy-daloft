# Security & Flight-Safety Policy

## 1. Safety-Critical Flight Software Notice

This repository contains companion-computer flight control logic (`companion/`) capable of arming, taking off, commanding velocity setpoints, and handing off autonomous landings on PX4 and ArduPilot aircraft.

- **Default safety posture:** `allow_auto_takeoff` and `allow_auto_landing` MUST remain `false` in committed example configs ([`companion/config.example.json`](companion/config.example.json)).
- **Bench vs. live separation:** `--source demo` is restricted strictly to `--control-mode observe` with zero MAVLink TX.
- **Props-off validation first:** Complete [`docs/PROPS_OFF_VALIDATION.md`](docs/PROPS_OFF_VALIDATION.md) and [`docs/SITL_GUIDE.md`](docs/SITL_GUIDE.md) before any armed outdoor hover.
- **Operator credential:** Never commit `config.local.json`, tokens, or service keys. Override the default GCS token in production via `DALOFT_TOKEN`.

---

## 2. Reporting Security or Safety Bugs

If you discover a safety bypass, MAVLink authority-latch flaw, remote execution issue, or credential leak:

1. **Do NOT open a public issue** with exploit steps on active field configurations.
2. Report privately to the Daloft Aerospace Engineering Lead or via GitHub Private Vulnerability Reporting on this repository.
3. Include affected commit hash, autopilot stack (`px4` or `ardupilot`), reproduction steps, and blackbox log snippets (`companion/replay_log.py`) if applicable.
