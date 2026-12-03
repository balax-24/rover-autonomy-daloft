# Contributing to Daloft Rover Autonomy

Thank you for maintaining clean engineering and flight-safety standards across this repository.

---

## 1. Branch & Commit Workflow

- Keep `main` always green and deployable — never push directly with failing tests.
- Create focused feature or fix branches:
  - `feat/<short-name>` (new companion/vision/bridge capability)
  - `fix/<short-name>` (safety latch, MAVLink, UI, or bug fix)
  - `docs/<short-name>` (flight test guides, architecture docs)
- Write clear, concise commit messages explaining **what** changed and **why**.

---

## 2. Mandatory Local Checks Before Pushing

Run these commands from the repository root before opening a Pull Request:

```bash
# 1. Python bytecode compile check
python3 -m py_compile companion/*.py companion/bridges/*.py

# 2. Companion unit & safety-latch regression suite
cd companion
python3 -B -m unittest test_companion.MissionTests test_companion.GeometryTests test_companion.HttpTests test_companion.TakeoverTests -v
cd ..
```

---

## 3. Non-Negotiable Safety Invariants

Any PR touching `companion/mission.py`, `companion/inputs.py`, `companion/server.py`, or `companion/config.example.json` MUST preserve:

1. **One-way manual takeover latch:** RC mode override, stale camera/FC telemetry, geofence breach, obstacle stop (`OBSTACLE_DISTANCE`), or sudden descent rangefinder drop immediately halts setpoints and locks `authority_latched_out = True` until disarmed on ground.
2. **Never commit runtime artifacts:** Keep `config.local.json`, `geometry.local.sqlite*`, `logs/`, `runs/`, model weights (`*.pt`, `*.onnx`), and flight logs (`*.ulg`, `*.bin`) out of git.
3. **Safe shared defaults:** Leave `allow_auto_takeoff` and `allow_auto_landing` set to `false` in `companion/config.example.json`.
4. **Update documentation:** Keep [`README.md`](README.md), [`docs/OVERALL_SYSTEM.md`](docs/OVERALL_SYSTEM.md), and regression tests in [`companion/test_companion.py`](companion/test_companion.py) in sync with code changes.
