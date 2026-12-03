"""Offline JSONL blackbox replay and summary diagnostic tool (zero flight output)."""
import argparse
import json
from pathlib import Path
import statistics


def summarize_log(path: Path) -> dict:
    records = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            records.append(json.loads(line))
    if not records:
        return {"records": 0, "transitions": [], "max_alt_m": 0.0, "max_speed_mps": 0.0}

    transitions = []
    prev = None
    dts_ms = []
    prev_t = None
    max_alt = 0.0
    max_speed = 0.0
    throttled_events = 0

    for rec in records:
        t = rec.get("t_mono")
        if prev_t is not None and t is not None:
            dts_ms.append(max(0.0, (t - prev_t) * 1000.0))
        prev_t = t

        pair = (rec.get("phase"), rec.get("reason"))
        if pair != prev:
            transitions.append({"ts": rec.get("ts_utc"), "phase": pair[0], "reason": pair[1]})
            prev = pair

        alt = rec.get("altitude_m")
        if isinstance(alt, (int, float)):
            max_alt = max(max_alt, float(alt))

        sp = rec.get("setpoint") or {}
        if sp.get("active"):
            spd = (float(sp.get("vx", 0.0)) ** 2 + float(sp.get("vy", 0.0)) ** 2) ** 0.5
            max_speed = max(max_speed, spd)

        pi = rec.get("pi_health") or {}
        if pi.get("undervoltage_or_throttled"):
            throttled_events += 1

    dts_sorted = sorted(dts_ms)
    p95 = dts_sorted[min(len(dts_sorted) - 1, int(0.95 * len(dts_sorted)))] if dts_sorted else 0.0
    return {
        "records": len(records),
        "duration_s": round((records[-1].get("t_mono", 0.0) - records[0].get("t_mono", 0.0)), 2),
        "p50_tick_ms": round(statistics.median(dts_sorted), 1) if dts_sorted else 0.0,
        "p95_tick_ms": round(p95, 1),
        "max_alt_m": round(max_alt, 2),
        "max_cmd_speed_mps": round(max_speed, 2),
        "throttled_samples": throttled_events,
        "transitions": transitions,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logfile", type=Path, help="Path to sortie_*.jsonl blackbox file")
    args = parser.parse_args()
    summary = summarize_log(args.logfile)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
