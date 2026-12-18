#!/usr/bin/env python3
"""Emergency stops in an rcs binary log (.rcslog), from the server's own per-cycle records.

For every cycle where the state becomes EStop, prints one JSON line:
  cycle_estop        the RT cycle in which the EStop event fired (the request reached the loop)
  cycle_rest         the first later cycle with the stop_done flag (every joint slower than the
                     controller's standstill velocity: the arm is at rest)
  brake_s            (cycle_rest - cycle_estop) periods: from the EStop in the loop to rest
  max_qd_at_estop    the fastest joint speed in the EStop cycle, rad/s
  travel_rad         the largest joint travel from the EStop cycle to rest, rad
  realtime_estop_ns  the EStop cycle's wake time on CLOCK_REALTIME (the log header's anchor)
  hold_s             how long the log then shows the arm still in EStop (at most 1 s is checked)
  hold_max_qd        the fastest joint speed in that window, rad/s
  hold_drift_rad     the largest joint travel in that window, rad (a creeping arm shows here)

    python3 bench/kitchen/estop_times.py LOG
"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "scripts"))
import replay_log  # noqa: E402


def main():
    log = replay_log.load(sys.argv[1])
    r = log.records
    states = log.names["states"]
    estop = states.index("EStop")
    done = log.flag_mask("stop_done")
    out = []
    for i in range(1, len(r)):
        if r["state"][i] != estop or r["state"][i - 1] == estop:
            continue
        j = next((k for k in range(i, len(r)) if r["flags"][k] & done), None)
        row = {
            "cycle_estop": int(r["cycle"][i]),
            "event": log.enum("events", int(r["event"][i])) if r["event"][i] != 0xFF else "-",
            "max_qd_at_estop": float(abs(r["qd"][i]).max()),
            "realtime_estop_ns": int(log.start_realtime_ns + (r["wake_ns"][i] - log.start_monotonic_ns)),
        }
        if j is not None:
            row["cycle_rest"] = int(r["cycle"][j])
            row["brake_s"] = (int(r["cycle"][j]) - int(r["cycle"][i])) * log.period_ns * 1e-9
            row["travel_rad"] = float(abs(r["q"][j] - r["q"][i]).max())
            row["max_qd_at_rest"] = float(abs(r["qd"][j]).max())
            k = j
            while k + 1 < len(r) and r["state"][k + 1] == estop and k - j < 1000:
                k += 1
            row["hold_s"] = (int(r["cycle"][k]) - int(r["cycle"][j])) * log.period_ns * 1e-9
            row["hold_max_qd"] = float(abs(r["qd"][j:k + 1]).max())
            row["hold_drift_rad"] = float(abs(r["q"][k] - r["q"][j]).max())
        out.append(row)
        print(json.dumps(row))
    return 0 if out else 1


if __name__ == "__main__":
    sys.exit(main())
