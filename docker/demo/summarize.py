"""Summarise the trials: median combined ATE (Table II of the paper) and the result line."""
import json
import statistics
import sys
from pathlib import Path

from evaluate import LIMIT_ATE, LIMIT_MATCHED


def main():
    results = [json.loads(Path(p).read_text(encoding="utf-8")) if Path(p).exists() else {}
               for p in sys.argv[1:]]
    errors = [r.get("ate_m", float("inf")) for r in results]
    matched = [min(a.get("matched", 0.0) for a in r["agents"].values()) if r else 0.0
               for r in results]
    median = statistics.median(errors)
    passed = median <= LIMIT_ATE and min(matched) >= LIMIT_MATCHED
    print("[demo] combined RMS ATE per trial [m]:", ", ".join(f"{e:.4f}" for e in errors))
    print("[demo] least matched share per trial:", ", ".join(f"{m:.3f}" for m in matched))
    print(f"[demo] median ATE {median:.4f} m (paper 0.059, limit {LIMIT_ATE}); "
          f"every agent matched >= {LIMIT_MATCHED:.0%} in every trial: "
          f"{min(matched) >= LIMIT_MATCHED}")
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
