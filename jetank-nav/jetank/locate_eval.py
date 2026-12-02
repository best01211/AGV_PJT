"""Go/no-go evaluation of localization, using a log with marks at measured spots."""
import math

from .geometry import wrap_angle

CRITERIA = {"coverage": 0.90, "position_m": 0.15, "yaw_deg": 10.0, "rate_hz": 2.0}
_WINDOW_S = 1.0
_MARK_GAP_S = 1.0


def evaluate(entries, points):
    """Score a log. points maps a mark name to {"x", "y"} and optionally "yaw_deg"."""
    fixes = sorted((e["t"], e) for e in entries if e.get("k") == "p")
    times = [e["t"] for e in entries if "t" in e]
    if not times:
        raise ValueError("the log is empty")
    start, end = min(times), max(times)
    duration = max(end - start, 1e-6)
    windows = max(1, int(duration / _WINDOW_S))
    covered = set(min(int((t - start) / _WINDOW_S), windows - 1) for t, _ in fixes)
    details = []
    for mark in (e for e in entries if e.get("k") == "m"):
        spot = points.get(mark["name"])
        if spot is None:
            details.append({"name": mark["name"], "error": "no measured point with this name"})
            continue
        nearest = min(fixes, key=lambda fix: abs(fix[0] - mark["t"])) if fixes else None
        if nearest is None or abs(nearest[0] - mark["t"]) > _MARK_GAP_S:
            details.append({"name": mark["name"], "error": "no pose near this mark"})
            continue
        fix = nearest[1]
        row = {"name": mark["name"],
               "position_m": math.hypot(fix["x"] - spot["x"], fix["y"] - spot["y"])}
        if "yaw_deg" in spot:
            row["yaw_deg"] = abs(math.degrees(wrap_angle(fix["yaw"] - math.radians(spot["yaw_deg"]))))
        details.append(row)
    measured = [d for d in details if "position_m" in d]
    yaws = [d["yaw_deg"] for d in measured if "yaw_deg" in d]
    result = {
        "coverage": len(covered) / float(windows),
        "rate_hz": len(fixes) / duration,
        "marks": len(details),
        "marks_failed": len(details) - len(measured),
        "position_m_mean": sum(d["position_m"] for d in measured) / len(measured) if measured else None,
        "position_m_worst": max(d["position_m"] for d in measured) if measured else None,
        "yaw_deg_worst": max(yaws) if yaws else None,
        "details": details,
    }
    checks = {
        "coverage": result["coverage"] >= CRITERIA["coverage"],
        "rate_hz": result["rate_hz"] >= CRITERIA["rate_hz"],
        "position": bool(measured) and result["marks_failed"] == 0
                    and result["position_m_worst"] <= CRITERIA["position_m"],
        "yaw": not yaws or result["yaw_deg_worst"] <= CRITERIA["yaw_deg"],
    }
    result["checks"] = checks
    result["passed"] = all(checks.values())
    return result
