"""Summarize validated paired trials. Never rank incomplete or unmatched runs."""

from math import isclose, isfinite
from statistics import median


def summarize(data, *, rtol=1e-6, atol=1e-8):
    """Compare metrics to the same round's baseline, not a best-run objective."""
    profiles, n = data["profiles"], data["rounds"]
    if not profiles or len(profiles) != len(set(profiles)) or n < 1:
        raise ValueError("Expected distinct profiles and positive rounds")
    key = {"source": "rho", "target": "rho", "cito": "objective"}[data["stage"]]
    by_profile = {p: {} for p in profiles}
    for row in data["trials"]:
        profile, number = row["profile"], row["round"]
        if profile not in profiles or not 1 <= number <= n or number in by_profile[profile]:
            raise ValueError("Duplicate or unexpected trial")
        if row["passed"]:
            for field in (key, "seconds", "process_seconds"):
                if not isfinite(row[field]) or (field != key and row[field] <= 0):
                    raise ValueError(f"Invalid {field}")
            if data["stage"] == "source" and row["certificate"] is not True:
                raise ValueError("Uncertified source marked passed")
        by_profile[profile][number] = row

    def successful(rows):
        return {k: r for k, r in rows.items() if r["passed"] is True}

    baseline = "base" if "base" in profiles else profiles[0]
    base = successful(by_profile[baseline])
    groups = {}
    for profile, trials in by_profile.items():
        passed = successful(trials)
        record = dict(
            attempted=len(trials),
            passed=len(passed),
            matched=False,
            wall_speedup=None,
            paired_wins=None,
        )
        groups[profile] = record
        if not passed:
            continue
        for field in (key, "seconds", "process_seconds"):
            values = [r[field] for r in passed.values()]
            record[field] = dict(median=median(values), low=min(values), high=max(values))
        if len(base) != n or len(passed) != n:
            continue
        record["max_metric_delta"] = max(abs(r[key] - base[i][key]) for i, r in passed.items())
        record["matched"] = all(
            isclose(r[key], base[i][key], rel_tol=rtol, abs_tol=atol)
            and (
                data["stage"] != "target"
                or ("objective" not in r and "objective" not in base[i])
                or ("objective" in r and "objective" in base[i] and
                    isclose(r["objective"], base[i]["objective"], rel_tol=rtol, abs_tol=atol))
            )
            and (
                data["stage"] != "cito"
                or (r["steps"], r["contacts"]) == (base[i]["steps"], base[i]["contacts"])
            )
            for i, r in passed.items()
        )
        if record["matched"]:
            record["wall_speedup"] = (
                median(r["seconds"] for r in base.values()) / record["seconds"]["median"]
            )
            record["paired_wins"] = sum(r["seconds"] < base[i]["seconds"] for i, r in passed.items())
    return dict(
        task=data["task"],
        stage=data["stage"],
        index=data["index"],
        metric=key,
        rounds=n,
        baseline=baseline,
        rtol=rtol,
        atol=atol,
        profiles=groups,
    )
