"""Print the results tables (Markdown) from the CSV files in results/.

Usage:  python scripts/summarize_results.py
Runs where the ambulance did not arrive within the simulated time are listed and excluded from that seed's comparison.
"""
import csv, glob, math, os, statistics as S

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODES = [("baseline", "Adaptive signals"), ("manual", "Police switch by hand"), ("preempt", "Automatic corridor")]


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return math.nan


def main():
    for fn in sorted(glob.glob(os.path.join(ROOT, "results", "results_adaptive_d*.csv"))):
        d = os.path.basename(fn).split("_d")[1].split(".")[0].split("_")[0]
        rows = list(csv.DictReader(open(fn)))
        by = {m: {int(r["seed"]): r for r in rows if r["mode"] == m} for m, _ in MODES}
        seeds = sorted(set(by["baseline"]))
        ok = [s for s in seeds if all(s in by[m] and not math.isnan(num(by[m][s]["amb_travel_s"])) for m, _ in MODES if by[m])]
        dnf = [s for s in seeds if s not in ok]
        print("\n### %s vehicles/hour (%d seeds%s)\n" % (d, len(ok), ", excluded: %s" % dnf if dnf else ""))
        print("| Mode | Ambulance trip (s) | Waiting at signals (s) | Others' delay (s) |\n|---|---|---|---|")
        for m, label in MODES:
            if not by[m]:
                continue
            g = lambda k: S.mean(num(by[m][s][k]) for s in ok)
            print("| %s | %.0f | %.1f | %.0f |" % (label, g("amb_travel_s"), g("amb_wait_s"), g("bg_mean_timeloss_s")))
        for m, label in MODES[1:]:
            if not by[m]:
                continue
            diff = [num(by["baseline"][s]["amb_travel_s"]) - num(by[m][s]["amb_travel_s"]) for s in ok]
            print("\n%s vs adaptive signals, trip time saved per seed: mean %.0f s, median %.0f s, better in %d of %d; range %.0f to %+.0f s"
                  % (label, S.mean(diff), S.median(diff), sum(x > 0 for x in diff), len(diff), min(diff), max(diff)))
            print("per seed: %s" % [round(x) for x in diff])


if __name__ == "__main__":
    main()
