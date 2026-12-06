"""Figures and summary numbers for the report, read only from the CSV files in this folder.

    uv run weeks/projects/teams/planet-walker/plot.py

Writes figures/walked_vs_gravity.png and figures/friction_diagnosis.png, and prints the
numbers each figure shows, so every value in the report can be traced to a CSV row.
"""

from __future__ import annotations

import csv
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
FIG = HERE / "figures"

# one colour per condition, the same in every figure
COLOR = {"default": "#257de0", "step_time": "#f47230", "informed": "#00b894"}
MARKER = {"default": "o", "step_time": "s", "informed": "^"}
LABEL = {"default": "default gait (twin)", "step_time": "step_time = 1.06 s (checked fix)",
         "informed": "controller told the gravity (diagnosis)"}
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e6e6e6", "#c2c2c2"
MARKS = {3.71: "Mars", 1.62: "Moon"}
EARTH = 9.81


def load(name):
    with (HERE / name).open(encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    for r in rows:
        r["gravity"] = float(r["gravity"])
        r["walked"] = int(r["walked"])
    return rows


def walked(rows, gait, g=None, below_earth=False):
    """(number walked, number of runs) for a gait, at one gravity or over all gravities below Earth."""
    rs = [r for r in rows if r["gait"] == gait
          and (g is None or r["gravity"] == g) and (not below_earth or r["gravity"] < EARTH)]
    return sum(r["walked"] for r in rs), len(rs)


def style(ax):
    ax.set_facecolor("white")
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def fig_walked_vs_gravity(rows):
    gaits = [g for g in ("default", "step_time", "informed") if any(r["gait"] == g for r in rows)]
    gravities = sorted({r["gravity"] for r in rows})
    n_seeds = len({r["seed"] for r in rows})

    fig, axes = plt.subplots(1, len(gaits), figsize=(4.2 * len(gaits), 4.0), sharey=True)
    for ax, gait in zip(axes, gaits):
        style(ax)
        for g, name in MARKS.items():
            ax.axvline(g, color=AXIS, linewidth=1, linestyle=":", zorder=0)
            ax.text(g, n_seeds + 0.35, name, ha="center", va="bottom", fontsize=8, color=INK2)
        if gait != "default":  # the twin as a grey reference in the other panels
            ys = [walked(rows, "default", g)[0] for g in gravities]
            ax.plot(gravities, ys, color="#b0b0b0", linewidth=1.5, marker="o", markersize=4,
                    label="default gait (twin)", zorder=1)
        ys = [walked(rows, gait, g)[0] for g in gravities]
        ax.plot(gravities, ys, color=COLOR[gait], linewidth=2, marker=MARKER[gait], markersize=7,
                markeredgecolor="white", markeredgewidth=1.5, label=LABEL[gait], zorder=2)
        k, n = walked(rows, gait, below_earth=True)
        ax.set_title(f"{LABEL[gait]}\nwalked {k}/{n} runs below Earth gravity",
                     fontsize=9.5, color=INK, loc="left")
        ax.set_xlabel("gravity (m/s²)", color=INK2, fontsize=9)
        ax.set_xlim(0, 10.3)
        ax.set_ylim(-0.4, n_seeds + 1.2)
    axes[0].set_ylabel(f"seeds that walked (of {n_seeds})", color=INK2, fontsize=9)
    fig.suptitle("Seeds that walked the full run, by gravity (results.csv)", x=0.01, ha="left",
                 fontsize=11, color=INK)
    handles = [plt.Line2D([], [], color=COLOR[g], linewidth=2, marker=MARKER[g], markersize=7,
                          markeredgecolor="white", label=LABEL[g]) for g in gaits]
    handles.append(plt.Line2D([], [], color="#b0b0b0", linewidth=1.5, marker="o", markersize=4,
                              label="default gait, repeated in grey for reference"))
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.01, 0.93), ncol=len(handles),
               fontsize=8, frameon=False, labelcolor=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    out = FIG / "walked_vs_gravity.png"
    fig.savefig(out, dpi=160, facecolor="white")
    plt.close(fig)

    print(f"\n{out.name}  (from results.csv, {n_seeds} seeds per cell)")
    print(f"{'g':>6}  " + "  ".join(f"{g:>10}" for g in gaits))
    for g in sorted(gravities, reverse=True):
        print(f"{g:>6g}  " + "  ".join(f"{'%d/%d' % walked(rows, gait, g):>10}" for gait in gaits))
    print("below Earth: " + ", ".join(f"{gait} {'%d/%d' % walked(rows, gait, below_earth=True)}" for gait in gaits))


def fig_friction(sets):
    """sets: list of (foot friction, rows). Grouped bars: runs walked below Earth gravity."""
    gaits = ["default", "informed"]
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    style(ax)
    width, gap = 0.36, 0.02
    print("\nfriction_diagnosis.png  (runs that walked below Earth gravity; Earth in brackets)")
    for i, gait in enumerate(gaits):
        xs, ks = [], []
        for j, (mu, rows) in enumerate(sets):
            k, n = walked(rows, gait, below_earth=True)
            ke, ne = walked(rows, gait, EARTH)
            xs.append(j + (i - 0.5) * (width + gap))
            ks.append(k)
            print(f"  foot friction {mu:<4} {gait:>9}: {k}/{n}   (Earth {ke}/{ne})")
        bars = ax.bar(xs, ks, width=width, color=COLOR[gait], label=LABEL[gait], zorder=2)
        for b, k in zip(bars, ks):
            ax.text(b.get_x() + b.get_width() / 2, k + 2, str(k), ha="center", va="bottom",
                    fontsize=9, color=INK)
    n = walked(sets[0][1], "default", below_earth=True)[1]
    ax.set_xticks(range(len(sets)))
    ax.set_xticklabels([f"{mu}" + (" (model)" if mu == 0.6 else "") for mu, _ in sets])
    ax.set_xlabel("foot friction", color=INK2, fontsize=9)
    ax.set_ylabel(f"runs that walked (of {n})", color=INK2, fontsize=9)
    ax.set_ylim(0, n * 0.75)
    ax.legend(loc="upper right", fontsize=8, frameon=False, labelcolor=INK2)
    ax.set_title("More grip does not help: runs walked below Earth gravity, by foot friction",
                 fontsize=10, color=INK, loc="left")
    fig.tight_layout()
    out = FIG / "friction_diagnosis.png"
    fig.savefig(out, dpi=160, facecolor="white")
    plt.close(fig)


PLANETS = {9.81: "Earth", 3.71: "Mars", 1.62: "Moon", 1.35: "Titan", 0.62: "Pluto"}
DEFAULT_GAIT = {"step_time": 0.65, "step_length": 0.14, "double_support": 0.2}


def condition(r):
    """Readable name of the condition a row was run under."""
    parts = []
    for k, v in DEFAULT_GAIT.items():
        if float(r[k]) != v:
            parts.append(f"{k}={float(r[k]):g}")
    parts.append("controller told gravity" if r["gait"] == "informed" else "controller assumes 9.81")
    parts.append(f"foot friction {float(r.get('foot_friction') or 0.6):g}")
    return ", ".join(parts)


def best_by_planet(sources):
    """For each planet, the condition (10-seed runs only) with the most seeds walked."""
    rows_out = []
    for g, body in PLANETS.items():
        cands = {}
        for fname, rows in sources:
            for r in rows:
                if r["gravity"] != g:
                    continue
                key = (r["gait"], condition(r), fname)
                c = cands.setdefault(key, {"walked": 0, "runs": 0, "seeds": []})
                c["walked"] += r["walked"]
                c["runs"] += 1
                if r["walked"]:
                    c["seeds"].append(r["seed"])
        default_k = next(v for (gait, cond, f), v in cands.items()
                         if gait == "default" and f == "results.csv")
        ranked = sorted(cands.items(), key=lambda kv: -kv[1]["walked"] / kv[1]["runs"])
        (gait, cond, fname), best = ranked[0]
        tied = [f"{g_} ({c_})" for (g_, c_, f_), v in ranked[1:]
                if v["walked"] / v["runs"] == best["walked"] / best["runs"]]
        rows_out.append({
            "body": body, "gravity": g, "best_gait": gait, "best_condition": cond,
            "walked": best["walked"], "runs": best["runs"],
            "walk_rate": round(best["walked"] / best["runs"], 2),
            "seeds_walked": " ".join(best["seeds"]) or "-",
            "default_gait_walked": f"{default_k['walked']}/{default_k['runs']}",
            "also_tied": "; ".join(tied) or "-", "source": fname,
        })
    out = HERE / "best_by_planet.csv"
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows_out[0]))
        w.writeheader()
        w.writerows(rows_out)
    print(f"\n{out.name}  (best of the 10-seed conditions per planet)")
    for r in rows_out:
        print(f"  {r['body']:>6} {r['gravity']:>5}: {r['walked']}/{r['runs']}  {r['best_gait']:>9}  {r['best_condition']}"
              f"   [default {r['default_gait_walked']}]" + (f"  tied: {r['also_tied']}" if r["also_tied"] != "-" else ""))


def main() -> int:
    FIG.mkdir(exist_ok=True)
    results = load("results.csv")
    fig_walked_vs_gravity(results)

    sets = [(0.6, results)]
    for mu in (0.3, 1.2):
        p = HERE / f"diagnosis_foot_friction_{mu}.csv"
        if p.exists():
            sets.append((mu, load(p.name)))
    if len(sets) > 1:
        fig_friction(sorted(sets, key=lambda s: s[0]))
    best_by_planet([("results.csv", results)] +
                   [(f"diagnosis_foot_friction_{mu}.csv", rows) for mu, rows in sets if mu != 0.6])
    print(f"\nfigures written to {FIG}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
