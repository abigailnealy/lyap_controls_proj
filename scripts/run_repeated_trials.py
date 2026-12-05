"""
Repeated trials of the realistic scenario (S7) over many noise seeds.

    python3 scripts/run_repeated_trials.py            # 20 seeds (default)
    python3 scripts/run_repeated_trials.py --seeds 50

Two studies, each with N trials; within a trial every controller sees the
identical plant, noise sequence and initial condition:
  A. repeatability: the S7 conditions exactly (added mass +30 %, damping -30 %,
     buoyancy +1 %, offset (+0.3, -0.3, +0.3) m); only the noise sequence changes.
  B. Monte Carlo: per trial, added-mass error ~ U[-30, +30] %, damping error
     ~ U[-30, +30] %, buoyancy error ~ U[-1, +1] %, a random direction for the
     0.52 m initial offset, and a new noise sequence.
Noise level (1 sigma) is always 2 cm, 0.5 deg, 1 cm/s, 0.5 deg/s. Two tests per trial:
    * fixed-heading helix starting 0.52 m off the reference (metrics after t = 20 s)
    * combined step x = y = z = 1 m, yaw 45 deg
Outputs: results/repeated_trials.csv (one row per seed x controller),
results/repeated_trials.md (mean +- std, min, max) and fig9_repeated_trials.
The PD bandwidth-matched gains are read from results/gains_table.md (written by run_comparison.py).
"""
import argparse
import csv
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import simplant as sp  # noqa: E402
from metrics import _trapz, error_metrics, step_metrics  # noqa: E402

bs = sp.bs
RES_TABLES = os.path.join(HERE, "..", "results")
D2R = np.pi / 180
ETA0 = np.array([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])
X0 = np.concatenate([ETA0, np.zeros(6)])
NOISE = np.r_[[0.02] * 3, [0.5 * D2R] * 3, [0.01] * 3, [0.5 * D2R] * 3]
TARGET = ETA0 + np.array([1, 1, 1, 0, 0, 45 * D2R])
T_HELIX = 2 * 2 * np.pi / 0.1
LABELS = {"BS": "Backstepping", "PD": "PD (as provided)", "PD-BW": "PD (bandwidth-matched)"}
COLORS = {"BS": "tab:blue", "PD": "tab:red", "PD-BW": "tab:orange"}
METRICS = [  # key, label, unit
    ("helix_pos_rms", "Helix position error (RMS)", "cm"),
    ("helix_att_rms", "Helix attitude error (RMS)", "deg"),
    ("thrust_jitter", "Thrust jitter, helix (RMS change per step)", "N"),
    ("helix_energy", "Thrust energy, helix", "N^2 s"),
    ("step_x_overshoot", "Combined step: x overshoot", "%"),
    ("step_z_offset", "Combined step: depth offset", "mm"),
]


def pd_bw_gains():
    kp = kd = None
    for line in open(os.path.join(RES_TABLES, "gains_table.md")):
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if cells[0] == "PD (bandwidth-matched)" and cells[1] == "Kp":
            kp = np.array(cells[2:8], float)
        if cells[0] == "PD (bandwidth-matched)" and cells[1] == "Kd":
            kd = np.array(cells[2:8], float)
    if kp is None or kd is None:
        sys.exit("run scripts/run_comparison.py first (it writes results/gains_table.md)")
    return kp, kd


def controllers():
    kp, kd = pd_bw_gains()
    return {"BS": sp.BacksteppingSim(), "PD": sp.PIDSim(),
            "PD-BW": sp.PIDSim(kp, sp.VP.pid_ki, kd, name="PD-BW")}


def trial(args):
    """All controllers, both tests, one trial. args = (seed, monte_carlo)."""
    seed, mc = args
    href = sp.helix_ref(yaw_rate=0.0)
    ed, edd, eddd = href(0.0)
    if mc:
        rng = np.random.default_rng(1000 + seed)
        am, dmp, buo = rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-0.01, 0.01)
        d = rng.normal(size=3); off = 0.3 * np.sqrt(3) * d / np.linalg.norm(d)
    else:
        am, dmp, buo, off = 0.30, -0.30, 0.01, np.array([0.3, -0.3, 0.3])
    p_pert = sp.plant_params(sp.perturbed_params(am, dmp, buo))
    x0h = np.concatenate([ed + np.r_[off, 0, 0, 0], bs.ned_to_body_reference(ed, edd, eddd)[0]])
    rows = []
    for k, c in controllers().items():
        r = sp.simulate(c, href, x0h, T_HELIX, p_plant=p_pert, noise=NOISE, seed=seed)
        e = r["x"][:, :6] - r["eta_d"]
        m = r["t"] >= 20.0
        u = r["u"]
        s = sp.simulate(c, sp.step_ref(TARGET), X0, 40.0, p_plant=p_pert, noise=NOISE, seed=seed)
        rows.append({
            "study": "monte_carlo" if mc else "repeatability", "seed": seed, "controller": LABELS[k],
            "added_mass_err_pct": 100 * am, "damping_err_pct": 100 * dmp, "buoyancy_err_pct": 100 * buo,
            "helix_pos_rms": 100 * error_metrics(r["t"][m], np.linalg.norm(e[m, :3], axis=1))["rms"][0],
            "helix_att_rms": error_metrics(r["t"][m], np.linalg.norm(e[m, 3:], axis=1) / D2R)["rms"][0],
            "thrust_jitter": float(np.sqrt(np.mean(np.diff(u, axis=0) ** 2))),
            "helix_energy": _trapz((u**2).sum(1), r["t"]),
            "step_x_overshoot": step_metrics(s["t"], s["x"][:, 0], TARGET[0], ETA0[0])["overshoot_pct"],
            "step_z_offset": 1000 * step_metrics(s["t"], s["x"][:, 2], TARGET[2], ETA0[2])["ss_error"],
        })
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    args = ap.parse_args()
    seeds = list(range(1, args.seeds + 1))
    jobs = [(sd, mc) for mc in (False, True) for sd in seeds]
    with Pool(min(len(jobs), os.cpu_count() or 1)) as pool:
        rows = [r for rs in pool.map(trial, jobs) for r in rs]

    fields = ["study", "seed", "controller", "added_mass_err_pct", "damping_err_pct", "buoyancy_err_pct"] + \
        [m[0] for m in METRICS]
    with open(os.path.join(RES_TABLES, "repeated_trials.csv"), "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=fields)
        wr.writeheader(); wr.writerows(rows)

    stats = {}
    with open(os.path.join(RES_TABLES, "repeated_trials.md"), "w") as f:
        for study, head in (("repeatability", "A. Repeatability: S7 conditions, only the noise sequence changes"),
                            ("monte_carlo", "B. Monte Carlo: random model error (added mass and damping "
                             "U[-30, +30] %, buoyancy U[-1, +1] %), random offset direction, new noise")):
            f.write(f"### {head} ({len(seeds)} trials)\n\nEach cell: mean ± std [min, max].\n\n")
            f.write("| Metric | " + " | ".join(LABELS.values()) + " |\n|---|---|---|---|\n")
            for key, lab, unit in METRICS:
                cells = []
                for k, name in LABELS.items():
                    v = np.array([r[key] for r in rows if r["controller"] == name and r["study"] == study])
                    stats[(study, key, k)] = v
                    cells.append(f"{v.mean():.3g} ± {v.std(ddof=1):.2g} [{v.min():.3g}, {v.max():.3g}]")
                f.write(f"| {lab} ({unit}) | " + " | ".join(cells) + " |\n")
            ratio = stats[(study, "helix_pos_rms", "PD")] / stats[(study, "helix_pos_rms", "BS")]
            jr = stats[(study, "thrust_jitter", "BS")] / stats[(study, "thrust_jitter", "PD")]
            ar = stats[(study, "helix_att_rms", "BS")] / stats[(study, "helix_att_rms", "PD")]
            wins = int(np.sum(stats[(study, "helix_pos_rms", "BS")] < stats[(study, "helix_pos_rms", "PD")]))
            f.write(f"\nPer trial, PD / backstepping helix position-error ratio: mean {ratio.mean():.2f}, "
                    f"min {ratio.min():.2f}, max {ratio.max():.2f} (backstepping better in {wins}/{len(seeds)}).  \n"
                    f"Backstepping / PD thrust-jitter ratio: mean {jr.mean():.2f}, min {jr.min():.2f}, "
                    f"max {jr.max():.2f}.  \n"
                    f"Backstepping / PD helix attitude-error ratio: mean {ar.mean():.2f}, min {ar.min():.2f}, "
                    f"max {ar.max():.2f}.\n\n")
    print(open(os.path.join(RES_TABLES, "repeated_trials.md")).read())

    # box plots (titled copy in results/, untitled copy in results/no_titles/)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    for no_titles in (False, True):
        plt.rcParams.update({"font.size": 13})
        out = os.path.join(RES_TABLES, "no_titles") if no_titles else RES_TABLES
        os.makedirs(out, exist_ok=True)
        fig, axs = plt.subplots(1, 3, figsize=(17, 5))
        for ax, (key, lab, unit) in zip(axs, METRICS[:3]):
            data = [stats[("monte_carlo", key, k)] for k in LABELS]
            b = ax.boxplot(data, patch_artist=True, widths=0.6)
            for patch, k in zip(b["boxes"], LABELS):
                patch.set_facecolor(COLORS[k]); patch.set_alpha(0.75)
            for med in b["medians"]:
                med.set_color("k")
            jit = np.random.default_rng(0)
            for n, (k, v) in enumerate(zip(LABELS, data)):
                ax.plot(n + 1 + jit.uniform(-0.12, 0.12, v.size), v, "o", ms=4, color="k", alpha=0.6,
                        label="individual trial" if n == 0 else None)
            ax.set_xticks([1, 2, 3]); ax.set_xticklabels(["BS", "PD", "PD-BW"])
            ax.set_ylabel(f"{lab} [{unit}]" if no_titles else f"[{unit}]")
            if not no_titles:
                ax.set_title(lab, fontsize=13)
            ax.grid(alpha=0.3, axis="y")
            if key == "helix_att_rms":
                ax.set_yscale("log")
        from matplotlib.lines import Line2D
        axs[0].legend([Patch(facecolor=COLORS[k], alpha=0.75) for k in LABELS] +
                      [Line2D([], [], ls="", marker="o", color="k", alpha=0.6)],
                      list(LABELS.values()) + ["individual trial"], loc="upper left", fontsize=10)
        if not no_titles:
            fig.suptitle(f"Monte Carlo, {len(seeds)} trials: random model error (±30 %), offset direction and noise")
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(out, f"fig9_repeated_trials.{ext}"), dpi=150)
        plt.close(fig)
    print("wrote fig9_repeated_trials (titled + no_titles)")
