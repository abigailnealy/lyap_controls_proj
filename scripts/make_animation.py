"""
Animated GIFs of the vehicle running in the simulator's plant, with live control stats.

    python3 scripts/make_animation.py            # writes results/anim_S7_helix.gif and results/anim_S3_far_ic.gif

"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import simplant as sp  # noqa: E402
from plotmode import NO_TITLES, results_dir  # noqa: E402

bs = sp.bs
RES = results_dir(os.path.join(HERE, "..", "results"))
D2R = np.pi / 180
plt.rcParams.update({"font.size": 11})
COL = {"BS": "tab:blue", "PD": "tab:red"}
LAB = {"BS": "Backstepping", "PD": "PD (as provided)"}
BOX = np.array([0.46, 0.58, 0.25])          # BlueROV2 Heavy footprint L x W x H [m]

# box corners in body frame and its 6 faces
_c = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)]) * BOX
_faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]


def box_faces(eta):
    R = bs.J(eta)[:3, :3]
    pts = eta[:3] + _c @ R.T
    return [pts[f] for f in _faces]


def animate(runs, title, fname, t_end, speed, fps=12, thrust_ctrl="BS", note=""):
    t = runs["BS"]["t"]
    stride = max(1, int(round(speed / fps / sp.DT)))
    frames = np.arange(0, np.searchsorted(t, t_end), stride)

    fig = plt.figure(figsize=(16, 9), dpi=80)
    fig.suptitle(title, fontsize=15)
    ax3 = fig.add_subplot(1, 2, 1, projection="3d")
    ref = runs["BS"]["eta_d"]
    if np.ptp(ref[:, :3], axis=0).max() < 1e-9:          # stationary target
        ax3.plot(ref[:1, 0], ref[:1, 1], ref[:1, 2], "k*", ms=16, label="target pose")
    else:
        ax3.plot(ref[:, 0], ref[:, 1], ref[:, 2], "k--", lw=1, label="reference path")
    allp = np.vstack([runs[k]["x"][:, :3] for k in runs] + [ref[:, :3]])
    lo, hi = allp.min(0) - 0.6, allp.max(0) + 0.6
    ax3.set_xlim(lo[0], hi[0]); ax3.set_ylim(lo[1], hi[1]); ax3.set_zlim(hi[2], lo[2])   # z down
    ax3.set_box_aspect(hi - lo)
    ax3.set_xlabel("x north [m]"); ax3.set_ylabel("y east [m]"); ax3.set_zlabel("z down [m]")
    trails, polys, arrows = {}, {}, {}
    for k in runs:
        trails[k], = ax3.plot([], [], [], color=COL[k], lw=2, label=f"{LAB[k]} path")
        polys[k] = Poly3DCollection(box_faces(runs[k]["x"][0, :6]), facecolor=COL[k], edgecolor="k",
                                    alpha=0.55, lw=0.5)
        ax3.add_collection3d(polys[k])
        arrows[k], = ax3.plot([], [], [], color=COL[k], lw=3)
    ax3.legend(loc="upper left", fontsize=10)

    axp = fig.add_subplot(3, 2, 2)
    axa = fig.add_subplot(3, 2, 4)
    axu = fig.add_subplot(3, 2, 6)
    lines = {}
    for k in runs:
        r = runs[k]
        e = r["x"][:, :6] - r["eta_d"]
        r["ep"] = np.linalg.norm(e[:, :3], axis=1)
        r["ea"] = np.linalg.norm(e[:, 3:], axis=1) / D2R
        lines[(k, "p")], = axp.plot([], [], color=COL[k], lw=2, label=LAB[k])
        lines[(k, "a")], = axa.plot([], [], color=COL[k], lw=2, label=LAB[k])
    for ax, key, lab in ((axp, "ep", "|position error| [m]"), (axa, "ea", "|attitude error| [deg]")):
        ax.set_xlim(0, t_end); ax.set_ylabel(lab); ax.grid(alpha=0.3); ax.legend(loc="upper right", fontsize=10)
        top = max(np.nanmax(runs[k][key][: frames[-1] + 1]) for k in runs)
        ax.set_ylim(0, 1.08 * top)
    axa.set_xlabel("t [s]")
    xs = np.arange(8)
    w = 0.38
    bars = {k: axu.bar(xs + (-w / 2 if k == "BS" else w / 2), np.zeros(8), w, color=COL[k], label=LAB[k])
            for k in runs}
    axu.axhline(sp.F_MAX, color="k", ls=":", lw=1, label="thruster limits")
    axu.axhline(sp.F_MIN, color="k", ls=":", lw=1)
    axu.set_xticks(xs); axu.set_xticklabels([f"T{j + 1}" for j in xs])
    if NO_TITLES:              # the H/V split was only in the panel title
        axu.set_xlabel("thruster (T1-T4 horizontal, T5-T8 vertical)")
    axu.set_ylim(sp.F_MIN - 3, sp.F_MAX + 3); axu.set_ylabel("thruster force [N]"); axu.grid(alpha=0.3, axis="y")
    axu.legend(loc="upper right", fontsize=9, ncol=3)
    axu.set_title("thruster forces now (T1-T4 horizontal, T5-T8 vertical)", fontsize=11)
    txt = fig.text(0.02, 0.03, "", family="monospace", fontsize=11)
    if note and not NO_TITLES:
        fig.text(0.02, 0.92, note, fontsize=10, color="0.25")
    fig.subplots_adjust(left=0.02, right=0.97, top=0.9, bottom=0.12, wspace=0.12, hspace=0.45)

    def update(n):
        i = frames[n]
        for k in runs:
            r = runs[k]
            x = r["x"]
            trails[k].set_data(x[: i + 1, 0], x[: i + 1, 1]); trails[k].set_3d_properties(x[: i + 1, 2])
            polys[k].set_verts(box_faces(x[i, :6]))
            nose = x[i, :3] + bs.J(x[i, :6])[:3, :3] @ np.array([0.6, 0, 0])
            arrows[k].set_data([x[i, 0], nose[0]], [x[i, 1], nose[1]]); arrows[k].set_3d_properties([x[i, 2], nose[2]])
            lines[(k, "p")].set_data(r["t"][: i + 1], r["ep"][: i + 1])
            lines[(k, "a")].set_data(r["t"][: i + 1], r["ea"][: i + 1])
            for b, v in zip(bars[k], r["u"][i]):
                b.set_height(v)
        stats = []
        for k in runs:
            r = runs[k]
            sat = r["sat"][: i + 1].mean() * 100
            stats.append(f"{LAB[k]:17s} |e_pos| = {r['ep'][i]:6.3f} m   |e_att| = {r['ea'][i]:6.2f} deg   "
                         f"max thrust = {np.abs(r['u'][i]).max():5.1f} N   saturated so far = {sat:4.1f} %")
        txt.set_text(f"t = {t[i]:6.1f} s   (playback {speed:g}x real time)\n" + "\n".join(stats))
        return []

    anim = FuncAnimation(fig, update, frames=len(frames), blit=False)
    out = os.path.join(RES, fname)
    anim.save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)
    print(f"wrote {out} ({len(frames)} frames, {os.path.getsize(out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    CT = {"BS": sp.BacksteppingSim(), "PD": sp.PIDSim()}
    eta0 = np.array([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])

    # S7: fixed-heading helix, noise + model mismatch, start 0.52 m off (the realistic case)
    noise = np.r_[[0.02] * 3, [0.5 * D2R] * 3, [0.01] * 3, [0.5 * D2R] * 3]
    href = sp.helix_ref(yaw_rate=0.0)
    ed, edd, eddd = href(0.0)
    x0 = np.concatenate([ed + [0.3, -0.3, 0.3, 0, 0, 0], bs.ned_to_body_reference(ed, edd, eddd)[0]])
    p_pert = sp.plant_params(sp.perturbed_params())
    T = 2 * np.pi / 0.1
    runs = {k: sp.simulate(c, href, x0, T, p_plant=p_pert, noise=noise, seed=7) for k, c in CT.items()}
    animate(runs, "S7: helix tracking with sensor noise and 30 % model error", "anim_S7_helix.gif", T, speed=5,
            note="noise: 2 cm, 0.5 deg, 1 cm/s, 0.5 deg/s  |  plant: added mass +30 %, damping -30 %, "
                 "buoyancy +1 %  |  start 0.52 m off")

    # S3: far initial condition (3 m, 40 deg roll, -30 deg pitch, 150 deg yaw), nominal plant
    x0 = np.concatenate([eta0, np.zeros(6)])
    x0[:6] += [3 / np.sqrt(3), -3 / np.sqrt(3), 3 / np.sqrt(3), 40 * D2R, -30 * D2R, 150 * D2R]
    runs = {k: sp.simulate(c, sp.step_ref(eta0), x0, 25.0) for k, c in CT.items()}
    animate(runs, "S3: recovery from a far initial condition (nominal plant)", "anim_S3_far_ic.gif", 25.0,
            speed=1.5, note="start: 3 m position error, roll 40 deg, pitch -30 deg, yaw 150 deg  |  "
                            "target: hold the origin 5 m deep")
