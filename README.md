# Lyapunov Backstepping Control of an Underwater Vehicle

**Abigail Nealy** · ME 7673 Advanced Mechanical System Control · Dr. Corina Barbalata · Louisiana State University · Fall 2026

**Project website:** https://abigailnealy.github.io/lyap_controls_proj/

This project is a Lyapunov-based backstepping controller for 6-DOF pose tracking of a BlueROV2 Heavy underwater vehicle (the "Dory" profile).
- It is implemented in a colleague's ROS 2 underwater vehicle–manipulator simulator.
- It is compared against the simulator's existing PD controller.
- The controller is proven exponentially stable when the model is exact, and uniformly ultimately bounded under model error.

> The model-based design pays off when the model is right. It still tracks position 4.5× better when the model is 30% wrong, at the cost of noisier thrust and weaker attitude.

## Results at a glance

| | Backstepping | PD (as provided) | PD (bandwidth-matched) |
|---|---|---|---|
| Step overshoot, exact model (all axes) | 0% | up to 5.9% | ≤ 0.08% |
| Step overshoot, 30% model error | 0% | up to 17.6% | up to 3.3% |
| Helix position error, exact model | 5×10⁻¹² m | 0.22 m | 0.43 m |
| Helix position error, noise + model error (RMS) | 5.2 cm | 23.6 cm | 40.8 cm |
| Helix attitude error, noise + model error (RMS) | 7.7° | 3.8° | 37.6° |
| Thrust jitter, noise + model error | 1.07 N | 0.52 N | 0.51 N |

Repeated trials (20 noise seeds, plus 20 Monte Carlo trials with random ±30% model error):
- Backstepping tracked position better than the PD in 20/20 trials of both studies.
- The PD / backstepping position-error ratio was 4.56 (repeatability) and 19.5 on average (Monte Carlo).

All numbers are in [`results/metrics_table.md`](results/metrics_table.md) and [`results/repeated_trials.md`](results/repeated_trials.md).

## Repository layout

```
controllers/backstepping.py   the controller: SimLab plug-in, plus a standalone vehicle model and control law
src/simplant.py               closed-loop harness around the simulator's compiled plant (libUV_xnext.so)
src/metrics.py                step and tracking-error metrics
src/plotmode.py               titled vs untitled figures (NO_TITLES=1)
scripts/check_plant.py        checks the controller's model against the compiled plant
scripts/sanity_checks.py      checks V decreases, exact feed-forward, 0% overshoot
scripts/run_comparison.py     scenarios S1–S7 -> fig1–fig8, metrics_table, gains_table
scripts/run_repeated_trials.py  20 + 20 repeated trials -> fig9, repeated_trials.csv/.md
scripts/make_animation.py     anim_S7_helix.gif, anim_S3_far_ic.gif
scripts/install_plugin.sh     registers the controller in the live simulator
results/                      all figures (PNG + PDF), GIFs and tables; results/no_titles/ for untitled copies
docs/                         the project website (GitHub Pages)
```

## Installation and usage

Tested on Ubuntu 24.04 with ROS 2 Jazzy (under WSL 2).

1. **Set up `blueboat_ws` from the simulator's GitHub.** Follow every step of the [uvms-simulator_coral README (branch `lance/blueboat`)](https://github.com/Llong112/uvms-simulator_coral/blob/lance/blueboat/README.md).
   - It installs ROS 2 Jazzy and CasADi and creates `~/.venvs/blueboat`.
   - It clones `uvms-simulator` and `uvms-simlab` into `~/blueboat_ws/src` and builds the workspace.

2. **Clone this repository inside the workspace.** The scripts look for the compiled plant in `~/blueboat_ws/install`. If your workspace is somewhere else, set `BLUEBOAT_WS`.
   ```bash
   cd ~/blueboat_ws
   git clone https://github.com/abigailnealy/lyap_controls_proj.git
   cd lyap_controls_proj
   ```

3. **Activate the environment and install the requirements:**
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/.venvs/blueboat/bin/activate
   pip install -r requirements.txt
   ```

4. **Run the checks:**
   ```bash
   python3 scripts/check_plant.py      # -> ALL CHECKS PASSED
   python3 scripts/sanity_checks.py    # -> ALL SANITY CHECKS PASSED
   ```

5. **Regenerate every figure and table** into `results/`. Run `run_comparison.py` first, because the repeated trials read its gains table.
   ```bash
   python3 scripts/run_comparison.py
   python3 scripts/run_repeated_trials.py
   python3 scripts/make_animation.py
   ```
   For the untitled copies in `results/no_titles/` (used on the website):
   ```bash
   NO_TITLES=1 python3 scripts/run_comparison.py
   NO_TITLES=1 python3 scripts/make_animation.py
   ```

6. **Optional: run backstepping in the live simulator.**
   ```bash
   bash scripts/install_plugin.sh
   cd ~/blueboat_ws && source install/setup.bash
   ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py \
     task:=interactive sim_robot_count:=2 sim_robot_types:=dory,blueboat \
     use_vehicle_hardware:=false use_manipulator_hardware:=false
   ```
   In the SimLab controller menu, choose **Backstepping** for the Dory vehicle.

## References

1. T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2nd ed. Wiley, 2021.
2. H. K. Khalil, *Nonlinear Systems*, 3rd ed. Prentice Hall, 2002.
3. M. von Benzon et al., "An open-source benchmark simulator: Control of a BlueROV2 underwater robot," *J. Mar. Sci. Eng.*, 10(12):1898, 2022.
4. M. Krstić, I. Kanellakopoulos, P. Kokotović, *Nonlinear and Adaptive Control Design*. Wiley, 1995.
5. J.-J. E. Slotine, W. Li, *Applied Nonlinear Control*. Prentice Hall, 1991.
6. E. Morgan, uvms-simulator. https://edxmorgan.github.io/uvms-simulator; fork used: https://github.com/Llong112/uvms-simulator_coral (branch `lance/blueboat`).
7. E. Morgan, uvms-simlab. https://github.com/edxmorgan/uvms-simlab
8. J. A. E. Andersson, J. Gillis, G. Horn, J. B. Rawlings, M. Diehl, "CasADi: A software framework for nonlinear optimization and optimal control," *Math. Prog. Comp.*, 11:1–36, 2019.
9. C. Barbalata, ME 7673 course notes, Weeks 7, 10, 11, 12. Louisiana State University, 2026.

The simulator, its vehicle model and the PD baseline belong to their authors [6, 7]. This repository adds the backstepping controller and the comparison.
