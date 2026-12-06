# Input-Shaped Liquid Transport

**Moving an open cup of water with a robot arm, fast, without spilling a drop.**

A 5+1-axis arm (turret, shoulder, elbow, 2-axis gimbal, linear rail) carries an open cup of water from a pick pose to a place pose. Three techniques are combined so the liquid barely moves: jerk-limited S-curve trajectories, a **ZVD input shaper** tuned to the slosh frequency, and **active gimbal tilt** that leans the cup into the acceleration the way a waiter tilts a tray. Everything is derived from first principles, simulated in MATLAB, and [run on a Kinetix 6000 servo rack](#on-hardware-kinetix-6000).

<p align="center">
  <img src="media/slosh.gif" alt="Side-by-side animation: trapezoidal, S-curve and optimised moves with the liquid surface in each cup" width="100%">
</p>

<p align="center"><em>Same arm, same path, same speed and acceleration limits. Left: trapezoidal. Middle: S-curve. Right: S-curve + ZVD + gimbal tilt.</em></p>

---

## Results

Water in a 38 mm radius cup, filled 70 mm deep (28 mm freeboard). The first slosh mode is at **f₁ = 3.47 Hz**.

| Motion strategy                    | Move time | Peak wall slosh | Residual slosh |
|------------------------------------|:---------:|:---------------:|:--------------:|
| Trapezoidal velocity               |  1.55 s   |     26.5 mm     |     9.6 mm     |
| S-curve (jerk-limited)             |  1.75 s   |     19.8 mm     |     4.7 mm     |
| S-curve + ZVD shaper               |  2.03 s   |     12.9 mm     |     0.6 mm     |
| **S-curve + ZVD + gimbal tilt**    | **2.04 s**|   **1.0 mm**    |   **0.5 mm**   |

The optimised move takes **0.5 s longer** than the trapezoid and cuts peak slosh **26×** (26.5 mm → 1.0 mm). The trapezoid comes within 1.5 mm of the rim. The optimised cup barely ripples.

<p align="center">
  <img src="docs/fig/slosh.png" alt="Wall slosh vs time for the four strategies, and the spectrum of the side force" width="85%">
</p>

The lower plot explains why it works: what stays sloshing after the stop is the excitation energy left near the slosh modes. The ZVD shaper puts a notch at mode 1. The gimbal tilt removes the side force at every frequency.

<details>
<summary><b>More figures</b>: motion profiles, side force, jerk-time sweep, tilt command and robustness</summary>

<br>

**Motion profiles** (rail axis: position, velocity, acceleration, jerk)
<img src="docs/fig/profiles.png" alt="Motion profiles">

**Side force felt by the liquid** (cup frame)
<img src="docs/fig/sideforce.png" alt="Side force in the cup frame">

**Tuning a plain S-curve.** Residual slosh is smallest when the jerk ramp time Tⱼ ≈ T₁, the slosh period. Even at that point the S-curve alone does not match the shaped move.
<img src="docs/fig/jerksweep.png" alt="Jerk time sweep">

**Gimbal command and robustness.** Tilt stays within ±18°. The optimised move stays well below the plain S-curve for fill depths from 35 to 90 mm, although it was tuned for 70 mm.
<img src="docs/fig/tilt.png" alt="Gimbal tilt and fill-level robustness">

</details>

---

## On hardware: Kinetix 6000

The same waypoint routines, GUI and servo setpoints that drive the simulation also drive a Rockwell **Kinetix 6000** servo rack. In the clip below, the *Anti-slosh arm – LAB* panel runs the **Transport A → B** routine. The live 3-D view and slosh gauge update from the servo feedback, and the camera inset shows the six servo shafts (one per axis, numbered 1–6) following the commanded trajectory.

<p align="center">
  <a href="media/kinetix_run.mp4">
    <img src="media/kinetix_demo.gif" alt="Lab run: control GUI on the left, live camera of the six Kinetix servo shafts in the top right" width="100%">
  </a>
</p>

<p align="center"><em>16 s excerpt. <a href="media/kinetix_run.mp4">Full 1:45 lab recording (MP4)</a>.</em></p>

---

## How it works

```
 pick pose ──► S-curve planner ──► ZVD shaper ──► joint trajectory ──► arm FK ──► cup acceleration
                (jerk-limited)     (notch at f₁)                                       │
                                                                                       ▼
                                   gimbal tilt  ◄── align cup axis with (a + g) ◄──────┤
                                   (q4, q5)                                            ▼
                                                                         multi-mode slosh model
                                                                         (wall height η, spill check)
```

1. **Slosh model.** Linear potential flow in an upright cylinder. Each antisymmetric mode is a forced, lightly damped oscillator:

   $$\ddot a_n + 2\zeta_n\omega_n \dot a_n + \kappa_n f_z(t)\,a_n = -\kappa_n c_n f_x(t), \qquad \omega_n^2 = g\,k_n\tanh(k_n h),\quad k_n = \xi_n / R$$

   Here ξₙ are the roots of J₁′, f is the specific force in the cup frame, and damping comes from a Stokes boundary-layer estimate. Vertical acceleration enters as a parametric term. The full derivation is in [`docs/slosh_derivation_notes.pdf`](docs/slosh_derivation_notes.pdf).

2. **Jerk-limited trajectory.** A 7-segment S-curve replaces the trapezoid's acceleration steps, which have infinite jerk and kick every mode.

3. **ZVD input shaping.** The path s(t) is convolved with three impulses spaced half a slosh period apart. This cancels the mode-1 response at a cost of T₁ ≈ 0.29 s of extra move time.

4. **Gimbal tilt compensation.** The 2-axis gimbal aligns the cup axis with **a + g**, so the liquid feels almost no side force. A zero-phase filter smooths the command and starts it slightly before the arm moves.

---

## Repository layout

```
├── sim/MATLAB/
│   ├── slosh_comparison.m     ← main script: runs all variants, prints the table, plots, animates
│   ├── runCase.m              trajectory → shaping/tilt → cup motion → slosh ODE
│   ├── motionProfile.m        trapezoidal / 7-segment S-curve generator
│   ├── sloshParams.m          modal slosh model of a cylindrical cup
│   ├── armFK.m                forward kinematics (joint axes taken from the CAD)
│   ├── stepReadMesh.m         pure-MATLAB STEP B-rep → triangle mesh reader
│   ├── plotComparison.m       static figures
│   ├── animateComparison.m    3-D side-by-side animation (GIF/AVI/MP4 export)
│   └── interactive/           Simulink / Simscape model + live control GUI
│       ├── arm_gui.m          joint / Cartesian control panel with live 3-D view and spill lamp
│       ├── arm_ik.m           inverse kinematics
│       ├── arm_trajectories.m waypoint routines (same list runs in sim and in the lab)
│       ├── build_arm3d.m      generates the Simscape Multibody model
│       ├── check_arm3d.m      Simscape vs. DH forward-kinematics check
│       ├── cup_kinematics.m   cup acceleration from q, q̇, q̈ (code-gen friendly)
│       ├── slosh_model.m      single-mode oscillator constants
│       └── params.m           every number in one place
├── cad/                       STL parts of the arm and cup
├── docs/
│   ├── slosh_derivation_notes.pdf   first-principles derivation of the slosh model
│   └── fig/                         result figures (PDF + PNG)
└── media/                     simulation animation and video, Kinetix lab recording
```

---

## Getting started

**Requirements:** MATLAB (R2021a or newer recommended). The comparison study needs **no toolboxes**. The `interactive/` model needs Simulink and Simscape Multibody.

```matlab
cd sim/MATLAB
slosh_comparison
```

This prints a comparison table with move time, peak and residual slosh, side force, tilt angle and rate, and a spill flag. It then draws Figures 1–5 and plays and saves the side-by-side animation. The settings at the top of the script control:

- pick/place poses (`cfg.qA`, `cfg.qB`) and joint limits (`vmax`, `amax`, `jmax`)
- cup geometry, fill depth and liquid properties
- `cfg.sweep` turns the jerk-time and fill-level sweeps on or off (about 50 extra runs)
- `cfg.anim.*` sets which variants to animate, playback speed, surface exaggeration and output file

> **Note:** `slosh_comparison.m` reads the arm geometry from `arm6_assembly.step`. Place that file next to the script before running it. The STL parts in `cad/` are the same geometry for viewing or printing.

For the interactive model:

```matlab
cd sim/MATLAB/interactive
build_arm3d          % generate the Simscape model once
app = arm_gui;       % open the control panel
```

---

## Theory notes

[`docs/slosh_derivation_notes.pdf`](docs/slosh_derivation_notes.pdf), *Liquid Slosh from Scratch: Formulation and Modal Derivation for a Moving Cup*, builds the model step by step: rules → modes → oscillators → arm forcing → solution. It starts from Laplace's equation and the free-surface conditions, solves the 2-D tank, extends it to the cylindrical cup with Bessel functions, and derives the forcing gain Γₙ that the simulation uses.

---

## Author

**Agustín Torres Bobadilla**, Universidad de Concepción, Chile. Built for *Tópicos en Control Automático*.
