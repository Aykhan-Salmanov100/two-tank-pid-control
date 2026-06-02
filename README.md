# Two-Tank Liquid-Level System — PID Control (MATLAB / Simulink)

Modelling, simulation, and PID control of a **coupled two-tank liquid-level
system** in MATLAB/Simulink. An actuated valve feeds Tank 1; liquid drains by
gravity from Tank 1 into Tank 2 and then to an outlet. A PID controller
regulates the level of Tank 1 at a desired set-point while keeping the coupled
Tank 2 stable.

This is a control-systems / robotics coursework project. It includes the two
Simulink models, a full technical report, and a standalone MATLAB script that
reproduces the model without needing Simulink.

## The system

The plant is **nonlinear**: each tank's outflow follows Torricelli's law
(proportional to the square root of the liquid height), which is the physically
correct behaviour for a free-draining tank.

```
dh1/dt = ( Qin        - k1*sqrt(h1) ) / A1
dh2/dt = ( k1*sqrt(h1) - k2*sqrt(h2) ) / A2
```

| Symbol | Meaning | Value |
| ------ | ------------------------------- | ------- |
| A1     | Cross-sectional area of Tank 1  | 2.0 m²  |
| A2     | Cross-sectional area of Tank 2  | 1.5 m²  |
| k1     | Outflow coefficient of Tank 1   | 0.4     |
| k2     | Outflow coefficient of Tank 2   | 0.3     |

The PID controller uses the final tuned gains **Kp = 1.0, Ki = 0.5, Kd = 0.1**,
obtained by starting from a Ziegler–Nichols estimate and refining in simulation.

## Results at a glance

| Metric | Value | Notes |
| ------------------ | ------ | --------------------------------- |
| Overshoot          | ≈ 5 %  | Minimal overshoot |
| Settling time      | ≈ 12 s | Down from ~50 s uncontrolled |
| Steady-state error | ≈ 0 %  | Set-point reached accurately |

The full analysis, all figures, and the discussion are in the report:
[`docs/Two_Tank_PID_Report.docx`](docs/Two_Tank_PID_Report.docx).

![Uncontrolled plant](docs/figures/fig1.png)
*Open-loop Simulink model.*

![PID-controlled system](docs/figures/fig2.png)
*Closed-loop (PID) Simulink model.*

## Repository structure

```
two-tank-pid-control/
├── README.md
├── LICENSE
├── .gitignore
├── models/
│   ├── Two_Tank_System.slx        # open-loop (uncontrolled) plant
│   └── Two_TankSystem_PID.slx     # closed-loop PID-controlled system
├── scripts/
│   └── two_tank_sim.m             # standalone MATLAB/Octave reproduction
└── docs/
    ├── Two_Tank_PID_Report.docx   # full technical report
    └── figures/                   # all report figures (PNG)
```

## Requirements

- **MATLAB R2024b** (the `.slx` models were created with this version) plus
  **Simulink**. The optional Bode/linearisation analysis uses Control System
  Toolbox / Simulink Control Design.
- The standalone script `scripts/two_tank_sim.m` runs in base MATLAB **or
  GNU Octave** — no Simulink or toolboxes required.

## How to run

### Option 1 — Simulink models

1. Open MATLAB R2024b and set this folder as the current directory.
2. Open a model, e.g. `open_system('models/Two_TankSystem_PID.slx')`.
3. Press **Run**. Double-click the Scope blocks to view the tank levels.

> Note: `.slx` files are version-specific. If you have an older MATLAB, open the
> models in R2024b (or later) or use the standalone script below.

### Option 2 — Standalone script (no Simulink needed)

```matlab
>> cd scripts
>> two_tank_sim
```

This integrates the same nonlinear equations with a fixed-step RK4 solver,
simulates both the open-loop and PID-controlled responses, plots the tank
levels and control effort, and prints the Tank 1 performance metrics.

## Report contents

The report covers the system description and derivation, the Simulink
implementation, the PID design and Ziegler–Nichols tuning, the time- and
frequency-domain results (step response, robustness comparison, long-horizon
settling, and a Bode stability analysis), a discussion of limitations
(actuator saturation, measurement noise, model nonlinearity), and future work.

## License

Released under the [MIT License](LICENSE).
