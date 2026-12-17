# Analog PID Controller Design and Tuning

This project designs a PID controller for a third-order plant, implements it as an op-amp circuit, and tunes it using the Ziegler-Nichols ultimate gain method. The design was done in MATLAB using root locus techniques and verified in TopSpice.

The full write-up is in [Tuned_PID_Controller_Report.pdf](Tuned_PID_Controller_Report.pdf).

Note: the report and files are currently being revised.

## Plant and Requirements

Plant transfer function:

```
G(s) = 120000 / ((s + 30)(s + 50)(s + 80))
```

Requirements:

- Peak time reduced by 55% relative to the proportional-only design (Tp ≤ 29.97 ms)
- Percent overshoot ≤ 22.4% (ζ = 0.43)
- Zero steady-state error to a step input

## Results

| Parameter | Requirement | Untuned PID (SPICE) | Tuned PID (MATLAB) | Tuned PID (SPICE) |
|---|---|---|---|---|
| Peak time | ≤ 29.97 ms | 26.4 ms | 21.2 ms | 21.2 ms |
| Settling time (2%) | N/A | 163 ms | 93.1 ms | 93.7 ms |
| Overshoot | ≤ 22.4% | 17.9% | 10.0% | 10.0% |
| Final value | 1 V | 1 V | 1 V | 1 V |

## Method

1. Modeled the plant as three cascaded first-order RC stages with op-amp buffers and compared the SPICE frequency response against the MATLAB Bode plot.
2. Used the root locus to find the proportional gain that places the dominant poles on the ζ = 0.43 line.
3. Added an integrator with a canceling zero at -10 rad/s to eliminate steady-state error.
4. Calculated the dominant pole location needed for the peak time requirement and placed a second zero at -51.07 rad/s using the angle condition.
5. Converted the resulting PID gains to component values for parallel proportional, integral, and derivative op-amp stages and simulated the closed loop in TopSpice.
6. Found the ultimate gain (Ku = 9.53) and oscillation period (Tu = 70.6 ms) with the integral and derivative gains set to zero, applied the Pessen integral rule variant of Ziegler-Nichols, then adjusted the gains manually to meet all requirements.

## Files

| File | Description |
|---|---|
| `Tuned_PID_Controller_Report.pdf` | Full report with derivations, figures, and MATLAB/SPICE comparisons |
| `matlab/pid_design_and_tuning.m` | MATLAB script that reproduces the design steps and prints the values used in the report |
| `spice/` | TopSpice schematic (.tsc) and netlist (.cir) of the final circuit |

The MATLAB script requires the Control System Toolbox. The circuit was simulated in TopSpice 10 (demo version). The netlist is plain text and can be adapted to other SPICE simulators.

## About

Final project for EE 4360 Linear Control Systems, Texas State University, Fall 2026.

Stephen Peterson

---

<sub>This README and the MATLAB script (`matlab/pid_design_and_tuning.m`) were written by Claude (Anthropic), based on the original report and MATLAB code. The design, calculations, circuit, and report are my own work.</sub>