<h1 align="center">Inverted pendulum on a cart</h1>

<h3 align="center">
  Design, identification and control of an inverted pendulum on a cart, built from scratch: 3D-printed parts, an STM32 microcontroller and a controller designed in MATLAB/Simulink and generated as C code.
</h3>

<p align="center">
  <img src="docs/videos/sim_vs_hw.gif" width="90%" alt="Swing-up and balance: simulation (CAD model) next to the real machine">
</p>

*Swing-up and balance in real time. Left: CAD model of the machine driven by the simulation of the closed loop. Right: the real machine, running the same controller. Both start from the hanging position at the same instant.*

## Overview

The cart runs on a linear rail and is driven by a DC gearmotor through a GT2 timing belt; the
pendulum angle is measured by an optical encoder on the pivot. The controller, running on an
STM32 Nucleo-F411RE, estimates the state with an extended Kalman filter (EKF), swings the
pendulum up from the hanging position with an energy-based law, balances it with an LQR, and
drives the cart through an inner velocity PI loop.

The project was developed in four steps, each in its own folder with a README, the models,
the scripts, the measured data and a report (PDF) with the details of that step. Each step provides parameters or checks
used by the next ones, so that the controller running on the machine is the same one designed
and tested in simulation.

<div align="center">

| Result on the hardware | Value |
|:---|:---:|
| Catch after the start of the swing-up | 3.00 s (simulation: 2.87 s) |
| Angle in balance (standard deviation) | 0.057° |
| Cart position in balance (standard deviation) | 0.66 mm |
| Pushes by hand recovered | up to about 15° from upright |
| Controller execution time on the board (PIL, 5 kHz) | 82 µs on average, out of 200 µs |

</div>

## Project steps

### 1. Motor identification – [`motor_identification`](motor_identification/)

<p align="center">
  <img src="motor_identification/docs/videos/validation_run.gif" width="75%" alt="Motor identification: measured vs simulated speed, CAD model and real motor">
</p>

The controller is model-based, so the first step was a model of the actuator. On a dedicated
test rig, the JGB37-520 gearmotor was characterized with bench tests (encoder resolution,
armature resistance, back-EMF constant) and its reduced model, with viscous and Coulomb
friction, was identified from random voltage sequences: first with an EKF, then refined by
maximum likelihood on the open-loop simulated speed. On a validation run not used for the
estimation, the open-loop model reproduces the measured speed with a fit of 96.8 %.

[README](motor_identification/README.md) · [Report](motor_identification/docs/report/motor_identification_report.pdf)

### 2. Controller design – [`pendulum_control`](pendulum_control/)

<p align="center">
  <img src="pendulum_control/docs/videos/sim_animation_nominal.gif" width="75%" alt="Simulated swing-up and balance">
</p>

The controller was designed on a nonlinear model of the machine, built with the identified
motor parameters:

- **EKF** (5 kHz) on `[x; v; θ; ω; d]`, with a disturbance force `d` on the cart;
- **velocity PI** (5 kHz), bandwidth 50 rad/s, with back-calculation anti-windup;
- **LQR** (1 kHz) on a reduced model with the velocity loop as a first-order lag;
- **swing-up** (1 kHz), energy-based (Åström–Furuta), with the switch to the LQR within 20°
  from upright.

The closed loop was simulated with the nonlinear plant (catch after 2.87 s), and the code
generated with Embedded Coder was run in processor-in-the-loop on the STM32: 82.4 µs on
average per step, out of the 200 µs available at 5 kHz.

[README](pendulum_control/README.md) · [Report](pendulum_control/docs/report/pendulum_control_report.pdf)

### 3. Cart bring-up – [`cart_bringup`](cart_bringup/)

<p align="center">
  <img src="cart_bringup/docs/videos/cart_pi_test.gif" width="75%" alt="Cart velocity PI test">
</p>

Before adding the pendulum, the inner velocity loop was tested on the real cart: with the same
design as in the controller, the PI follows speed steps from 0.05 to 0.20 m/s in both
directions, using the speed estimated by a Kalman filter from the motor encoder. The
disturbance force estimated by the filter gave the Coulomb friction of rail and belt, a
parameter of the model that could not be measured on the motor alone (about 3.1 N in the last
test, 3.5–3.8 N in the first ones). The sign conventions and the safety functions were also
checked here.

[README](cart_bringup/README.md) · [Report](cart_bringup/docs/report/cart_bringup_report.pdf)

### 4. Pendulum bring-up – [`pendulum_bringup`](pendulum_bringup/)

<p align="center">
  <img src="pendulum_bringup/docs/videos/pendulum_test.gif" width="75%" alt="Swing-up and balance on the hardware">
</p>

The last step runs the controller of `pendulum_control` on the complete machine, without a
separate copy: the board model refers directly to the controller model and to its parameters.
A free-oscillation test first corrected the inertia of the pendulum in the model (about 5 %
higher than the value computed from the parts). On the hardware the pendulum is caught 3.00 s
after the start of the swing-up and balanced with an angle standard deviation of 0.057°; a
filter on the LQR output roughly halves the motor voltage in balance. The swing-up follows the
simulation closely.

The robustness was checked by pushing the tip of the balanced pendulum by hand: the controller
recovered from all the pushes, up to about 15° from upright, in about 1.6–2.2 s each.

<p align="center">
  <img src="pendulum_bringup/docs/videos/pendulum_pushes.gif" width="75%" alt="Pushes by hand on the tip of the pendulum">
</p>

[README](pendulum_bringup/README.md) · [Report](pendulum_bringup/docs/report/pendulum_bringup_report.pdf)

## How the steps are connected

<div align="center">

| From | To | What |
|:---|:---|:---|
| `motor_identification` | `pendulum_control` | Motor parameters (resistance, back-EMF constant, inertia, friction) |
| `cart_bringup` | `pendulum_control` | Coulomb friction of rail and belt; check of the velocity PI |
| `pendulum_bringup` | `pendulum_control` | Inertia of the pendulum and friction of the pivot (free oscillation) |
| `pendulum_control` | `pendulum_bringup` | Controller model (`pend_controller.slx`) and parameters (`pend_params.m`), used directly |

</div>

All the parameters of the model and of the controller are collected in
`pendulum_control/scripts/pend_params.m`, with comments on where each value comes from.

## Repository structure

```
motor_identification/   step 1: motor test rig, identification (EKF + maximum likelihood)
pendulum_control/       step 2: controller model, closed-loop simulation, PIL test
cart_bringup/           step 3: velocity PI test on the cart, friction estimate
pendulum_bringup/       step 4: free oscillation, swing-up and balance on the machine,
                        comparison with the simulation
animation/              CAD animation shared by the modules:
  animate_cart_pendulum.m   3D animation of the machine from STL files (used by
                            pendulum_control/scripts/animate_sim.m)
  sim_vs_hw_video.m         GIF at the top of this README (simulation next to the camera)
  stl/                      simplified visual models of the machine (not the printed parts)
hardware/
  BOM.md                bill of materials
  wiring.md             pin-by-pin wiring
  cad/                  CAD of the 3D-printed parts
docs/                   images and videos of this README
LICENSE                 MIT License
```

Each module has the same internal structure: `firmware/` (Simulink models and STM32CubeMX
project), `scripts/` (MATLAB scripts, in the order given in the module README), `data/`
(measured data), `results/` (results of the scripts) and `docs/` (report, images, videos).

## Hardware

- STM32 Nucleo-F411RE (Cortex-M4 with FPU, 84 MHz)
- BTS7960 motor driver and 12 V bench power supply
- JGB37-520 12 V DC gearmotor with Hall quadrature encoder
- E6B2-CWZ1X optical encoder (2500 P/R) on the pivot of the pendulum
- Linear rail, GT2 belt and pulleys, 3D-printed supports, wooden base

Components and wiring: [`hardware/BOM.md`](hardware/BOM.md),
[`hardware/wiring.md`](hardware/wiring.md).

## Tools

- MATLAB and Simulink R2021b, Embedded Coder and Embedded Coder Support Package for STM32
  Processors
- STM32CubeMX
- FreeCAD for the mechanical parts

The measured data of every test are included, so all the analysis scripts can be run without
the hardware; the Simulink models running on the board need the STM32 support package and the
board itself.

## Future work

- **Reinforcement learning:** a controller for swing-up and balance trained with
  reinforcement learning on the nonlinear model of `pendulum_control`, then run on the STM32
  and compared with the current energy-based swing-up and LQR, on the same test protocol.
- **Double inverted pendulum:** an extension of the machine with a second link on top of the
  first, with a second encoder, and of the model, the estimator and the controller to the
  double pendulum.

## Acknowledgements

The mechanical design is adapted from Magdi Laoun's
[MLSinglePendulum](https://github.com/MagdiLaoun/MLSinglePendulum). All parts were redrawn
in FreeCAD and modified for different hardware.

## License

Released under the MIT License – see [`LICENSE`](LICENSE).

Code developed with the assistance of an AI tool (Claude).