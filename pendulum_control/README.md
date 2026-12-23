<h1 align="center">Pendulum control – swing-up, LQR and EKF</h1>

<h3 align="center">
  Design, simulation and timing on the STM32 of the controller that swings up and balances the inverted pendulum on a cart.
</h3>

Controller of the inverted pendulum on a cart: energy-based swing-up, LQR balance, velocity PI
and extended Kalman filter (EKF), designed in MATLAB/Simulink and generated as C code for the
STM32 Nucleo-F411RE with Embedded Coder. This module contains the controller model, the
simulation of the closed loop with the nonlinear plant and the processor-in-the-loop (PIL)
timing test. The board model used on the real machine (`pend_hw.slx`) is in
[`pendulum_bringup`](../pendulum_bringup).

A detailed description of the design and of the results is in the
[report](docs/report/pendulum_control_report.pdf).

<p align="center">
  <img src="docs/videos/sim_animation_nominal.gif" alt="Simulated swing-up and balance" width="60%">
</p>

## Controller structure

<p align="center">
  <img src="docs/images/controller_structure.svg" alt="Structure of the controller" width="60%">
</p>

- **EKF** (5 kHz): nonlinear cart-pendulum model, state `[x; v; θ; ω; d]`, where `d` is a
  disturbance force on the cart (meant to absorb the Coulomb friction, which is not modelled
  explicitly in the filter). Measurements: cart position
  from the motor encoder and pendulum angle from the encoder on the pivot. Since the model is
  not linearized around a single point, the same filter is used with the pendulum hanging
  and upright.
- **Velocity PI** (5 kHz, inner loop): bandwidth 50 rad/s (Kp = 26.2 V/(m/s)), anti-windup by
  back-calculation, output limited to ±12 V.
- **LQR** (1 kHz): designed on a reduced model with the closed velocity loop approximated by a
  first-order lag; input `v_ref`, weights from Bryson's rule.
  K = [−20.00 −11.57 −26.36 −3.87] on `[x; v; θ; ω]`. A first-order low-pass filter at 15 Hz
  on its output was added to reduce the back-and-forth of the motor observed in balance.
- **Swing-up** (1 kHz): energy-based law (Åström–Furuta) with a short initial push and a
  recall of the cart to the center of the rail. The LQR takes over when |θ| < 20° from the
  upright position and gives the pendulum back to the swing-up if |θ| > 45°.

The controller input `cmd` selects the operating mode: 0 = estimation only (zero motor
voltage), 1 = LQR only (the pendulum is lifted by hand; until then the cart is held still),
2 = swing-up + LQR.

Angle convention: θ = 0 with the pendulum up, positive towards +x (the side opposite the
motor); at start-up the pendulum hangs at rest and the estimate starts from θ = π.

## Parameters

All the parameters are computed by [`scripts/pend_params.m`](scripts/pend_params.m), which is
run automatically by the models. The motor parameters come from the bench identification in
[`motor_identification`](../motor_identification); the rail friction (3.6 N) was measured with
the EKF disturbance estimate in the velocity PI test (first tests; a repeated test gave 3.1 N,
see [`cart_bringup`](../cart_bringup)); the pendulum inertia was
corrected with the measured period of the free oscillation (1.0026 s). Some values are assumed
and not measured: armature inductance, viscous friction of the rail, kt = ke.
`pend_params.m` builds three structures: `par` (nominal parameters, used for the design),
`psim` (parameters of the simulated plant, which can be perturbed) and `ctl` (the numbers used
by the code on the board, in single precision).

## Folder contents

```
firmware/
  pend_controller.slx    controller (EKF, PI, LQR, swing-up): the model that becomes C code
  pend_pil.slx           closed-loop simulation: nonlinear plant + pend_controller (Model block)
  cubemx_nucleo/         STM32CubeMX project (.ioc) of the board
scripts/
  pend_params.m          parameters of plant and controller
  pend_params_initial.m  first assumed parameters, kept for reference (not used)
  plot_sim_results.m     figures and metrics of the last simulation
  animate_sim.m          3D animation of the last simulation
  check_cpu_load.m       execution time of the controller on the board (PIL)
data/      pil_execution_profile.mat (PIL profiling data)
results/   sim_metrics_nominal.mat, sim_metrics_perturbed.mat
docs/      report (PDF, in report/), images and animations used in this README
```

The 3D animation uses the shared function and STL models in the root folder
[`animation`](../animation).

## How to run

Requirements: MATLAB/Simulink R2021b, Embedded Coder, Embedded Coder Support Package for
STMicroelectronics STM32 Processors, STM32CubeMX.

**Simulation.** Open `firmware/pend_pil.slx` and run it (15 s, swing-up and balance with
`cmd` = 2). The model runs `pend_params.m` by itself (InitFcn). Then, from any folder:

```matlab
plot_sim_results    % figures in docs/images, metrics in results/
animate_sim         % 3D animation (set save_video = true to save the GIF)
```

To simulate the perturbed plant, set `true_system = 'perturbed'` in `pend_params.m`
(see below) and run the model again.

**PIL.** Set the Model block of `pend_controller` in `pend_pil.slx` to *Processor-in-the-loop
(PIL)* with *Code interface: Top model*, enable *Measure task execution time* and check the
serial port of the board in the configuration of `pend_controller` (USART2). After the run,
`check_cpu_load` prints the statistics and saves the figure. The path of the `.ioc` file is
set automatically when `pend_controller.slx` is loaded (PostLoadFcn), so that the module does
not depend on its location on disk.

## Results

### Simulation

Nonlinear plant with motor electrics, Coulomb friction of the cart and quantized encoders,
integrated with a fixed step (ode4, Ts/5). Two cases: the nominal plant and a plant with the
Coulomb friction of the cart halved (`perturbed`, `fact.FC = 0.5`). Balance metrics computed
from 1.5 s after the catch to the end of the run (15 s).

<div align="center">

| | Nominal | Perturbed (friction × 0.5) |
|---|---|---|
| Catch after the start | 2.87 s | 2.82 s |
| Cart travel during the swing-up | +0.168 / −0.107 m | +0.164 / −0.104 m |
| θ std in balance | 0.135° | 0.067° |
| x std in balance | 1.14 mm | 0.39 mm |
| Motor voltage RMS in balance | 2.34 V | 1.00 V |
| Joule losses in the motor | 1.31 W | 0.24 W |

</div>

<p align="center">
  <img src="docs/images/sim_swingup_nominal.png" alt="Simulated swing-up, nominal plant" width="45%">
  &nbsp;
  <img src="docs/images/sim_balance_nominal.png" alt="Simulated balance, nominal plant" width="45%">
</p>

In the nominal case the pendulum is caught at 2.87 s and then balanced, with
a small limit cycle in balance (period of about 0.8 s). A possible cause is the Coulomb
friction of the cart (3.7 N in the model, with a sharp change of sign at zero speed): at every
reversal of the cart the PI integrator has to build up the voltage again, and this may
introduce a delay that the LQR design model does not include. The friction value was measured
with the cart moving, and the friction for very small motions might be different. The perturbed case is a
sensitivity test on this parameter: with the friction halved the balance improves clearly
(angle and voltage), while the swing-up does not change; the limit cycle remains, with a
smaller amplitude (about ±0.5 mm). These results seem consistent with the hypothesis above,
but they do not prove it. The friction parameter is kept at the measured value. The
comparison with the real machine is in [`pendulum_bringup`](../pendulum_bringup).

<p align="center">
  <img src="docs/images/sim_balance_perturbed.png" alt="Simulated balance, cart friction halved" width="45%">
</p>

Animation of the perturbed case: [`docs/videos/sim_animation_perturbed.gif`](docs/videos/sim_animation_perturbed.gif).

A Coulomb friction on the pivot (the free-oscillation decay is fitted slightly better by a
Coulomb model than by a viscous one) was also tried in the plant: the simulated balance got
worse (θ std 0.456°), so the viscous equivalent was kept.

### Execution time on the board (PIL)

PIL simulation on the STM32F411 at 84 MHz, 5 s of swing-up and balance, with the controller
running at 5 kHz (200 µs available per step):

<div align="center">

| | Mean | Max |
|---|---|---|
| Controller step | 82.4 µs | 92.5 µs |
| CPU utilization | 41 % | 46 % |

</div>

Steps that also run the LQR / swing-up (1 kHz) take 85.6 µs on average, the others 81.6 µs.

<p align="center">
  <img src="docs/images/pil_cpu_time.png" alt="Controller execution time in PIL" width="45%">
  &nbsp;
  <img src="docs/images/pil_cpu_report.png" alt="Simulink execution profiling report" width="45%">
</p>

## Notes

- The plant model in `pend_pil.slx` and the controller share the same parameters but not the
  same model: the EKF uses a simplified model (no motor inductance, Coulomb friction absorbed by
  `d`).
- External disturbances can be added in `pend_pil.slx` with the Step blocks `F_ext` (force on
  the cart) and `F_tip` (horizontal force on the tip of the pendulum); both are zero by default.
- The tuning of the EKF noise (`sig_th` = 0.5°, `q_om` = 10), of the PI bandwidth and of the
  LQR filter was done on the real machine; the history of each choice is in the comments of
  `pend_params.m`.

## License

Released under the MIT License – see [`LICENSE`](../LICENSE).

Code developed with the assistance of an AI tool (Claude).