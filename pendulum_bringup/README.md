<h1 align="center">Pendulum bring-up – swing-up and balance on the hardware</h1>

<h3 align="center">
  The controller designed in simulation, running on the real machine: pendulum encoder check, free oscillation of the pendulum, swing-up, balance and comparison with the simulation.
</h3>

<p align="center">
  <img src="docs/videos/pendulum_test.gif" width="75%" alt="Swing-up and balance on the hardware: plots and camera">
</p>

*Swing-up, catch and the first seconds of balance, in real time. Left: cart position and pendulum angle from the test data. Right: the machine. The whole test is shown in the figures under [Results](#results).*

A detailed description of the setup, of the tests and of the results is in the
[report](docs/report/pendulum_bringup_report.pdf).

## Goal

The controller of [`pendulum_control`](../pendulum_control) (EKF and velocity PI at 5 kHz,
swing-up and LQR at 1 kHz) was designed and tested in simulation and in processor-in-the-loop.
This module runs the same controller on the real machine, after two preliminary steps: a check
of the pendulum encoder and a free-oscillation test, used to correct the inertia of the
pendulum in the model. The hardware results are then compared with the simulation.

## Dependency on `pendulum_control`

This module does not contain a copy of the controller:

- `firmware/pend_hw.slx` uses a Model block that refers to
  `pendulum_control/firmware/pend_controller.slx`; the folder is added to the MATLAB path when
  the model is loaded (PostLoadFcn);
- `scripts/pend_hw_params.m` (run by the model, InitFcn) runs
  `pendulum_control/scripts/pend_params.m` through a relative path, so the gains, the EKF and the
  filter settings are the same as in simulation.

For this reason the two modules have to stay in the same repository, with the same folder
structure. A change in `pend_params.m` (for example `f_lqr`) is used by `pend_hw.slx` at the next
build.

## Setup

- **Hardware:** the complete machine, with the pendulum mounted on the cart. Components and
  wiring: [`hardware/BOM.md`](../hardware/BOM.md), [`hardware/wiring.md`](../hardware/wiring.md).
  The pendulum angle is read by the E6B2-CWZ1X encoder on the pivot (2500 P/R, 10000 counts per
  revolution in x4 mode) on TIM4; the cart position by the motor encoder on TIM2.
- **Firmware:** two Simulink models running on the STM32 Nucleo-F411RE at 5 kHz in External
  Mode (Monitor & Tune), with the same STM32CubeMX project (`firmware/pend_enc/pend_enc.ioc`):
  - `pend_enc_test.slx`: reading of the two encoders and logging, with the driver disabled
    (used for the encoder check and the free oscillation);
  - `pend_hw.slx`: the complete controller (`pend_controller`), with safety logic, PWM and
    logging.
- **Safety** (`hw_safety` in `pend_hw.slx`): the voltage goes to zero, and stays there until the
  board is reset, if the cart leaves ±0.22 m from its position at power-on; no command is
  applied while the supply voltage is below 6 V.
- **Convention:** as in `pendulum_control`: x positive towards the side opposite the motor,
  θ = π with the pendulum hanging (position at power-on), θ = 0 (or 2π) upright.

Simulink model of the complete test (`firmware/pend_hw.slx`):

<p align="center">
  <img src="docs/images/simulink_model_pend_hw.png" width="50%" alt="Simulink model running on the board: encoders, safety, controller, PWM and logging">
</p>

The encoder test model (`firmware/pend_enc_test.slx`) is shown in
[`docs/images/simulink_model_pend_enc_test.png`](docs/images/simulink_model_pend_enc_test.png).

**Test protocol** (the same for all the swing-up tests): cart at the centre of the rail and
pendulum hanging and still at power-on; swing-up command at 15 s (catch at about 18 s); balance
without disturbances until 30 s; pushes by hand on the tip of the pendulum from 30 to 45 s;
controller off at 50 s. The balance statistics are computed on the EKF estimates in the window
20–30 s, without pushes.

## Results

### Free oscillation of the pendulum

Pendulum moved away from the hanging position by hand and released, motor off
(`scripts/pend_free_osc.m`, `results/pend_free_osc.mat`):

<p align="center">
  <img src="docs/images/pend_free_osc.png" width="50%" alt="Free oscillation of the pendulum: angle, amplitude decay and period">
</p>

<div align="center">

| Quantity | Value |
|:---|:---:|
| Small-amplitude period | 1.0026 s (0.980 s with the inertia computed from the parts) |
| Inertia about the pivot, from the period | 1.525e-3 kg·m² (computed from the parts: 1.457e-3 kg·m²) |
| Viscous fit of the decay | ζ = 0.0114, b_p = 2.08e-4 N·m·s/rad (RMS error 4.9°) |
| Coulomb fit of the decay | 1.43° per cycle, T_f = 3.73e-4 N·m (RMS error 1.8°) |

</div>

The inertia obtained from the period is used in `pend_params.m`, with the mass and the
centre-of-mass distance kept at the computed values. The Coulomb fit describes the amplitude
decay better than the viscous one; the model keeps a viscous equivalent for the pivot friction
(see the note in `pend_params.m`). The period grows with the amplitude (about 1.065 s at 55°); only
the small-amplitude period (cycles below 15°) is used for the inertia.

### Swing-up and balance

Reference test, with the 15 Hz filter on the LQR output (`f_lqr = 15` in `pend_params.m`,
`data/pend_swingup_lqr15Hz.mat`):

<p align="center">
  <img src="docs/images/pend_swingup_lqr15Hz_balance.png" width="50%" alt="Swing-up and balance on the hardware, with the 15 Hz filter on the LQR output">
</p>

The pendulum is caught 3.00 s after the start of the swing-up, with a cart travel between −0.105
and +0.170 m during the swing-up, within the safety limit.

**Filter on the LQR output.** The same test was repeated without the filter (`f_lqr = Inf`,
`data/pend_swingup_nofilter.mat`). Balance window 20–30 s (`scripts/pend_hw_filter_compare.m`):

<div align="center">

| Test | Catch | Travel in swing-up | θ std | x std | V rms | v_ref std |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|
| Filter 15 Hz | 3.00 s | +0.170 / −0.105 m | 0.057° | 0.7 mm | 1.13 V | 0.0237 m/s |
| No filter | 2.95 s | +0.168 / −0.104 m | 0.055° | 0.5 mm | 2.22 V | 0.0674 m/s |

</div>

<p align="center">
  <img src="docs/images/pend_filter_comparison.png" width="50%" alt="Balance with and without the filter on the LQR output">
</p>

The swing-up and the angle in balance are about the same in the two tests; with the filter the
speed reference and the motor voltage fluctuate less (V rms about halved). The filter is kept
in the reference configuration.

### Pushes by hand

<p align="center">
  <img src="docs/videos/pendulum_pushes.gif" width="60%" alt="Pushes by hand on the tip of the pendulum">
</p>

Pushes by hand on the tip of the pendulum, reference test with the filter (whole test:
`docs/images/pend_swingup_lqr15Hz_full.png`). A push starts when the angle from upright exceeds
0.5°; the recovery is the time until |θ| < 0.2° and |x| < 5 mm for 0.5 s
(`scripts/pend_hw_balance_stats.m` with `plot_range = 'full'`):

<div align="center">

| Push | Time from the start of the swing-up | Max \|θ\| | Max \|x\| | Max \|V\| | Recovery |
|:---:|:---:|:---:|:---:|:---:|:---:|
| 1 | 19.44 s | 9.11° | 0.111 m | 12 V | 2.16 s |
| 2 | 23.34 s | 10.03° | 0.118 m | 12 V | 1.57 s |
| 3 | 27.07 s | 15.51° | 0.203 m | 12 V | 1.96 s |
| 4 | 31.39 s | 8.34° | 0.097 m | 12 V | 1.66 s |

</div>

The controller recovered from all four pushes, up to about 15° from upright; in the third one
the cart came close to the safety limit (0.22 m). The pushes are given by hand and cannot be
repeated exactly, so they show only that the controller tolerates disturbances of this size;
they are not used to compare configurations.

<p align="center">
  <img src="docs/images/pend_swingup_lqr15Hz_full.png" width="50%" alt="Whole test with the pushes by hand">
</p>

### Simulation vs hardware

Same definitions for both, times from the start of the swing-up, balance window 5–15 s
(`scripts/pend_sim_vs_hw.m`, `results/pend_sim_vs_hw.mat`); the simulation is the nominal case
of `pendulum_control`:

<div align="center">

| | Catch | Travel in swing-up | θ std | x std | V rms |
|:---|:---:|:---:|:---:|:---:|:---:|
| Simulation | 2.87 s | +0.168 / −0.107 m | 0.134° | 1.16 mm | 2.33 V |
| Hardware | 3.00 s | +0.170 / −0.105 m | 0.057° | 0.66 mm | 1.13 V |

</div>

<p align="center">
  <img src="docs/images/pend_sim_vs_hw.png" width="50%" alt="Swing-up and balance: simulation vs hardware">
</p>

The swing-up on the hardware follows the simulation closely, with a catch about 0.1 s later. In
balance the two behave differently:

- the simulation shows a small regular oscillation (limit cycle) of about ±1.5 mm; a possible
  cause, the Coulomb friction of the cart in the model, and a sensitivity test on it are
  discussed in [`pendulum_control`](../pendulum_control);
- on the hardware no regular oscillation is visible: the cart position changes in steps of
  about 0.29 mm, the resolution of the motor encoder, and the fluctuations of angle, position
  and voltage are smaller than in the simulation;
- on the hardware the cart balances about 2.4 mm away from the starting point. This offset is
  consistent with the relation x ≈ −(K₃/K₁)·θ_mean of the LQR in steady state: with the filter
  θ_mean = +0.083° gives −1.9 mm (measured −2.4 mm), without the filter θ_mean = +0.020° gives
  −0.5 mm (measured −0.6 mm). It could therefore come from a small offset of the encoder zero,
  i.e. of the hanging position at power-on.

## Folder contents

```
firmware/
  pend_enc_test.slx      encoder test model: reading of the two encoders (read_encoder,
                         read_encoder_pend) and logging, driver disabled
  pend_hw.slx            complete test model: encoders, safety (hw_safety), controller
                         (Model block of pendulum_control/firmware/pend_controller.slx),
                         voltage to duty (volt_to_duty), PWM, driver enable, logging at 100 Hz
  pend_enc/              STM32CubeMX project (.ioc) of the board, used by both models
scripts/
  pend_enc_params.m      parameters of pend_enc_test.slx (run by the model, InitFcn)
  pend_hw_params.m       parameters of pend_hw.slx: runs pend_params.m of pendulum_control and
                         adds the hardware settings (run by the model, InitFcn)
  pend_free_osc.m        free oscillation: period, damping, inertia from the period
  pend_save_test_data.m  saves the last test of pend_hw.slx from the Data Inspector
  pend_hw_balance_stats.m  catch time, travel, balance statistics, pushes, figures
  pend_hw_filter_compare.m balance with and without the filter on the LQR output
  pend_sim_vs_hw.m       comparison with the simulation of pendulum_control
  pend_hw_video.m        GIFs of plots and camera (needs the raw video, not included)
data/
  pend_free_osc.mat          free-oscillation test
  pend_swingup_lqr15Hz.mat   swing-up test, filter 15 Hz (reference)
  pend_swingup_nofilter.mat  swing-up test, no filter
  pend_sim_nominal.mat       simulation of pend_pil.slx (pendulum_control), resampled at 100 Hz
results/   pend_free_osc.mat, pend_sim_vs_hw.mat, pend_swingup_*_stats.mat
docs/      report (PDF, in report/), images and videos used in this README
```

## How to run

**Without hardware:** the measured data and the simulation are already in `data/`, so you can
start from step 4.

<div align="center">

| Step | File | Output |
|:---:|:---|:---|
| 1 | `firmware/pend_enc_test.slx` – Monitor & Tune; move the pendulum away from the hanging position by hand and release it | Signals in the Data Inspector |
| 2 | `scripts/pend_free_osc.m` with `use_sdi = true` | `data/pend_free_osc.mat`, `results/pend_free_osc.mat`, `docs/images/pend_free_osc.png` |
| 3 | Cart centred, pendulum hanging and still; `firmware/pend_hw.slx` – Monitor & Tune, supply output on before 15 s | Test with the protocol above, signals in the Data Inspector |
| 4 | `scripts/pend_save_test_data.m` (set `test_name`) | `data/pend_<test_name>.mat` |
| 5 | `scripts/pend_hw_balance_stats.m` (`plot_range = 'balance'` or `'full'`) | `results/pend_<test_name>_stats.mat`, figures in `docs/images` |
| 6 | `scripts/pend_hw_filter_compare.m` | `docs/images/pend_filter_comparison.png` |
| 7 | `scripts/pend_sim_vs_hw.m` | `results/pend_sim_vs_hw.mat`, `docs/images/pend_sim_vs_hw.png` |
| 8 | `scripts/pend_hw_video.m` (optional) | GIFs in `docs/videos` |

</div>

The parameter scripts are run automatically by the models (InitFcn). The path of the `.ioc`
file is set when a model is loaded (PostLoadFcn), so the build does not depend on the current
folder; check the serial port of the board in the model configuration (Connectivity). The
output of the power supply can be switched on right after the start of Monitor & Tune or be
already on: no command is applied while the supply voltage is below 6 V, so it only has to be on
before the swing-up command at 15 s. In
`pend_hw.slx` the switch `cmd_source` selects the command: the timed steps of the protocol, or
the constant `cmd_req` to be changed by hand during the run (0 = estimation only, 1 = LQR,
2 = swing-up + LQR). The test without the filter was run in the same way, with `f_lqr = Inf` in
`pend_params.m` and `test_name = 'swingup_nofilter'`. To regenerate `data/pend_sim_nominal.mat`,
run `pend_pil.slx` of `pendulum_control` and then `pend_sim_vs_hw.m` with `save_sim = true`. The
raw camera video used in step 8 is not included in the repository (too large).

## Requirements

- MATLAB and Simulink R2021b
- Embedded Coder and Embedded Coder Support Package for STM32 Processors (steps 1 and 3 only)
- STM32CubeMX (only to modify `firmware/pend_enc/pend_enc.ioc`)
- The [`pendulum_control`](../pendulum_control) module, in the same repository

## License

Released under the MIT License – see [`LICENSE`](../LICENSE).

Code developed with the assistance of an AI tool (Claude).