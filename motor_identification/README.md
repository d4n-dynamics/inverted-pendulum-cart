<h1 align="center">Motor identification – JGB37-520 DC gearmotor</h1>

<h3 align="center">
  Characterization and identification (Extended Kalman Filter + maximum likelihood) of the DC gearmotor that drives the inverted pendulum cart.
</h3>

<p align="center">
  <img src="docs/videos/validation_run.gif" width="60%" alt="Validation run: applied voltage, measured vs simulated speed, CAD model driven by the simulated angle and real motor">
</p>

*Filmed run, first 4 s in 4× slow motion. Left: applied voltage and output-shaft speed, measured vs simulated in open loop with the identified parameters. Right: CAD model driven by the simulated angle (top) and the real motor (bottom). In this excerpt the motor turns mostly in the negative direction, where the model is a few percent faster than the real motor (about 4 % on this run, see [Known limits](#results)), so the CAD flag slowly gets ahead of the real one.*

## Goal

The pendulum controller (LQR + PI) is model-based, so it needs a reliable model of the actuator.
The datasheet only gives nominal values (voltage, no-load speed), and friction and real motor constants are not available.
This module identifies them from measurements on a dedicated test rig.

## Approach

- **Test rig:** STM32 Nucleo-F411RE + BTS7960 driver, programmed from Simulink (Embedded Coder, External Mode). Encoder read at 5 ms, supply voltage measured with the ADC.
- **Bench tests:** encoder resolution, static duty–speed characteristic, step-response time constant, armature resistance (locked rotor) and back-EMF constant.
- **Excitation:** random duty sequence (±20–80 %, levels of 0.2–1.0 s).
- **Identification, step 1 – EKF:** an Extended Kalman Filter estimates the parameters of the reduced model from the encoder position only.
- **Identification, step 2 – maximum likelihood (output error):** starting from the EKF values, the parameters are refined by minimizing the error between the **open-loop** simulated speed and the measured speed. A criterion on the angle was also tried and not retained: the estimate degraded, possibly because over 60 s the angle residual is dominated by a slow drift rather than by measurement noise.
- **Validation:** the identified model is simulated in open loop on a second, different sequence that was not used for the estimation, and on a third (filmed) run.

Wiring of the test rig (pin-by-pin tables in [`hardware/wiring.md`](hardware/wiring.md), components in [`hardware/BOM.md`](hardware/BOM.md)):

<p align="center">
  <img src="docs/images/wiring_diagram.svg" width="50%" alt="Wiring diagram of the motor test rig">
</p>

Simulink model running on the STM32 (`firmware/motor_pwm_test.slx`):

<p align="center">
  <img src="docs/images/simulink_model.png" width="50%" alt="Simulink model of the test rig">
</p>

Reduced model (output shaft):

<div align="center">

$$
\dot{\omega} = -a\,\omega + c\,V - d\,\mathrm{sign}(\omega)
$$

</div>

with:

<div align="center">

$$
a = \frac{b}{J} + \frac{k_e k_t}{RJ},
\qquad
c = \frac{k_t}{RJ},
\qquad
d = \frac{\tau_c}{J}
$$

</div>

<div align="center">

| Symbol | Description | Unit |
|:---:|:---|:---:|
| $\omega$ | Output-shaft angular speed | rad/s |
| $V$ | Voltage applied to the motor (duty × supply voltage) | V |
| $J$ | Inertia of rotor and gearbox, referred to the output shaft | kg·m² |
| $b$ | Viscous friction coefficient | N·m·s/rad |
| $\tau_c$ | Coulomb (dry) friction torque | N·m |
| $R$ | Armature resistance | Ω |
| $k_e$ | Back-EMF constant | V·s/rad |
| $k_t$ | Torque constant ($k_t = k_e$ in SI units) | N·m/A |
| $a$, $c$, $d$ | Lumped parameters estimated by EKF and maximum likelihood | 1/s, rad/s²/V, rad/s² |

</div>

The armature inductance is neglected in the model (it was not identified).

## Results

Final parameters (maximum likelihood, `results/motor_params_ml.mat`):

<div align="center">

| Parameter | Value | Source |
|:---|:---:|:---:|
| Encoder resolution | 275.2 counts/rev (output shaft, x4) | Bench test |
| Armature resistance $R$ | 4.05 Ω | Locked-rotor test |
| $k_e = k_t$ | 0.0701 V·s/rad | Steady state at 100 % duty |
| $a$ | 16.10 ± 0.03 1/s | Maximum likelihood |
| $c$ | 208.2 ± 0.3 rad/s²/V | Maximum likelihood |
| $d$ | 17.0 ± 1.3 rad/s² | Maximum likelihood |
| Inertia $J$ | 8.31·10⁻⁵ kg·m² | From $c$, $R$, $k_t$ |
| Viscous friction $b$ | 1.25·10⁻⁴ N·m·s/rad | From $a$, $J$ |
| Coulomb friction $\tau_c$ | 1.42·10⁻³ N·m | From $d$, $J$ |

</div>

All values refer to the gearbox output shaft. The ± values are one standard deviation from the Cramér–Rao bound, a lower bound of the real uncertainty.

Open-loop speed fit and best scale factor $k$ (measured / model speed), EKF vs maximum likelihood:

<div align="center">

| Run | Fit EKF | Fit ML | $k$ EKF | $k$ ML |
|:---|:---:|:---:|:---:|:---:|
| Identification (seed 1) | 96.2 % | 96.9 % | 0.981 | 0.998 |
| Validation (seed 2) | 95.7 % | 96.8 % | 0.972 | 0.989 |
| Filmed run (seed 2) | 94.3 % | 95.8 % | 0.955 | 0.971 |

</div>

Without the Coulomb friction term the validation fit drops to 94.4 % (EKF) and 96.1 % (ML).

<p align="center">
  <img src="docs/images/validation_fit.png" width="50%" alt="Validation: measured vs simulated speed">
</p>

**Known limits**

- **Direction asymmetry:** the data suggest that the real motor is about 2–3 % slower in the negative direction than in the positive one; a symmetric model cannot reproduce this, and its cause was not investigated.
- **Run-to-run variability:** with the same parameters, the scale factor decreases by up to about 3 % in the later runs; temperature or gearbox run-in could play a role, but they were not monitored.
- **Open-loop angle drift:** the simulation receives only the measured voltage, with no feedback from the encoder. Small speed errors therefore accumulate in the angle, and in the video the CAD flag slowly drifts from the real one (a few revolutions over a 60 s run, out of several hundred travelled by the motor). Some drift is to be expected for any identified model used in open loop; in closed loop, feedback and state estimation are expected to remove it, which will have to be confirmed on the pendulum.

Full derivation and discussion: [report (PDF)](docs/report/motor_identification_report.pdf)

## Folder contents

```
firmware/
  motor_pwm_test.slx         test model running on the board: duty sequence, PWM, encoder,
                             supply voltage
  motor_pwm/                 STM32CubeMX project (.ioc) of the board
  seq_id.mat                 duty sequence played back by the model (rewritten by
                             generate_id_sequence.m for each seed)
scripts/
  motor_characterization.m   bench tests: encoder resolution, R, ke, time constant
  generate_id_sequence.m     random duty sequence (seed 1: identification, seed 2: validation)
  save_test_data.m           saving of a test from the Data Inspector to data/
  ekf_identification.m       identification with the Extended Kalman Filter
  ml_identification.m        refinement with maximum likelihood (output error)
  model_validation.m         open-loop validation on a run not used for the estimation
  compare_models.m           EKF vs maximum likelihood on all the runs
  motor_animation.m          video of plots, CAD model and camera
hardware/
  BOM.md                     bill of materials of the test rig
  wiring.md                  pin-by-pin wiring
  cad/                       CAD of motor, flange and flag
data/        motor_id_data.mat (identification run, seed 1), motor_val_data.mat (validation
             run, seed 2), motor_video_data.mat (filmed run, seed 2)
results/     motor_params.mat (EKF), motor_params_ml.mat (maximum likelihood)
docs/        report (PDF, in report/), images and videos used in this README
```

## How to run

**Without hardware:** the measured data are already in `data/`, so you can start from step 6.

<div align="center">

| Step | File | Output |
|:---:|:---|:---|
| 1 | `scripts/motor_characterization.m` – bench tests, one section at a time | cpr, R, ke, time constant |
| 2 | `scripts/generate_id_sequence.m` with `seed = 1` | `firmware/seq_id.mat` |
| 3 | `firmware/motor_pwm_test.slx` – Monitor & Tune, run the test | Signals in the Data Inspector |
| 4 | `scripts/save_test_data.m` with `dataset = 'id'` | `data/motor_id_data.mat` |
| 5 | Repeat steps 2–4 with `seed = 2` and `dataset = 'val'` | `data/motor_val_data.mat` |
| 6 | `scripts/ekf_identification.m` | `results/motor_params.mat` |
| 7 | `scripts/ml_identification.m` with `criterion = 'speed'` | `results/motor_params_ml.mat` |
| 8 | `scripts/model_validation.m` | Validation fit and plots |
| 9 | `scripts/compare_models.m` | EKF vs ML table on all runs |
| 10 | `scripts/motor_animation.m` (optional) | Video of plots, CAD model and camera |

</div>

Before step 3, build the rig as described in [`hardware/BOM.md`](hardware/BOM.md) and [`hardware/wiring.md`](hardware/wiring.md).

The camera video used in step 10 is not included in the repository (too large): without it, the animation shows a placeholder in its place.

## Requirements

- MATLAB and Simulink R2021b
- Embedded Coder and Embedded Coder Support Package for STM32 Processors (steps 1–5 only)
- STM32CubeMX (only to modify `firmware/motor_pwm/motor_pwm.ioc`)

## License

Released under the MIT License – see [`LICENSE`](../LICENSE).

Code developed with the assistance of an AI tool (Claude).