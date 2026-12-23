<h1 align="center">Cart bring-up – velocity PI test</h1>

<h3 align="center">
  Test of the inner velocity loop of the pendulum controller on the real cart (pendulum removed), and estimate of the friction of rail and belt.
</h3>

<p align="center">
  <img src="docs/videos/cart_pi_test.gif" width="75%" alt="Cart velocity PI test: velocity reference and estimate, cart position and camera">
</p>

*A 10 s excerpt of the test, in real time. Left: velocity reference and estimated speed, estimated cart position. Right: the cart on the rail. The whole test is shown in the figure under [Results](#results).*

A detailed description of the setup, of the estimation and control and of the results is in the
[report](docs/report/cart_bringup_report.pdf).

## Goal

The pendulum controller sends a speed reference to an inner PI loop that drives the motor
voltage (see [`pendulum_control`](../pendulum_control)). Before adding the pendulum, this
module checks that loop on the real cart and uses it to estimate the Coulomb friction of rail
and belt, a parameter of the pendulum model.

## Setup

- **Hardware:** the complete machine with the pendulum removed; the pendulum encoder and the
  coupling stay on the cart. Components and wiring: [`hardware/BOM.md`](../hardware/BOM.md),
  [`hardware/wiring.md`](../hardware/wiring.md). Only the motor encoder is used here; the
  pendulum encoder is added in [`pendulum_bringup`](../pendulum_bringup).
- **Firmware:** Simulink model `firmware/cart_pi_test.slx`, running on the STM32 Nucleo-F411RE
  at 5 kHz in External Mode (Monitor & Tune).
- **Estimation:** steady-state Kalman filter on `[x; v; d]`, with the cart position from the
  motor encoder; `d` is a disturbance force on the cart, which includes the friction.
- **Control:** velocity PI with the same formula and bandwidth as in the pendulum controller
  (50 rad/s), anti-windup by back-calculation, voltage converted to duty with the measured
  supply voltage.
- **Safety:** the voltage goes to zero, and stays there, if the cart leaves ±0.22 m from the
  starting point; it is also zero while the supply voltage is below 6 V.
- **Reference:** a speed profile only, with no position feedback; after 15 s at rest (time to switch the supply on), symmetric steps at 0.10,
  0.20 and 0.05 m/s, each followed by the opposite one, so that the cart returns to the
  starting point; the whole sequence is then repeated mirrored (first towards −x).

Convention: x positive towards the side opposite the motor, as in `pendulum_control`
(checked in the test: with the first positive step the cart moves away from the motor).

Simulink model running on the STM32 (`firmware/cart_pi_test.slx`):

<p align="center">
  <img src="docs/images/simulink_model_cart_bringup.png" width="50%" alt="Simulink model of the cart velocity PI test">
</p>

## Results

The test was repeated several times during the development of the machine; the results below
refer to the last test, with the final version of the controller (`data/cart_pi_test.mat`):

<p align="center">
  <img src="docs/images/cart_pi_test.png" width="50%" alt="Cart velocity PI test: speed, position, voltage and estimated disturbance force">
</p>

The estimated speed follows the reference at all levels, in both directions. The cart travels
between −17.3 and +17.3 cm, within the safety limit; the commanded voltage stays between −5.2
and +4.0 V, without saturation.

Only the speed is controlled: the position is not fed back. The reference profile is symmetric,
so in principle the cart returns to the starting point, but the small speed errors during the
steps (transients, friction reversals) add up in the position and are not corrected. For this
reason the cart ends the test close to the starting point (within about 1 cm) but not exactly
on it. In the pendulum controller the position is instead controlled by the outer loop (LQR).

**Friction.** Mean of the estimated disturbance force `d` in the steady part of each
constant-speed level (`results/cart_friction.mat`):

<div align="center">

| | +0.10 m/s | −0.10 m/s | +0.20 m/s | −0.20 m/s | +0.05 m/s | −0.05 m/s |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|
| First half | 3.07 N | −3.17 N | 2.96 N | −2.89 N | 3.22 N | −3.34 N |
| Second half | 3.09 N | −3.27 N | 3.01 N | −3.11 N | 3.22 N | −3.38 N |

</div>

The force is almost independent of the speed and similar in the two directions, consistent
with a Coulomb friction; its mean magnitude is 3.14 N. In the first tests on the cart, done with
a PI bandwidth of 100 rad/s, the same estimate gave 3.5–3.8 N, and the value 3.6 N is the one
used in the pendulum model. The difference may be due to changes in the setup between the
tests, such as the lubrication of the rail; since the friction is not used by the controller,
but only by the simulated plant, the value 3.6 N was kept.

**Speed estimate.** In the speed and voltage plots the fluctuations at constant speed are
large, especially at 0.05 m/s. To see how much of them comes from the filter, the test was
repeated with a lower process noise of the disturbance force in the filter (`q_d` = 100 instead
of 1000, PI unchanged), and the estimated speed `v_est` was compared with a speed `v_enc`
computed directly from the encoder counts over 40 ms, which does not depend on the filter.
Standard deviation of the fluctuations at constant speed (`scripts/cart_pi_compare.m`):

<div align="center">

| Test | Signal | 0.05 m/s | 0.10 m/s | 0.20 m/s |
|:---|:---:|:---:|:---:|:---:|
| `q_d` = 1000 | `v_est` | 0.0130 m/s | 0.0086 m/s | 0.0072 m/s |
| `q_d` = 1000 | `v_enc` | 0.0043 m/s | 0.0046 m/s | 0.0054 m/s |
| `q_d` = 100 | `v_est` | 0.0051 m/s | 0.0046 m/s | 0.0054 m/s |
| `q_d` = 100 | `v_enc` | 0.0048 m/s | 0.0053 m/s | 0.0055 m/s |

</div>

<p align="center">
  <img src="docs/images/cart_pi_qd_comparison.png" width="50%" alt="Speed estimate with q_d = 1000 and q_d = 100: two steps and spectrum of the fluctuations">
</p>

With `q_d` = 1000 the estimated speed fluctuates up to three times more than the speed from the
encoder, with a broadband component that does not appear in `v_enc`; with `q_d` = 100 the two
are about the same, at all the speeds. This suggests that, with `q_d` = 1000, a large part of
the fluctuations of the estimated speed comes from the estimate itself, while the remaining
fluctuations (about 0.005 m/s, mainly at low frequency, near the rotation frequency of the
pulley) may be a real motion of the cart. With `q_d` = 100 the friction estimate is the same
(3.15 N) and the step responses look similar, with a slightly different start from rest. The
reference test keeps `q_d` = 1000, the value used in the pendulum controller; a lower value in
the pendulum filter would have to be checked in simulation and on the machine, especially
during the swing-up, where the cart reverses often.

**Encoder.** The cart displacement computed from the motor encoder (counts, output-shaft
resolution and pulley radius) was checked against a ruler on the rail.

## Folder contents

```
firmware/
  cart_pi_test.slx       test model running on the board: encoder, Kalman filter + velocity PI
                         (cart_pi_ctrl), PWM, supply voltage, logging
  cart_pi/               STM32CubeMX project (.ioc) of the board
scripts/
  cart_pi_params.m       parameters of the cart, PI, Kalman filter and reference profile
  cart_pi_plot.m         figure, friction estimate and saving of the test data
  cart_pi_noise.m        fluctuations of the estimated speed vs speed from the encoder (one test)
  cart_pi_compare.m      comparison of the two filter tunings (q_d = 1000 and 100)
  cart_pi_video.m        GIF of plots and camera (needs the raw video, not included)
data/      cart_pi_test.mat (reference test, q_d = 1000), cart_pi_test_qd100.mat (q_d = 100)
results/   cart_friction.mat, cart_friction_qd100.mat (mean disturbance force at each level)
docs/      report (PDF, in report/), images and videos used in this README
```

## How to run

**Without hardware:** the measured data are already in `data/`, so you can start from step 3.

<div align="center">

| Step | File | Output |
|:---:|:---|:---|
| 1 | Center the cart on the rail by hand, power supply off | x = 0 at the start |
| 2 | `firmware/cart_pi_test.slx` – Monitor & Tune, switch the supply on within 15 s | Signals in the Data Inspector |
| 3 | `scripts/cart_pi_plot.m` | `data/cart_pi_test.mat`, `docs/images/cart_pi_test.png`, `results/cart_friction.mat` |
| 4 | `scripts/cart_pi_compare.m` | Filter tuning comparison, `docs/images/cart_pi_qd_comparison.png` |
| 5 | `scripts/cart_pi_video.m` (optional) | GIF of plots and camera |

</div>

`cart_pi_params.m` is run automatically by the model (InitFcn). The path of the `.ioc` file is
set when the model is loaded (PostLoadFcn), so the build does not depend on the current folder;
check the serial port of the board in the model configuration (Connectivity). The raw camera
video used in step 5 is not included in the repository (too large).
The comparison test was run in the same way, with `q_d = 100` in `cart_pi_params.m` and
`test_tag = '_qd100'` in `cart_pi_plot.m`, so that the files of the reference test are not
overwritten.

## Requirements

- MATLAB and Simulink R2021b
- Embedded Coder and Embedded Coder Support Package for STM32 Processors (steps 1–2 only)
- STM32CubeMX (only to modify `firmware/cart_pi/cart_pi.ioc`)

## License

Released under the MIT License – see [`LICENSE`](../LICENSE).

Code developed with the assistance of an AI tool (Claude).