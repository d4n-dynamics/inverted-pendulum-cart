# Animation

Shared 3D animation of the cart and pendulum, used by the module scripts (for example
`pendulum_control/scripts/animate_sim.m`) and by the animation of the root README.

- `animate_cart_pendulum.m`: animation function. Inputs are time, cart position and pendulum
  angle (project convention: θ = 0 up, positive towards +x). Optional time plots, phases,
  external forces and video export (MP4 or GIF).
- `stl/`: STL models used **only for the animation**. They are simplified visual models and do
  not match the printed parts exactly; some of them (motor, rail, pendulum rod) are not printed
  at all. The parts to print are in [`hardware/cad`](../hardware/cad).

Parts that move with the cart: `encoder_fixture`, `encoder_pendulum`, `belt_fixture`.
Parts that rotate with the pendulum: `pendulum`, `pendulum_mass`. All the other files stay fixed.