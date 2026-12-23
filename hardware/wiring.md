# Wiring – Inverted pendulum on a cart

Complete wiring of the cart–pendulum system: bench supply, BTS7960 driver, JGB37-520 gearmotor,
pendulum encoder (Omron E6B2-CWZ1X) and STM32 Nucleo-F411RE.
Components are listed in [`BOM.md`](BOM.md).

<p align="center">
  <img src="../docs/images/wiring_diagram.svg" alt="Wiring diagram of the complete system" width="80%">
</p>

## Power

| From | To |
|---|---|
| Supply + | Fuse holder (5 A) → driver **B+** |
| Supply − | Driver **B−** |

The Nucleo and both encoders are powered from the USB cable (ST-LINK connector).

## Motor cable

Colors refer to the motor used here. **Check them on your own motor before connecting**: applying 12 V to the encoder destroys it.

| Wire | Function | Connected to |
|---|---|---|
| Red | Motor M1 | Driver **M+** |
| White | Motor M2 | Driver **M−** |
| Black | Encoder GND | Nucleo **GND** |
| Blue | Encoder VCC (3.3–5 V) | Nucleo **3V3** |
| Yellow | Encoder channel A | Nucleo **A0** (PA0, TIM2_CH1) |
| Green | Encoder channel B | Nucleo **A1** (PA1, TIM2_CH2) |

## Driver logic header (IBT-2)

| Driver pin | Nucleo pin | STM32 pin | Function |
|---|---|---|---|
| VCC | 3V3 (morpho CN7) | — | Logic supply, 3.3 V |
| GND | GND | — | Common ground |
| RPWM | D12 | PA6 (TIM3_CH1) | PWM, positive direction |
| LPWM | D11 | PA7 (TIM3_CH2) | PWM, negative direction |
| R_EN | D6 | PB10 | Right half-bridge enable |
| L_EN | D7 | PA8 | Left half-bridge enable |
| R_IS, L_IS | not connected | — | Current sense (not used) |

## Pendulum encoder cable

| Wire | Function | Connected to |
|---|---|---|
| Brown | +5 V supply | Nucleo **5V** |
| Blue | 0 V | Nucleo **GND** |
| Black | Channel A | Nucleo **D10** (PB6, TIM4_CH1) |
| White | Channel B | Nucleo **CN7 pin 21** (PB7, TIM4_CH2), morpho connector only |
| Black/red, white/red, orange, orange/red | Ā, B̄, Z, Z̄ | Not connected, each **insulated** on its own |

Note that the same wire color has different meanings in the two cables (for example, blue is the
encoder supply in the motor cable and 0 V in the pendulum encoder cable).
Details (signal levels, power-up order, TIM4 counter): [`pendulum_bringup/hardware/wiring.md`](../pendulum_bringup/hardware/wiring.md).

## Supply voltage measurement

```
B+ ──[ 10 kΩ ]──●──[ 2 kΩ ]── GND
                │
                └──► A2 (PA4, ADC1_IN4)
```

The divider ratio is 1/6: 12 V on B+ gives about 2 V on A2.
Details: [`motor_identification/hardware/wiring.md`](../motor_identification/hardware/wiring.md).

## Microcontroller peripherals (STM32CubeMX project in `pendulum_bringup/firmware/pend_enc/`)

| Peripheral | Configuration | Use |
|---|---|---|
| TIM2 | Encoder mode TI1 and TI2, 32-bit counter, input filter 3 | Motor encoder counts (x4) |
| TIM3 | PWM mode 1, CH1 and CH2, 20 kHz | Motor PWM |
| TIM4 | Encoder mode TI1 and TI2, 16-bit counter, input filter 0 | Pendulum encoder counts (x4) |
| ADC1 | Channel 4, 12 bit | Supply voltage |
| GPIO | PB10, PA8 push-pull outputs, initial level low | Driver enables |
| USART2 | ST-LINK virtual COM port | Simulink External Mode |

## Sign conventions

The controller uses: x positive on the side opposite to the motor (the direction of the cart
with positive duty), θ = 0 with the pendulum up, positive towards +x, θ = π with the pendulum hanging.
With this wiring both encoder counts have the opposite sign, and they are inverted in the board model
(`hw.dir_x = -1`, `hw.dir_th = -1` in `pendulum_bringup/scripts/pend_hw_params.m`).
At board start-up the cart must be at the center of the rail and the pendulum hanging and at rest:
these positions are the zero of x and θ = π.

## Safety in the board model

The board model (`pendulum_bringup/firmware/pend_hw.slx`) disables the driver and sets the voltage
to zero if the cart position exceeds ±0.22 m (permanent stop until reset; usable travel ±0.266 m)
or if the supply voltage measured on A2 is below 6 V.