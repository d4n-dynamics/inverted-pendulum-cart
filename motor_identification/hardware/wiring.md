# Wiring – Motor test rig

Connections between the bench supply, the BTS7960 driver, the JGB37-520 motor and the STM32 Nucleo-F411RE.

![Wiring diagram of the motor test rig](../docs/images/wiring_diagram.svg)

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

The encoder already uses the 3V3 pin of the Arduino power header; the driver VCC uses the 3V3 pin of the morpho connector CN7 (check continuity between the two with a multimeter before use).

## Power

| From | To |
|---|---|
| Supply + | Fuse holder → driver **B+** |
| Supply − | Driver **B−** |

## Supply voltage measurement

```
B+ ──[ 10 kΩ ]──●──[ 2 kΩ ]── GND
                │
                └──► A2 (PA4, ADC1_IN4)
```

The divider ratio is 1/6: 12 V on B+ gives about 2 V on A2 (the ADC limit of 3.3 V is reached at 19.8 V).
The 10 kΩ resistor must be on the B+ side: it also limits the current into the STM32 pin if the 2 kΩ resistor opens.
**Before connecting A2**, power the supply and check with a multimeter that the divider midpoint is about 2 V.

## Microcontroller peripherals (STM32CubeMX project in `firmware/motor_pwm/`)

| Peripheral | Configuration | Use |
|---|---|---|
| TIM2 | Encoder mode TI1 and TI2, 32-bit counter, input filter 3 | Encoder counts (x4) |
| TIM3 | PWM mode 1, CH1 and CH2, 20 kHz (84 MHz timer clock, period 4199) | Motor PWM |
| ADC1 | Channel 4, 12 bit, sampling time 480 cycles, software trigger | Supply voltage |
| GPIO | PB10, PA8 push-pull outputs, initial level low | Driver enables |
| USART2 | ST-LINK virtual COM port | Simulink External Mode |

Peripherals used by Simulink blocks must use the **LL** driver (Project Manager → Advanced Settings → Driver Selector), and generated init functions must not be `static`.

## Sign convention

With this wiring a positive duty (RPWM) **decreases** the encoder count. The identification scripts flip the measured position (`dir_sign = -1`) so that positive duty corresponds to positive speed.
