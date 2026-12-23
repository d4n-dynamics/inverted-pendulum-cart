# Bill of Materials – Motor test rig

Hardware used for the characterization and identification of the cart motor.

## Components

| Component | Qty | Specification | Notes |
|---|---|---|---|
| DC gearmotor JGB37-520 | 1 | 12 V, 1590 rpm (no-load, nominal), Hall quadrature encoder | Measured at the bench: ~1500 rpm at 12 V no-load, 275.2 counts per output-shaft revolution (x4 decoding) |
| Motor flange | 1 | 3D-printed | CAD in [`cad/`](cad/) |
| Screws, motor to flange | 6 | M3 × 8 mm, low flat head, hex socket, stainless steel A2 | Motor fastened to the flange |
| STM32 Nucleo-F411RE | 1 | STM32F411RE, Cortex-M4 with FPU | Programmed through the on-board ST-LINK |
| Motor driver BTS7960 (IBT-2 module) | 1 | Dual half-bridge, logic supply (VCC) at 3.3 V | VCC at 3.3 V so that the on-board 74HC244 buffer accepts the STM32 logic levels |
| Bench power supply | 1 | 12 V, ≥ 3 A, adjustable current limit | Used: Wanptek WPS3010H (30 V, 10 A). Estimated motor stall current at 12 V: 12 V / 4.05 Ω ≈ 3 A (from the locked-rotor resistance) |
| Inline fuse holder + fuse | 1 | Mini blade fuse, **5 A** recommended | In series with the supply positive (B+) |
| Resistor | 1 | 10 kΩ, 1/4 W | Voltage divider, high side (to B+) |
| Resistor | 1 | 2 kΩ, 1/4 W | Voltage divider, low side (to GND) |
| Breadboard | 1 | | Voltage divider |
| Jumper wires | — | Female–female and male–female | Driver and encoder connections |
| USB cable | 1 | For the Nucleo ST-LINK connector | Power, programming and External Mode communication |

## Test equipment

| Item | Use |
|---|---|
| Digital multimeter | Continuity checks, voltage divider check, locked-rotor resistance test |

On the final rig the flange is screwed to the wooden base with M4 × 20 mm screws and M4 washers (listed with the cart hardware).

See [`wiring.md`](wiring.md) for the connections.