# Bill of Materials – Inverted pendulum on a cart

Complete hardware of the cart–pendulum system. The motor bench used for the identification
has its own list in [`motor_identification/hardware/BOM.md`](../motor_identification/hardware/BOM.md).

Masses are the weighed values used in the model (`pendulum_control/pend_params.m`),
unless marked as estimated. 3D-printed parts are provided as STL files in [`cad/`](cad/);
the wiring is described in [`wiring.md`](wiring.md).

## Rail and cart

| Component | Qty | Specification | Mass | Notes |
|---|---|---|---|---|
| Linear rail with carriage | 1 | MGN12, 600 mm, MGN12C carriage | 35 g (carriage, estimated) | Usable travel 533 mm (±266 mm from the center), measured |
| Encoder mount | 1 | 3D-printed, [`encoder_mount.stl`](cad/encoder_mount.stl) | 35 g (with the belt clamp) | Screwed to the carriage |
| Belt clamp | 1 | 3D-printed, [`belt_clamp.stl`](cad/belt_clamp.stl) | (included above) | Toothed clamps holding the two ends of the belt |

## Drive

| Component | Qty | Specification | Mass | Notes |
|---|---|---|---|---|
| DC gearmotor JGB37-520 | 1 | 12 V, 1590 rpm, Hall quadrature encoder | — | Identified in `motor_identification` |
| Motor flange | 1 | 3D-printed, [`motor_flange.stl`](cad/motor_flange.stl) | — | Same part as the motor bench |
| GT2 timing pulley, 40 teeth | 2 | Bore 6 mm, for 6 mm belt, pitch radius 12.73 mm | 15 g each | Motor pulley and idler pulley; their inertia is included in the model as an equivalent mass |
| GT2 timing belt | about 1.6 m | 2 mm pitch, 6 mm wide | 16 g | Open belt, ends clamped in the belt clamp; the whole belt moves with the cart |
| Idler shaft | 1 | 6 mm | — | Output shaft taken from a spare JGB37-520 gearmotor |
| Ball bearings | 2 | 6 × 17 × 6 mm (type 606) | — | In the idler tensioner, carrying the idler shaft |
| Idler tensioner | 1 | 3D-printed, [`idler_tensioner.stl`](cad/idler_tensioner.stl) | — | Holds the bearings and the idler shaft |
| Idler tensioner base | 1 | 3D-printed, [`idler_tensioner_base.stl`](cad/idler_tensioner_base.stl) | — | Embedded hex nut; belt tension adjusted with an M6 screw |

## Pendulum

| Component | Qty | Specification | Mass | Notes |
|---|---|---|---|---|
| Rigid shaft coupling | 1 | QUARKZMAN, bores 6 mm / 8 mm, L 25 mm × D 14 mm | 7 g | 6 mm side on the encoder shaft; counted in the cart mass |
| Threaded rod | 1 | M4 × 300 mm, stainless steel AISI 304 | 23 g | Screwed through the two threaded holes on the pendulum side of the coupling, locked with an M4 washer and nut; pivot to tip 308 mm |
| End mass: threaded sleeve + nut | 1 + 1 | Sleeve M4 × 8 × 30 mm, stainless steel 304; M4 nut | 9 g (together) | Sleeve screwed for 15 mm onto the rod, resting on the nut |

Model values: m_p = 0.033 kg, l = 0.185 m (pivot to center of mass),
Jt = 1.525e-3 kg·m² (from the measured free-oscillation period, 1.003 s).

## Sensors

| Component | Qty | Specification | Mass | Notes |
|---|---|---|---|---|
| Rotary encoder Omron E6B2-CWZ1X | 1 | 2500 P/R, line-driver outputs, 5 V supply | 60 g | Pendulum angle, 10 000 counts/rev (x4 decoding); moves with the cart |
| Encoder cable post | 1 | 3D-printed, [`cable_post.stl`](cad/cable_post.stl) | — | Fixed to the base; keeps the encoder cable from swinging while the cart moves |
| Encoder cable clamp | 1 | 3D-printed, [`cable_clamp.stl`](cad/cable_clamp.stl) | — | Clamps the cable against the cable post |

The motor encoder is integrated in the gearmotor.

## Electronics and power

Same as the motor bench (see [`motor_identification/hardware/BOM.md`](../motor_identification/hardware/BOM.md)):
STM32 Nucleo-F411RE, BTS7960 driver, bench power supply (12 V, current limit), 5 A fuse,
10 kΩ / 2 kΩ divider for the supply voltage, breadboard, jumper wires, USB cable.
The pendulum encoder is powered from the 5V pin of the Nucleo. All connections are described in [`wiring.md`](wiring.md).

## Base and threaded inserts

| Component | Qty | Specification | Notes |
|---|---|---|---|
| Base | 1 | Fir wood, 800 × 250 × 18 mm | |
| Threaded inserts for wood | 10 | M4 | 4 for the motor flange, 4 for the idler tensioner base, 2 for the cable post |
| Brass threaded inserts | 4 | M3, length 4 mm, outer diameter 4.5 mm | 2 in the belt clamp, 2 in the cable post |

## Fasteners

| Joint | Qty | Fastener |
|---|---|---|
| Motor to motor flange | 6 | M3 × 8 mm, low flat head, hex socket, stainless steel A2 |
| Motor flange to base | 4 | M4 screws + washers, into the wood inserts |
| Rail to base | 3 | Wood screws, 3 mm |
| Encoder mount to carriage | 4 | M3 screws + washers |
| Encoder to encoder mount | 3 | M3 screws (supplied with the encoder) |
| Belt clamp to encoder mount | 2 | M3 screws, into the brass inserts |
| Idler tensioner base to base | 4 | M4 screws + washers, into the wood inserts |
| Belt tension adjustment | 1 | M6 screw + hex nut (embedded in the idler tensioner base) |
| Cable post to base | 2 | M4 screws + washers, into the wood inserts |
| Cable clamp to cable post | 2 | M3 screws, into the brass inserts |
| Rod to coupling | 1 + 1 | M4 washer + nut |

## Moving mass (summary)

| Item | Value |
|---|---|
| Mass translating with the cart (carriage, supports, screws, encoder, coupling, belt) | 155 g |
| Equivalent mass of the two pulleys | about 15 g |
| Cart mass in the model, m_c | about 0.170 kg |
| Total translating mass seen by the motor, including the motor inertia, M | 0.683 kg |