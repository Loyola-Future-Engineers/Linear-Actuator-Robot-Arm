# Bills of materials

Canadian retail **estimates** (late 2026), not quotes. No product links are given because none were verified.

| Item | Cost (CAD) |
|---|---|
| One LA-80 actuator (purchased 42 + filament 2.5) | 45 |
| Arm without actuators (purchased 182 + filament 15) | 197 |
| 2 actuators | 90 |
| **Complete arm** | **287** |

Printed mass: one actuator 88 g of filament; arm structure 588 g.

## Section 1: one linear actuator (LA-80; LA-50 / LA-120 differ only in the housing, screw and tube lengths)

| Part ID | Component | Description | Dimensions (mm) | Material | Qty | Unit cost (CAD) | Total cost (CAD) | Supplier | Product link | Manufacturing / purchasing notes |
|---|---|---|---|---|---|---|---|---|---|---|
| A-C01 | NEMA 17 stepper, 34 mm body, integrated T8x2 lead screw | 1.0 A/phase, about 0.28 N·m holding; screw cut to length | 42 × 42 × 34 | - | 1 | 24.00 | 24.00 | 3D-printer / CNC supplier | | order the screw >= the 'screw' length in data/actuators.csv |
| A-H01 | T8 brass flange nut (lead 2 mm) | usually included with the motor | 22 flange | brass | 1 | 3.00 | 3.00 | CNC supplier | | |
| A-H02 | F8-16M thrust ball bearing | 8 × 16 × 5 | 8 × 16 × 5 | steel | 1 | 2.00 | 2.00 | bearing supplier | | |
| A-H03 | Aluminium tube 12 × 1 mm | extension rod, cut to the 'tube' length | 12 OD x 10 ID | 6061 Al | 1 | 5.00 | 5.00 | metal supplier | | deburr; one 1 m length makes 5 tubes |
| A-H04 | Bronze sleeve bushing 12 × 18 × 8 | front guide | 12 × 18 × 8 | sintered bronze | 1 | 3.00 | 3.00 | bearing supplier | | oil-impregnated |
| A-E01 | Microswitch with lever (KW11 / SS-5) | retract + extend limits, wired NC | 12.8 × 5.8 × 6.5 | - | 2 | 1.00 | 2.00 | electronics retailer | | |
| A-H05 | M3 screws (8 × 10, 8 × 16), 4 x M3 heat-set inserts, M4 × 20 cross-bolt | | - | steel | 1 | 3.00 | 3.00 | hardware | | |
| A-H06 | PTFE / lithium grease | screw + nut lubrication | - | - | 1 | 0.50 | 0.50 | hardware | | share one tube |
| A-P01 | act_rear_clevis | printed | 42.0 × 42.0 × 16.0 | PETG | 1 | 0.22 | 0.22 | printed in-house | | about 7.8 g each; 0.2 mm, 4 walls, 60 %; flat; supports: none |
| A-P02 | act_motor_plate | printed | 44.0 × 44.0 × 6.0 | PETG | 1 | 0.24 | 0.24 | printed in-house | | about 8.4 g each; 0.2 mm, 4 walls, 60 %; flat; supports: none |
| A-P03 | act_nut_carrier | printed | 27.3 × 25.3 × 24.0 | PETG | 1 | 0.27 | 0.27 | printed in-house | | about 9.5 g each; 0.16 mm, 3 walls, 100 %; nut flange down; supports: none |
| A-P04 | act_front_cap | printed | 44.0 × 44.0 × 10.0 | PETG | 1 | 0.41 | 0.41 | printed in-house | | about 14.5 g each; 0.2 mm, 4 walls, 60 %; flat; supports: none |
| A-P05 | act_rod_end | printed | 24.0 × 18.0 × 18.0 | PETG | 1 | 0.08 | 0.08 | printed in-house | | about 3.0 g each; 0.2 mm, 4 walls, 60 %; flat; supports: none |
| A-P06 | act_housing_LA-80 | printed | 114.0 × 44.0 × 44.0 | PETG | 1 | 1.24 | 1.24 | printed in-house | | about 44.4 g each; 0.2 mm, 4 walls, 40 %; on its side (slot up); supports: none |

Test bench extras (not part of the arm): a second Uno + CNC shield or A4988 board, a 10 k pot, 2 buttons and, optionally, an S-type 50 kg load cell + HX711 (about $15).

## Section 2: robot arm (plus 2 x the actuator BOM above)

| Part ID | Component | Description | Dimensions (mm) | Material | Qty | Unit cost (CAD) | Total cost (CAD) | Supplier | Product link | Manufacturing / purchasing notes |
|---|---|---|---|---|---|---|---|---|---|---|
| E01 | Arduino Uno R3 (or compatible) | controller (Uno chosen per the project requirements) | 69 × 53 | - | 1 | 18.00 | 18.00 | electronics retailer | | |
| E02 | CNC Shield V3 + 3 x A4988 drivers | X shoulder, Y elbow, Z base | - | - | 1 | 15.00 | 15.00 | electronics retailer | | add heatsinks; set Vref before connecting motors |
| E03 | 12 V 5 A power supply + DC jack | | - | - | 1 | 20.00 | 20.00 | electronics retailer | | |
| E04 | Buck converter 12 → 5 V 5 A (XL4015 type) | servo supply (MG996R stalls at about 2.5 A) | - | - | 1 | 7.00 | 7.00 | electronics retailer | | set to 5.0-5.5 V before connecting the servos |
| E05 | Latching E-stop 22 mm, 2 x NC | pole 1 cuts the 12 V motor feed; pole 2 sense loop | 22 | - | 1 | 9.00 | 9.00 | electronics retailer | | |
| E06 | Rocker switch + inline 5 A fuse | | - | - | 1 | 4.00 | 4.00 | electronics retailer | | |
| E07 | MG90S metal-gear micro servo | wrist roll | 22.8 × 12.2 × 28 | - | 1 | 7.00 | 7.00 | hobby retailer | | |
| E11 | MG996R metal-gear servo | gripper (drives the left finger gear directly) | 40.7 × 19.7 × 42.9 | - | 1 | 12.00 | 12.00 | hobby retailer | | |
| E08 | Analog thumb joystick module | | - | - | 2 | 3.00 | 6.00 | electronics retailer | | |
| E09 | Push button 12 mm + microswitch (base home cam) | | - | - | 1 | 2.00 | 2.00 | electronics retailer | | |
| E10 | 8-core cable 1.5 m, Dupont / JST leads, heat-shrink | joystick box + wiring | - | - | 1 | 12.00 | 12.00 | electronics retailer | | |
| M01 | NEMA 17 stepper, 40 mm body, 5 mm shaft | base rotation | 42 × 42 × 40 | - | 1 | 16.00 | 16.00 | 3D-printer supplier | | |
| H01 | GT2 20 T pulley, 5 mm bore, 6 mm belt | base drive | 16 OD | Al | 1 | 3.00 | 3.00 | 3D-printer supplier | | |
| H02 | GT2 6 mm open belt, 1 m | glued teeth-out round the turntable rim (267 T ring) | 6 wide | rubber / glass fibre | 1 | 5.00 | 5.00 | 3D-printer supplier | | CA glue + 2 M3 clamp screws at the joint |
| H03 | Lazy-susan bearing 6 in (152 mm) | turntable | 152 × 152 × 8 | steel | 1 | 8.00 | 8.00 | hardware | | |
| H04 | 608-2RS bearing | shoulder + elbow (4 stub pins) | 8 × 22 × 7 | steel | 4 | 1.00 | 4.00 | bearing supplier | | |
| H05 | 8 mm steel rod 150 mm | shoulder / elbow stub pins (2 × 17, 2 × 14.5 mm) + spares | 8 | steel | 1 | 5.00 | 5.00 | metal supplier | | or 4 x M8 shoulder bolts |
| H06 | 6 mm steel rod 300 mm + 8 e-clips | actuator pins G1 74, P1 56, G2 56, P2 69 mm | 6 | steel | 1 | 6.00 | 6.00 | metal supplier | | |
| H07 | M3 / M4 screws, nuts, heat-set inserts, rubber feet | | - | steel | 1 | 15.00 | 15.00 | hardware | | |
| H08 | TPU pad strip / grip tape | gripper finger pads | - | TPU | 1 | 2.00 | 2.00 | hobby retailer | | |
| H09 | Steel ballast 0.5 kg (M10 washers or steel shot) | in the ballast box: stability with the rated payload | - | steel | 1 | 6.00 | 6.00 | hardware | | |
| P01 | base_plate | printed | 240.0 × 240.0 × 12.0 | PLA | 1 | 4.15 | 4.15 | printed in-house | | about 166.1 g each; 0.24 mm, 4 walls, 25 %; flat; supports: none |
| P02 | base_tray | printed | 240.0 × 240.0 × 45.0 | PLA | 1 | 3.30 | 3.30 | printed in-house | | about 131.9 g each; 0.2 mm, 3 walls, 20 %; open side up; supports: none |
| P03 | ballast_box | printed | 90.0 × 60.0 × 24.0 | PLA | 1 | 0.25 | 0.25 | printed in-house | | about 10.2 g each; 0.2 mm, 3 walls, 20 %; open side up; supports: none |
| P04 | turntable_disk | printed | 170.0 × 169.5 × 12.2 | PETG | 1 | 2.64 | 2.64 | printed in-house | | about 94.4 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P05 | tower_plate_left | printed | 110.0 × 85.0 × 13.0 | PETG | 1 | 0.74 | 0.74 | printed in-house | | about 26.5 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P06 | tower_plate_right | printed | 110.0 × 85.0 × 13.0 | PETG | 1 | 0.74 | 0.74 | printed in-house | | about 26.5 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P07 | upper_arm_plate_left | printed | 247.9 × 82.4 × 5.0 | PETG | 1 | 0.99 | 0.99 | printed in-house | | about 35.3 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P08 | upper_arm_plate_right | printed | 247.9 × 82.4 × 5.0 | PETG | 1 | 0.99 | 0.99 | printed in-house | | about 35.3 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P09 | forearm_plate_left | printed | 227.2 × 27.7 × 4.0 | PETG | 1 | 0.35 | 0.35 | printed in-house | | about 12.6 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P10 | forearm_plate_right | printed | 227.2 × 27.7 × 4.0 | PETG | 1 | 0.35 | 0.35 | printed in-house | | about 12.6 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P11 | wrist_bracket | printed | 61.0 × 36.0 × 4.0 | PETG | 1 | 0.13 | 0.13 | printed in-house | | about 4.8 g each; 0.2 mm, 4 walls, 40 %; flat; supports: none |
| P12 | gripper_palm | printed | 56.0 × 44.0 × 13.0 | PETG | 1 | 0.30 | 0.30 | printed in-house | | about 10.8 g each; 0.2 mm, 4 walls, 50 %; flat; supports: none |
| P13 | gripper_finger_left | printed | 60.9 × 16.0 × 5.0 | PETG | 1 | 0.05 | 0.05 | printed in-house | | about 1.7 g each; 0.2 mm, 4 walls, 50 %; flat; supports: none |
| P14 | gripper_finger_right | printed | 61.0 × 15.8 × 5.0 | PETG | 1 | 0.05 | 0.05 | printed in-house | | about 1.8 g each; 0.2 mm, 4 walls, 50 %; flat; supports: none |
| P15 | joystick_box | printed | 120.0 × 70.0 × 34.0 | PLA | 1 | 0.43 | 0.43 | printed in-house | | about 17.1 g each; 0.2 mm, 3 walls, 20 %; open side up; supports: none |

The arm uses two LA-80 actuators (shoulder and elbow): add 2 x the Section 1 list.

