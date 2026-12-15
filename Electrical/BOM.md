# MazeBot - Bill of Materials

| # | Component | Qty | Reference | Role |
|---|-----------|-----|-----------|------|
| 1 | Arduino Uno R3 | 1 | U1 | Main controller |
| 2 | HC-SR04 ultrasonic sensor | 2 | DIST1, DIST2 | Front and left distance sensing |
| 3 | IR sensor (HW-201) | 3 | U2, U3, U4 | Mounted and wired, not used by the current sketch |
| 4 | TT gearmotor | 2 | M1, M2 | Rear drive wheels |
| 5 | L298N motor driver | 1 | U7 | Motor control with PWM speed |
| 6 | 9V battery | 1 | BAT1 | Power supply |
| 7 | Slide switch | 1 | S1 | Main power on/off |
| 8 | Small breadboard | 1 | - | Used in the Tinkercad circuit |

The wiring diagram (`MazeBot_Wiring_Diagram.jpg`) was drawn in Tinkercad Circuits and shows an L293D H-bridge. The sketch and the CAD model target the L298N.
