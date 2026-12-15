<div align="center">

<img src="Docs/MazeBot_Cover_Isometric.png" alt="MazeBot cover, isometric render" width="600">

# MazeBot

**A 3D-printed Arduino robot that solves mazes with the left-hand rule.**

Built by team Git Hub for the CREPS MazeBot competition.

</div>

## Overview

MazeBot follows the left wall of a maze, turns into every opening on its left, and turns around in dead ends. This finds the exit of any maze whose exit is on the outer wall. The body is designed in SolidWorks and 3D-printed. Only the electronics, motors and wheels are bought parts.

| | |
|---|---|
| Controller | Arduino Uno R3 |
| Sensors | 2 x HC-SR04 ultrasonic (front and left) |
| Drive | 2 x TT gearmotors through an L298N driver |
| Strategy | Left-hand rule with proportional wall centering |
| Software | One sketch, non-blocking state machine on `millis()` |
| Body | 3D-printed cover, chassis and sensor mounts |

## Gallery

<table>
  <tr>
    <td width="50%"><img src="Docs/MazeBot_Cover_Isometric.png" alt="Cover, front three-quarter view"></td>
    <td width="50%"><img src="Docs/MazeBot_Cover_Rear.png" alt="Cover, rear three-quarter view"></td>
  </tr>
  <tr>
    <td align="center"><sub>Cover, front: sensor pods, roof ramp and vents</sub></td>
    <td align="center"><sub>Cover, rear: spoiler on two struts</sub></td>
  </tr>
  <tr>
    <td><img src="Docs/MazeBot_In_Maze.jpeg" alt="MazeBot in the maze"></td>
    <td><img src="Docs/MazeBot_Printed_Parts_Overview.png" alt="Printed parts overview"></td>
  </tr>
  <tr>
    <td align="center"><sub>The finished car in the maze</sub></td>
    <td align="center"><sub>Printed parts: cover, second floor, sensor mount, gear</sub></td>
  </tr>
</table>

## Competition

MazeBot is an autonomous robot competition run by the Center of Research Excellence in Renewable Energy and Power Systems (CREPS) at King Abdulaziz University. Each team has 2 to 4 members and registers one robot.

### Format

| Stage | Task | Limit |
|-------|------|-------|
| 1. Maze | Drive from the entrance to the exit of the maze | 300 s per attempt, 2 attempts |
| 2. Line following | Follow a black line from the start square to the end square | 300 s per attempt, 2 attempts |

The fastest completed attempt of each stage is the one that counts. The winner is the team with the highest total score among the teams that completed both stages.

### Scoring

The total is 100 points.

| Category | Points | Judged by |
|----------|--------|-----------|
| Stage 1: Maze | 35 | Timing and referee observation |
| Stage 2: Line following | 35 | Timing and referee observation |
| Appearance | 20 | Judges, at inspection |
| Innovation and programming | 10 | Judges, in a short interview |

Each stage is worth 35 points:

| Item | Points | How it is scored |
|------|--------|------------------|
| Completion | 12 | Given when the robot reaches the end |
| Speed | 12 | By rank among the finishing teams: 12, 10, 8, 6, 5, 4, 3, then 2 for 8th place and below |
| Accuracy | 6 | Starts at 6 and loses points for the events below, down to 0 |
| No touch | 5 | Given only if nobody touches the robot after the start signal |

Accuracy deductions:

| Event | Stage 1 | Stage 2 |
|-------|---------|---------|
| Collision with a wall | 1 point each | Not applicable |
| Leaving the line | Not applicable | 2 points each |
| Stopping for more than 3 seconds | 1 point each | 1 point each |

Touching the robot after the start signal: the first and second touch cost no points but remove the 5 no-touch points. From the third touch, 3 points are deducted per touch. The sixth touch ends the attempt as incomplete.

### Robot rules

- The robot fits in a 20 x 20 x 20 cm cube at the start of every attempt and stays inside it during the run, including wheels, sensors, mounts and wires.
- It is fully autonomous. Remote control, Wi-Fi, Bluetooth and radio are not allowed, and wireless features are disabled in the firmware.
- A robot may carry at most 5 sensors from the approved parts list, and a mounted sensor counts even if it is not connected. MazeBot uses exactly 5: two ultrasonic and three IR.
- Electronic parts come from the approved parts list and cannot be replaced or modified. The robot has a main power switch that the judges can reach at once.
- The organizers print the chassis and sensor mounts from STL files submitted by each team (up to 10 files, 100 MB each).
- Teams write their own program, may use any algorithm, and must be able to explain it to the judges. The program must handle any maze layout, so replaying a fixed sequence of turns written for one layout is not allowed.
- The robot must not mark, damage or touch the arena, or drop anything in it.

### Arena

There are two arenas of 2.00 m x 4.00 m, one for the maze and one for the line track.

<table>
  <tr>
    <td width="42%" valign="top"><img src="Docs/MazeBot_Arena_Layout.png" alt="Maze arena dimensions"></td>
    <td valign="top">

**Maze**

- Walls are built on a 0.40 m grid of 5 columns by 10 rows. Corridors are 0.40 m wide, measured between wall centers.
- The outer wall has two openings of 0.40 m, one on the top edge and one on the bottom edge, in the third column from the left.
- Three cells are marked with a circle.
- The organizers may rotate, mirror or change the wall layout before or during the competition.
- A clear collision costs accuracy points. Climbing, damaging or moving a wall ends the attempt at once. Light friction is allowed, and the robot may go back to cells it has already visited.
- The lighting is the ambient light of the venue and may be uneven, so the sensors are calibrated on site.

</td>
  </tr>
</table>

**Line track**

| Element | Dimensions |
|---------|------------|
| Line | Black, 2 cm wide, on a light floor |
| Start square | Black, 0.40 x 0.40 m, on the bottom edge |
| Zigzag | Three segments at 22 degrees, with 0.30 m side margins |
| Triangle | 0.80 m base |
| Straight and arc | 0.50 m straight leading to a semicircle of 0.40 m radius |
| Straight and lettering | 0.80 m straight leading to the word CREPS |
| Hexagons | Three hexagons with 0.22 m sides |
| End square | Black, 0.40 x 0.40 m, on the top edge |

If no part of the line is under the robot, it must find the line again by itself. After 10 seconds the team may request a touch.

### Timeline

| Stage | Dates |
|-------|-------|
| Registration | 29 October to 5 November |
| Workshops | 8 to 19 November |
| STL files for printing due | 16 November |
| Training | 29 to 30 November |
| Final competition | 1 to 2 December |

Source: the official MazeBot Rule Book.

## Hardware

| Component | Qty | Role |
|-----------|-----|------|
| Arduino Uno R3 | 1 | Main controller |
| HC-SR04 ultrasonic sensor | 2 | Front and left distance |
| IR sensor (HW-201) | 3 | Mounted and wired, not used by the current sketch |
| TT gearmotor | 2 | Rear drive wheels |
| L298N motor driver | 1 | Motor control with PWM speed |
| 9V battery | 1 | Power |
| Slide switch | 1 | Main power on/off |

The same list is in [`Electrical/BOM.md`](Electrical/BOM.md) and [`Electrical/bom.csv`](Electrical/bom.csv).

> [!NOTE]
> The three IR sensors are connected to pins 11, 12 and 13, but the sketch does not read them. The car navigates with the two ultrasonic sensors only. Together they make up the five sensors that the rules allow.

### Wiring

<img src="Electrical/MazeBot_Wiring_Diagram.jpeg" alt="Wiring diagram" width="760">

The diagram was drawn in Tinkercad Circuits and shows an L293D H-bridge. The sketch targets an L298N.

### Pin map

| Function | Arduino pin |
|----------|-------------|
| Front ultrasonic, Trig / Echo | `A2` / `A3` |
| Left ultrasonic, Trig / Echo | `A0` / `A1` |
| Motor driver direction pins | `4`, `7`, `3`, `2` |
| Motor driver enable A / B (PWM) | `5` / `6` |
| IR sensors 1, 2, 3 | `11`, `12`, `13` |
| Serial Monitor | 115200 baud |

Both motors run at PWM 230 out of 255. Enable A drives the left motor and enable B the right motor.

## Mechanical design

All parts are designed in SolidWorks. The sources, a STEP export of the full assembly and the printable STL files are in `3D_Design/`.

| Part | Description |
|------|-------------|
| Cover | Main shell with front sensor pods, roof ramp, vents, spoiler and internal standoffs |
| Chassis | Base plate that carries the motors, wheels and electronics |
| Second floor | Upper deck plate with mounting posts |
| Ultrasonic mount | Holds one HC-SR04 sensor |
| IR sensor mount | Holds one IR sensor |
| Small gear | Gear for the drivetrain |

The cover measures 184 x 194 mm and is 106 mm tall, inside the 20 x 20 x 20 cm limit of the competition.

## Getting started

1. **Print.** Print the STL files from `3D_Design/`.
2. **Wire.** Connect the parts as shown in the wiring diagram and pin map.
3. **Flash.**
   1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
   2. Open `Code/MazeBot.ino`. The Arduino IDE asks to move the sketch into a folder named `MazeBot`. Accept it.
   3. Select **Arduino Uno** and the correct COM port, then click **Upload**.
4. **Check.** Open the Serial Monitor at 115200 baud. It prints the live distances, detected openings and turns.
5. **Run.** Switch the car on with the slide switch and place it in the maze.

## How it works

The car has one ultrasonic sensor facing front and one facing left. About every 15 ms the sketch reads one of them, alternating between the two, so the main loop never blocks.

| Situation | Action |
|-----------|--------|
| Front is clear (25 cm or more) | Drive forward and hold 12 cm from the left wall |
| Front is 17 to 25 cm | Stop for 200 ms, then turn right if there is a wall on the left, or left if the left side is open |
| Front is under 17 cm | Reverse for 300 ms, then decide again |
| The left wall ends (above 28 cm, confirmed by 2 readings) | Drive on 450 ms to the middle of the opening, stop, and turn left if it is still open |
| 5 quick turns in a row, each opposite to the last | Reverse 300 ms and spin 180 degrees to the right, then carry on |

At power-on the same rule is applied once, so the car turns left first if the left side is open at the start.

```mermaid
stateDiagram-v2
    [*] --> PAUSING : power on
    DRIVING --> PAUSING : front 17-25 cm
    DRIVING --> REVERSING : front under 17 cm
    DRIVING --> ADVANCING : left wall ends
    ADVANCING --> PAUSING : 450 ms or front close
    PAUSING --> DRIVING : opening is gone
    PAUSING --> TURNING : turn left or right
    PAUSING --> ESCAPING_BACK : stuck detected
    TURNING --> DRIVING : 540 ms
    REVERSING --> DRIVING : 300 ms
    ESCAPING_BACK --> ESCAPING_TURN : 300 ms
    ESCAPING_TURN --> DRIVING : 1080 ms
```

<details>
<summary>Ultrasonic reading and wall centering</summary>

<br>

Each reading uses `pulseIn` with a 15 ms timeout, which gives a range of about 2.5 m. A failed reading keeps the last good value. The third failed reading in a row sets the distance to 300 cm, so a missing echo is treated as open space, not as a wall.

While driving straight, the left sensor keeps the car near the wall. The controller slows one wheel by 10 PWM per cm of error, capped at 30. A left reading above 22 cm counts as an opening, not as drift, and is ignored.

</details>

## Tuning

All behaviour is set by constants at the top of the sketch.

| Constant | Default | Effect |
|----------|---------|--------|
| `ena`, `enb` | 230 | Motor speed (0-255) |
| `leftTargetDistance` | 12 cm | Wanted distance from the left wall. Put the car in the middle of a straight corridor and read `Distance2` |
| `turnTime` | 540 ms | Duration of a turn. Adjust until the car turns exactly 90 degrees |
| `openingAdvanceTime` | 450 ms | How far the car drives into an opening before it turns |
| `frontClearDistance` | 25 cm | Distance at which the car decides to turn |
| `steerPerCm`, `maxSteer` | 10, 30 | Strength and limit of the wall-centering correction |
| `stuckTurnLimit` | 5 | Quick alternating turns that count as stuck |
| `useLeftHandRule` | true | Set to false to stop the car from entering side openings |
| `logLeftOpenings` | true | Prints every detected opening to the Serial Monitor |

## Known limitations and next steps

- The sketch in this repository solves Stage 1 (the maze). Stage 2 (line following) needs the IR sensors, which are mounted and wired but not read by this sketch.
- If the car swings left and right in a straight corridor, raise `leftLookAheadTime`. The sketch suggests 300 to 500 ms.

## Repository structure

| Path | Contents |
|------|----------|
| `Code/MazeBot.ino` | Arduino sketch |
| `3D_Design/` | SolidWorks sources, STEP assembly and STL files |
| `Electrical/BOM.md` | Bill of materials |
| `Electrical/bom.csv` | Component export from Tinkercad |
| `Electrical/MazeBot_Wiring_Diagram.jpeg` | Wiring diagram |
| `Docs/` | Renders, photos and diagrams used in this README |
