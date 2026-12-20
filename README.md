# SweepBot: Autonomous Table-Cleaning Robot

SweepBot is a VEX IQ (2nd gen) robot that sweeps debris off dining tables and wipes the surface on its own. It finds the table edges with two forward-facing cliff sensors, measures the table, cleans it in overlapping passes, and sweeps debris into an onboard dustpan with a spinning brush. It can also be driven by hand with the VEX IQ controller.

We built it for MTE 100 (Mechatronics Engineering, University of Waterloo, Fall 2026) as Team 27. The idea came from the residence dining halls, where it was often hard to find a clean table and there weren't enough staff to keep up.

- CAD (Onshape): https://cad.onshape.com/documents/4ad8d210dcf2ae8f283fa851/w/64493d9c762f3486748952aa/e/8cbe4eb1f56cf326cc22955f
- Demo Videos: https://youtube.com/shorts/T52Hs3l1fgc
- Photos: [`Prototype Pic/`](Prototype%20Pic/)
- Source code: [`src/main.cpp`](src/main.cpp)

## Results

| Requirement | Result | Status |
| --- | --- | --- |
| Autonomous rectangular cleaning | About 1 m² table cleaned in 2 min 50 s | Met |
| Debris collection | Over 90% of scattered debris ends up in the collector | Met |
| Surface wiping | Disinfectant wipe held against the table the whole run | Met |
| Manual control | Fully drivable with the controller | Met |
| Different table sizes and shapes | Rectangle and circle modes, any size (user picks the shape) | Partially met |
| Circular tables | About 0.8 m² table cleaned in 2 min 30 s | Met (stretch goal) |
| Stop and alert after a collision | Works with the bumper; IMU detection gave false alerts | Partially met |
| Onboard debris collection | Most debris swept onto the dustpan | Partially met |

The final robot weighs about 1.7 kg.

## Features

- **Rectangle mode:** finds an edge, squares itself to it, drives the full perimeter to measure the table, then cleans it row by row with one extra pass to cover the last strip. No need to enter the table size.
- **Circle mode:** measures the table diameter, cleans in "pizza slice" spokes from the centre outward, then finishes with one lap around the rim.
- **Manual mode:** drive with the controller. The collector tilts automatically when you turn.
- **Edge detection:** a distance sensor (front left) and an optical sensor (front right) stick out ahead of the collector, so the robot sees the edge before it pushes debris off.
- **Obstacle handling:** stops when the bumper is pressed or the IMU senses a collision, beeps and flashes, and waits for you to clear the way.
- **Cleaning hardware:** 3D printed guiding arms, a spinning TPU brush, a 3D printed dustpan, a seesaw collector and a disinfectant wipe mounted at the back.

## Hardware and wiring

| Device | Port | Role |
| --- | --- | --- |
| Distance sensor | 1 | Left front cliff sensor (table below = less than 100 mm) |
| Collector motor | 2 | Tilts the seesaw collector |
| Bumper switch | 3 | Obstacle detection (right side, see below) |
| Brush motor | 4 | Spins the brush that sweeps debris onto the dustpan |
| Optical sensor | 6 | Right front cliff sensor |
| Left drive motor | 7 | Drive |
| Touch LED | 8 | Select / start / resume button and status light |
| Right drive motor | 12 | Drive (reversed) |
| Brain inertial sensor | built in | Heading, turning and collision detection |
| VEX IQ controller | wireless | Manual mode |

The bumper is on the right side because the cleaning routines turn right most of the time.

## Building and downloading the code

1. Open the project folder in VS Code with the **VEX Robotics** extension (or import `src/main.cpp` into VEXcode IQ as a C++ project).
2. Connect the Brain by USB or through the controller.
3. Build and download, then run the program from the Brain.

## User instructions

### 1. Before you start

- Use a free-standing table with straight edges (or a round table), not one pushed against a wall.
- Remove cups, plates and other large objects. SweepBot is for crumbs and small debris.
- Attach a fresh disinfectant wipe to the holder at the back of the robot.
- Make sure the dustpan is empty and the battery is charged. To take the battery out, you first need to remove the left drive wheel's upper pushing-wheel assembly.

### 2. Set up and choose a mode

1. Place the robot on the table with both front sensors over the surface, facing roughly toward an edge. For a round table, it can start anywhere.
2. Run the program. The Touch LED lights white and the screen shows `Selection:`.
3. Press the Brain's **right** or **left** button to cycle through **Rectangle**, **Circle** and **Manual**.
4. **Tap the Touch LED** to select.

### 3. Rectangle or Circle cleaning

1. The screen says `Collector RIGHT down, then tap Touch`. Tilt the collector by hand so its **right side touches the table**, then tap the Touch LED. This sets the collector's zero position.
2. Keep the robot still while it shows `Calibrating Sensors`. Do not touch it until the Touch LED turns green.
3. The brush starts and the robot cleans on its own:
   - **Rectangle:** drives to the first edge, squares up, drives all four sides to measure the table, then cleans in rows. When done, the screen shows `Rows finished` and the measured length and width.
   - **Circle:** drives across the table to measure it, returns to the centre, cleans in spokes, then follows the rim for one lap. When done, the screen shows `Finished Cleaning`, the radius and the number of spokes.
4. The program ends by itself when cleaning is finished. You don't need the Brain's back button.

### 4. Manual mode

| Control | Action |
| --- | --- |
| Left joystick, up/down (Axis A) | Drive forward / backward |
| Right joystick, left/right (Axis C) | Turn |
| Let go of both joysticks | Stop |
| **E Up** button | Exit manual mode (stops the drive and brush) |

The brush runs the whole time and the collector tilts to the inside of each turn on its own. Top speed is capped at 80%. The bumper and edge detection are not active in manual mode, so keep the robot away from the edge yourself.

### 5. If something is in the way

When the bumper is pressed or the robot senses a collision, it stops, the Touch LED flashes red and it beeps. The screen shows `Remove obstacle, then tap Touch`.

1. Remove the obstacle.
2. Tap the Touch LED. The robot carries on from where it stopped.

The robot stays paused until someone taps the Touch LED.

### 6. Status lights and error messages

| Touch LED | Meaning |
| --- | --- |
| White | Waiting for mode selection |
| Green | Cleaning |
| Flashing red + beep | Paused for an obstacle |
| Solid red | Stopped with an error (message on screen) |

If the robot stops with a solid red light, read the message, reposition the robot and restart the program:

| Message | What it means / what to do |
| --- | --- |
| `Alignment not settled` | Could not square up to the edge after 8 tries. Check that the edge is straight and the sensors are clean. |
| `Perimeter mismatch` | Opposite sides measured more than 10% apart. The table may not be rectangular, or the wheels slipped. |
| `Unexpected early edge` | Reached an edge much earlier than the measured size. Usually something hanging over the edge. |
| `Edge during distance move` | A sensor saw the edge during a short move. Start the robot further onto the table. |
| `Collector timeout` / `Collector not level` | The collector couldn't reach its position. Check for jams and that it was set right side down at the start. |
| `Turn timeout`, `Move timeout`, `Straight travel limit` | A move took far longer than expected. Check for wheel slip or a blocked wheel. |
| `Invalid circular span`, `Center check failed`, `Rim edge not tracked` | Circle mode couldn't measure or follow the table. Start closer to the centre of a round table. |

### 7. After cleaning

- Empty the dustpan and the collector area.
- Remove hair and fibres from the brush.
- Replace the disinfectant wipe.
- Wipe the lenses of the distance and optical sensors. Dust on them can make the robot think it is at an edge.

## How it works

**Squaring up to an edge.** The robot creeps forward at 15% speed and times when each front sensor leaves the table. The time difference shows how crooked it is, and a PID turn corrects it. It repeats until both sensors drop off within 150 ms of each other. That heading becomes the reference for the whole run, because once the robot leaves an edge it has no other way to correct its heading until the next one.

**Rectangle path.** After squaring up, the robot follows all four sides and measures each with the wheel encoders. Opposite sides are compared to catch bad readings, then the length is averaged and the smaller width (minus 10 mm) is split into rows at most 80 mm apart. Every row is driven on one of two fixed headings relative to the first edge.

**Circle path.** The robot measures the diameter by driving across the table and returns to the centre. The spoke angle comes from the law of cosines using the 210 mm cleaning width, so neighbouring spokes overlap at the rim. A final lap around the rim, steered by the left sensor, cleans what the spokes miss.

**Driving and turning.** One `PIDcontroller` struct is used everywhere. Straight driving holds a gyro heading; turning uses an integral zone, a speed cap near the target and a settle check. Gains were tuned with the Ziegler-Nichols method, printing the error to the Brain screen on each run. The PID and collision logic live in their own structs (`PIDcontroller`, `collisionMonitor`) so team members could work on them without touching the movement code.

**Collision detection.** The `collisionMonitor` calculates jerk from the Brain's IMU every loop and only flags a collision when it goes over 13 m/s³ three times within 150 ms. The bumper covers obstacles directly in the robot's path.

## Major challenges and how we solved them

### Mechanical

1. **A collector that loses debris on turns.** Our first collector was a small static U shape. When the robot pivoted, it pushed debris out of the way instead of catching it. A bigger version with two motor-driven claws pushed debris off the table. The final design is a seesaw on one motor: when the robot turns, the side on the inside of the turn lowers and the other side lifts so it doesn't push debris away. This caught everything in the collector's path during turns.

2. **Seeing the edge too late.** With the cliff sensors right behind the collector, the collector had already pushed debris off the table by the time the edge was detected. We moved both sensors forward, ahead of the collector, raised them so large debris wouldn't hit them, and spread them wider as the collector grew.

3. **Wheel slip.** With one wheel per side, the wheels slipped, which also threw off the encoder distances used to measure the table. Rubber bands on the wheels helped at first, but slip came back once the wet wipe was added. We added an upper "pushing" wheel above each drive wheel to press it down with more normal force, and moved the wipe to the back of the robot so the drive wheels never run on the wet surface.

4. **Brush mounting and stiffness.** The first 3D printed brush arms had no mounting points for the brush motor, and the brush bristles were so stiff they lifted the robot and made noise against the table. We reprinted the arms with mounting points and made thinner, more flexible brushes.

### Software

5. **Turns overshooting.** The first PID calculation ignored the time step between loops. This acted like integral windup: the robot overshot its turns even with a tiny Ki. Adding the time step to the integral and derivative terms, then retuning, fixed it.

6. **An uncleaned strip on the last side.** Because row spacing comes from the measured width, the last row could stop short of the far edge. After the planned rows, the robot now turns toward the side edge, drives until the sensors trigger, backs up, and cleans one final pass in the opposite direction.

7. **Drifting off centre on round tables.** Small errors added up each time the robot returned to the centre, so fixed-length spokes started stopping short of the rim. We switched the outward passes to drive until the sensors see the edge, so every spoke reaches the rim even when the robot is slightly off centre, then added the rim lap.

8. **A hidden way to fall off the table.** During integration we added status prints after each function to find which one was failing. This exposed a case in straight driving where only one sensor was over the edge, which could have let the robot fall off during row cleaning. The driving function now stops and corrects as soon as either sensor leaves the table.

9. **Timers counting while paused.** Waiting for an obstacle made moves look timed out and skewed the edge-timing measurement. Every pause now returns its length, which is subtracted from the move's timers, and the PID's memory is reset so the robot doesn't lurch when it resumes.

10. **Bad measurements leading to bad runs.** Wheel slip or a missed edge could give a wrong table size. The code checks opposite sides against each other, rejects edges that appear too early, and puts a timeout on every move. When a check fails, the robot stops safely with a specific message.

## Known limitations

- **IMU collision detection is unreliable.** Thresholds high enough to ignore the robot's own motion missed most real collisions. After lowering them before the demo, the robot had 7 false collision stops on the rectangle run. The bumper works well. Next step: measure real collision profiles and set the thresholds from data.
- **No obstacle avoidance.** The robot stops and asks for help instead of driving around obstacles; there aren't enough sensors for navigation.
- **Can't cross between connected tables.** The dustpan catches on a slightly higher neighbouring table.
- **Battery access.** Part of the drive assembly has to come off to change the battery.
- **Tested with VEX parts as debris**, not real food on dining hall tables.

## Repository layout

```
src/main.cpp        All robot code (PID, collision monitor, robot struct, cleaning modes)
include/vex.h       VEX headers
vex/                VEX build rules
Prototype Pic/      Photos of each prototype
makefile            VEX build file
```

## Team

| Member | Mechanical | Software |
| --- | --- | --- |
| Yunhao | 3D printed dustpan, rotating brushes and arms | PID controller, turning, squaring up to an edge, collision monitor, mode selection, `main()` |
| Richard | Frame, drive motor mounts, upper pushing wheels, seesaw collector, wipe attachment | Rectangle cleaning, perimeter measurement, manual control, distance driving |
| Tao (Riley) | Redesigned the garbage collector and chassis | Heading-hold straight driving, circle cleaning |
| Matt | Testing and repositioning the brush and sensors, overall structure | Collector control, optimizing functions during testing |
