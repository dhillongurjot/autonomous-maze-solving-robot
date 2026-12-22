# Autonomous maze-solving robot

We programmed an eebot in HCS12 assembly to follow black tape, recover from dead ends and retrace its route. The robot stores up to eight junction decisions in 16 bytes of RAM. It starts each run with an empty route.

![The eebot follows the tape to a barrier, reverses, pivots and takes the side branch](docs/junction.gif)

*First dead end, played at 1.5× speed. [View the 66-second outbound recording](docs/outbound.mp4) at normal speed.*

Our team completed the outbound and return trips during the COE538 lab demonstration at Toronto Metropolitan University. The recording ends partway through the outbound trip.

## How the robot corrects a wrong turn

Watch the first junction in the clip. The robot can go straight or turn right. It goes straight, hits the barrier and turns around. When it reaches the same junction again, the branch it originally saw on its right is now on its left.

The controller keeps two pieces of information for each decision in [main.asm](Sources/main.asm).

| Step | Stored value | Action |
| --- | --- | --- |
| First approach | `OPTS = 110` | Bits 2, 1 and 0 represent right, straight and left. Straight and right are open. |
| Choose a branch | `PATH = 010` | `PICK_FIRST` tries left, then straight, then right. |
| Retry | `110 XOR 010 = 100` | `DC_RETRY` replaces the saved choice with right and marks the junction as corrected. |
| Re-enter the junction | `PATH = 100` | `RETRY_TURN` accounts for the reversed approach and commands a left turn. |

These are the three direction bits for the example. Bit 7 of `OPTS` records whether a correction has already been made. The robot can correct the most recent two-way decision once. It stops if both branches fail or the route buffer fills and another decision is needed.

## Following the tape

The controller samples the front, left, centre and right reflectance sensors through the HCS12 analog-to-digital converter. Each channel has its own threshold. While following the line, the controller checks bumpers first, junctions second and steering last.

A single junction can stay under the sensors for several passes through the control loop. Once the centre and a side sensor see tape together, `JUNC_ARMED` clears. Both side sensors must see the floor before another junction can register. Forced corners use no route memory.

## Return trip

The rear bumper signals the destination. The robot pivots 180°, reads the saved decisions in reverse order and swaps left and right. Straight stays straight. For example, a route of **right → straight → right** becomes **left → straight → left** on the way home.

The controller treats roughly two seconds without tape as a fault on the outbound run and as the end of the route on the return run. A long gap in the tape on the way back can therefore cause an early stop.

[Controller states, timings and calibration](docs/controller.md)

## Opening the project

Open [Robot_Guidance_Challenge_Project.mcp](Robot_Guidance_Challenge_Project.mcp) in CodeWarrior for HCS12. The project uses absolute assembly and the HCS12 serial monitor. [derivative.inc](Sources/derivative.inc) references the toolchain's `mc9s12c32.inc`. Check the register definitions, memory map and monitor configuration against your lab board before loading the program.

The checked-in setting is `TEST_MODE = 2`. For a different robot, start with mode 0 to check the sensors with the motors disabled. Rebuild after changing the mode or calibration constants.

**Team** · Gurjot Dhillon, Harshan Singh and Rayyan Irfan
