# Controller states and calibration

[Project overview](../README.md) · [Assembly source](../Sources/main.asm)

`DISPATCHER` reads `CRNT_STATE` on each pass through the main loop. The timer overflow interrupt increments `TOF_COUNTER`. Timed movements set an alarm and return to the loop.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAIT_REL: Front pressed, mode 1 or 2
    WAIT_REL --> FOLLOW: Release and clear route
    FOLLOW --> JUNC_FWD: Turn at junction
    JUNC_FWD --> ROTATE: Clear junction
    FOLLOW --> BACKUP: Recoverable dead end
    BACKUP --> ROTATE: Reverse complete
    FOLLOW --> ROTATE: Start return trip
    ROTATE --> FOLLOW: Pivot complete
    FOLLOW --> DONE: Finish or return timeout
    FOLLOW --> LOST: Fault or outbound timeout
    DONE --> WAIT_REL: Front pressed
    LOST --> WAIT_REL: Front pressed
```

## Bench setup

1. Set `TEST_MODE` to 0 in the tuning block and rebuild. Check the LCD readings over the floor and tape under the lighting used for the run.
2. Pick a threshold between the light and dark readings for each channel. The original values are A (front) `$60`, B (left) `$A0`, C (centre) `$40` and D (right) `$A0`. Fine steering from the E–F difference signal is disabled by default.
3. Use mode 1 to check steering and bumper response on a short line. Press and release the front bumper to start. A front impact triggers a turnaround. The rear bumper stops the robot.
4. Use mode 2 for junction memory and the return trip. Verify a single blocked branch before attempting the whole maze. The corrected junction should still occupy just one entry.

## Motion timing

The lab setup used approximately 23 timer ticks per second.

| Constant | Ticks | Purpose |
| --- | ---: | --- |
| `T_JFWD` | 8 | Move the wheels past the junction before pivoting |
| `T_TURN_90` | 22 | Quarter turn |
| `T_SPIN_180` | 52 | Turnaround |
| `T_BACKUP` | 12 | Clear a barrier before rotating |
| `T_LOST` | 46 | Search in the last steering direction before stopping |

A turnaround takes 52 ticks, eight more than two quarter turns. Tune the two movements separately. The controller ends each pivot on a timer, so battery voltage and wheel slip can change the final heading.
