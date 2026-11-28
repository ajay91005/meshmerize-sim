# Robot firmware

What runs on the ESP32 at the competition. The maze brain (`../core`) is
the same code the simulator runs on your PC, and the driving code
(`../hardware`) is the same code the calibration wizard measured. So a
strategy that wins in `make compare`, with numbers the wizard measured, is
what the robot drives.

```
make calib-flash    1. calibrate (once, and again when hardware changes)
make flash          2. flash this firmware
make monitor        3. serial menu
```

## Where things are

| file | what | do you edit it? |
|---|---|---|
| [../hardware/config.h](../hardware/config.h) | pins, IR type, motor wiring, encoders yes/no, **odometry mode**, strategy | yes, once |
| [../hardware/sensors.h](../hardware/sensors.h) | IR array: reading, calibration, line position, branches | only for an unusual array |
| [../hardware/motors.h](../hardware/motors.h) | TB6612 driver, encoders, the odometry switch | only for another driver |
| [../hardware/drive.h](../hardware/drive.h) | line following, junction detection, turns | if junctions are misread |
| [../hardware/tuning.h](../hardware/tuning.h) | every measured value; lives in flash | no, the wizard fills it |
| `src/robot_walker.h` | the robot as the maze brain sees it | no |
| `src/menu.h`, `src/main.cpp` | serial menu, button, LED, Dry Run, Actual Run | no |

Speeds, PID gains, wheel sizes and turn settings are **not** in
`config.h` any more; the wizard measures them and stores them in flash.
Change one by hand with `set <name> <value>` in either menu.

## The menu

Type a key, then Enter.

| key | what |
|---|---|
| `1` | IR live view |
| `2` | IR calibrate. **Do this at the venue**, under its lights |
| `3` | follow the line to the next junction and say what it saw |
| `4` | turn test: left, right, about-face |
| `5` | maze logic benchmark on the chip (microseconds, stack) |
| `t` | show all tuning values |
| `d` / `a` / `m` | Dry Run / Actual Run / print the map |

At boot it warns if the wizard has not been run, if the IR array is not
calibrated, or if time-based odometry is selected without a measured speed
model.

## In the arena

No laptop allowed. A **short press** of the button starts the Dry Run; the
red LED lights on End. The next short press starts the Actual Run. If the
robot was reset in between, a **long press (2 s)** drives the route saved
in flash.

## Encoders or time

```cpp
constexpr OdoMode ODOMETRY = OdoMode::Encoders;   // or OdoMode::Time
constexpr bool HAS_ENCODERS = true;
constexpr bool SNAP_TO_CELLS = true;
```

Both work with the same maze code. With **time**, distance comes from the
speed model the wizard measured (step `v`), and every corridor is rounded
to whole cells while the robot learns how far its speed estimate is off.
After a Dry Run the monitor prints the learned scale: close to 1.000 means
the calibration was good; far from it means re-run step `v`. Which to use,
and how good each is on *your* robot, is what the wizard's step `o`
measures. See [../calibration/README.md](../calibration/README.md).

## Choosing the strategy

`POLICY` in `config.h` takes the same names as `make compare`. Paste the
wizard's `p` block into `robot.cfg` (or `robot_time.cfg`), run
`make compare ROBOT=...`, set the winner here. The robot's time guard uses
the same measured numbers, read from flash.

## What the End looks like

Unknown. The firmware assumes a patch where all sensors read line for
`end_mark_mm`. Check the real arena first thing at the venue and change
`followUntilNode()` in `drive.h` if the End is marked differently.

## Different hardware

- **Digital IR array**: `IR_ANALOG = false`.
- **Fewer/more sensors**: `IR_COUNT`, `IR_PIN`, `BAR_MIN_LIT`. 5 works; 8 is
  more forgiving at junctions.
- **DRV8833 / L298N**: replace `Motors::drive()` in `motors.h`; keep
  `set(left, right)` meaning the same.
- **No encoders**: `HAS_ENCODERS = false`, `ODOMETRY = OdoMode::Time`, then
  calibrate carefully. A voltage divider on `VBAT_PIN` helps a lot.

## Honest status

Compiles for `esp32dev` (Arduino core 3.x, ~31% RAM, no warnings). **Not
yet driven on a real robot.** The maze brain and the odometry maths are
covered by the PC tests; junction reading and turning will need tuning on
real hardware.
