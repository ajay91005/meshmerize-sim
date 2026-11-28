# Calibration and measurement wizard

A separate firmware for your robot that measures everything the maze
brain needs: sensors, motor directions, the smallest PWM that moves, wheel
base, true speed per PWM, how long a junction stop and a U-turn take, PID
quality, and how accurate the odometry really is. Every result is saved in
the ESP32's flash. The competition firmware (`../firmware`) reads it at
boot, so nothing has to be copied by hand.

```
make calib-flash        flash the wizard and open the serial monitor
  ... work through the steps ...
make flash              flash the competition firmware; it uses the saved values
```

Both firmwares use the same wiring file, [../hardware/config.h](../hardware/config.h),
and the same driving code, so the wizard measures exactly what the robot
will drive. Uploading one does not erase what the other saved.

---

## Why bother

The simulator ranks strategies with your robot's numbers, and the robot
decides when to stop exploring with them too. Placeholder numbers give
placeholder answers. More importantly, if you go **without encoders**
(time-based odometry), the speed model *is* your distance sensor: a robot
that thinks it drives 500 mm/s but really does 430 maps every corridor
16% too long.

---

## What you need

**1. The calibration strip.** Use the same tape and floor as the maze:

```
 dead end                                                          dead end
   |<-300->|                                                       |<-300->|
   =========|=========|=========|=========|=========|==================
            |         |         |         |         |
          bar 0     bar 1     bar 2     bar 3     bar 4
            0        300       600       900       1200   mm (near edge to near edge)

 each bar: a 200 mm cross-piece, 100 mm either side of the line
```

- Measure bar spacing with a steel rule from **near edge to near edge**.
  1 mm of error here is 0.1% of speed error; take care.
- If your spacing differs, write it into `STRIP_BAR_MM` in `config.h`.
  Uneven spacing is fine; the wizard knows which way it is driving.
- The bars double as crosses for the turn test.
- 2 m of floor is enough. Tape it on the competition-like surface if you can.

**2. A few maze pieces** for the junction step: a T, a cross, an L corner,
a dead end and a mock End patch, each with 300 mm of line before it.

**3. Battery charged** to the level you will race with. Optional but
strongly recommended for time-based odometry: a voltage divider into an ADC
pin (`VBAT_PIN`, `VBAT_DIVIDER` in `config.h`), so the robot can correct
its speed as the battery sags.

---

## How to talk to it

`make calib-flash` opens the serial monitor. Type a key and press
**Enter**. Change any value with `set <name> <value>`, for example
`set kp 1.1`. `a` lists every value with the step that measures it.

The **robot's button stops any moving test** immediately.

`s` shows a checklist of which steps are done; `g` runs them all in the
recommended order (each step can be skipped with `q`).

---

## The steps, in order

Each step tells you how to place the robot, then measures by itself.

### Sensors

| key | step | what you do | what you get |
|---|---|---|---|
| `1` | IR raw | move the robot over floor and line | each column must swing a lot. A flat column is a wiring fault. Values rising on white: set `IR_LINE_READS_HIGH = true` |
| `2` | IR calibrate | slide the robot sideways across the line for 8 s | per-sensor dark/bright saved. A span under 200 is flagged. **Repeat at the venue**, the lighting will differ |
| `3` | IR live | move it around | floor ~0, line ~1000, `pos` from -1000 to +1000, `L`/`R`/`BAR` flags. If `L`/`R` flicker on a plain line, raise `ir_on_line` |

### Motors (wheels lifted)

| key | step | what you get |
|---|---|---|
| `4` | directions | each wheel must turn forward; encoder numbers must be positive. Fix with `M_*_REVERSED` / `E_*_REVERSED` in `config.h` and re-flash |
| `5` | deadband | the smallest PWM that turns each wheel. Every speed should be well above it; turns automatically stay above it |

### Spin (robot on a straight line)

| key | step | what you get |
|---|---|---|
| `w` | spin two full turns, counting line crossings | true **wheel base** (for encoders and for time), turn rate in deg/s. Run it again after `v` and `b`; `g` does that automatically |

### On the strip

Put the robot on the line at the **bar-0 end, before bar 0**, facing along
the strip. It drives to the far dead end, turns round and comes back by
itself, so most steps need no help after you press Enter.

| key | step | passes | what you get |
|---|---|---|---|
| `e` | encoder scale | 1 | `counts_per_rev` from encoder ticks over the known 1200 mm. Encoders only |
| `v` | **speed model** | 5 at rising PWM + 2 stopping at every bar | mm/s per PWM step, the PWM where motion starts, start-up lag per stop, battery voltage. **This is the heart of time-based odometry** |
| `b` | straight-line balance | up to 4 | wheel trims, from how much the line follower had to steer. Stops when it drives straight within 1.5% |
| `l` | PID check | 2 | wobble (how much it weaves) at Dry Run and Actual Run speed. Below ~120 is smooth, above ~250 is weaving |
| `k` | PID auto-tune | 9 | tries kp/kd at 0.7x, 1x, 1.4x around the current values at Actual Run speed, keeps the smoothest. Run again to refine |
| `c` | time costs | 4 | speed, time lost per junction stop, per U-turn, at both speeds. These feed the explorer's time guard and `robot.cfg` |
| `o` | **odometry accuracy** | ~3 minutes of shuttling | speed error, random error per mm, start/stop jitter and battery sag, for **time and encoders side by side**, plus a verdict |

### Maze pieces

| key | step | what you get |
|---|---|---|
| `t` | turns, on a cross (a strip bar works) | the angle at which each quarter turn found the line and its time. Sets how far to turn blind before looking, and the corner cost |
| `j` | junction reading, on each test piece | what the robot thinks each piece is. Fix misreads with `node_confirm_mm`, `dead_end_mm`, `end_mark_mm` |

### Results

| key | what |
|---|---|
| `a` | every stored value and which step sets it |
| `p` | a ready block to paste into `robot.cfg` or `robot_time.cfg` on the PC |
| `x` | wipe everything back to defaults (asks for `YES`) |

---

## Reading the odometry accuracy result

```
              speed err   random /mm   jitter mm   sag /min
  time          +1.80%       2.40%        14.0     +0.90%
  encoders      +0.30%       0.40%         3.0     +0.00%

  time-based odometry is GOOD ENOUGH for grid mazes with SNAP_TO_CELLS (sweep: ~100% shortest).
```

(Example numbers, not a measurement.)

- **speed err**: how far the speed model is off right now. Large means
  re-run `v`.
- **random /mm**: the one that matters most. The simulator's `make sweep`
  shows that with learning snap, time-based mapping stays ~100% correct up
  to about **6%** and falls apart near 10%.
- **jitter mm**: extra error per stop/start; braking and wheel slip.
- **sag /min**: how fast the time odometer drifts as the battery drains.
  With `VBAT_PIN` wired this should be near 0.

Then check it on the PC, the honest way:

```
p                                  (in the wizard) copy the block
paste it into robot_time.cfg       (on the PC)
make sweep ROBOT=robot_time.cfg    how often does it find the shortest route?
make compare ROBOT=robot_time.cfg  which exploration strategy wins with this robot?
```

---

## Encoders or time?

Set in `config.h`:

```cpp
constexpr OdoMode ODOMETRY = OdoMode::Encoders;   // or OdoMode::Time
constexpr bool HAS_ENCODERS = true;               // false if the motors have none
constexpr bool SNAP_TO_CELLS = true;              // keep true for Time
```

With encoders fitted you can measure **both** in the same `o` run and
choose with numbers. Time-based mode needs, in this order: `2`, `4`, `w`,
`v`, `b`, `w` again, `o`. Re-run `v` whenever you change the battery, the
wheels, the floor or the speeds.

How time-based odometry works: the robot integrates the PWM it commands
through the measured speed model (with the start-up lag and, if wired, the
battery voltage). At every junction the measured corridor is rounded to a
whole number of cells, and every confident rounding also teaches the robot
how far its speed estimate is off, so the error does not pile up.
Simulated over 40 mazes at 15% speed error: 38 correct maps, against 22
without rounding and 5 with plain rounding.

---

## When something looks wrong

| symptom | likely cause | fix |
|---|---|---|
| a pass says INCOMPLETE | missed a bar or lost the line | `3`: does `BAR` show on every bar? lower speed, `k` |
| speed model "did not rise with PWM" | battery flat, motor stalling | charge, check `5` |
| trims never balance | strip not straight, a wheel rubbing | re-tape, check the wheel |
| turns overshoot the line | turning too fast, blind angle too big | lower `speed_turn`, redo `t` |
| U-turn never finds the line | wheel base very wrong | redo `w` on a straight line |
| odometry accuracy jitter is huge | wheels slip when braking | lower speeds, raise `settle_ms`, cleaner tyres |

---

## Honest status

Compiles for `esp32dev` (Arduino core 3.x) with no warnings. The maths
behind every result (speed fit, start-up lag, trims, wheel base, noise
split, sag) is unit-tested on the PC in `tests/test_motion.cpp`, including
a simulated strip run that recovers the speed and lag it was given. The
wizard itself has **not yet been run on a real robot**; expect to adjust
prompts and thresholds on the first afternoon with hardware.
