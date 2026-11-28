# meshmerize-sim

A maze-solving brain for a Meshmerize line-following robot, plus the
simulator that proves it works before you have a working robot.

```
 PC                                          ESP32
 make test       run the tests               make calib-flash  measure and calibrate the robot
 make show       look at one maze            make flash        upload the competition firmware
 make compare    which strategy scores best  make monitor      serial menu
 make sweep      how accurate must odometry be
```

Needs only `g++` and `make` on the PC side. The robot side needs
PlatformIO (`pip install platformio`), nothing else.

---

## Why this exists, in plain words

In Meshmerize your robot gets two runs. First a **Dry Run**: it drives
through an unknown maze of white lines, finds the End and remembers what it
saw. Then an **Actual Run**: back at the Start, it must drive the
**shortest** route to the End. Points come from finishing both runs, from
being fast, and most of all from really driving the shortest route: that
alone is worth about 160 of the roughly 400 points on offer.

The trap: during the Dry Run every second costs one point, so you want to
stop exploring early. But if you stop too early you may never see the
shorter corridor two junctions over, and then the 160 points are gone.
When is it worth exploring more? Nobody can answer that by staring at one
maze. You answer it by playing thousands of mazes, and that is what a
simulator is for.

This project gives you four things:

1. **The brain** (`core/`): code that explores a maze, builds a map, finds
   the shortest route and converts it to turn commands. Written so the
   exact same files run in the simulator and on the ESP32. No "it worked
   on the PC but the robot does something else".
2. **The simulator** (`sim/`, `tools/`): random mazes, a model of your
   robot's speed and odometry errors, the official scoring formula, and
   batch runners that compare strategies over hundreds of mazes.
3. **The calibration wizard** (`calibration/`): a separate ESP32 firmware
   that measures your robot (sensors, motor directions and deadband, wheel
   base, real speed per PWM, junction and U-turn time, PID quality, and how
   accurate its distance measurement is) and stores it in flash.
4. **The firmware** (`firmware/`): the competition program (button, Dry
   Run, red LED, Actual Run), reading what the wizard stored.

Distance between junctions can be measured two ways, and both are built
in: **wheel encoders**, or **time x calibrated speed** for motors without
encoders. The simulator tells you how accurate the second has to be, and
the wizard tells you how accurate yours is.

You do not need to understand the brain to use it. You need to be able to
follow the wizard, read the result tables, and change one line (`POLICY`)
to pick a strategy.

---

## If you are the hardware person

You know your sensors, your motors and your ESP32. Here is the whole
workflow without touching the maze code:

```
1. hardware/config.h          pins, wiring, encoders or not, odometry mode
2. tape the calibration strip one line, five cross-bars (calibration/README.md)
3. make calib-flash, then g   the guided wizard measures everything and saves it
4. wizard key p               copy the block into robot.cfg or robot_time.cfg
5. make sweep ROBOT=...       is my odometry good enough?
   make compare ROBOT=...     which strategy wins for MY robot?
6. config.h: POLICY = ...     set that strategy
7. make flash                 the competition firmware reads the calibration
8. tape a test maze, press the button
```

The measuring guide, with a drawing of the strip and what every result
means, is in [calibration/README.md](calibration/README.md). The
competition firmware is described in [firmware/README.md](firmware/README.md).

### Where your hardware knowledge goes

| I want to... | edit |
|---|---|
| set pins, sensor count, analog/digital IR, motor wiring, encoders or time, strategy | [hardware/config.h](hardware/config.h) |
| measure speeds, wheel base, trims, PID, turn and junction behaviour | nothing: run the wizard, it stores them |
| change one measured value by hand | `set <name> <value>` in either serial menu |
| use a different IR array, change how "I see a branch" is decided | [hardware/sensors.h](hardware/sensors.h) |
| use a different motor driver (DRV8833, L298N) or encoder scheme | [hardware/motors.h](hardware/motors.h) |
| change how the robot follows the line, detects junctions, turns | [hardware/drive.h](hardware/drive.h) |
| add my own measurement | [calibration/src/steps.h](calibration/src/steps.h) |

The IR array is assumed to be an 8-channel analog reflectance array
(QTR-8A style) because that is the most common choice, but it is fully
configurable: sensor count, pins, analog or digital, which way the readings
go on white, how many outer sensors must light up to count as a branch,
and calibration is done live and stored in flash. A 5-sensor digital bar
is a matter of changing a few constants.

### What the firmware promises and what it does not

Both ESP32 programs **compile** for `esp32dev` (Arduino core 3.x, no
warnings), and the maze logic and all calibration maths are the same code
that passes 322 checks on the PC. Neither has **been run on a real robot
yet**. Expect to spend the first afternoon with hardware in the wizard,
and probably adjusting junction detection in `drive.h`.

---

## Tutorial (PC side)

### 1. Build and run the tests

```sh
make test
```

Prints `name: OK` for 322 checks. Stops at the first `FAIL`, and the
name tells you what broke ("prune: visits A but not B").

### 2. Look at a maze

```sh
make show SEED=4 W=6 H=6 LOOPS=2
```

```
maze seed 4, 6x6 cells of 230 mm, 2 loop(s), 0 checkpoint(s)
25 nodes, 26 edges, 37 passages
true shortest: 2760 mm, 8 turns, 7.71 s at Actual Run pace

+---+---+---+---+---+---+
|*S  *                  |
+---+   +   +---+---+   +
|*   *      |           |
+   +---+   +   +---+---+
|*   *  |   |           |
+   +   +   +---+---+   +
|   |*  |       |       |
+   +   +---+---+   +---+
|   |*   *   *  |       |
+   +---+---+   +---+   +
|           |*   *   *E |
+---+---+---+---+---+---+
route as driven: E1 S1 W1 S1 E1 S2 E2 S1 E2   (direction + cells, 8 turns)
```

Same seed, same maze, on every computer. `LOOPS` adds wall openings; each
one creates exactly one loop. `LOOPS=0` is a maze with a single route.

### 3. Watch a strategy drive it

```sh
make show SEED=4 W=6 H=6 LOOPS=2 STRAT=first-path
```

```
== first-path: stop the moment End is seen (depth-first) ==
  dry run     14.56 s  reached End
  actual       9.78 s  reached End, route 3680 mm vs true 2760 mm
  points    A 0 + B 30 + C 165.44 + S 0 + L 5 + T 0.00 - P 0 = 200.44

+---+---+---+---+---+---+
|*S  *   *   *   *   *  |
+---+   +   +---+---+   +
|           |*   *   *  |
+   +---+   +   +---+---+
|       |   |*   *   *  |
+   +   +   +---+---+   +
|   |   |       |*   *  |
+   +   +---+---+   +---+
|   |           |*   *  |
+   +---+---+   +---+   +
|           |        *E |
+---+---+---+---+---+---+
3 exit(s) were left untried
```

It found End in 14.6 s, stopped, and retraced a 3680 mm route. The real
shortest is 2760 mm, so S and T (about 140 points) are lost. Add
`EXTRA=--all` to see everyone on the same maze:

```
strategy          total   dry s   run s short  sure drove m
first-path       200.44   14.56    9.78    no    no    3.68
dfs-full         332.61   54.68    7.71   yes   yes   13.34
prune-grid       338.19   49.10    7.71   yes   yes   11.50
wall-left        200.44   14.56    9.78    no    no    3.68
```

Forty seconds more exploring bought 138 points here. Try `SEED=5`: there
every strategy scores the same because the first route is already the
shortest. One maze proves nothing, hence the next step.

### 4. Compare strategies over many mazes

```sh
make compare SEEDS=300
```

```
strategy          score      sd  short%   sure%   dry s   >180%   run s walked m
first-path        233.4    84.8    53.7     0.0    67.2     0.0    22.6     16.6
dfs-full          202.2    13.2   100.0   100.0   181.6    51.7    19.9     44.1
nearest-full      205.0    14.8   100.0   100.0   176.9    43.0    19.9     42.9
prune             238.0    44.2   100.0   100.0   141.3    25.0    20.0     34.5
prune-grid        243.3    46.8   100.0   100.0   135.6    23.3    20.0     33.1
prune-guard       225.1    81.4    84.0    63.7   124.1     0.0    21.2     30.4
nearest-guard     207.8    44.5    91.3    24.7   153.7     0.0    20.2     37.3
wall-left         212.4    87.0    37.3     0.0    62.7     0.0    24.1     15.6
```

`score` mean points; `sd` how much it swings between mazes; `short%` how
often the robot really drove a shortest route; `sure%` how often it could
*prove* nothing shorter was left; `dry s` Dry Run time; `>180%` how often
it overran the 3 minutes; `walked m` metres driven exploring.

Knobs: `SEEDS`, `W`, `H`, `LOOPS`, `CPS` (checkpoints), `ROBOT=robot.cfg`,
`CSV=out.csv`, `EXTRA="--margin 5 --by-time"`. `./build/compare --help`
lists everything.

### 5. Put your robot's numbers in

[robot.cfg](robot.cfg) holds how fast your robot drives, how long it loses
at a junction, a corner and a dead-end turnaround, separately for the Dry
Run and the Actual Run. The shipped values are **guesses**. The wizard's
`p` key prints the measured block to paste in. Until then, trust the
*ranking* of strategies, not the seconds.

### 6. Make the simulated robot as clumsy as the real one

Set `odom.enabled = 1` in `robot.cfg`. Now the explorer is no longer told
which junction it is standing on; it recognises places from its own
measured positions, and every corridor length it records is the
*measured* one, with the speed error, random error, start/stop jitter and
battery sag you set. A bad measurement can make it map the maze wrongly
or choose the wrong route, and that shows up in the score instead of being
hidden. [robot_time.cfg](robot_time.cfg) is a ready preset for a robot
without encoders.

### 7. Encoders or time: how accurate is accurate enough?

```sh
make sweep
```

plays every error level with no rounding, plain rounding to whole cells,
and **learning** rounding (what the firmware does), 200 mazes per cell:

```
table 1: systematic speed error (random noise fixed at 2%)
speed error   |   no snapping    |   plain snap     |  learning snap
              | short%   lost%   | short%   lost%   | short%   lost%
      0%      |  96.0     4.0    | 100.0     0.0    | 100.0     0.0
      5%      |  96.0     4.0    |  96.0     3.0    | 100.0     0.0
     12%      |  96.0     4.0    |  39.0    56.0    | 100.0     0.0
     20%      |  96.0     4.0    |  16.0    75.0    |  98.0     2.0

table 2: random error per corridor (speed error fixed at 5%)
random noise  |   no snapping    |   plain snap     |  learning snap
      2%      |  96.0     4.0    |  96.0     3.0    | 100.0     0.0
      4%      |  82.0    18.0    |  87.0    12.0    | 100.0     0.0
      6%      |  55.0    43.0    |  74.0    25.0    |  99.0     1.0
     10%      |  18.0    81.0    |  53.0    47.0    |  81.0    19.0
```

(100 mazes per cell, abridged.) What it says:

- A wrong speed calibration on its own does little harm without rounding
  (every corridor is off by the same factor, so loops still close), but
  **ruins plain rounding**: a 9-cell corridor at 12% error rounds to 10.
- Rounding that **learns** the speed error from short corridors fixes
  both. That is why the firmware uses it.
- The limit is random error per corridor: keep it **under about 6%** and
  time-based mapping is as good as encoders. The wizard's step `o`
  measures exactly this number on your robot.

`make sweep ROBOT=robot_time.cfg` adds a line for the numbers in that file.

### 8. Write your own strategy

Two ways. **Configure the built-in explorer**: `ExploreConfig` in
[core/explorer.h](core/explorer.h) has the switches (stop at End, frontier
order, pruning, time guard); add a line to `builtinStrategies()` in
[sim/strategies.h](sim/strategies.h). **Or bring your own algorithm**: write

```cpp
ExploreResult myExplore(TimedWalker& w, MazeGraph& known);
```

drive `w` during the Dry Run, record what you learn in `known`, and add it
as `Strategy{"my-name", "what it does", ExploreConfig{}, myExplore}` in
`tools/compare.cpp`. It is scored like everyone else: the simulator takes
the shortest route from *your* map, converts it to commands and replays
them on the real maze. A wrong map shows up as a failed run, not as a good
score. [examples/wall_follower.h](examples/wall_follower.h) is a complete
60-line example.

The thing you drive is the **Walker**, the same interface the real robot
implements in `firmware/src/robot_walker.h`:

| call | meaning |
|---|---|
| `here()` | node id, or `-1` when the robot cannot know (odometry mode, real robot) |
| `type()` | `Start`, `End`, `CheckPoint`, `DeadEnd`, `Normal` |
| `exitCount()` | corridors leaving this node |
| `backExit()` | index of the corridor we arrived through (`-1` at Start) |
| `go(k)` | drive through corridor `k`; returns mm driven, or `-1` and stays put |
| `totalMm()` | distance so far |
| `xMm()`, `yMm()` | position estimate of this node |

Record `known.addEdge(a, b, len, cmd_at_a, cmd_at_b)` so the route can be
replayed. No randomness except `Rng` with a fixed seed, no peeking at the
true maze, finish standing on End.

---

## What the numbers say (placeholder robot, 10x10, 3 loops)

- **Stopping at the first route is a coin flip.** 54% shortest. When it
  misses, ~140 points are gone. Biggest spread of all.
- **Mapping everything is safe but slow.** Always shortest, but the Dry
  Run averages 180 s and overruns 3 minutes in half the mazes.
- **Pruning is the sweet spot.** Once End is seen, skip every unexplored
  exit that cannot possibly lead to a shorter route (known distance to it
  plus straight line to End is already too long). `prune-grid` keeps the
  100% guarantee while driving 25% less. Best scorer here.
- **The time guard loses points in this setup**: giving up the search
  forfeits ~160 to protect at most ~45. This depends on a rule nobody has
  confirmed: if overrunning the Dry Run only zeroes C, do not guard; if it
  voids the attempt, guard. **Ask the organisers.**
- **Maze size dominates.** On 8x8 nobody overruns and pruning reaches 296
  vs 268 for first-path. On 12x12 the placeholder robot often cannot even
  find End in time. Cell size matters more than algorithm choice.
- **Distance vs time** routes differ in under 2% of mazes.

Re-run after calibration; conclusions may move.

---

## Calibration (turn guesses into measurements)

Done by the wizard: [calibration/README.md](calibration/README.md). In
short: tape one straight line with five cross-bars 300 mm apart, flash the
wizard, press `g`. The robot drives the strip up and down by itself and
measures its speed per PWM, start-up lag, wheel base, trims, junction and
U-turn time, PID quality and odometry accuracy. Everything is saved in
flash for the competition firmware; `p` prints the block for the
simulator.

---

## How it works, briefly

```mermaid
flowchart LR
    gen[random maze] --> truth[(true maze)]
    truth --> walker[simulated robot: clock, odometry]
    walker <--> brain[Explorer  core/]
    brain --> known[(map)]
    known --> solver[PathFinder  core/]
    solver --> cmds[turn commands]
    cmds --> replay[Actual Run on the true maze]
    replay --> score[official formula]
    robot[real robot  firmware/] <--> brain
```

The maze is a **graph**: junctions, corners, dead ends, Start and End are
nodes; corridors are edges with a length in mm. Straight stretches of any
length are one edge. That is why the same code handles grids, loops and
later curved mazes.

Everything uses **fixed-size arrays**, no heap: `MazeGraph` 18 KB,
`Explorer` 15 KB, `PathFinder` 16 KB. On the ESP32 they are globals.

The **Explorer** keeps a list of untried exits. Each round: pick one
(deepest = classic DFS, or nearest), drive there along known corridors,
take it, record what is found. Pruning drops exits that cannot hold a
shorter route; the time guard refuses exits that would not fit in the
remaining time (estimated pessimistically). When nothing is left it drives
to End. Errors (`GraphFull`, `WalkerError`, `LostPosition`) are reported,
never swallowed.

The **PathFinder** is Dijkstra over *(node, direction arrived from)* so a
corner can be priced; ties go to fewer turns.

**Scoring** implements `A + B + C + S + L + T - P` from the Techfest page.
The Actual Run is really replayed on the true maze.

---

## Assumptions (rules do not say; change in one place)

| Unknown | Assumed | Where |
|---|---|---|
| Maze layout | grid, 90-degree corridors, loops possible | `core/maze_gen.h` |
| Cell size | 230 mm | `W`, `H`, `--cell`; `cell_mm` in the wizard |
| Robot timing | placeholders until the wizard runs | `robot.cfg`, flash |
| What End looks like | all sensors on line for 60 mm | `end_mark_mm`, `drive.h` |
| Exits at Start | straight only | `START_EXITS` |
| "Shortest" | by distance | `Metric` default |
| Dry Run clock stops | on arrival at End | `sim/scoring.h` |
| Dry Run not completed | no B, C, L | `sim/scoring.h` |
| Dry Run over 180 s | C = 0, overrun shortens the Actual Run | `sim/scoring.h` |
| Checkpoints | random cells, counted once over both runs | `--checkpoints` |
| Penalties P | a number you pass in, default 0 | `AttemptSetup::penalties` |
| Restarts | not modelled | - |

---

## Layout

```
core/         portable C++17, runs on the PC and on the ESP32 unchanged
              (maze brain, plus motion.h: time odometer and calibration maths, snap.h)
sim/          PC-only: simulated robot, scoring, strategies, batch, ASCII view
tools/        show.cpp, compare.cpp, sweep.cpp
tests/        one test_*.cpp per module, `make test`
examples/     wall_follower.h, a complete custom strategy
hardware/     ESP32 wiring and driving code shared by the two programs below
calibration/  PlatformIO: the measuring wizard (see calibration/README.md)
firmware/     PlatformIO: the competition program (see firmware/README.md)
robot.cfg     the simulated robot with encoders
robot_time.cfg  the simulated robot without encoders
```

Conventions: `core/` has no iostream, STL containers, heap or exceptions;
lengths are integer mm, time integer ms; failed calls return `-1`/`false`
and change nothing; every feature has tests including bad input and at
least one implementation-independent invariant; test labels say what is
checked; warning-free build; no new dependencies.

Not done yet: restarts and penalties (only the `P` input exists);
checkpoint-seeking strategies; hardware-in-the-loop over serial; and,
above all, a run of the wizard and the firmware on a real robot.
