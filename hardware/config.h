#pragma once
// YOUR robot: wiring and the choices that are fixed when you build it.
// Everything that gets measured (speeds, wheel size, trims, PID, turn
// times...) has a starting value at the bottom of this file, but the real
// values come from the calibration wizard and live in the ESP32's flash.
// See calibration/README.md.

// ------------------------------------------------------------------ odometry
// How the robot measures how far it drove between two junctions.
//   Encoders: wheel encoders (most accurate, needs encoder motors)
//   Time:     time x calibrated speed (no encoders needed; calibrate first!)
enum class OdoMode { Encoders, Time };
constexpr OdoMode ODOMETRY = OdoMode::Encoders;
constexpr bool HAS_ENCODERS = true;        // false if the motors have no encoders at all
constexpr bool SNAP_TO_CELLS = true;       // round corridors to whole cells; essential for Time

// ------------------------------------------------------------------ IR sensor array
// Left to right as seen from behind the robot. QTR-8A style analog by
// default; IR_ANALOG = false for arrays that give a digital 0/1 per sensor.
constexpr int  IR_COUNT = 8;
constexpr int  IR_PIN[IR_COUNT] = {36, 39, 34, 35, 32, 33, 25, 26};
constexpr bool IR_ANALOG = true;
constexpr int  IR_EMITTER_PIN = -1;        // LEDON pin, -1 if always on
constexpr bool IR_LINE_READS_HIGH = false; // QTR-8A reads LOW on a white line
constexpr int  IR_SPACING_MM = 8;
constexpr int  NODE_SIDE_SENSORS = 2;      // outer sensors on one side lit = a branch to that side
constexpr int  BAR_MIN_LIT = IR_COUNT - 1; // this many lit at once = a cross-bar (calibration strip, End)

// ------------------------------------------------------------------ motors (TB6612FNG)
constexpr int  M_LEFT_PWM  = 16;
constexpr int  M_LEFT_IN1  = 17;
constexpr int  M_LEFT_IN2  = 5;
constexpr int  M_RIGHT_PWM = 4;
constexpr int  M_RIGHT_IN1 = 18;
constexpr int  M_RIGHT_IN2 = 19;
constexpr int  M_STBY      = 21;
constexpr bool M_LEFT_REVERSED  = false;   // flip if a wheel turns backwards in the motor test
constexpr bool M_RIGHT_REVERSED = false;
constexpr int  PWM_FREQ_HZ = 20000;
constexpr int  PWM_BITS    = 10;
constexpr int  PWM_MAX     = (1 << PWM_BITS) - 1;

// ------------------------------------------------------------------ encoders (ignored without HAS_ENCODERS)
constexpr int  E_LEFT_A  = 23;
constexpr int  E_LEFT_B  = 22;
constexpr int  E_RIGHT_A = 27;
constexpr int  E_RIGHT_B = 13;
constexpr bool E_LEFT_REVERSED  = false;   // flip if counts go down while driving forward
constexpr bool E_RIGHT_REVERSED = false;

// ------------------------------------------------------------------ battery (optional, helps Time a lot)
constexpr int   VBAT_PIN = -1;             // ADC pin on a voltage divider, -1 = not wired
constexpr float VBAT_DIVIDER = 3.0f;       // battery volts per volt at the pin

// ------------------------------------------------------------------ buttons and lights
constexpr int BUTTON_PIN     = 0;          // BOOT button on most dev boards, active low
constexpr int LED_RED_PIN    = 15;         // the "at End" LED the rules ask for
constexpr int LED_STATUS_PIN = 2;
constexpr int BUZZER_PIN     = -1;

// ------------------------------------------------------------------ the maze
constexpr int START_HEADING = 1;           // which way the robot faces at Start: 0 N, 1 E, 2 S, 3 W
constexpr int START_EXITS   = 2;           // exits at Start: bit0 left, bit1 straight, bit2 right
constexpr int LOOP_MS = 5;

enum class Policy { FirstPath, DfsFull, NearestFull, Prune, PruneGrid, PruneGuard, NearestGuard };
constexpr Policy POLICY = Policy::PruneGrid;   // same names as `make compare`

// ------------------------------------------------------------------ calibration strip
// One straight line with cross-bars, all in the same tape as the maze.
// Distances are from the near edge of bar 0 to the near edge of each bar.
// Bars are 200 mm long (100 mm each side of the line) so turns can find
// them. Leave 300 mm of plain line before bar 0 and after the last bar.
// See calibration/README.md for a drawing.
constexpr int STRIP_BARS = 5;
constexpr int STRIP_BAR_MM[STRIP_BARS] = {0, 300, 600, 900, 1200};

// ------------------------------------------------------------------ starting values
// Used until the wizard has saved real ones. Do not tune here, tune in the wizard.
namespace defaults{
    constexpr float WHEEL_DIAMETER_MM = 32.0f;
    constexpr float WHEEL_BASE_MM     = 90.0f;
    constexpr float COUNTS_PER_REV    = 700.0f;
    constexpr int   CELL_MM  = 230;
    constexpr int   MERGE_MM = 100;
    constexpr int   SPEED_DRY  = 450;
    constexpr int   SPEED_RUN  = 750;
    constexpr int   SPEED_TURN = 400;
    constexpr float LINE_KP = 0.9f;
    constexpr float LINE_KD = 6.0f;
    constexpr int   IR_ON_LINE = 500;
    constexpr int   IR_TO_AXLE_MM = 60;
}
