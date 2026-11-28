#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "motion.h"

// Everything the calibration wizard measures. Saved in flash, read by the
// competition firmware at boot, so the wizard and the robot never disagree.
struct Tuning{
    uint32_t signature = 0;
    uint32_t done = 0;                                 // wizard steps completed, see Step

    // geometry
    float wheel_diam_mm = defaults::WHEEL_DIAMETER_MM;
    float wheel_base_mm = defaults::WHEEL_BASE_MM;    // effective, from the spin test
    float counts_per_rev = defaults::COUNTS_PER_REV;
    int   ir_to_axle_mm = defaults::IR_TO_AXLE_MM;

    // motors
    float trim_l = 1.0f;                               // straight-line balance, max 1.0
    float trim_r = 1.0f;
    SpeedModel speed;                                  // PWM -> mm/s, for Time odometry
    int   deadband_l = 120;
    int   deadband_r = 120;

    // driving
    int   speed_dry  = defaults::SPEED_DRY;
    int   speed_run  = defaults::SPEED_RUN;
    int   speed_turn = defaults::SPEED_TURN;
    float kp = defaults::LINE_KP;
    float kd = defaults::LINE_KD;
    int   ir_on_line = defaults::IR_ON_LINE;
    int   node_confirm_mm = 15;
    int   dead_end_mm = 20;
    int   end_mark_mm = 60;
    int   turn_blind_deg = 55;                         // turn this far without looking, then find the line
    int   settle_ms = 60;

    // maze
    int   cell_mm = defaults::CELL_MM;
    int   merge_mm = defaults::MERGE_MM;

    // what the explorer believes about time (measured by the cost test)
    int dry_mm_per_s = 500, dry_node_ms = 300, dry_turn_ms = 400, dry_uturn_ms = 1000;
    int run_mm_per_s = 900, run_node_ms = 250, run_turn_ms = 300, run_uturn_ms = 800;

    // odometry quality (measured by the accuracy test, for the simulator)
    float odo_scale_err = 0, odo_noise = 0, odo_fixed_mm = 0, odo_sag_per_min = 0;

    // raw spin measurement, so the time-based wheel base can be redone after the speed test
    int spin_ms = 0;
    int spin_pwm = 0;
};

enum Step : uint32_t {
    STEP_IR = 1u << 0, STEP_MOTORS = 1u << 1, STEP_DEADBAND = 1u << 2, STEP_SPIN = 1u << 3,
    STEP_ENCODER = 1u << 4, STEP_SPEED = 1u << 5, STEP_TRIM = 1u << 6, STEP_PID = 1u << 7,
    STEP_TURN = 1u << 8, STEP_JUNCTION = 1u << 9, STEP_COST = 1u << 10, STEP_ACCURACY = 1u << 11
};

constexpr uint32_t TUNING_VERSION = 4;

inline uint32_t tuningSignature(){ return (TUNING_VERSION << 16) ^ (uint32_t)sizeof(Tuning); }

inline Tuning& tuning(){
    static Tuning t;
    return t;
}

inline bool loadTuning(){
    Preferences p;
    p.begin("tuning", true);
    Tuning t;
    const bool ok = p.getBytes("t", &t, sizeof t) == sizeof t && t.signature == tuningSignature();
    p.end();
    if(ok) tuning() = t;
    return ok;
}

inline void saveTuning(){
    tuning().signature = tuningSignature();
    Preferences p;
    p.begin("tuning", false);
    p.putBytes("t", &tuning(), sizeof(Tuning));
    p.end();
}

inline void resetTuning(){ tuning() = Tuning{}; }

// both wheels at +-spin_pwm for spin_ms turned the robot 720 degrees:
// each wheel covered base * 2 * pi
inline void recomputeTimeBase(){
    Tuning& t = tuning();
    if(t.spin_ms <= 0) return;
    const float v = steadySpeed(t.speed, (int)(t.spin_pwm * (t.trim_l + t.trim_r) / 2));
    if(v > 0) t.speed.base_mm = v * t.spin_ms / 1000.0f / (2 * PI);
}

// name -> field, for `set name value` and for printing
struct Field{ const char* key; float* f; int* i; const char* help; };

inline int tuningFields(Field* out){
    Tuning& t = tuning();
    int n = 0;
    out[n++] = {"wheel_diam_mm",   &t.wheel_diam_mm, nullptr, "ruler, or the encoder test"};
    out[n++] = {"wheel_base_mm",   &t.wheel_base_mm, nullptr, "spin test"};
    out[n++] = {"counts_per_rev",  &t.counts_per_rev, nullptr, "encoder test"};
    out[n++] = {"ir_to_axle_mm",   nullptr, &t.ir_to_axle_mm, "ruler: sensor row to wheel axle"};
    out[n++] = {"trim_l",          &t.trim_l, nullptr, "straight test"};
    out[n++] = {"trim_r",          &t.trim_r, nullptr, "straight test"};
    out[n++] = {"deadband_l",      nullptr, &t.deadband_l, "deadband test"};
    out[n++] = {"deadband_r",      nullptr, &t.deadband_r, "deadband test"};
    out[n++] = {"speed_slope",     &t.speed.mm_per_s_per_pwm, nullptr, "speed test: mm/s per PWM step"};
    out[n++] = {"speed_deadband",  nullptr, &t.speed.deadband_pwm, "speed test"};
    out[n++] = {"speed_tau_ms",    &t.speed.tau_ms, nullptr, "speed test: time to get up to speed"};
    out[n++] = {"speed_base_mm",   &t.speed.base_mm, nullptr, "spin test, time based"};
    out[n++] = {"vbat_ref",        &t.speed.vbat_ref, nullptr, "battery volts during the speed test"};
    out[n++] = {"speed_dry",       nullptr, &t.speed_dry, "PWM while exploring"};
    out[n++] = {"speed_run",       nullptr, &t.speed_run, "PWM in the Actual Run"};
    out[n++] = {"speed_turn",      nullptr, &t.speed_turn, "PWM while turning"};
    out[n++] = {"kp",              &t.kp, nullptr, "line PID, line test"};
    out[n++] = {"kd",              &t.kd, nullptr, "line PID, line test"};
    out[n++] = {"ir_on_line",      nullptr, &t.ir_on_line, "0..1000, IR live view"};
    out[n++] = {"node_confirm_mm", nullptr, &t.node_confirm_mm, "junction test"};
    out[n++] = {"dead_end_mm",     nullptr, &t.dead_end_mm, "junction test"};
    out[n++] = {"end_mark_mm",     nullptr, &t.end_mark_mm, "how long the End patch is"};
    out[n++] = {"turn_blind_deg",  nullptr, &t.turn_blind_deg, "turn test"};
    out[n++] = {"settle_ms",       nullptr, &t.settle_ms, "pause after braking"};
    out[n++] = {"cell_mm",         nullptr, &t.cell_mm, "arena cell size"};
    out[n++] = {"merge_mm",        nullptr, &t.merge_mm, "same-place radius"};
    out[n++] = {"dry_mm_per_s",    nullptr, &t.dry_mm_per_s, "cost test"};
    out[n++] = {"dry_node_ms",     nullptr, &t.dry_node_ms, "cost test"};
    out[n++] = {"dry_turn_ms",     nullptr, &t.dry_turn_ms, "cost test"};
    out[n++] = {"dry_uturn_ms",    nullptr, &t.dry_uturn_ms, "cost test"};
    out[n++] = {"run_mm_per_s",    nullptr, &t.run_mm_per_s, "cost test"};
    out[n++] = {"run_node_ms",     nullptr, &t.run_node_ms, "cost test"};
    out[n++] = {"run_turn_ms",     nullptr, &t.run_turn_ms, "cost test"};
    out[n++] = {"run_uturn_ms",    nullptr, &t.run_uturn_ms, "cost test"};
    out[n++] = {"odo_scale_err",   &t.odo_scale_err, nullptr, "accuracy test"};
    out[n++] = {"odo_noise",       &t.odo_noise, nullptr, "accuracy test"};
    out[n++] = {"odo_fixed_mm",    &t.odo_fixed_mm, nullptr, "accuracy test"};
    out[n++] = {"odo_sag_per_min", &t.odo_sag_per_min, nullptr, "accuracy test"};
    return n;
}

constexpr int MAX_FIELDS = 48;

inline bool setTuning(const char* key, float value){
    Field f[MAX_FIELDS];
    const int n = tuningFields(f);
    for(int i=0;i<n;i++){
        if(strcmp(f[i].key, key)) continue;
        if(f[i].f) *f[i].f = value; else *f[i].i = (int)lroundf(value);
        return true;
    }
    return false;
}

inline void printTuning(Stream& s){
    Field f[MAX_FIELDS];
    const int n = tuningFields(f);
    for(int i=0;i<n;i++){
        if(f[i].f) s.printf("  %-16s %10.4f   %s\n", f[i].key, *f[i].f, f[i].help);
        else       s.printf("  %-16s %10d   %s\n", f[i].key, *f[i].i, f[i].help);
    }
}

// The block to paste into robot.cfg / robot_time.cfg on the PC.
inline void printSimConfig(Stream& s){
    const Tuning& t = tuning();
    s.println("# ---- paste into robot.cfg (encoders) or robot_time.cfg (time) ----");
    s.printf("dry.mm_per_s  = %d\ndry.node_ms   = %d\ndry.turn_ms   = %d\ndry.uturn_ms  = %d\n",
             t.dry_mm_per_s, t.dry_node_ms, t.dry_turn_ms, t.dry_uturn_ms);
    s.printf("run.mm_per_s  = %d\nrun.node_ms   = %d\nrun.turn_ms   = %d\nrun.uturn_ms  = %d\n",
             t.run_mm_per_s, t.run_node_ms, t.run_turn_ms, t.run_uturn_ms);
    s.printf("odom.enabled     = 1\nodom.scale_err   = %.4f\nodom.noise       = %.4f\n",
             t.odo_scale_err, t.odo_noise);
    s.printf("odom.fixed_mm    = %.1f\nodom.sag_per_min = %.4f\n", t.odo_fixed_mm, t.odo_sag_per_min);
    s.printf("odom.snap_mm     = %d\nodom.snap_learn  = %d\nodom.merge_mm    = %d\n",
             SNAP_TO_CELLS ? t.cell_mm : 0, SNAP_TO_CELLS ? 1 : 0, t.merge_mm);
    s.println("# ------------------------------------------------------------------");
}
