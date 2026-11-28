#pragma once
#include <Arduino.h>
#include "config.h"
#include "tuning.h"
#include "sensors.h"
#include "motors.h"
#include "drive.h"

// The calibration strip as a test rig. The robot follows the line, notes
// the moment it reaches each cross-bar (with both odometers), carries on to
// the dead end, turns round and is ready for the next pass. So a test can
// run many passes without anyone touching the robot.

struct BarHit{
    unsigned long ms;
    float enc_mm;
    float time_mm;
};

struct Pass{
    bool ok = false;           // every bar seen, dead end reached, turned round
    bool reverse = false;      // driven from the last bar towards bar 0
    int bars = 0;
    BarHit hit[STRIP_BARS];
    float wobble = 0;
    float mean_corr = 0;
    unsigned long uturn_ms = 0;
    float volts = 0;

    // distance along the strip from the first bar hit to bar hit k
    float along(int k) const {
        const int last = STRIP_BARS - 1;
        return reverse ? (float)(STRIP_BAR_MM[last] - STRIP_BAR_MM[last - k]) : (float)(STRIP_BAR_MM[k] - STRIP_BAR_MM[0]);
    }
    float trueMm(int a, int b) const { return along(b) - along(a); }
};

class Strip{
    private:
        IrArray& ir_;
        Motors& motors_;
        Driver& drive_;
        Odometry& odo_;
        bool reverse_ = false;

    public:
        Strip(IrArray& ir, Motors& m, Driver& d, Odometry& o) : ir_(ir), motors_(m), drive_(d), odo_(o) {}

        // the robot was just placed at the bar-0 end, facing along the strip
        void placedAtStart(){ reverse_ = false; }

        // stop_at_bars: brake on every bar like at a maze junction, then go on
        Pass run(int pwm, bool stop_at_bars, bool turn_round = true){
            Pass p;
            p.reverse = reverse_;
            const Tuning& t = tuning();
            drive_.clearAbort();
            drive_.resetPid();
            bool was_on_bar = true;      // ignore a bar the robot starts on
            unsigned long last_bar_ms = 0;
            float dark_since = -1;
            const unsigned long t0 = millis();

            while(!drive_.checkAbort() && millis() - t0 < 20000){
                ir_.read();
                const bool on_bar = ir_.onBar();
                if(on_bar && !was_on_bar && millis() - last_bar_ms > 80 && p.bars < STRIP_BARS){
                    BarHit& h = p.hit[p.bars++];
                    h.ms = millis();
                    h.enc_mm = odo_.encMm();
                    h.time_mm = odo_.timeMm();
                    last_bar_ms = h.ms;
                    if(stop_at_bars && p.bars < STRIP_BARS){
                        drive_.brakeStop();
                        drive_.resetPid();
                    }
                }
                was_on_bar = on_bar;

                if(ir_.allDark()){
                    if(dark_since < 0) dark_since = odo_.mm();
                    if(odo_.mm() - dark_since > t.dead_end_mm) break;
                } else dark_since = -1;

                drive_.followStep(pwm);
                drive_.tick();
            }
            p.wobble = drive_.wobble();
            p.mean_corr = drive_.meanCorrection();
            p.volts = odo_.volts();
            drive_.brakeStop();
            if(drive_.wasAborted()) return p;

            if(turn_round){
                const unsigned long u0 = millis();
                if(!drive_.turn(2)) return p;
                p.uturn_ms = millis() - u0;
                reverse_ = !reverse_;
            }
            p.ok = p.bars == STRIP_BARS;
            return p;
        }
};

inline void printPass(Stream& s, const Pass& p){
    s.printf("  %s%s, %d/%d bars, wobble %.0f, steering %+.1f", p.ok ? "ok" : "INCOMPLETE",
             p.reverse ? " (back)" : "", p.bars, STRIP_BARS, p.wobble, p.mean_corr);
    if(p.bars >= 2){
        const BarHit& a = p.hit[0];
        const BarHit& b = p.hit[p.bars - 1];
        const float d = p.trueMm(0, p.bars - 1);
        s.printf(", %.0f mm in %lu ms = %.0f mm/s", d, b.ms - a.ms, d * 1000.0f / (b.ms - a.ms));
    }
    s.println();
}
