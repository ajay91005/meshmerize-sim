#pragma once
#include <Arduino.h>
#include "config.h"
#include "tuning.h"
#include "sensors.h"
#include "motors.h"

struct NodeInfo{
    bool left = false;
    bool straight = false;
    bool right = false;
    bool dead_end = false;
    bool end_mark = false;
    int segment_mm = 0;          // distance since the previous node, by the active odometry
    unsigned long ms = 0;        // time it took
    float mean_corr = 0;         // average steering correction; non-zero = motors unbalanced
};

// Line following, junction detection and turns. Everything the maze logic
// needs from the hardware goes through here, and so does every wizard test,
// so what you calibrate is exactly what the competition firmware drives.
class Driver{
    private:
        IrArray& ir_;
        Motors& motors_;
        Odometry& odo_;
        float last_err_ = 0;
        float corr_sum_ = 0;
        float err_sq_ = 0;
        long corr_n_ = 0;
        bool stop_flag_ = false;
        float turn_deg_ = 0;
        unsigned long turn_ms_ = 0;

        bool aborted(){
            if(digitalRead(BUTTON_PIN) == LOW) stop_flag_ = true;
            return stop_flag_;
        }

        void settle(){
            motors_.brake();
            const unsigned long t0 = millis();
            while(millis() - t0 < (unsigned long)tuning().settle_ms) tick();
            motors_.stop();
        }

    public:
        Driver(IrArray& ir, Motors& m, Odometry& o) : ir_(ir), motors_(m), odo_(o) {}

        // one control period: wait, then integrate the odometry
        void tick(){
            delay(LOOP_MS);
            odo_.update();
        }

        bool wasAborted() const { return stop_flag_; }
        void clearAbort(){ stop_flag_ = false; }
        bool checkAbort(){ return aborted(); }
        Odometry& odometry(){ return odo_; }
        float lastTurnDeg() const { return turn_deg_; }
        unsigned long lastTurnMs() const { return turn_ms_; }

        float headingDeg() const {
            const float base = odo_.usingTime() ? tuning().speed.base_mm : tuning().wheel_base_mm;
            return base > 0 ? (odo_.leftMm() - odo_.rightMm()) / base * 57.2957795f : 0;
        }

        void resetPid(){ last_err_ = 0; corr_sum_ = 0; err_sq_ = 0; corr_n_ = 0; }
        float meanCorrection() const { return corr_n_ ? corr_sum_ / corr_n_ : 0; }
        // rms line position, 0..1000; how much the robot weaves on a straight line
        float wobble() const { return corr_n_ ? sqrtf(err_sq_ / corr_n_) * 1000 : 0; }

        // one PD step on the line position; call ir.read() first
        void followStep(int base){
            const Tuning& t = tuning();
            const float err = ir_.linePosition() / 1000.0f;
            const float corr = (t.kp * err + t.kd * (err - last_err_)) * base;
            last_err_ = err;
            corr_sum_ += corr;
            err_sq_ += err * err;
            corr_n_++;
            motors_.set(base + (int)corr, base - (int)corr);
        }

        // Follow the line until a branch (then roll the axle onto the
        // junction), a dead end or the End patch. skip > 0 drives straight
        // through that many junctions first (calibration strip).
        NodeInfo followUntilNode(int base, int skip = 0){
            const Tuning& t = tuning();
            NodeInfo n;
            resetPid();
            odo_.update();
            const float seg_start = odo_.mm();
            const unsigned long t0 = millis();
            float lit_since = -1, dark_since = -1, left_since = -1, right_since = -1;

            while(!aborted()){
                ir_.read();
                const float here = odo_.mm();

                if(ir_.allLit()){
                    if(lit_since < 0) lit_since = here;
                    if(here - lit_since > t.end_mark_mm){ n.end_mark = true; break; }
                } else lit_since = -1;

                if(ir_.allDark()){
                    if(dark_since < 0) dark_since = here;
                    if(here - dark_since > t.dead_end_mm){ n.dead_end = true; break; }
                } else dark_since = -1;

                if(ir_.leftBranch()){ if(left_since < 0) left_since = here; } else left_since = -1;
                if(ir_.rightBranch()){ if(right_since < 0) right_since = here; } else right_since = -1;

                const bool left_ok = left_since >= 0 && here - left_since > t.node_confirm_mm;
                const bool right_ok = right_since >= 0 && here - right_since > t.node_confirm_mm;
                if((left_ok || right_ok) && skip > 0){
                    skip--;
                    while(!aborted()){
                        ir_.read();
                        if(!ir_.leftBranch() && !ir_.rightBranch()) break;
                        followStep(base);
                        tick();
                    }
                    left_since = right_since = lit_since = -1;
                    continue;
                }
                if(left_ok || right_ok){
                    n.left = left_ok;
                    n.right = right_ok;
                    const float roll_start = odo_.mm();
                    while(odo_.mm() - roll_start < t.ir_to_axle_mm && !aborted()){
                        ir_.read();
                        if(ir_.leftBranch()) n.left = true;
                        if(ir_.rightBranch()) n.right = true;
                        if(ir_.allLit() && odo_.mm() - roll_start > t.ir_to_axle_mm / 2) n.end_mark = true;
                        motors_.set(base, base);
                        tick();
                    }
                    ir_.read();
                    n.straight = ir_.centreLit() && !ir_.allLit();
                    break;
                }

                followStep(base);
                tick();
            }
            n.mean_corr = meanCorrection();
            settle();
            if(n.dead_end || n.end_mark) forward(t.ir_to_axle_mm, base / 2);
            n.segment_mm = (int)(odo_.mm() - seg_start + 0.5f);
            n.ms = millis() - t0;
            return n;
        }

        // Quarter turns: +1 right, -1 left, +-2 about-face. Turns blind for
        // most of the way by odometry, then keeps turning until the centre
        // sensors find the line, so a wrong wheel base or speed estimate only
        // costs a little time instead of a lost line.
        bool turn(int quarters){
            if(quarters == 0) return true;
            const Tuning& t = tuning();
            const int dir = quarters > 0 ? 1 : -1;
            const float blind = abs(quarters) == 2 ? 180 - (90 - t.turn_blind_deg) : t.turn_blind_deg;
            const float limit = abs(quarters) * 90 + 60;
            const int deadband = t.deadband_l > t.deadband_r ? t.deadband_l : t.deadband_r;
            int slow = t.speed_turn * 2 / 3;
            if(slow < deadband + 40) slow = deadband + 40;
            const float h0 = headingDeg();
            const unsigned long t0 = millis();

            while(fabsf(headingDeg() - h0) < blind && !aborted()){
                motors_.set(t.speed_turn * dir, -t.speed_turn * dir);
                tick();
            }
            bool found = false;
            while(!aborted() && fabsf(headingDeg() - h0) < limit){
                ir_.read();
                if(ir_.centreLit()){ found = true; break; }
                motors_.set(slow * dir, -slow * dir);
                tick();
            }
            turn_deg_ = fabsf(headingDeg() - h0);
            settle();
            turn_ms_ = millis() - t0;
            return found;
        }

        // straight by odometry, wheels kept in step when encoders are fitted
        void forward(int mm, int speed){
            const float start = odo_.mm();
            while(odo_.mm() - start < mm && !aborted()){
                const float diff = odo_.usingTime() ? 0 : odo_.leftMm() - odo_.rightMm();
                const int corr = (int)(diff * 8);
                motors_.set(speed - corr, speed + corr);
                tick();
            }
            motors_.stop();
        }

        // drive at a fixed PWM for a while, no line following (wizard tests)
        void run(int left, int right, unsigned long ms){
            const unsigned long t0 = millis();
            while(millis() - t0 < ms && !aborted()){
                motors_.set(left, right);
                tick();
            }
        }

        void stop(){ motors_.stop(); }
        void brakeStop(){ settle(); }
};
