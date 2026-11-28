#pragma once
#include <Arduino.h>
#include "config.h"
#include "tuning.h"
#include "motion.h"
#include "sensors.h"
#include "motors.h"
#include "drive.h"
#include "strip.h"

// Every calibration step. Each one says what to set up, measures, prints
// what it found and what that means, saves to flash and marks itself done.
class Wizard{
    private:
        IrArray& ir_;
        Motors& motors_;
        Odometry& odo_;
        Driver& drive_;
        Strip strip_;

        // ------------------------------------------------------------ helpers
        static void flush(){ delay(20); while(Serial.available()) Serial.read(); }

        static bool keyPressed(){
            if(!Serial.available()) return false;
            flush();
            return true;
        }

        // Enter = go, 'q' = cancel
        static bool waitGo(const char* what){
            Serial.printf("%s\n  press Enter to start, q to cancel\n", what);
            flush();
            while(!Serial.available()) delay(10);
            const char c = Serial.read();
            flush();
            return c != 'q';
        }

        void done(uint32_t step){
            tuning().done |= step;
            saveTuning();
            odo_.reloadModel();
            Serial.println("  saved to flash.");
        }

        void driveRaw(int l, int r, unsigned long ms){
            motors_.setRaw(true);
            drive_.clearAbort();
            drive_.run(l, r, ms);
            motors_.stop();
            motors_.setRaw(false);
        }

        // several strip passes in a row; returns how many came back ok
        int passes(Pass* out, int n, int pwm, bool stops){
            int ok = 0;
            for(int i=0;i<n;i++){
                out[i] = strip_.run(pwm, stops);
                printPass(Serial, out[i]);
                if(!out[i].ok){
                    Serial.println("  pass failed (line lost, bar missed or button). put the robot back at the bar-0 end.");
                    break;
                }
                ok++;
            }
            return ok;
        }

        bool startStrip(const char* extra){
            Serial.println("  put the robot on the strip's line at the BAR-0 end, before bar 0, facing along the strip.");
            if(extra) Serial.println(extra);
            if(!waitGo("")) return false;
            strip_.placedAtStart();
            delay(500);
            return true;
        }

    public:
        Wizard(IrArray& ir, Motors& m, Odometry& o, Driver& d)
            : ir_(ir), motors_(m), odo_(o), drive_(d), strip_(ir, m, d, o) {}

        // ------------------------------------------------------------ 1  IR
        void irRaw(){
            Serial.println("raw ADC per sensor. move the robot over floor and line: every column must change a lot.");
            Serial.println("a column that does not move = wiring or dead sensor. values going UP on white = set IR_LINE_READS_HIGH.");
            Serial.println("any key stops");
            flush();
            while(!keyPressed()){
                ir_.read();
                ir_.print(Serial, false);
                delay(120);
            }
        }

        void irCalibrate(){
            Serial.println("for 8 s, slide the robot slowly sideways so every sensor passes over the line and the floor.");
            if(!waitGo("")) return;
            ir_.resetCalibration();
            const unsigned long t0 = millis();
            while(millis() - t0 < 8000){ ir_.calibrateStep(); delay(2); }
            ir_.saveCalibration();
            Serial.println("  sensor   dark   bright   span");
            for(int i=0;i<IR_COUNT;i++)
                Serial.printf("  %4d   %6d   %6d   %5d%s\n", i, ir_.low(i), ir_.high(i), ir_.high(i) - ir_.low(i),
                              ir_.high(i) - ir_.low(i) < 200 ? "   <- too small, sensor did not see both" : "");
            if(ir_.calibrated()){ tuning().done |= STEP_IR; saveTuning(); Serial.println("  IR calibration saved."); }
            else Serial.println("  saved, but redo it: some sensor never saw line and floor.");
        }

        void irLive(){
            Serial.println("normalised: floor ~0, line ~1000. 'pos' -1000 = line under the leftmost sensor.");
            Serial.printf("a sensor counts as on the line above ir_on_line = %d. any key stops\n", tuning().ir_on_line);
            flush();
            while(!keyPressed()){
                ir_.read();
                for(int i=0;i<IR_COUNT;i++) Serial.printf("%5d", ir_.norm(i));
                Serial.printf("  pos %5d  lit %d%s%s%s\n", ir_.linePosition(), ir_.litCount(),
                              ir_.leftBranch() ? " L" : "", ir_.rightBranch() ? " R" : "", ir_.onBar() ? " BAR" : "");
                delay(120);
            }
        }

        // ------------------------------------------------------------ 2  motors
        void motorCheck(){
            Serial.println("lift the robot so the wheels spin freely.");
            if(!waitGo("left wheel forward 1.5 s, then right, then both")) return;
            const char* names[3] = {"left ", "right", "both "};
            const int pwm[3][2] = {{350, 0}, {0, 350}, {350, 350}};
            for(int k=0;k<3;k++){
                const long l0 = HAS_ENCODERS ? (long)odo_.encLeft() : 0, r0 = HAS_ENCODERS ? (long)odo_.encRight() : 0;
                driveRaw(pwm[k][0], pwm[k][1], 1500);
                if(HAS_ENCODERS)
                    Serial.printf("  %s  encoder mm: left %+.0f  right %+.0f\n", names[k], odo_.encLeft() - l0, odo_.encRight() - r0);
                else Serial.printf("  %s  done\n", names[k]);
                delay(400);
            }
            Serial.println("  every wheel must have turned FORWARD. if not, flip M_LEFT/RIGHT_REVERSED in hardware/config.h.");
            if(HAS_ENCODERS){
                Serial.println("  every encoder number must be positive when its wheel turned. if not, flip E_*_REVERSED.");
                Serial.println("  a wheel that turned with 0 counts: check the encoder wiring (A/B pins, 3.3 V).");
            }
            tuning().done |= STEP_MOTORS;
            saveTuning();
        }

        void deadband(){
            Serial.println("finds the smallest PWM that turns each wheel. lift the robot.");
            if(!HAS_ENCODERS) Serial.println("no encoders: press any key the moment the wheel starts turning.");
            if(!waitGo("")) return;
            int found[2] = {0, 0};
            for(int w=0; w<2; w++){
                const float start = w == 0 ? odo_.encLeft() : odo_.encRight();
                motors_.setRaw(true);
                flush();
                for(int pwm = 20; pwm <= PWM_MAX / 2; pwm += 5){
                    motors_.set(w == 0 ? pwm : 0, w == 1 ? pwm : 0);
                    const unsigned long t0 = millis();
                    bool moved = false;
                    while(millis() - t0 < 150){
                        drive_.tick();
                        if(HAS_ENCODERS && fabsf((w == 0 ? odo_.encLeft() : odo_.encRight()) - start) > 2) moved = true;
                        if(!HAS_ENCODERS && keyPressed()) moved = true;
                    }
                    if(moved){ found[w] = pwm; break; }
                }
                motors_.stop();
                motors_.setRaw(false);
                Serial.printf("  %s wheel starts at PWM %d of %d\n", w == 0 ? "left" : "right", found[w], PWM_MAX);
                delay(500);
            }
            if(found[0] == 0 || found[1] == 0){ Serial.println("  a wheel never moved: wiring, STBY pin or battery."); return; }
            tuning().deadband_l = found[0];
            tuning().deadband_r = found[1];
            const int worst = found[0] > found[1] ? found[0] : found[1];
            Serial.printf("  on the floor it needs a bit more. keep every speed above ~%d.\n", worst + 40);
            if(tuning().speed_turn < worst + 60) Serial.printf("  speed_turn %d is too close to that: set speed_turn %d\n", tuning().speed_turn, worst + 120);
            done(STEP_DEADBAND);
        }

        // ------------------------------------------------------------ 3  spin: wheel base
        void spin(){
            Serial.println("put the robot ON a straight line, centred. it spins two full turns on the spot,");
            Serial.println("counting each time the line passes under the centre sensors.");
            if(!waitGo("")) return;
            Tuning& t = tuning();
            const float l0e = odo_.encLeft(), r0e = odo_.encRight();
            int crossings = 0;
            bool was_lit = true;
            unsigned long last = 0;
            const unsigned long t0 = millis();
            drive_.clearAbort();
            while(crossings < 4 && millis() - t0 < 15000 && !drive_.checkAbort()){
                motors_.set(t.speed_turn, -t.speed_turn);
                drive_.tick();
                ir_.read();
                const bool lit = ir_.centreLit();
                if(lit && !was_lit && millis() - last > 150){ crossings++; last = millis(); }
                was_lit = lit;
            }
            const unsigned long ms = millis() - t0;
            drive_.brakeStop();
            if(crossings < 4){ Serial.println("  did not see the line 4 times. is the robot on the line? is speed_turn high enough?"); return; }

            t.spin_ms = (int)ms;
            t.spin_pwm = t.speed_turn;
            Serial.printf("  720 degrees in %lu ms (%.0f deg/s, a quarter turn takes ~%lu ms)\n", ms, 720000.0f / ms, ms / 8);
            if(HAS_ENCODERS){
                const float base = baseFromSpin(odo_.encLeft() - l0e, odo_.encRight() - r0e, 720);
                Serial.printf("  encoder wheel base: %.1f mm (was %.1f)\n", base, t.wheel_base_mm);
                if(base > 20 && base < 300) t.wheel_base_mm = base;
                else Serial.println("  that is not plausible; run the encoder step first, then spin again");
            }
            recomputeTimeBase();
            Serial.printf("  time-based wheel base: %.1f mm%s\n", t.speed.base_mm,
                          (t.done & STEP_SPEED) ? "" : " (rough until the speed step is done; it is redone automatically)");
            done(STEP_SPIN);
        }

        // ------------------------------------------------------------ 4  encoder scale
        void encoderScale(){
            if(!HAS_ENCODERS){ Serial.println("no encoders configured (HAS_ENCODERS = false). skip this step."); return; }
            if(!startStrip("  it drives the strip once, slowly, and counts encoder ticks between the first and last bar.")) return;
            Tuning& t = tuning();
            const float mpc_old = Encoders::mmPerCount();
            Pass p = strip_.run(t.speed_dry * 3 / 4, false);
            printPass(Serial, p);
            if(!p.ok) return;
            const float enc = p.hit[p.bars - 1].enc_mm - p.hit[0].enc_mm;
            const float truth = p.trueMm(0, p.bars - 1);
            if(enc <= 0){ Serial.println("  encoders went backwards: flip E_*_REVERSED"); return; }
            const float mpc = mpc_old * truth / enc;
            t.counts_per_rev = t.wheel_diam_mm * PI / (mpc * 2);
            Serial.printf("  %.0f mm of strip read as %.0f mm. now %.4f mm per count\n", truth, enc, mpc);
            Serial.printf("  counts_per_rev = %.1f for a %.1f mm wheel. (only their ratio matters)\n", t.counts_per_rev, t.wheel_diam_mm);
            done(STEP_ENCODER);
        }

        // ------------------------------------------------------------ 5  speed model
        void speedModel(){
            if(!startStrip("  it does 5 passes at different speeds, then 2 passes stopping at every bar.")) return;
            Tuning& t = tuning();
            const int levels[5] = {t.speed_dry * 6 / 10, t.speed_dry * 8 / 10, t.speed_dry, (t.speed_dry + t.speed_run) / 2, t.speed_run};
            float pwm[5], v[5];
            int n = 0;
            float volts = 0;
            for(int k=0;k<5;k++){
                Pass p = strip_.run(levels[k], false);
                Serial.printf("  PWM %4d:", levels[k]);
                printPass(Serial, p);
                if(!p.ok) break;
                float d[STRIP_BARS], ms[STRIP_BARS];
                for(int i=0;i<p.bars;i++){ d[i] = p.trueMm(0, i); ms[i] = (float)(p.hit[i].ms - p.hit[0].ms); }
                const StripFit f = fitStrip(d, ms, p.bars);
                if(!f.ok) break;
                pwm[n] = levels[k] * (t.trim_l + t.trim_r) / 2;
                v[n] = f.mm_per_s;
                volts += p.volts;
                n++;
            }
            if(n < 3){ Serial.println("  need at least 3 good passes."); return; }
            const LineFit lf = fitLine(pwm, v, n);
            if(!lf.ok || lf.slope <= 0){ Serial.println("  speed did not rise with PWM. check the battery and motors."); return; }

            Pass sp[2];
            const int ns = passes(sp, 2, t.speed_dry, true);
            const float v_dry = lf.slope * t.speed_dry * (t.trim_l + t.trim_r) / 2 + lf.intercept;
            float lag = 0;
            int nl = 0;
            for(int i=0;i<ns;i++) for(int k=1;k<sp[i].bars;k++){
                const float seg_ms = (float)(sp[i].hit[k].ms - sp[i].hit[k-1].ms - t.settle_ms);
                lag += seg_ms - sp[i].trueMm(k-1, k) * 1000.0f / v_dry;
                nl++;
            }

            t.speed.mm_per_s_per_pwm = lf.slope;
            t.speed.deadband_pwm = (int)(-lf.intercept / lf.slope);
            if(nl > 0) t.speed.tau_ms = lag / nl > 0 ? lag / nl : 0;
            t.speed.vbat_ref = volts / n;
            recomputeTimeBase();

            Serial.printf("  speed = %.3f mm/s per PWM step above PWM %d (fit error %.0f mm/s)\n",
                          lf.slope, t.speed.deadband_pwm, lf.residual_sd);
            Serial.printf("  start-up lag %.0f ms per stop%s\n", t.speed.tau_ms, nl ? "" : " (stop passes failed, kept old value)");
            Serial.printf("  at speed_dry %d: %.0f mm/s   at speed_run %d: %.0f mm/s\n",
                          t.speed_dry, steadySpeed(t.speed, t.speed_dry), t.speed_run, steadySpeed(t.speed, t.speed_run));
            if(t.speed.vbat_ref > 0) Serial.printf("  battery during the test: %.2f V\n", t.speed.vbat_ref);
            else Serial.println("  no battery sensing (VBAT_PIN). time odometry will drift as the battery drains; recalibrate before runs.");
            done(STEP_SPEED);
        }

        // ------------------------------------------------------------ 6  straight-line balance
        void trim(){
            if(!startStrip("  up to 4 passes; after each one the wheel trims are adjusted until it runs straight.")) return;
            Tuning& t = tuning();
            for(int i=0;i<4;i++){
                Pass p = strip_.run(t.speed_dry, false);
                printPass(Serial, p);
                if(!p.ok) return;
                const float rel = p.mean_corr / t.speed_dry;
                if(fabsf(rel) < 0.015f){
                    Serial.printf("  balanced: trims left %.3f right %.3f\n", t.trim_l, t.trim_r);
                    recomputeTimeBase();
                    done(STEP_TRIM);
                    return;
                }
                trimFromCorrection(p.mean_corr, t.speed_dry, t.trim_l, t.trim_r);
                Serial.printf("  the line follower was steering %+.1f%%. new trims left %.3f right %.3f\n", rel * 100, t.trim_l, t.trim_r);
                saveTuning();
            }
            Serial.println("  still not balanced after 4 passes. the strip may not be straight, or a motor is binding.");
        }

        // ------------------------------------------------------------ 7  line PID
        void pid(bool automatic){
            Tuning& t = tuning();
            if(!automatic){
                if(!startStrip("  one pass at speed_dry, one at speed_run. change gains with: set kp 1.2 / set kd 8")) return;
                Pass a = strip_.run(t.speed_dry, false);
                Serial.print("  dry:"); printPass(Serial, a);
                if(!a.ok) return;
                Pass b = strip_.run(t.speed_run, false);
                Serial.print("  run:"); printPass(Serial, b);
                Serial.println("  wobble below ~120 is smooth; above ~250 it is weaving. weaving fast = lower kp or raise kd;");
                Serial.println("  slow drifting off the line = raise kp. Actual Run speed is what matters most.");
                if(b.ok){ tuning().done |= STEP_PID; saveTuning(); }
                return;
            }
            if(!startStrip("  tries 9 gain pairs at speed_run and keeps the smoothest. ~3 minutes.")) return;
            const float kp0 = t.kp, kd0 = t.kd;
            float best_kp = kp0, best_kd = kd0, best = 1e9f;
            const float f[3] = {0.7f, 1.0f, 1.4f};
            for(int i=0;i<3;i++) for(int j=0;j<3;j++){
                t.kp = kp0 * f[i];
                t.kd = kd0 * f[j];
                Pass p = strip_.run(t.speed_run, false);
                Serial.printf("  kp %.2f kd %.2f:", t.kp, t.kd);
                printPass(Serial, p);
                if(!p.ok){ Serial.println("  lost the line with these gains. put it back at the bar-0 end and press Enter."); t.kp = kp0; t.kd = kd0; if(!startStrip(nullptr)) return; continue; }
                if(p.wobble < best){ best = p.wobble; best_kp = t.kp; best_kd = t.kd; }
            }
            t.kp = best_kp;
            t.kd = best_kd;
            Serial.printf("  best: kp %.2f kd %.2f (wobble %.0f). run 'k' again to search around it.\n", t.kp, t.kd, best);
            done(STEP_PID);
        }

        // ------------------------------------------------------------ 8  turns
        void turns(){
            Serial.println("put the robot on the strip line a little before bar 1 or 2 (a cross).");
            Serial.println("it drives onto the cross, then turns left 4 times: line, bar, line, bar.");
            if(!waitGo("")) return;
            Tuning& t = tuning();
            drive_.clearAbort();
            drive_.followUntilNode(t.speed_dry);
            float deg[4], ms[4];
            int ok = 0;
            for(int i=0;i<4;i++){
                const bool found = drive_.turn(-1);
                deg[i] = drive_.lastTurnDeg();
                ms[i] = (float)drive_.lastTurnMs();
                Serial.printf("  turn %d: %s at %.0f deg (odometry), %.0f ms\n", i + 1, found ? "found the line" : "NO LINE", deg[i], ms[i]);
                if(!found) break;
                ok++;
                delay(300);
            }
            if(ok < 4){ Serial.println("  a turn missed. check speed_turn, the spin step, and that the robot sat on the cross."); return; }
            const float m = mean(deg, 4);
            Serial.printf("  odometry says a quarter turn is %.0f deg (should be 90; spin step fixes the scale)\n", m);
            float lo = deg[0];
            for(int i=1;i<4;i++) if(deg[i] < lo) lo = deg[i];
            const int blind = (int)(lo * 0.65f);
            Serial.printf("  turn_blind_deg %d -> %d (turn blind to 65%% of the shortest one, then look)\n", t.turn_blind_deg, blind);
            t.turn_blind_deg = blind < 30 ? 30 : blind;
            t.dry_turn_ms = (int)mean(ms, 4);
            t.run_turn_ms = t.dry_turn_ms;
            Serial.printf("  a corner costs about %d ms: saved as dry_turn_ms and run_turn_ms\n", t.dry_turn_ms);
            done(STEP_TURN);
        }

        // ------------------------------------------------------------ 9  junction reading
        void junctions(){
            Serial.println("put the robot before a junction piece (T, cross, L, dead end, End patch). Enter drives to it");
            Serial.println("and prints what it saw. repeat on every piece; q ends.");
            while(waitGo("")){
                drive_.clearAbort();
                NodeInfo n = drive_.followUntilNode(tuning().speed_dry);
                Serial.printf("  saw: %s%s%s%s%s after %d mm, %lu ms\n", n.left ? "LEFT " : "", n.straight ? "STRAIGHT " : "",
                              n.right ? "RIGHT " : "", n.dead_end ? "DEAD-END " : "", n.end_mark ? "END " : "", n.segment_mm, n.ms);
                Serial.println("  wrong? missed branches: set node_confirm_mm lower. invented branches: higher.");
                Serial.println("  End not recognised: set end_mark_mm to a bit less than the End patch length.");
            }
            tuning().done |= STEP_JUNCTION;
            saveTuning();
        }

        // ------------------------------------------------------------ 10  cost model
        void cost(){
            if(!startStrip("  measures what the explorer needs: speed, time lost per junction, per U-turn. 4 passes.")) return;
            Tuning& t = tuning();
            const int speeds[2] = {t.speed_dry, t.speed_run};
            for(int s=0;s<2;s++){
                Pass go = strip_.run(speeds[s], false);
                Pass st = strip_.run(speeds[s], true);
                printPass(Serial, go);
                printPass(Serial, st);
                if(!go.ok || !st.ok) return;
                const float d = go.trueMm(0, go.bars - 1);
                const float v = d * 1000.0f / (go.hit[go.bars - 1].ms - go.hit[0].ms);
                const float node = ((st.hit[st.bars - 1].ms - st.hit[0].ms) - d * 1000.0f / v) / (st.bars - 1);
                const int uturn = (int)((go.uturn_ms + st.uturn_ms) / 2);
                if(s == 0){ t.dry_mm_per_s = (int)v; t.dry_node_ms = (int)node; t.dry_uturn_ms = uturn; }
                else      { t.run_mm_per_s = (int)v; t.run_node_ms = (int)node; t.run_uturn_ms = uturn; }
                Serial.printf("  %s: %d mm/s, %d ms per junction stop, %d ms per U-turn\n", s == 0 ? "dry" : "run", (int)v, (int)node, uturn);
            }
            if(!(t.done & STEP_TURN)) Serial.println("  corner time comes from the turn step ('t'); run it too.");
            done(STEP_COST);
        }

        // ------------------------------------------------------------ 11  odometry accuracy
        void accuracy(){
            if(!startStrip("  shuttles up and down for ~3 minutes, half the passes stopping at every bar like at junctions.\n"
                           "  compares encoder and time odometry against the strip. press the robot's button to stop early.")) return;
            Tuning& t = tuning();
            constexpr int MAXS = 64;
            float long_t[16], long_e[16], short_t[MAXS], short_e[MAXS], when[16];
            int nl = 0, ns = 0;
            const unsigned long t0 = millis();
            for(int i=0; i<16 && millis() - t0 < 180000UL; i++){
                const bool stops = i % 2 == 1;
                Pass p = strip_.run(t.speed_dry, stops);
                printPass(Serial, p);
                if(!p.ok) break;
                if(!stops){
                    const float d = p.trueMm(0, p.bars - 1);
                    long_t[nl] = (p.hit[p.bars - 1].time_mm - p.hit[0].time_mm) / d;
                    long_e[nl] = (p.hit[p.bars - 1].enc_mm - p.hit[0].enc_mm) / d;
                    when[nl] = (p.hit[0].ms - t0) / 60000.0f;
                    nl++;
                } else {
                    for(int k=1;k<p.bars && ns<MAXS;k++){
                        const float d = p.trueMm(k-1, k);
                        short_t[ns] = (p.hit[k].time_mm - p.hit[k-1].time_mm) / d;
                        short_e[ns] = (p.hit[k].enc_mm - p.hit[k-1].enc_mm) / d;
                        ns++;
                    }
                }
            }
            if(nl < 2 || ns < 4){ Serial.println("  not enough good passes."); return; }

            const float long_mm = (float)(STRIP_BAR_MM[STRIP_BARS-1] - STRIP_BAR_MM[0]);
            const float short_mm = long_mm / (STRIP_BARS - 1);
            struct R{ float scale, per_mm, fixed, sag; } res[2];
            for(int m=0;m<2;m++){
                const float* L = m == 0 ? long_t : long_e;
                const float* S = m == 0 ? short_t : short_e;
                const LineFit drift = fitLine(when, L, nl);
                const float per_mm = stddev(L, nl);
                const float fixed = jitterMm(stddev(S, ns) * short_mm, per_mm, short_mm);
                res[m].scale = (drift.ok ? drift.intercept : mean(L, nl)) - 1;
                res[m].per_mm = uniformAmplitude(per_mm);
                res[m].fixed = uniformAmplitude(fixed);
                res[m].sag = drift.ok ? drift.slope : 0;
            }

            Serial.println();
            Serial.println("              speed err   random /mm   jitter mm   sag /min");
            Serial.printf("  time        %+7.2f%%     %6.2f%%     %7.1f    %+6.2f%%\n",
                          res[0].scale * 100, res[0].per_mm * 100, res[0].fixed, res[0].sag * 100);
            if(HAS_ENCODERS)
                Serial.printf("  encoders    %+7.2f%%     %6.2f%%     %7.1f    %+6.2f%%\n",
                              res[1].scale * 100, res[1].per_mm * 100, res[1].fixed, res[1].sag * 100);

            const R& a = res[odo_.usingTime() ? 0 : 1];
            t.odo_scale_err = a.scale;
            t.odo_noise = a.per_mm;
            t.odo_fixed_mm = a.fixed;
            t.odo_sag_per_min = a.sag;

            Serial.println();
            const R& tm = res[0];
            if(tm.per_mm < 0.04f && fabsf(tm.scale) < 0.15f)
                Serial.println("  time-based odometry is GOOD ENOUGH for grid mazes with SNAP_TO_CELLS (sweep: ~100% shortest).");
            else if(tm.per_mm < 0.07f)
                Serial.println("  time-based odometry is MARGINAL: expect the occasional wrong map. improve line following and braking.");
            else
                Serial.println("  time-based odometry is TOO NOISY for reliable maps. use encoders, or fix wheel slip / braking first.");
            Serial.println("  check it on the PC: paste the block from 'p' into robot_time.cfg and run make sweep ROBOT=robot_time.cfg");
            done(STEP_ACCURACY);
        }

        // ------------------------------------------------------------ report
        void status(){
            const Tuning& t = tuning();
            struct S{ uint32_t bit; char key; const char* name; } steps[] = {
                {STEP_IR, '2', "IR calibration"}, {STEP_MOTORS, '4', "motor directions"}, {STEP_DEADBAND, '5', "motor deadband"},
                {STEP_SPIN, 'w', "wheel base (spin)"}, {STEP_ENCODER, 'e', "encoder scale"}, {STEP_SPEED, 'v', "speed model"},
                {STEP_TRIM, 'b', "straight-line balance"}, {STEP_PID, 'k', "line PID"}, {STEP_TURN, 't', "turns"},
                {STEP_JUNCTION, 'j', "junction reading"}, {STEP_COST, 'c', "time costs"}, {STEP_ACCURACY, 'o', "odometry accuracy"}};
            Serial.println("  step                     key  done");
            for(const S& s : steps){
                const bool skip = s.bit == STEP_ENCODER && !HAS_ENCODERS;
                Serial.printf("  %-24s  %c   %s\n", s.name, s.key, skip ? "n/a" : ((t.done & s.bit) ? "yes" : "-"));
            }
            Serial.printf("  odometry mode: %s%s\n", odo_.usingTime() ? "TIME" : "ENCODERS", SNAP_TO_CELLS ? ", snapped to cells" : "");
            const float vb = batteryVolts();
            if(vb > 0) Serial.printf("  battery %.2f V (speed calibrated at %.2f V)\n", vb, t.speed.vbat_ref);
        }
};
