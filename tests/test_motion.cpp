#include <cstdio>
#include <cmath>
#include "motion.h"

static int failures = 0;

static void check(const char* name, bool ok) {
    std::printf("%s: %s\n", name, ok ? "OK" : "FAIL");
    if (!ok) failures++;
}

static bool near(float a, float b, float tol){ return std::fabs(a - b) <= tol; }

int main() {
    SpeedModel m;
    m.mm_per_s_per_pwm = 1.0f;
    m.deadband_pwm = 100;
    m.tau_ms = 0;
    m.base_mm = 100;

    check("speed: zero inside the deadband", steadySpeed(m, 80) == 0 && steadySpeed(m, -100) == 0);
    check("speed: linear above it", near(steadySpeed(m, 600), 500, 1e-3f));
    check("speed: negative PWM drives backwards", near(steadySpeed(m, -600), -500, 1e-3f));

    SpeedModel b = m;
    b.vbat_ref = 8.0f;
    check("speed: battery at 7.2 V of 8 V gives 90%", near(steadySpeed(b, 600, 7.2f), 450, 1e-2f));
    check("speed: no voltage reading means no compensation", near(steadySpeed(b, 600, 0), 500, 1e-3f));

    {
        TimeOdometer o;
        o.setModel(m);
        for(int i=0;i<200;i++) o.update(600, 600, 5);
        check("odometer: 1 s at 500 mm/s without lag = 500 mm", near(o.mm(), 500, 0.5f));
        check("odometer: straight means no heading change", near(o.headingDeg(), 0, 1e-3f));
        o.update(0, 0, 1000);
        check("odometer: stops instantly (brake)", near(o.mm(), 500, 0.5f));
        o.reset();
        check("odometer: reset clears distance", o.mm() == 0);
    }
    {
        SpeedModel lag = m;
        lag.tau_ms = 100;
        TimeOdometer o;
        o.setModel(lag);
        for(int i=0;i<200;i++) o.update(600, 600, 5);
        // 1 s with a 100 ms lag loses about 0.1 s worth: ~450 mm
        check("odometer: 100 ms lag costs about 50 mm over 1 s", near(o.mm(), 450, 8));
    }
    {
        TimeOdometer o;
        o.setModel(m);
        // spin: left forward, right back, 157 mm each = quarter of a 100 mm wheel base circle... x2
        for(int i=0;i<63;i++) o.update(600, -600, 5);
        check("odometer: spin in place keeps distance at 0", near(o.mm(), 0, 0.5f));
        check("odometer: 157 mm per wheel on a 100 mm base is about 180 degrees",
              near(o.headingDeg(), 180, 2));
    }

    {
        const float x[5] = {300, 400, 500, 600, 700};
        const float y[5] = {300, 450, 600, 750, 900};
        LineFit f = fitLine(x, y, 5);
        check("fit: exact line slope 1.5", f.ok && near(f.slope, 1.5f, 1e-4f));
        check("fit: intercept -150, i.e. deadband 100", near(f.intercept, -150, 1e-2f) && near(-f.intercept / f.slope, 100, 1e-2f));
        check("fit: no residual on exact data", near(f.residual_sd, 0, 1e-3f));
        check("fit: refuses one point", !fitLine(x, y, 1).ok);
        const float same[3] = {5, 5, 5};
        check("fit: refuses identical x values", !fitLine(same, y, 3).ok);
    }

    {
        const float v[4] = {2, 4, 4, 6};
        check("mean", near(mean(v, 4), 4, 1e-5f));
        check("stddev (sample)", near(stddev(v, 4), 1.63299f, 1e-4f));
        check("stddev of one value is 0", stddev(v, 1) == 0);
    }

    {
        // short 300 mm segments spread 10 mm; 2% per-mm noise alone explains 6 mm of that
        check("jitter: leftover after per-mm noise is 8 mm", near(jitterMm(10, 0.02f, 300), 8, 1e-3f));
        check("jitter: none when per-mm noise explains everything", jitterMm(5, 0.02f, 300) == 0);
        check("jitter: all of it when there is no per-mm noise", near(jitterMm(12, 0, 300), 12, 1e-5f));
    }

    {
        float tl = 1.0f, tr = 1.0f;
        trimFromCorrection(30, 300, tl, tr);
        check("trim: follower pushing left harder raises left trim", tl > tr);
        check("trim: strongest wheel stays at 1.0", near(tl, 1.0f, 1e-5f) && near(tr, 270.0f / 330.0f, 1e-4f));
        float a = 1.0f, c = 1.0f;
        trimFromCorrection(0, 300, a, c);
        check("trim: no correction, no change", a == 1.0f && c == 1.0f);
    }

    {
        // simulate a strip run with the odometer itself: 500 mm/s, 80 ms lag
        SpeedModel truth;
        truth.mm_per_s_per_pwm = 1.0f;
        truth.deadband_pwm = 100;
        truth.tau_ms = 80;
        TimeOdometer o;
        o.setModel(truth);
        const float bars[4] = {300, 600, 900, 1200};
        float t[4];
        int k = 0;
        for(int ms = 0; ms < 4000 && k < 4; ms++){
            o.update(600, 600, 1);
            if(o.mm() >= bars[k]) t[k++] = (float)ms + 1;
        }
        const StripFit f = fitStrip(bars, t, 4);
        check("strip fit: recovers 500 mm/s", f.ok && near(f.mm_per_s, 500, 2));
        check("strip fit: recovers the 80 ms start-up lag", near(f.tau_ms, 80, 4));
        const float back[2] = {600, 300};
        const float tb[2] = {1000, 1500};
        check("strip fit: refuses time going backwards", !fitStrip(back, tb, 2).ok);
    }

    {
        // 90 mm base, two full turns: each wheel travels 90/2 * 4pi = 565 mm, opposite ways
        const float arc = 45.0f * 4 * 3.14159265f;
        check("spin: base from 720 degrees", near(baseFromSpin(arc, -arc, 720), 90, 0.01f));
        check("spin: zero angle gives 0, not a crash", baseFromSpin(10, -10, 0) == 0);
    }

    check("uniform amplitude: sd of U(-1,1) maps back to 1", near(uniformAmplitude(0.57735f), 1.0f, 1e-4f));
    check("sag: ratio 1.00 -> 1.03 over 3 min is 1% per minute", near(sagPerMinute(1.00f, 1.03f, 3), 0.01f, 1e-5f));
    check("sag: zero minutes gives 0", sagPerMinute(1, 2, 0) == 0);

    return failures;
}
