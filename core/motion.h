#pragma once
#include <cmath>

// Physics for time-based odometry and the calibration fits. Floats on
// purpose: this models a motor, not the maze, and the ESP32 has an FPU.

struct SpeedModel{
    float mm_per_s_per_pwm = 1.5f;   // slope above the deadband
    int   deadband_pwm = 120;        // below this the wheels do not turn
    float tau_ms = 80.0f;            // how long the robot needs to reach speed
    float base_mm = 90.0f;           // effective wheel base, from the spin test
    float vbat_ref = 0.0f;           // battery voltage during calibration, 0 = no compensation
};

inline float steadySpeed(const SpeedModel& m, int pwm, float vbat = 0){
    const int a = pwm < 0 ? -pwm : pwm;
    if(a <= m.deadband_pwm) return 0;
    float v = m.mm_per_s_per_pwm * (a - m.deadband_pwm);
    if(m.vbat_ref > 0 && vbat > 0) v *= vbat / m.vbat_ref;
    return pwm < 0 ? -v : v;
}

// Integrates the commanded PWM into distance. Speeding up follows a
// first-order lag; slowing down is instant because the driver brakes hard.
class TimeOdometer{
    private:
        SpeedModel m_;
        float vl_ = 0, vr_ = 0;
        float l_ = 0, r_ = 0;

        float approach(float v, float target, float a) const {
            const bool faster = (target > 0 && target > v) || (target < 0 && target < v);
            return faster ? v + (target - v) * a : target;
        }

    public:
        void setModel(const SpeedModel& m){ m_ = m; }
        const SpeedModel& model() const { return m_; }

        void reset(){ l_ = r_ = 0; vl_ = vr_ = 0; }

        void update(int pwm_l, int pwm_r, float dt_ms, float vbat = 0){
            if(dt_ms <= 0) return;
            const float a = m_.tau_ms > 0 ? 1.0f - std::exp(-dt_ms / m_.tau_ms) : 1.0f;
            vl_ = approach(vl_, steadySpeed(m_, pwm_l, vbat), a);
            vr_ = approach(vr_, steadySpeed(m_, pwm_r, vbat), a);
            l_ += vl_ * dt_ms / 1000.0f;
            r_ += vr_ * dt_ms / 1000.0f;
        }

        float leftMm() const { return l_; }
        float rightMm() const { return r_; }
        float mm() const { return (l_ + r_) / 2; }
        float headingDeg() const { return m_.base_mm > 0 ? (l_ - r_) / m_.base_mm * 57.2957795f : 0; }
};

struct LineFit{
    bool ok = false;
    float slope = 0;
    float intercept = 0;
    float residual_sd = 0;
    int n = 0;
};

// least squares y = slope * x + intercept
inline LineFit fitLine(const float* x, const float* y, int n){
    LineFit f;
    f.n = n;
    if(n < 2) return f;
    float mx = 0, my = 0;
    for(int i=0;i<n;i++){ mx += x[i]; my += y[i]; }
    mx /= n; my /= n;
    float sxx = 0, sxy = 0;
    for(int i=0;i<n;i++){
        sxx += (x[i] - mx) * (x[i] - mx);
        sxy += (x[i] - mx) * (y[i] - my);
    }
    if(sxx <= 0) return f;
    f.slope = sxy / sxx;
    f.intercept = my - f.slope * mx;
    float ss = 0;
    for(int i=0;i<n;i++){
        const float r = y[i] - (f.slope * x[i] + f.intercept);
        ss += r * r;
    }
    f.residual_sd = n > 2 ? std::sqrt(ss / (n - 2)) : 0;
    f.ok = true;
    return f;
}

inline float mean(const float* v, int n){
    if(n <= 0) return 0;
    float s = 0;
    for(int i=0;i<n;i++) s += v[i];
    return s / n;
}

inline float stddev(const float* v, int n){
    if(n < 2) return 0;
    const float m = mean(v, n);
    float s = 0;
    for(int i=0;i<n;i++) s += (v[i] - m) * (v[i] - m);
    return std::sqrt(s / (n - 1));
}

// Split a length error into a part that grows with distance and a fixed
// part, from the spread measured at two different lengths.
inline void splitNoise(float len_a, float sd_a, float len_b, float sd_b, float& per_mm, float& fixed_mm){
    per_mm = 0;
    fixed_mm = sd_a > sd_b ? sd_a : sd_b;
    if(len_b == len_a) return;
    const float k2 = (sd_b * sd_b - sd_a * sd_a) / (len_b * len_b - len_a * len_a);
    if(k2 <= 0) return;
    per_mm = std::sqrt(k2);
    const float f2 = sd_a * sd_a - k2 * len_a * len_a;
    fixed_mm = f2 > 0 ? std::sqrt(f2) : 0;
}

// New wheel trims from the line follower's average correction: a weak left
// motor shows up as the follower steadily pushing the left wheel harder.
inline void trimFromCorrection(float mean_corr, int base, float& trim_l, float& trim_r){
    if(base <= 0) return;
    trim_l *= (base + mean_corr) / base;
    trim_r *= (base - mean_corr) / base;
    const float top = trim_l > trim_r ? trim_l : trim_r;
    if(top > 0){ trim_l /= top; trim_r /= top; }   // never ask for more than full PWM
}
