#pragma once
#include <Arduino.h>
#include "config.h"
#include "tuning.h"
#include "motion.h"
#include "sensors.h"

// TB6612FNG: PWM plus two direction pins per motor, STBY high to enable.
// Every set() is remembered so the time odometer knows what was commanded.
class Motors{
    private:
        int last_l_ = 0, last_r_ = 0;
        bool raw_ = false;

        static void drive(int pwm_pin, int in1, int in2, int speed, bool reversed){
            if(reversed) speed = -speed;
            if(speed > PWM_MAX) speed = PWM_MAX;
            if(speed < -PWM_MAX) speed = -PWM_MAX;
            digitalWrite(in1, speed > 0 ? HIGH : LOW);
            digitalWrite(in2, speed < 0 ? HIGH : LOW);
            ledcWrite(pwm_pin, speed < 0 ? -speed : speed);
        }

        static int clamp(int v){ return v > PWM_MAX ? PWM_MAX : (v < -PWM_MAX ? -PWM_MAX : v); }

    public:
        void begin(){
            pinMode(M_LEFT_IN1, OUTPUT);  pinMode(M_LEFT_IN2, OUTPUT);
            pinMode(M_RIGHT_IN1, OUTPUT); pinMode(M_RIGHT_IN2, OUTPUT);
            pinMode(M_STBY, OUTPUT);
            ledcAttach(M_LEFT_PWM, PWM_FREQ_HZ, PWM_BITS);
            ledcAttach(M_RIGHT_PWM, PWM_FREQ_HZ, PWM_BITS);
            digitalWrite(M_STBY, HIGH);
            stop();
        }

        // raw mode skips the trims, for the tests that measure them
        void setRaw(bool on){ raw_ = on; }

        // -PWM_MAX .. PWM_MAX each, trims applied
        void set(int left, int right){
            const Tuning& t = tuning();
            const int l = raw_ ? left : (int)(left * t.trim_l);
            const int r = raw_ ? right : (int)(right * t.trim_r);
            last_l_ = clamp(l);
            last_r_ = clamp(r);
            drive(M_LEFT_PWM, M_LEFT_IN1, M_LEFT_IN2, last_l_, M_LEFT_REVERSED);
            drive(M_RIGHT_PWM, M_RIGHT_IN1, M_RIGHT_IN2, last_r_, M_RIGHT_REVERSED);
        }

        void stop(){ set(0, 0); }

        void brake(){
            last_l_ = last_r_ = 0;
            digitalWrite(M_LEFT_IN1, HIGH);  digitalWrite(M_LEFT_IN2, HIGH);
            digitalWrite(M_RIGHT_IN1, HIGH); digitalWrite(M_RIGHT_IN2, HIGH);
            ledcWrite(M_LEFT_PWM, PWM_MAX);
            ledcWrite(M_RIGHT_PWM, PWM_MAX);
        }

        int lastLeft() const { return last_l_; }
        int lastRight() const { return last_r_; }
};

namespace enc{
    volatile long left_count = 0;
    volatile long right_count = 0;

    void IRAM_ATTR onLeft(){
        const bool a = digitalRead(E_LEFT_A);
        const bool b = digitalRead(E_LEFT_B);
        left_count += ((a == b) != E_LEFT_REVERSED) ? 1 : -1;
    }
    void IRAM_ATTR onRight(){
        const bool a = digitalRead(E_RIGHT_A);
        const bool b = digitalRead(E_RIGHT_B);
        right_count += ((a == b) != E_RIGHT_REVERSED) ? -1 : 1;
    }
}

// Quadrature encoders, both edges of channel A.
class Encoders{
    public:
        void begin(){
            if(!HAS_ENCODERS) return;
            pinMode(E_LEFT_A, INPUT_PULLUP);  pinMode(E_LEFT_B, INPUT_PULLUP);
            pinMode(E_RIGHT_A, INPUT_PULLUP); pinMode(E_RIGHT_B, INPUT_PULLUP);
            attachInterrupt(digitalPinToInterrupt(E_LEFT_A), enc::onLeft, CHANGE);
            attachInterrupt(digitalPinToInterrupt(E_RIGHT_A), enc::onRight, CHANGE);
            reset();
        }

        long left() const { return enc::left_count; }
        long right() const { return enc::right_count; }

        void reset(){
            noInterrupts();
            enc::left_count = 0;
            enc::right_count = 0;
            interrupts();
        }

        static float mmPerCount(){
            const Tuning& t = tuning();
            return t.wheel_diam_mm * PI / (t.counts_per_rev * 2);   // both edges of A
        }
        float leftMm() const { return left() * mmPerCount(); }
        float rightMm() const { return right() * mmPerCount(); }
};

// One place that answers "how far have the wheels gone", from encoders or
// from time x calibrated speed. The driving code never needs to know which.
class Odometry{
    private:
        Motors& motors_;
        Encoders& enc_;
        TimeOdometer time_;
        bool use_time_;
        unsigned long last_us_ = 0;
        float vbat_ = 0;
        unsigned long vbat_ms_ = 0;

    public:
        Odometry(Motors& m, Encoders& e) : motors_(m), enc_(e), use_time_(ODOMETRY == OdoMode::Time || !HAS_ENCODERS) {}

        void begin(){
            time_.setModel(tuning().speed);
            time_.reset();
            last_us_ = micros();
        }

        void useTime(bool on){ use_time_ = on || !HAS_ENCODERS; }
        bool usingTime() const { return use_time_; }
        void reloadModel(){ time_.setModel(tuning().speed); }

        // call every control-loop step, before reading distances
        void update(){
            const unsigned long now = micros();
            const float dt = (now - last_us_) / 1000.0f;
            last_us_ = now;
            if(VBAT_PIN >= 0 && millis() - vbat_ms_ > 200){ vbat_ = batteryVolts(); vbat_ms_ = millis(); }
            time_.update(motors_.lastLeft(), motors_.lastRight(), dt, vbat_);
        }

        float leftMm() const { return use_time_ ? time_.leftMm() : enc_.leftMm(); }
        float rightMm() const { return use_time_ ? time_.rightMm() : enc_.rightMm(); }
        float mm() const { return (leftMm() + rightMm()) / 2; }
        float timeLeft() const { return time_.leftMm(); }
        float timeRight() const { return time_.rightMm(); }
        float timeMm() const { return time_.mm(); }
        float encLeft() const { return HAS_ENCODERS ? enc_.leftMm() : 0; }
        float encRight() const { return HAS_ENCODERS ? enc_.rightMm() : 0; }
        float encMm() const { return (encLeft() + encRight()) / 2; }
        long encCounts() const { return HAS_ENCODERS ? (enc_.left() + enc_.right()) / 2 : 0; }
        float volts() const { return vbat_; }
};
