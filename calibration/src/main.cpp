// Calibration and measurement wizard.
//
// Separate firmware for the same robot and the same wiring. It measures
// everything the competition firmware and the simulator need and saves it
// in flash, where the competition firmware picks it up. Flash this, work
// through the steps, then flash ../firmware. See ../calibration/README.md.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_bt.h>
#include <Preferences.h>   // listed here so PlatformIO links it for ../hardware
#include "config.h"
#include "tuning.h"
#include "sensors.h"
#include "motors.h"
#include "drive.h"
#include "steps.h"

static IrArray ir;
static Motors motors;
static Encoders encoders;
static Odometry odometry(motors, encoders);
static Driver driver(ir, motors, odometry);
static Wizard wizard(ir, motors, odometry, driver);

static char line[48];
static int line_len = 0;

static void menu(){
    Serial.println();
    Serial.println("=== calibration wizard ===   (type a key, then Enter)");
    Serial.println(" g  guided: every step below in order");
    Serial.println(" s  status: which steps are done");
    Serial.println(" -- sensors --------------------------------------------------");
    Serial.println(" 1  IR raw values (wiring check)");
    Serial.println(" 2  IR calibrate (slide over the line)");
    Serial.println(" 3  IR live: normalised, line position, branches");
    Serial.println(" -- motors ---------------------------------------------------");
    Serial.println(" 4  motor and encoder directions (wheels lifted)");
    Serial.println(" 5  motor deadband: smallest PWM that moves (wheels lifted)");
    Serial.println(" w  spin: wheel base and turn rate (on a line)");
    Serial.println(" -- on the calibration strip ---------------------------------");
    Serial.println(" e  encoder scale (encoders only)");
    Serial.println(" v  speed model: PWM -> mm/s, start-up lag (needed for TIME odometry)");
    Serial.println(" b  straight-line balance: wheel trims");
    Serial.println(" l  line PID check            k  line PID auto-tune");
    Serial.println(" c  time costs: speed, junction stop, U-turn");
    Serial.println(" o  odometry accuracy: time vs encoders, noise, battery sag");
    Serial.println(" -- maze pieces ----------------------------------------------");
    Serial.println(" t  turns: blind angle, corner time (on a cross)");
    Serial.println(" j  junction reading (T, cross, L, dead end, End)");
    Serial.println(" -- results --------------------------------------------------");
    Serial.println(" a  all tuning values      set <name> <value>  change one");
    Serial.println(" p  print the block for robot.cfg / robot_time.cfg (simulator)");
    Serial.println(" x  forget everything (back to defaults)");
    Serial.print("> ");
}

static void guided(){
    Serial.println("guided calibration. each step explains itself; q at any prompt skips that step.");
    wizard.irRaw();
    wizard.irCalibrate();
    wizard.motorCheck();
    wizard.deadband();
    wizard.spin();
    if(HAS_ENCODERS) wizard.encoderScale();
    wizard.speedModel();
    wizard.trim();
    wizard.pid(false);
    wizard.turns();
    wizard.spin();          // again, now with a calibrated speed model and trims
    wizard.cost();
    wizard.accuracy();
    wizard.status();
    printSimConfig(Serial);
}

static void command(const char* cmd){
    char key[32];
    float v;
    if(sscanf(cmd, "set %31s %f", key, &v) != 2){ Serial.println("usage: set <name> <value>   ('a' lists names)"); return; }
    if(!setTuning(key, v)){ Serial.printf("unknown name '%s'\n", key); return; }
    saveTuning();
    odometry.reloadModel();
    Serial.printf("%s = %g saved\n", key, v);
}

static void handle(char c){
    switch(c){
        case 'g': guided(); break;
        case 's': wizard.status(); break;
        case '1': wizard.irRaw(); break;
        case '2': wizard.irCalibrate(); break;
        case '3': wizard.irLive(); break;
        case '4': wizard.motorCheck(); break;
        case '5': wizard.deadband(); break;
        case 'w': wizard.spin(); break;
        case 'e': wizard.encoderScale(); break;
        case 'v': wizard.speedModel(); break;
        case 'b': wizard.trim(); break;
        case 'l': wizard.pid(false); break;
        case 'k': wizard.pid(true); break;
        case 'c': wizard.cost(); break;
        case 'o': wizard.accuracy(); break;
        case 't': wizard.turns(); break;
        case 'j': wizard.junctions(); break;
        case 'a': printTuning(Serial); break;
        case 'p': printSimConfig(Serial); break;
        case 'x':
            Serial.println("type YES and Enter to wipe all calibration");
            while(!Serial.available()) delay(10);
            delay(100);
            if(Serial.readStringUntil('\n').startsWith("YES")){ resetTuning(); saveTuning(); odometry.reloadModel(); Serial.println("wiped."); }
            break;
        default: break;
    }
    motors.stop();
}

void setup(){
    Serial.begin(115200);
    WiFi.mode(WIFI_OFF);
    btStop();
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    pinMode(LED_RED_PIN, OUTPUT);
    pinMode(LED_STATUS_PIN, OUTPUT);

    ir.begin();
    motors.begin();
    encoders.begin();
    const bool had = loadTuning();
    odometry.begin();
    delay(500);

    Serial.println();
    Serial.println(had ? "calibration found in flash." : "no calibration in flash yet: start with 'g' (guided).");
    Serial.println("the robot's button stops any moving test.");
    wizard.status();
    menu();
}

void loop(){
    while(Serial.available()){
        const char c = Serial.read();
        if(c == '\r') continue;
        if(c != '\n' && line_len < (int)sizeof line - 1){ line[line_len++] = c; continue; }
        line[line_len] = 0;
        const int n = line_len;
        line_len = 0;
        if(n == 1) handle(line[0]);
        else if(n > 1) command(line);
        menu();
    }
    delay(10);
}
