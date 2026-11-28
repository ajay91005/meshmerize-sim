#pragma once
#include <Arduino.h>
#include "config.h"
#include "tuning.h"
#include "sensors.h"
#include "motors.h"
#include "drive.h"
#include "maze_gen.h"
#include "explorer.h"
#include "solver.h"
#include "walker.h"

// Quick checks for the competition firmware. Full measurement and tuning
// live in the calibration wizard (../calibration), which saves to the same
// flash this firmware reads.
class Menu{
    private:
        IrArray& ir_;
        Driver& drive_;
        MazeGraph& known_;
        Explorer& explorer_;
        PathFinder& finder_;
        Path& path_;
        char line_[48];
        int len_ = 0;

        static bool keyPressed(){
            if(!Serial.available()) return false;
            while(Serial.available()) Serial.read();
            return true;
        }

        void irLive(){
            Serial.println("normalised 0..1000, line position, branch flags. any key stops");
            while(!keyPressed()){
                ir_.read();
                for(int i=0;i<IR_COUNT;i++) Serial.printf("%5d", ir_.norm(i));
                Serial.printf("   pos %5d%s%s%s\n", ir_.linePosition(),
                              ir_.leftBranch() ? " L" : "", ir_.rightBranch() ? " R" : "", ir_.onBar() ? " BAR" : "");
                delay(100);
            }
        }

        void irCalibrate(){
            Serial.println("sweep the sensor row across the line for 6 seconds...");
            ir_.resetCalibration();
            const unsigned long t0 = millis();
            while(millis() - t0 < 6000){ ir_.calibrateStep(); delay(2); }
            ir_.saveCalibration();
            Serial.println(ir_.calibrated() ? "saved" : "saved, but some sensor barely changed. check option 1");
        }

        void lineTest(){
            Serial.println("follow the line to the next node");
            drive_.clearAbort();
            NodeInfo n = drive_.followUntilNode(tuning().speed_dry);
            Serial.printf("  %d mm in %lu ms: %s%s%s%s%s  (mean steering %.1f)\n", n.segment_mm, n.ms,
                          n.left ? "L " : "", n.straight ? "S " : "", n.right ? "R " : "",
                          n.dead_end ? "dead-end " : "", n.end_mark ? "END " : "", n.mean_corr);
        }

        void bench(){
            GridMaze* maze = new GridMaze;
            MazeGraph* truth = new MazeGraph;
            for(unsigned int seed = 1; seed <= 5; seed++){
                int s, e;
                if(!generateGrid(*maze, 10, 10, 3, seed) || !buildGraph(*maze, tuning().cell_mm, *truth, s, e)) continue;
                ExploreConfig cfg;
                cfg.order = Frontier::Nearest;
                cfg.prune = true;
                cfg.manhattan = true;
                known_ = MazeGraph{};
                Walker w(*truth, s);
                const int64_t t0 = esp_timer_get_time();
                ExploreResult r = explorer_.run(w, known_, cfg);
                const int64_t t1 = esp_timer_get_time();
                finder_.find(known_, r.start, r.end, Metric{}, path_);
                const int64_t t2 = esp_timer_get_time();
                Serial.printf("  seed %u: %d nodes, explore %lld us, solve %lld us\n",
                              seed, known_.nodeCount(), (long long)(t1 - t0), (long long)(t2 - t1));
            }
            Serial.printf("stack high-water mark: %u words, free heap %u\n",
                          (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)ESP.getFreeHeap());
            delete truth;
            delete maze;
        }

        void command(const char* cmd){
            char key[32];
            float v;
            if(sscanf(cmd, "set %31s %f", key, &v) != 2){ Serial.println("usage: set <name> <value>"); return; }
            if(!setTuning(key, v)){ Serial.printf("unknown name '%s', 't' lists them\n", key); return; }
            saveTuning();
            drive_.odometry().reloadModel();
            Serial.printf("%s = %g saved\n", key, v);
        }

    public:
        Menu(IrArray& ir, Driver& d, MazeGraph& known, Explorer& ex, PathFinder& pf, Path& p)
            : ir_(ir), drive_(d), known_(known), explorer_(ex), finder_(pf), path_(p) {}

        void show(){
            Serial.println();
            Serial.println("=== meshmerize robot ===");
            Serial.printf("odometry: %s%s\n", drive_.odometry().usingTime() ? "TIME" : "ENCODERS",
                          SNAP_TO_CELLS ? ", snapped to cells" : "");
            Serial.println(" 1  IR live view");
            Serial.println(" 2  IR calibrate (do this at the venue)");
            Serial.println(" 3  follow the line to the next node");
            Serial.println(" 4  turn test: left, right, about-face");
            Serial.println(" 5  maze logic benchmark (wipes the map)");
            Serial.println(" t  show tuning        set <name> <value>  change one");
            Serial.println(" d  Dry Run    a  Actual Run    m  print map");
            Serial.println("calibration and measurements: flash ../calibration");
            Serial.print("> ");
        }

        // returns 'd', 'a' or 'm' for main to handle, 0 otherwise
        char poll(){
            while(Serial.available()){
                const char c = Serial.read();
                if(c == '\r') continue;
                if(c != '\n' && len_ < (int)sizeof line_ - 1){ line_[len_++] = c; continue; }
                line_[len_] = 0;
                const int n = len_;
                len_ = 0;
                Serial.println(line_);
                if(n == 0){ show(); return 0; }
                if(n > 1){ command(line_); show(); return 0; }
                switch(line_[0]){
                    case '1': irLive(); break;
                    case '2': irCalibrate(); break;
                    case '3': lineTest(); break;
                    case '4': drive_.clearAbort(); drive_.turn(-1); delay(600); drive_.turn(1); delay(600); drive_.turn(2); break;
                    case '5': bench(); break;
                    case 't': printTuning(Serial); break;
                    case 'd': case 'a': case 'm': return line_[0];
                    default: break;
                }
                show();
            }
            return 0;
        }
};
