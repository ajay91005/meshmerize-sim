#include <cstdio>
#include "scoring.h"
#include "maze_gen.h"
#include "snap.h"

static int failures = 0;

static void check(const char* name, bool ok) {
    std::printf("%s: %s\n", name, ok ? "OK" : "FAIL");
    if (!ok) failures++;
}

static AttemptSetup timeBased(double scale, double noise, double fixed, double sag, int snap, bool learn, unsigned int seed){
    AttemptSetup s;
    s.robot.use_odometry = true;
    s.robot.merge_mm = 100;
    s.robot.odom.scale_err = scale;
    s.robot.odom.noise = noise;
    s.robot.odom.fixed_mm = fixed;
    s.robot.odom.sag_per_min = sag;
    s.robot.odom.snap_mm = snap;
    s.robot.odom.snap_learn = learn;
    s.robot.odom.seed = seed;
    return s;
}

struct Tally{ int shortest = 0, lost = 0, exact_map = 0; };

static Tally runMazes(const ExploreConfig& cfg, double scale, double noise, double fixed, int snap, bool learn, int n){
    Tally t;
    for(unsigned int seed = 1; seed <= (unsigned)n; seed++){
        GridMaze m;
        MazeGraph truth;
        int st, en;
        generateGrid(m, 10, 10, 3, seed);
        buildGraph(m, 230, truth, st, en);
        ScoreBreakdown sb = playAttempt(truth, st, en, cfg, timeBased(scale, noise, fixed, 0.01, snap, learn, seed));
        if(sb.is_shortest) t.shortest++;
        if(sb.status != ExploreStatus::Ok) t.lost++;
        if(sb.known_nodes == truth.nodeCount()) t.exact_map++;
    }
    return t;
}

int main() {
    check("snap: exact cells stay", snapToCells(690, 230) == 690);
    check("snap: rounds to nearest cell", snapToCells(800, 230) == 690 && snapToCells(810, 230) == 920);
    check("snap: never below one cell", snapToCells(40, 230) == 230 && snapToCells(1, 230) == 230);
    check("snap: off when cell is 0", snapToCells(777, 0) == 777);
    check("snap error: distance to the nearest cell", snapError(700, 230) == 10 && snapError(920, 230) == 0);

    {
        // robot thinks it is 12% faster than it is; corridors of 1, 2, 1, 3, 1 then 9 cells
        CellSnapper cs(230);
        const int cells[6] = {1, 2, 1, 3, 1, 9};
        bool short_ok = true;
        for(int i=0;i<5;i++) if(cs.snap((int)(cells[i] * 230 * 1.12f)) != cells[i] * 230) short_ok = false;
        check("learning snap: short corridors snap right", short_ok);
        check("learning snap: has learned about 1.12", cs.scale() > 1.10f && cs.scale() < 1.13f && cs.samples() == 5);
        check("learning snap: then gets a 9-cell corridor right", cs.snap((int)(9 * 230 * 1.12f)) == 9 * 230);
        check("plain snap: gets the same 9-cell corridor wrong", snapToCells((int)(9 * 230 * 1.12f), 230) == 10 * 230);

        CellSnapper off(0);
        check("learning snap: off when cell is 0", off.snap(777) == 777);
    }

    // S(0,0) - A(1000,0) - B(1000,1000) - E(2000,1000)
    MazeGraph g;
    int s = g.addNode(NodeType::Start, 0, 0);
    int a = g.addNode(NodeType::Normal, 1000, 0);
    int b = g.addNode(NodeType::Normal, 1000, 1000);
    int e = g.addNode(NodeType::End, 2000, 1000);
    g.addEdge(s, a, 1000);
    g.addEdge(a, b, 1000);
    g.addEdge(b, e, 1000);

    {
        OdomParams op;
        op.scale_err = 0.05;
        TimedWalker w(g, s, dryRunModel());
        w.useOdometry(op);
        check("measured: go() returns 1050 for 1000 mm at +5%", w.go(0) == 1050);
        check("measured: but the robot really drove 1000", w.totalMm() == 1000);
        check("measured: and the clock runs on the true distance", w.elapsedMs() == 2300);
    }
    {
        OdomParams op;
        op.fixed_mm = 30;
        op.seed = 4;
        TimedWalker w(g, s, dryRunModel());
        w.useOdometry(op);
        const int m = w.go(0);
        check("fixed error: within 30 mm of the truth", m >= 970 && m <= 1030);
    }
    {
        // 2%/min sag: after the first 2.3 s the scale is 1.0008, after 60 s it would be 1.02
        OdomParams op;
        op.sag_per_min = 0.6;
        TimedWalker w(g, s, dryRunModel());
        w.useOdometry(op);
        const int first = w.go(0);
        w.go(1);
        const int third = w.go(1);
        check("sag: later corridors of the same length measure longer", third > first);
        check("sag: first corridor already slightly long", first == 1023);
    }
    {
        OdomParams op;
        op.scale_err = 0.08;
        op.noise = 0.02;
        op.snap_mm = 250;
        op.seed = 9;
        TimedWalker w(g, s, dryRunModel());
        w.useOdometry(op);
        const int m = w.go(0);
        check("snap: 1000 mm at +8% snaps to 4 cells of 250", m == 1000);
        check("snap: position is exact after snapping", w.xMm() == 1000 && w.yMm() == 0);
    }

    ExploreConfig prune;
    prune.order = Frontier::Nearest;
    prune.prune = true;
    prune.manhattan = true;
    ExploreConfig full;
    full.order = Frontier::Nearest;

    {
        // a decent time-based robot: 4% speed error, 2% noise, 15 mm start/stop jitter
        const Tally raw = runMazes(prune, 0.04, 0.02, 15, 0, false, 25);
        const Tally plain = runMazes(prune, 0.04, 0.02, 15, 230, false, 25);
        const Tally learn = runMazes(prune, 0.04, 0.02, 15, 230, true, 25);
        std::printf("  (4%%/2%%/15mm, 25 mazes, shortest: none %d, plain snap %d, learning snap %d)\n",
                    raw.shortest, plain.shortest, learn.shortest);
        check("moderate error + learning snap: shortest route on all 25, never lost", learn.shortest == 25 && learn.lost == 0);
        check("moderate error: learning snap at least as good as no snap and plain snap",
              learn.shortest >= raw.shortest && learn.shortest >= plain.shortest);
        const Tally exact = runMazes(full, 0.04, 0.02, 15, 230, true, 25);
        check("moderate error + learning snap + full mapping: map matches the maze node for node", exact.exact_map == 25);
    }
    {
        // a poor one: 10% speed error, 5% noise, 30 mm jitter
        const Tally raw = runMazes(prune, 0.10, 0.05, 30, 0, false, 25);
        const Tally plain = runMazes(prune, 0.10, 0.05, 30, 230, false, 25);
        const Tally learn = runMazes(prune, 0.10, 0.05, 30, 230, true, 25);
        std::printf("  (10%%/5%%/30mm, 25 mazes, shortest: none %d, plain snap %d, learning snap %d)\n",
                    raw.shortest, plain.shortest, learn.shortest);
        check("large error: plain snapping is worse than no snapping (cells slip on long corridors)", plain.shortest < raw.shortest);
        check("large error: learning snap beats no snapping", learn.shortest > raw.shortest);
        check("large error: learning snap still finds the shortest route in at least 22 of 25", learn.shortest >= 22);
    }

    {
        GridMaze m;
        MazeGraph truth;
        int st, en;
        generateGrid(m, 10, 10, 3, 7);
        buildGraph(m, 230, truth, st, en);
        ScoreBreakdown x = playAttempt(truth, st, en, prune, timeBased(0.05, 0.03, 20, 0.02, 230, true, 3));
        ScoreBreakdown y = playAttempt(truth, st, en, prune, timeBased(0.05, 0.03, 20, 0.02, 230, true, 3));
        check("deterministic: same odometry seed, same attempt",
              x.total == y.total && x.walked_mm == y.walked_mm && x.known_nodes == y.known_nodes);
    }

    return failures;
}
