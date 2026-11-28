// sweep: how much odometry error can the maze brain take?
//
//   sweep                         default table, prune-grid, 200 mazes per cell
//   sweep --robot robot_time.cfg  also score the odometry numbers in that file
//   sweep --strategy nearest-full --seeds 100 --size 8 8

#include <cstdio>
#include "args.h"
#include "batch.h"

static const char* const kOptions[] = {
    "--seeds", "--size", "--loops", "--cell", "--robot", "--strategy", "--noise", "--fixed", "--scale", "--help"
};

struct Cell{ double shortest = 0, lost = 0, score = 0; };

static Cell runOne(const BatchParams& p, const Strategy& s, const OdomParams& op, int merge_mm){
    static GridMaze maze;
    static MazeGraph truth;
    Cell c;
    int n = 0;
    for(int i=0;i<p.seeds;i++){
        const unsigned int seed = (unsigned int)(p.first_seed + i);
        int st, en;
        if(!generateGrid(maze, p.width, p.height, p.loops, seed) || !buildGraph(maze, p.cell_mm, truth, st, en)) continue;
        AttemptSetup setup = p.setup;
        setup.robot.use_odometry = true;
        setup.robot.merge_mm = merge_mm;
        setup.robot.odom = op;
        setup.robot.odom.seed = seed * 7919u;
        const ScoreBreakdown sb = playStrategy(truth, st, en, s, setup);
        n++;
        if(sb.is_shortest) c.shortest++;
        if(sb.status != ExploreStatus::Ok) c.lost++;
        c.score += sb.total;
    }
    if(n > 0){ c.shortest = 100 * c.shortest / n; c.lost = 100 * c.lost / n; c.score /= n; }
    return c;
}

static void usage(){
    std::printf(
        "sweep: shortest-route rate vs odometry error, with and without grid snapping\n\n"
        "  --seeds N         mazes per table cell (default 200)\n"
        "  --size W H        cells (default 10 10)\n"
        "  --loops K         extra openings (default 3)\n"
        "  --cell MM         cell size (default 230)\n"
        "  --strategy NAME   default prune-grid\n"
        "  --noise F         random error per move for table 1 (default 0.02)\n"
        "  --scale F         speed error for table 2 (default 0.05)\n"
        "  --fixed MM        start/stop jitter per corridor (default 15)\n"
        "  --robot FILE      also evaluate the odometry numbers in this file\n");
}

static void row(const BatchParams& p, const Strategy& s, double scale, double noise, double fixed, double shown){
    OdomParams op;
    op.scale_err = scale;
    op.noise = noise;
    op.fixed_mm = fixed;
    op.sag_per_min = 0.01;
    op.snap_mm = 0;
    const Cell a = runOne(p, s, op, p.setup.robot.merge_mm);
    op.snap_mm = p.cell_mm;
    op.snap_learn = false;
    const Cell b = runOne(p, s, op, p.setup.robot.merge_mm);
    op.snap_learn = true;
    const Cell c = runOne(p, s, op, p.setup.robot.merge_mm);
    std::printf("   %4.0f%%      | %5.1f   %5.1f    | %5.1f   %5.1f    | %5.1f   %5.1f\n",
                shown * 100, a.shortest, a.lost, b.shortest, b.lost, c.shortest, c.lost);
}

static void header(const char* what){
    std::printf("%-13s |   no snapping    |   plain snap     |  learning snap\n", what);
    std::printf("              | short%%   lost%%   | short%%   lost%%   | short%%   lost%%\n");
}

int main(int argc, char** argv){
    Args args(argc, argv);
    if(args.has("--help")){ usage(); return 0; }
    if(!args.onlyKnown(kOptions, sizeof kOptions / sizeof kOptions[0])){ usage(); return 2; }

    BatchParams p;
    p.seeds = args.intAfter("--seeds", 200);
    p.width = args.intAfter("--size", 10, 1);
    p.height = args.intAfter("--size", 10, 2);
    p.loops = args.intAfter("--loops", 3);
    p.cell_mm = args.intAfter("--cell", 230);
    const double noise = args.doubleAfter("--noise", 0.02);
    const double scale = args.doubleAfter("--scale", 0.05);
    const double fixed = args.doubleAfter("--fixed", 15);

    const char* robot_file = args.strAfter("--robot", nullptr);
    if(robot_file){
        const int rc = loadRobotConfig(robot_file, p.setup.robot);
        if(rc != 0){ std::fprintf(stderr, "%s: %s\n", robot_file, rc == -1 ? "cannot open" : "bad value or line"); return 2; }
    }

    Strategy all[MAX_STRATEGIES];
    const int n = builtinStrategies(all, p.setup.robot.dry, p.setup.rules.dry_limit_s * 1000, 20000);
    const Strategy* s = findStrategy(all, n, args.strAfter("--strategy", "prune-grid"));
    if(!s){ std::fprintf(stderr, "unknown strategy\n"); return 2; }

    std::printf("strategy %s, %d mazes %dx%d per cell, cell %d mm, jitter %.0f mm, sag 1%%/min\n\n",
                s->name, p.seeds, p.width, p.height, p.cell_mm, fixed);

    std::printf("table 1: systematic speed error (random noise fixed at %.0f%%)\n", noise * 100);
    header("speed error");
    const double errors[] = {0.0, 0.02, 0.05, 0.08, 0.12, 0.20};
    for(double e : errors) row(p, *s, e, noise, fixed, e);

    std::printf("\ntable 2: random error per corridor (speed error fixed at %.0f%%)\n", scale * 100);
    header("random noise");
    const double noises[] = {0.0, 0.01, 0.02, 0.04, 0.06, 0.10};
    for(double nz : noises) row(p, *s, scale, nz, fixed, nz);

    if(robot_file){
        const OdomParams& op = p.setup.robot.odom;
        const Cell c = runOne(p, *s, op, p.setup.robot.merge_mm);
        std::printf("\nyour numbers (%s): speed error %.1f%%, noise %.1f%%, jitter %.0f mm, sag %.1f%%/min, snap %d mm%s\n",
                    robot_file, op.scale_err * 100, op.noise * 100, op.fixed_mm, op.sag_per_min * 100, op.snap_mm,
                    op.snap_mm > 0 ? (op.snap_learn ? " (learning)" : " (plain)") : "");
        std::printf("  shortest route %.1f%%, lost %.1f%%, mean score %.1f\n", c.shortest, c.lost, c.score);
    }

    std::printf("\nshort%% = Actual Run drove a shortest route; lost%% = map broke during the Dry Run.\n"
                "A uniform speed error alone does not break an unsnapped map (every corridor is off by the\n"
                "same factor, loops still close); random error does. Snapping fixes random error, and\n"
                "learning snap also keeps up with a systematic one.\n");
    return 0;
}
