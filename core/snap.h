#pragma once

// In a grid maze every corridor is a whole number of cells, so a measured
// length that is off by less than half a cell can be made exact. This is
// what keeps cheap time-based odometry from drifting. cell_mm <= 0 = off.
inline int snapToCells(int measured_mm, int cell_mm){
    if(cell_mm <= 0) return measured_mm;
    int cells = (measured_mm + cell_mm / 2) / cell_mm;
    if(cells < 1) cells = 1;
    return cells * cell_mm;
}

// how far the measurement was from the nearest whole cell, 0..cell/2
inline int snapError(int measured_mm, int cell_mm){
    if(cell_mm <= 0) return 0;
    const int d = measured_mm - snapToCells(measured_mm, cell_mm);
    return d < 0 ? -d : d;
}

// Snapping that learns the robot's own speed error while it drives. Every
// corridor that lands close to a whole number of cells shows how far off
// the speed calibration (or the sagging battery) is; that ratio is taken
// out of the next measurement before snapping. Plain snapping breaks on
// long corridors once the error passes half a cell; this keeps up as long
// as the error drifts slowly.
class CellSnapper{
    private:
        int cell_;
        float scale_ = 1.0f;      // measured / true
        int learned_ = 0;

    public:
        explicit CellSnapper(int cell_mm = 0) : cell_(cell_mm) {}

        void reset(int cell_mm){ cell_ = cell_mm; scale_ = 1.0f; learned_ = 0; }
        float scale() const { return scale_; }
        int samples() const { return learned_; }

        int snap(int measured_mm){
            if(cell_ <= 0) return measured_mm;
            const float corrected = measured_mm / scale_;
            int cells = (int)(corrected / cell_ + 0.5f);
            if(cells < 1) cells = 1;
            const float off = corrected - cells * cell_;
            if(off < cell_ / 4.0f && off > -cell_ / 4.0f){   // only learn from confident snaps
                const float ratio = (float)measured_mm / (cells * cell_);
                const float a = learned_ < 4 ? 0.5f : 0.25f;
                scale_ += (ratio - scale_) * a;
                learned_++;
            }
            return cells * cell_;
        }
};
