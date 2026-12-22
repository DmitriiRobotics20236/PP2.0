package org.firstinspires.ftc.teamcode.pedro.Utilities.Control;
public class LowPassFilter {
    private double alpha, value;
    private boolean initialized;
    public LowPassFilter(double alpha) { setAlpha(alpha); }
    public void setAlpha(double a) { alpha = Math.max(0, Math.min(1, a)); }
    public double update(double input) {
        if (!initialized) { value = input; initialized = true; }
        else value += alpha * (input - value);
        return value;
    }
    public void reset(double initial) { value = initial; initialized = true; }
}
