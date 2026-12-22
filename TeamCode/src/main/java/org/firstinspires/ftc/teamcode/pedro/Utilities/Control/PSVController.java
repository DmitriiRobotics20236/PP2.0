package org.firstinspires.ftc.teamcode.pedro.Utilities.Control;
public class PSVController {
    private double kP, kS, kV;
    public PSVController(double p, double s, double v) { setCoefficients(p, s, v); }
    public void setCoefficients(double p, double s, double v) { kP=p; kS=s; kV=v; }
    public double calculate(double target, double current, double voltage) {
        if (target <= 0) return 0;
        double out = kS + kV * target + kP * (target - current);
        if (voltage > 1) out *= 12.0 / voltage;
        return Math.max(0, Math.min(1, out));
    }
}
