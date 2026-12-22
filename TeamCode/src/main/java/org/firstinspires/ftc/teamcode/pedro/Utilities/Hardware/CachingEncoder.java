package org.firstinspires.ftc.teamcode.pedro.Utilities.Hardware;
import com.qualcomm.robotcore.hardware.DcMotorEx;
public class CachingEncoder {
    private final DcMotorEx motor;
    private double ticksPerRev;
    public CachingEncoder(DcMotorEx motor, double ticksPerRev) {
        this.motor=motor; this.ticksPerRev=ticksPerRev;
    }
    public void setTicksPerRev(double v) { if (v > 0) ticksPerRev=v; }
    public double getRPM() { return motor.getVelocity() * 60.0 / ticksPerRev; }
}
