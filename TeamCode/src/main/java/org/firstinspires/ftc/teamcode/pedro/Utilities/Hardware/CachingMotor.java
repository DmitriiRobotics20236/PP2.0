package org.firstinspires.ftc.teamcode.pedro.Utilities.Hardware;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
public class CachingMotor {
    private final DcMotorEx motor;
    private double last=Double.NaN, threshold;
    public CachingMotor(DcMotorEx motor, double threshold) {
        this.motor=motor; this.threshold=threshold;
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }
    public void setWriteThreshold(double v) { threshold=Math.max(0, v); }
    public void setPower(double p) {
        p=Math.max(0, Math.min(1, p));
        if (Double.isNaN(last) || Math.abs(p-last)>=threshold) {
            motor.setPower(p); last=p;
        }
    }
    public void stop() { motor.setPower(0); last=0; }
}
