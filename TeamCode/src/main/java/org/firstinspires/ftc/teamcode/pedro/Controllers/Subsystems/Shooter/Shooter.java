
package org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.pedro.Utilities.Hardware.CachingMotor;

@Configurable
public class Shooter implements Subsystem {

    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 87.0 / 43.0;

    public static double kP = 0.0025;
    public static double kS = 0.12;
    public static double kV = 0.000275;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;
    public static double TARGET_RPM = 2300.0;

    public static double WRITE_THRESHOLD = 0.002;

    public static double SERVO_POSITION = 0.65;
    public static double SERVO_STEP = 0.015;

    private DcMotorEx rawMotor;
    private CachingMotor motor;
    private Servo axonServo;

    private VoltageSensor voltage;
    private TelemetryManager panels;

    private double targetRPM = 0;
    private double requestedRPM = 0;
    private double measuredRPM = 0;

    private double targetVelocityTicks = 0;
    private double currentVelocityTicks = 0;

    private double power = 0;
    private double battery = 12.0;
    private double error = 0;

    private long lastTime;

    public void init(HardwareMap map) {

        rawMotor = map.get(DcMotorEx.class, "motor1");

        rawMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        rawMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rawMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        motor = new CachingMotor(rawMotor, WRITE_THRESHOLD);

        axonServo = map.get(Servo.class, "servo1");
        axonServo.setPosition(SERVO_POSITION);

        if (map.voltageSensor.iterator().hasNext()) {
            voltage = map.voltageSensor.iterator().next();
        }

        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        lastTime = System.nanoTime();
    }

    public void setTargetRPM(double rpm) {
        requestedRPM = Range.clip(rpm, 0, MAX_RPM);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return measuredRPM;
    }

    public double getPower() {
        return power;
    }

    public void setServoPosition(double position) {
        SERVO_POSITION = Range.clip(position, 0.0, 1.0);

        if (axonServo != null) {
            axonServo.setPosition(SERVO_POSITION);
        }
    }

    public void moveServo(double step) {
        setServoPosition(SERVO_POSITION + step);
    }

    public double getServoPosition() {
        return SERVO_POSITION;
    }

    @Override
    public void read() {

        currentVelocityTicks = Math.abs(rawMotor.getVelocity());

        measuredRPM = currentVelocityTicks * 60.0
                / (TICKS_PER_REV * GEAR_RATIO);

        battery = voltage != null
                ? voltage.getVoltage()
                : 12.0;
    }

    @Override
    public void update() {

        long now = System.nanoTime();

        double dt = Math.min(
                (now - lastTime) / 1_000_000_000.0,
                0.1
        );

        lastTime = now;

        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (targetRPM < requestedRPM) {
            targetRPM = Math.min(
                    requestedRPM,
                    targetRPM + maxChange
            );
        } else {
            targetRPM = Math.max(
                    requestedRPM,
                    targetRPM - maxChange
            );
        }

        targetVelocityTicks = targetRPM
                * GEAR_RATIO
                * TICKS_PER_REV / 60.0;

        error = targetVelocityTicks - currentVelocityTicks;

        power = kS * Math.signum(targetVelocityTicks)
                + kV * targetVelocityTicks
                + kP * error;

        power = Range.clip(power, 0.0, 1.0);

        if (targetRPM < 5) {
            power = 0;
            targetRPM = 0;
        }

        if (axonServo != null) {
            axonServo.setPosition(
                    Range.clip(SERVO_POSITION, 0.0, 1.0)
            );
        }
    }

    @Override
    public void write() {
        motor.setWriteThreshold(WRITE_THRESHOLD);
        motor.setPower(power);
    }

    public void stop() {

        requestedRPM = 0;
        targetRPM = 0;
        power = 0;

        if (motor != null) {
            motor.stop();
        }
    }

    public void sendPanelsTelemetry() {

        if (panels == null) return;

        panels.addData("Shooter/Requested RPM", requestedRPM);
        panels.addData("Shooter/Target RPM", targetRPM);
        panels.addData("Shooter/Current RPM", measuredRPM);
        panels.addData("Shooter/Error RPM", error);
        panels.addData("Shooter/Motor Power", power);
        panels.addData("Shooter/Battery Voltage", battery);
        panels.addData("Shooter/Servo Position", SERVO_POSITION);

        panels.update();
    }
}
