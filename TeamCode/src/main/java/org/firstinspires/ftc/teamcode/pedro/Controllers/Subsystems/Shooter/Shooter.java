package org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Shooter {

    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 87.0 / 43.0;

    public static double kP = 0.0025;
    public static double kS = 0.12;
    public static double kV = 0.000275;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;
    public static double TARGET_RPM = 2300;

    public static double WRITE_THRESHOLD = 0.002;

    public static double SERVO_POSITION = 0.65;
    public static double SERVO_STEP = 0.015;

    public static double READY_TOLERANCE = 75;

    private DcMotorEx rawMotor;
    private Servo servo;
    private VoltageSensor voltage;

    private TelemetryManager panelsTelemetry;

    private double requestedRPM = 0;
    private double targetRPM = 0;
    private double measuredRPM = 0;

    private double currentVelocityTicks = 0;
    private double targetVelocityTicks = 0;

    private double activeKP = kP;
    private double activeKV = kV;

    private double power = 0;
    private double battery = 12.0;
    private double error = 0;

    private double servoPosition = SERVO_POSITION;

    private long lastTime = 0;

    public void init(HardwareMap hardwareMap) {

        rawMotor = hardwareMap.get(DcMotorEx.class, "motor1");
        servo = hardwareMap.get(Servo.class, "servo1");

        rawMotor.setDirection(DcMotor.Direction.REVERSE);
        rawMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rawMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servo.setPosition(SERVO_POSITION);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            voltage = hardwareMap.voltageSensor.iterator().next();
        }

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        lastTime = System.nanoTime();
    }

    public void setTargetRPM(double rpm) {
        requestedRPM = Range.clip(rpm, 0, MAX_RPM);
    }

    public void setShotParameters(
            double rpm,
            double newServoPosition,
            double newKP,
            double newKV
    ) {
        requestedRPM = Range.clip(rpm, 0, MAX_RPM);

        servoPosition = Range.clip(newServoPosition, 0.0, 1.0);

        activeKP = newKP;
        activeKV = newKV;
    }

    public void setServoPosition(double position) {
        servoPosition = Range.clip(position, 0.0, 1.0);
    }

    public void moveServo(double delta) {
        setServoPosition(servoPosition + delta);
    }

    public void read() {

        currentVelocityTicks = Math.abs(rawMotor.getVelocity());

        measuredRPM = currentVelocityTicks * 60.0
                / (TICKS_PER_REV * GEAR_RATIO);

        battery = voltage != null ? voltage.getVoltage() : 12.0;
    }

    public void update() {

        long now = System.nanoTime();

        double dt = (now - lastTime) / 1_000_000_000.0;
        lastTime = now;

        dt = Range.clip(dt, 0.001, 0.1);

        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (targetRPM < requestedRPM) {
            targetRPM = Math.min(targetRPM + maxChange, requestedRPM);
        } else if (targetRPM > requestedRPM) {
            targetRPM = Math.max(targetRPM - maxChange, requestedRPM);
        }

        targetVelocityTicks = targetRPM
                * GEAR_RATIO
                * TICKS_PER_REV / 60.0;

        error = targetVelocityTicks - currentVelocityTicks;

        if (targetRPM < 5) {

            power = 0;
            targetRPM = 0;
            targetVelocityTicks = 0;

        } else {

            power = kS * Math.signum(targetVelocityTicks)
                    + activeKV * targetVelocityTicks
                    + activeKP * error;

            power = Range.clip(power, 0.0, 1.0);
        }

        servo.setPosition(servoPosition);
    }

    public void write() {
        rawMotor.setPower(power);
    }

    public void stop() {

        requestedRPM = 0;
        targetRPM = 0;
        targetVelocityTicks = 0;
        power = 0;

        rawMotor.setPower(0);
    }

    // ==============================
    // PANELS TELEMETRY
    // ==============================

    public void sendPanelsTelemetry(Telemetry telemetry) {

        panelsTelemetry.debug("========== SHOOTER ==========", "");

        panelsTelemetry.debug("Requested RPM", requestedRPM);
        panelsTelemetry.debug("Target RPM", targetRPM);
        panelsTelemetry.debug("Measured RPM", measuredRPM);

        panelsTelemetry.debug("Target Velocity Ticks", targetVelocityTicks);
        panelsTelemetry.debug("Current Velocity Ticks", currentVelocityTicks);

        panelsTelemetry.debug("Error", error);

        panelsTelemetry.debug("Power", power);
        panelsTelemetry.debug("Battery Voltage", battery);

        panelsTelemetry.debug("========== REGULATOR ==========", "");

        panelsTelemetry.debug("kP", activeKP);
        panelsTelemetry.debug("kS", kS);
        panelsTelemetry.debug("kV", activeKV);

        panelsTelemetry.debug("========== SERVO ==========", "");

        panelsTelemetry.debug("Servo Position", servoPosition);

        panelsTelemetry.debug("========== STATUS ==========", "");

        panelsTelemetry.debug("Ready", isReady());

        panelsTelemetry.update(telemetry);
    }

    // ==============================
    // GETTERS
    // ==============================

    public double getRequestedRPM() {
        return requestedRPM;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getMeasuredRPM() {
        return measuredRPM;
    }

    // Совместимость с твоим Osnova
    public double getCurrentRPM() {
        return measuredRPM;
    }

    public double getActiveKP() {
        return activeKP;
    }

    public double getActiveKV() {
        return activeKV;
    }

    public double getError() {
        return error;
    }

    public double getPower() {
        return power;
    }

    public double getBattery() {
        return battery;
    }

    public double getServoPosition() {
        return servoPosition;
    }

    public boolean isReady() {
        return requestedRPM > 0
                && Math.abs(measuredRPM - requestedRPM) <= READY_TOLERANCE
                && Math.abs(targetRPM - requestedRPM) <= READY_TOLERANCE;
    }
}