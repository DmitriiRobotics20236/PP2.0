package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
public class MainShoot {
    public static double kP = 0.0009;
    public static double kS = 0.008;
    public static double kV = 0.000544;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;
    public static double READY_TOLERANCE_RPM = 80;

    public static double SERVO_STEP = 0.015;
    public static double servoPosition = 0.72;

    private TelemetryManager panelsTelemetry;

    private DcMotorEx motor;
    private Servo axonServo;
    private static final double TICKS_PER_REV = 28.0;
    private static final double GEAR_RATIO = 87.0 / 43.0;

    private final ElapsedTime timer = new ElapsedTime();

    private double currentTargetRPM = 0;
    private double requestedRPM = 0;

    private double rpm = 0;
    private double output = 0;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    public void init(HardwareMap hardwareMap) {

        motor = hardwareMap.get(DcMotorEx.class, "motor1");
        axonServo = hardwareMap.get(Servo.class, "servo1");

        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        axonServo.setPosition(servoPosition);

        timer.reset();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    public void update(
            double requestedRPM,
            Telemetry telemetry,
            com.qualcomm.robotcore.hardware.Gamepad gamepad
    ) {

        this.requestedRPM = Range.clip(requestedRPM, 0, MAX_RPM);

        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (currentTargetRPM < this.requestedRPM) {

            currentTargetRPM = Math.min(
                    this.requestedRPM,
                    currentTargetRPM + maxChange
            );

        } else {

            currentTargetRPM = Math.max(
                    this.requestedRPM,
                    currentTargetRPM - maxChange
            );
        }

        double currentVelocityTicks = Math.abs(motor.getVelocity());

        double targetVelocityTicks =
                currentTargetRPM
                        * GEAR_RATIO
                        * TICKS_PER_REV / 60.0;

        double error = targetVelocityTicks - currentVelocityTicks;

        output = kS * Math.signum(targetVelocityTicks)
                + kV * targetVelocityTicks
                + kP * error;

        output = Range.clip(output, 0.0, 1.0);

        if (currentTargetRPM < 5) {

            output = 0;
            currentTargetRPM = 0;
        }

        motor.setPower(output);

        boolean dpadUp = gamepad.dpad_up;
        boolean dpadDown = gamepad.dpad_down;

        if (dpadUp && !previousDpadUp) {
            servoPosition += SERVO_STEP;
        }

        if (dpadDown && !previousDpadDown) {
            servoPosition -= SERVO_STEP;
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;

        servoPosition = Range.clip(servoPosition, 0.0, 1.0);

        axonServo.setPosition(servoPosition);

        rpm = Math.abs(
                motor.getVelocity() * 60.0
                        / (TICKS_PER_REV * GEAR_RATIO)
        );

        boolean ready = currentTargetRPM > 50
                && Math.abs(rpm - currentTargetRPM)
                <= READY_TOLERANCE_RPM;

        panelsTelemetry.debug("Requested RPM " + this.requestedRPM);
        panelsTelemetry.debug("Target RPM " + currentTargetRPM);
        panelsTelemetry.debug("Flywheel RPM " + rpm);

        panelsTelemetry.debug("Error " + (currentTargetRPM - rpm));
        panelsTelemetry.debug("Power " + output);

        panelsTelemetry.debug("Ready " + ready);

        panelsTelemetry.debug("Servo " + servoPosition);

        panelsTelemetry.debug("kP " + kP);
        panelsTelemetry.debug("kS " + kS);
        panelsTelemetry.debug("kV " + kV);

        panelsTelemetry.debug(
                "Motor Current " + motor.getCurrent(CurrentUnit.AMPS)
        );

        panelsTelemetry.debug(
                "Motor Position " + motor.getCurrentPosition()
        );

        panelsTelemetry.update(telemetry);
    }

    public void stop() {

        if (motor != null) {
            motor.setPower(0);
        }

        currentTargetRPM = 0;
        requestedRPM = 0;
        output = 0;
    }

    public double getCurrentTargetRPM() {
        return currentTargetRPM;
    }

    public double getRpm() {
        return rpm;
    }

    public boolean isReady() {

        return currentTargetRPM > 50
                && Math.abs(rpm - currentTargetRPM)
                <= READY_TOLERANCE_RPM;
    }
}
