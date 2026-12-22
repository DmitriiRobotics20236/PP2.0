package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TURRET {

    private final Servo servo1;
    private final Servo servo2;

    private final TelemetryManager panelsTelemetry =
            PanelsTelemetry.INSTANCE.getTelemetry();

    private final ElapsedTime panelsTimer = new ElapsedTime();

    private static final double PANELS_INTERVAL = 0.2;

    private double robotX;
    private double robotY;
    private double rawHeading;
    private double robotHeading;

    private double fieldBearing;
    private double relativeAngle;
    private double correctedAngle;

    private double targetAngle;
    private double targetPosition;

    private double distanceToTarget1;
    private double distanceToTarget2;

    private int selectedTarget = 1;

    private boolean manualCenter = false;

    public TURRET(HardwareMap hardwareMap) {

        servo1 = hardwareMap.get(
                Servo.class,
                TurretConfig.SERVO_1
        );

        servo2 = hardwareMap.get(
                Servo.class,
                TurretConfig.SERVO_2
        );

        servo1.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);

        center();
    }

    public void update(Pose robotPose, boolean manualCenter) {

        this.manualCenter = manualCenter;

        // Ручная фиксация
        if (manualCenter) {

            targetAngle = 0;

            targetPosition = limitServoPosition(
                    TurretConfig.MANUAL_CENTER_POSITION
            );

            applyServoPosition(targetPosition);

            return;
        }

        // Координаты робота
        robotX = robotPose.x();
        robotY = robotPose.y();

        rawHeading = robotPose.heading();
        robotHeading = Math.toDegrees(rawHeading);

        // Расстояние до первой цели
        distanceToTarget1 = Math.hypot(
                TurretConfig.TARGET_1_X - robotX,
                TurretConfig.TARGET_1_Y - robotY
        );

        // Расстояние до второй цели
        distanceToTarget2 = Math.hypot(
                TurretConfig.TARGET_2_X - robotX,
                TurretConfig.TARGET_2_Y - robotY
        );

        // Выбор ближайшей цели с гистерезисом
        if (selectedTarget == 1) {

            if (distanceToTarget2 + TurretConfig.SWITCH_MARGIN
                    < distanceToTarget1) {

                selectedTarget = 2;
            }

        } else {

            if (distanceToTarget1 + TurretConfig.SWITCH_MARGIN
                    < distanceToTarget2) {

                selectedTarget = 1;
            }
        }

        // Координаты выбранной цели
        double targetX = selectedTarget == 1
                ? TurretConfig.TARGET_1_X
                : TurretConfig.TARGET_2_X;

        double targetY = selectedTarget == 1
                ? TurretConfig.TARGET_1_Y
                : TurretConfig.TARGET_2_Y;

        // Направление на цель
        fieldBearing = Math.toDegrees(
                Math.atan2(
                        targetY - robotY,
                        targetX - robotX
                )
        );

        // Угол относительно робота
        relativeAngle = wrapAngle(
                fieldBearing - robotHeading
        );

        // Коррекция угла
        correctedAngle =
                (relativeAngle - TurretConfig.ANGLE_OFFSET)
                        * TurretConfig.ANGLE_SIGN;

        // Ограничение угла турели
        targetAngle = clamp(
                correctedAngle,
                TurretConfig.MIN_ANGLE,
                TurretConfig.MAX_ANGLE
        );

        // Перевод угла в позицию сервоприводов
        double requestedPosition =
                TurretConfig.CENTER_POSITION
                        + targetAngle / 270.0;

        // Ограничение позиции сервоприводов
        targetPosition = limitServoPosition(
                requestedPosition
        );

        // Отправка команды обоим сервоприводам
        applyServoPosition(targetPosition);
    }

    // Отправка одинаковой команды двум сервоприводам
    private void applyServoPosition(double position) {

        servo1.setPosition(position);
        servo2.setPosition(position);
    }

    // Ограничение позиции сервоприводов
    private double limitServoPosition(double position) {

        double min = Math.min(
                TurretConfig.SERVO_MIN_POSITION,
                TurretConfig.SERVO_MAX_POSITION
        );

        double max = Math.max(
                TurretConfig.SERVO_MIN_POSITION,
                TurretConfig.SERVO_MAX_POSITION
        );

        return clamp(position, min, max);
    }

    // Нормализация угла
    private double wrapAngle(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle <= -180) {
            angle += 360;
        }

        return angle;
    }

    // Ограничение значения
    private double clamp(double value, double min, double max) {

        return Math.max(min, Math.min(max, value));
    }

    // Установка турели прямо
    public void center() {

        targetAngle = 0;

        targetPosition = limitServoPosition(
                TurretConfig.CENTER_POSITION
        );

        applyServoPosition(targetPosition);
    }

    // Телеметрия
    public void telemetry(Telemetry telemetry) {

        telemetry.addData(
                "Selected Target",
                selectedTarget
        );

        telemetry.addData(
                "Distance Target 1",
                distanceToTarget1
        );

        telemetry.addData(
                "Distance Target 2",
                distanceToTarget2
        );

        telemetry.addData("Robot X", robotX);
        telemetry.addData("Robot Y", robotY);

        telemetry.addData("Robot Heading", robotHeading);

        telemetry.addData("Field Bearing", fieldBearing);
        telemetry.addData("Relative Angle", relativeAngle);
        telemetry.addData("Corrected Angle", correctedAngle);

        telemetry.addData("Final Angle", targetAngle);
        telemetry.addData("Servo Position", targetPosition);

        telemetry.addData(
                "Servo Min Limit",
                TurretConfig.SERVO_MIN_POSITION
        );

        telemetry.addData(
                "Servo Max Limit",
                TurretConfig.SERVO_MAX_POSITION
        );

        telemetry.addData("Manual Center", manualCenter);

        // Panels Debug обновляется 5 раз в секунду
//        if (panelsTimer.seconds() >= PANELS_INTERVAL) {
//
//            panelsTelemetry.debug(
//                    "Selected Target: " + selectedTarget,
//                    "Distance Target 1: " + distanceToTarget1,
//                    "Distance Target 2: " + distanceToTarget2,
//                    "Robot X: " + robotX,
//                    "Robot Y: " + robotY,
//                    "Raw Heading: " + rawHeading,
//                    "Heading Degrees: " + robotHeading,
//                    "Field Bearing: " + fieldBearing,
//                    "Relative Angle: " + relativeAngle,
//                    "Corrected Angle: " + correctedAngle,
//                    "Final Angle: " + targetAngle,
//                    "Servo Position: " + targetPosition,
//                    "Manual Center: " + manualCenter
//            );
//
//            panelsTelemetry.update(telemetry);
//
//            panelsTimer.reset();
    }

    // Остановка турели
    public void stop() {

        center();
    }
}