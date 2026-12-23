
package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class TR {

    // ===== HIVE COORDINATES =====

    public static double HIVE1_X = 58;
    public static double HIVE1_Y = 53;

    public static double HIVE2_X = 58;
    public static double HIVE2_Y = 87;

    // ===== AIMING SETTINGS =====

    public static double ANGLE_OFFSET = 15;
    public static double ANGLE_SIGN = -1.0;

    public static double SWITCH_MARGIN = 0.0;

    // ===== LINEAR X COMPENSATION =====

    // Коэффициент линейной поправки
    public static double X_COMPENSATION = 0.2;

    // Максимальное смещение точки по X
    public static double MAX_X_SHIFT = 10.0;

    // ===== PANELS =====

    private final TelemetryManager panelsTelemetry =
            PanelsTelemetry.INSTANCE.getTelemetry();

    private final ElapsedTime panelsTimer = new ElapsedTime();

    public static double PANELS_INTERVAL = 0.2;

    // ===== TELEMETRY VALUES =====

    public static double robotX;
    public static double robotY;
    public static double robotHeading;

    public static double fieldBearing;
    public static double relativeAngle;
    public static double correctedAngle;

    public static double distanceHive1;
    public static double distanceHive2;

    public static double horizontalDistanceX;
    public static double xShift;

    public static double originalTargetX;
    public static double targetXDynamic;
    public static double targetYDynamic;

    public static double currentAngle;
    public static double currentPosition;
    public static double targetPosition;

    public static int selectedHive = 1;

    private final Turret turret;

    private boolean centerMode = false;
    private boolean lastY = false;

    public TR(HardwareMap hardwareMap) {
        turret = new Turret(hardwareMap);
        panelsTimer.reset();
    }

    private double wrapAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle <= -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double calculateDistance(
            double x1,
            double y1,
            double x2,
            double y2
    ) {
        return Math.hypot(x2 - x1, y2 - y1);
    }

    // ===== HIVE SELECTION =====

    private void selectHive(Pose pose) {

        distanceHive1 = calculateDistance(
                pose.x(),
                pose.y(),
                HIVE1_X,
                HIVE1_Y
        );

        distanceHive2 = calculateDistance(
                pose.x(),
                pose.y(),
                HIVE2_X,
                HIVE2_Y
        );

        if (selectedHive == 1) {

            if (distanceHive2 + SWITCH_MARGIN < distanceHive1) {
                selectedHive = 2;
            }

        } else {

            if (distanceHive1 + SWITCH_MARGIN < distanceHive2) {
                selectedHive = 1;
            }
        }
    }

    // ===== LINEAR X COMPENSATION =====

    private double calculateDynamicTargetX(double hiveX) {

        // Горизонтальная разница между роботом и Hive
        horizontalDistanceX = robotX - hiveX;

        // Линейная зависимость смещения от расстояния по X
        xShift = horizontalDistanceX * X_COMPENSATION;

        // Ограничиваем максимальное смещение
        xShift = Math.max(
                -MAX_X_SHIFT,
                Math.min(MAX_X_SHIFT, xShift)
        );

        return hiveX + xShift;
    }

    // ===== ORIGINAL AIMING LOGIC =====

    private double calculateTargetAngle(Pose pose) {

        double targetX;
        double targetY;

        if (selectedHive == 1) {

            targetX = HIVE1_X;
            targetY = HIVE1_Y;

        } else {

            targetX = HIVE2_X;
            targetY = HIVE2_Y;
        }

        robotX = pose.x();
        robotY = pose.y();

        robotHeading = Math.toDegrees(pose.heading());

        originalTargetX = targetX;

        // Новая динамическая координата X
        targetXDynamic = calculateDynamicTargetX(targetX);

        // Y остаётся прежней
        targetYDynamic = targetY;

        // Исходная формула наведения
        fieldBearing = Math.toDegrees(
                Math.atan2(
                        targetYDynamic - robotY,
                        targetXDynamic - robotX
                )
        );

        relativeAngle = wrapAngle(
                fieldBearing - robotHeading
        );

        correctedAngle =
                (relativeAngle - ANGLE_OFFSET) * ANGLE_SIGN;

        return correctedAngle;
    }

    public void update(Pose robotPose, boolean yButton) {

        if (yButton && !lastY) {
            centerMode = !centerMode;
        }

        lastY = yButton;

        if (centerMode) {

            correctedAngle = 0.0;

        } else {

            selectHive(robotPose);
            correctedAngle = calculateTargetAngle(robotPose);
        }

        turret.setAngle(correctedAngle);
        turret.write();

        currentAngle = turret.getTargetAngle();
        currentPosition = turret.getPosition();
        targetPosition = turret.getTargetPosition();
    }

    // ===== PANELS DEBUG =====

    public void debug(Telemetry telemetry) {

        if (panelsTimer.seconds() < PANELS_INTERVAL) {
            return;
        }

        panelsTelemetry.debug(
                "========== TURRET ==========",
                "Selected Hive: " + selectedHive,
                "Center Mode: " + centerMode,

                "========== DISTANCES ==========",
                "Distance Hive 1: " + distanceHive1,
                "Distance Hive 2: " + distanceHive2,

                "========== ROBOT ==========",
                "Robot X: " + robotX,
                "Robot Y: " + robotY,
                "Robot Heading: " + robotHeading,

                "========== LINEAR X ==========",
                "Original Target X: " + originalTargetX,
                "Horizontal X Distance: " + horizontalDistanceX,
                "X Compensation: " + X_COMPENSATION,
                "X Shift: " + xShift,
                "Dynamic Target X: " + targetXDynamic,
                "Dynamic Target Y: " + targetYDynamic,

                "========== AIMING ==========",
                "Field Bearing: " + fieldBearing,
                "Relative Angle: " + relativeAngle,
                "Corrected Angle: " + correctedAngle,

                "========== SERVOS ==========",
                "Current Angle: " + currentAngle,
                "Current Position: " + currentPosition,
                "Target Position: " + targetPosition,
                "Turret Ready: " + turret.ready()
        );

        panelsTelemetry.update(telemetry);

        panelsTimer.reset();
    }

    public boolean ready() {
        return turret.ready();
    }

    public boolean isCenterMode() {
        return centerMode;
    }

    public Turret getTurret() {
        return turret;
    }

    public void stop() {
        turret.setAngle(0.0);
        turret.write();
    }
}
