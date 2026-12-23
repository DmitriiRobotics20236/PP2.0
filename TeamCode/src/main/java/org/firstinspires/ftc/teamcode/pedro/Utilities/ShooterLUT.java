package org.firstinspires.ftc.teamcode.pedro.Utilities;

import java.util.ArrayList;
import java.util.List;

public class ShooterLUT {

    private static class CalibrationPoint {
        double distance;
        double velocity;
        double servoPosition;
        double kP;
        double kV;

        CalibrationPoint(
                double distance,
                double velocity,
                double servoPosition,
                double kP,
                double kV
        ) {
            this.distance = distance;
            this.velocity = velocity;
            this.servoPosition = servoPosition;
            this.kP = kP;
            this.kV = kV;
        }
    }

    private final List<CalibrationPoint> table = new ArrayList<>();

    public ShooterLUT() {
        // Дистанция в метрах.
        // RPM, положение сервы 0..1, kP, kV.

        add(0.6, 1500, 0.65, 0.0012, 0.000350);
        add(1.4, 1750, 0.65, 0.0012, 0.000325);
        add(2.0, 1850, 0.65, 0.0015, 0.000325);
    }

    private void add(
            double distance,
            double velocity,
            double servoPosition,
            double kP,
            double kV
    ) {
        table.add(new CalibrationPoint(
                distance,
                velocity,
                servoPosition,
                kP,
                kV
        ));
    }

    public ShotParams getParams(double distance) {

        if (table.isEmpty()) {
            return null;
        }

        CalibrationPoint first = table.get(0);
        CalibrationPoint last = table.get(table.size() - 1);

        if (distance <= first.distance) {
            return convert(first);
        }

        if (distance >= last.distance) {
            return convert(last);
        }

        for (int i = 0; i < table.size() - 1; i++) {

            CalibrationPoint a = table.get(i);
            CalibrationPoint b = table.get(i + 1);

            if (distance >= a.distance && distance <= b.distance) {

                double t = (distance - a.distance)
                        / (b.distance - a.distance);

                return new ShotParams(
                        interpolate(a.velocity, b.velocity, t),
                        interpolate(a.servoPosition, b.servoPosition, t),
                        interpolate(a.kP, b.kP, t),
                        interpolate(a.kV, b.kV, t)
                );
            }
        }

        return null;
    }

    private double interpolate(double a, double b, double t) {
        return a + (b - a) * t;
    }

    private ShotParams convert(CalibrationPoint point) {
        return new ShotParams(
                point.velocity,
                point.servoPosition,
                point.kP,
                point.kV
        );
    }

    public static class ShotParams {
        public final double velocity;
        public final double servoPosition;
        public final double kP;
        public final double kV;

        public ShotParams(
                double velocity,
                double servoPosition,
                double kP,
                double kV
        ) {
            this.velocity = velocity;
            this.servoPosition = servoPosition;
            this.kP = kP;
            this.kV = kV;
        }
    }
}