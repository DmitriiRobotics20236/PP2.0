package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    public static String SERVO_1 = "STL";
    public static String SERVO_2 = "STR";

    // Первая цель
    public static double TARGET_1_X = 57.08;
    public static double TARGET_1_Y = 62.98;

    // Вторая цель
    public static double TARGET_2_X = 57.08;
    public static double TARGET_2_Y = 88.87;

    // Ограничения угла турели
    public static double MIN_ANGLE = -81;
    public static double MAX_ANGLE = 81;

    // Прямое положение турели
    public static double CENTER_POSITION = 0.5;

    // Положение при ручной фиксации
    public static double MANUAL_CENTER_POSITION = 0.5;

    // Коррекция угла
    public static double ANGLE_OFFSET = 0;
    public static double ANGLE_SIGN = 1;

    // Ограничения сервоприводов
    public static double SERVO_MIN_POSITION = 0.20;
    public static double SERVO_MAX_POSITION = 0.80;

    // Запас переключения между целями
    public static double SWITCH_MARGIN = 2.0;
}