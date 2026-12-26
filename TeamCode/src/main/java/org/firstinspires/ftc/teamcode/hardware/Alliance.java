package org.firstinspires.ftc.teamcode.hardware;

/**
 * Alliance-specific field targets (in inches, Pedro/Pinpoint field coordinates).
 * Currently both point to (0, 0) for initial Aim testing — update to actual
 * Red/Blue hive coordinates once field coordinates are set.
 */
public enum Alliance {
    RED(0.0, 0.0),
    BLUE(0.0, 0.0);

    public final double hiveX;
    public final double hiveY;

    Alliance(double hiveX, double hiveY) {
        this.hiveX = hiveX;
        this.hiveY = hiveY;
    }
}
