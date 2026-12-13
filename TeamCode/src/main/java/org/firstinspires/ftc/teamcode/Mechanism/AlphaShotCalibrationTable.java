package org.firstinspires.ftc.teamcode.Mechanism;

/**
 * Distance -> Flywheel Velocity calibration table for Alpha Cosmos (no hood
 * servo).
 * Update the (distanceInches, velocityTicksPerSec) points after testing on the
 * field.
 */
public final class AlphaShotCalibrationTable {

    // Sorted by distance ascending: { distance_in, velocity_ticks_per_sec }
    private static final double[][] CALIBRATION_POINTS = {
            { 26.2, 1360.0 },
            { 34.0, 1400.0 },
            { 35.0, 1420.0 },
            { 41.9, 1430.0 },
            { 54.7, 1520.0 }
    };

    private AlphaShotCalibrationTable() {
    }

    public static double getVelocity(double distanceInches) {
        if (distanceInches <= CALIBRATION_POINTS[0][0]) {
            return CALIBRATION_POINTS[0][1];
        }
        int last = CALIBRATION_POINTS.length - 1;
        if (distanceInches >= CALIBRATION_POINTS[last][0]) {
            return CALIBRATION_POINTS[last][1];
        }
        for (int i = 0; i < last; i++) {
            double d0 = CALIBRATION_POINTS[i][0];
            double v0 = CALIBRATION_POINTS[i][1];
            double d1 = CALIBRATION_POINTS[i + 1][0];
            double v1 = CALIBRATION_POINTS[i + 1][1];
            if (distanceInches >= d0 && distanceInches <= d1) {
                double t = (distanceInches - d0) / (d1 - d0);
                return v0 + t * (v1 - v0);
            }
        }
        return CALIBRATION_POINTS[last][1];
    }
}
