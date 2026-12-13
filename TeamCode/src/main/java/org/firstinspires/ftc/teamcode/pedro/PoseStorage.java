package org.firstinspires.ftc.teamcode.pedro;

import android.content.Context;
import android.content.SharedPreferences;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Persists the robot's last known Pedro Pose across Autonomous -> TeleOp transitions.
 */
public final class PoseStorage {
    private static final String PREFS_NAME = "alphacosmos_pose_storage";
    private static final String KEY_X = "pose_x";
    private static final String KEY_Y = "pose_y";
    private static final String KEY_HEADING = "pose_heading_rad";
    private static final String KEY_TIMESTAMP_MS = "pose_timestamp_ms";
    private static final long MAX_AGE_MS = 10 * 60 * 1000L; // 10 minutes

    private static volatile Pose cachedPose = null;
    private static volatile long cachedTimestampMs = 0L;

    private PoseStorage() {}

    public static void saveLastPose(HardwareMap hardwareMap, Pose pose) {
        if (pose == null) {
            return;
        }
        double x = pose.x();
        double y = pose.y();
        double heading = pose.heading();
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            return;
        }

        long now = System.currentTimeMillis();
        cachedPose = new Pose(x, y, heading);
        cachedTimestampMs = now;

        if (hardwareMap != null && hardwareMap.appContext != null) {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
            prefs.edit()
                    .putString(KEY_X, Double.toString(x))
                    .putString(KEY_Y, Double.toString(y))
                    .putString(KEY_HEADING, Double.toString(heading))
                    .putLong(KEY_TIMESTAMP_MS, now)
                    .apply();
        }
    }

    public static Pose loadLastPose(HardwareMap hardwareMap) {
        long now = System.currentTimeMillis();
        if (cachedPose != null && (now - cachedTimestampMs) <= MAX_AGE_MS) {
            return cachedPose;
        }

        if (hardwareMap == null || hardwareMap.appContext == null) {
            return null;
        }

        SharedPreferences prefs = hardwareMap.appContext
                .getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        long savedAt = prefs.getLong(KEY_TIMESTAMP_MS, 0L);
        if (savedAt <= 0L || (now - savedAt) > MAX_AGE_MS) {
            return null;
        }

        try {
            double x = Double.parseDouble(prefs.getString(KEY_X, ""));
            double y = Double.parseDouble(prefs.getString(KEY_Y, ""));
            double heading = Double.parseDouble(prefs.getString(KEY_HEADING, ""));
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
                return null;
            }
            Pose loaded = new Pose(x, y, heading);
            cachedPose = loaded;
            cachedTimestampMs = savedAt;
            return loaded;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    public static void clearLastPose(HardwareMap hardwareMap) {
        cachedPose = null;
        cachedTimestampMs = 0L;
        if (hardwareMap != null && hardwareMap.appContext != null) {
            SharedPreferences prefs = hardwareMap.appContext
                    .getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
            prefs.edit().clear().apply();
        }
    }
}
