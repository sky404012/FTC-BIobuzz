package org.firstinspires.ftc.teamcode.TeleOP.manual.Tuner;

import androidx.annotation.NonNull;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "turret.t")
public class turret extends OpMode {
    private double leftGoalX;
    private double leftGoalY;
    private double rightGoalX;
    private double rightGoalY;
    private boolean goalsConfigured;

    private static final double RIGHT_SWITCH_Y = 65.0;
    private static final double LEFT_SWITCH_Y = 73.0;

    private static final double MIN_ANGLE = -225;
    private static final double MAX_ANGLE = 124;

    // {มุมคอเป็นองศา, ตำแหน่งเซอร์โว} — เรียงจากน้อยไปมากเพื่อให้ lookupServoPos() ทำงานถูกช่วง
    private static final double[][] TURRET_TABLE = {
            {-225.0, 0.000},
            {-180.0, 0.130},
            {-135.0, 0.254},
            { -90.0, 0.390},
            { -50.0, 0.500},
            { -52.0, 0.499},
            { -54.0, 0.489},
            { -56.0, 0.484},
            { -58.0, 0.474},
            { -60.0, 0.468},
            { -45.0, 0.518},
            {   0.0, 0.651},
            { 5.0, 0.499},
            {  45.0, 0.765},
            {  90.0, 0.903},
            { 124.0, 1.000}
    };

    private Follower follower;
    private Servo turretLeft;
    private Servo turretRight;

    private boolean aimRight = true;
    private boolean autoAim = false;
    private boolean lastBumperPressed = false;
    private double requiredAngle;
    private double commandedAngle;
    private boolean angleLimited;
    private double lastServoPos = 0.638;

    public void init(@NonNull HardwareMap hardwareMap) {
        turretLeft = hardwareMap.get(Servo.class, "turret1");
        turretRight = hardwareMap.get(Servo.class, "turret2");

        turretLeft.setDirection(Servo.Direction.FORWARD);
        turretRight.setDirection(Servo.Direction.FORWARD);

        double centerPos = lookupServoPos(0.0); // ได้ค่า 0.638
        turretLeft.setPosition(centerPos);
        turretRight.setPosition(centerPos);
        lastServoPos = centerPos;
    }

    @Override
    public void init() {
        init(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        // ปรับพิกัดเป้าซ้าย/ขวาให้ตรงกับสนามที่ทดสอบ
        setGoalCoordinates(84.02, 89.14, 84.19, 52.18);

        telemetry.addLine("turret.t ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();

        boolean bumperPressed = gamepad1.left_bumper;
        if (bumperPressed && !lastBumperPressed) {
            setAutoAim(!isAutoAim());
        }
        lastBumperPressed = bumperPressed;

        update(follower.pose());

        telemetry.addData("Auto Aim", autoAim ? "ON" : "OFF");
          telemetry.addData("Req Angle", "%.2f", requiredAngle);
        telemetry.addData("Cmd Angle", "%.2f", commandedAngle);
        telemetry.addData("Servo Pos", "%.3f", lastServoPos);
        telemetry.addData("Limited", angleLimited);
        telemetry.update();
    }

    public void update(Pose robotPose) {
        if (!goalsConfigured) {
            throw new IllegalStateException(
                    "Call setGoalCoordinates() before update()"
            );
        }

        // Y ระหว่าง 65–73: จำเป้าฝั่งเดิมไว้
        if (robotPose.y() < RIGHT_SWITCH_Y) {
            aimRight = true;
        } else if (robotPose.y() > LEFT_SWITCH_Y) {
            aimRight = false;
        }

        double goalX = getGoalX();
        double goalY = getGoalY();

        double targetAngle = Math.toDegrees(
                Math.atan2(
                        goalY - robotPose.y(),
                        goalX - robotPose.x()
                )
        );
        double heading = Math.toDegrees(robotPose.heading());

        requiredAngle = Math.toDegrees(
                Math.atan2(
                        Math.sin(Math.toRadians(heading - targetAngle)),
                        Math.cos(Math.toRadians(heading - targetAngle))
                )
        );

        commandedAngle = Range.clip(
                requiredAngle,
                MIN_ANGLE,
                MAX_ANGLE
        );
        angleLimited = requiredAngle < MIN_ANGLE
                || requiredAngle > MAX_ANGLE;

        // ปิด Auto Aim แล้วค้างตำแหน่งเซอร์โวล่าสุด
        if (!autoAim) return;

        double servoPos = lookupServoPos(commandedAngle);

        turretRight.setPosition(servoPos);
        turretLeft.setPosition(servoPos);
        lastServoPos = servoPos;
    }

    public void setGoalCoordinates(
            double leftX,
            double leftY,
            double rightX,
            double rightY
    ) {
        leftGoalX = leftX;
        leftGoalY = leftY;
        rightGoalX = rightX;
        rightGoalY = rightY;
        goalsConfigured = true;
    }

    public void setAutoAim(boolean enabled) {
        autoAim = enabled;
    }

    public boolean isAutoAim() {
        return autoAim;
    }

    public double getGoalX() {
        return aimRight ? rightGoalX : leftGoalX;
    }

    public double getGoalY() {
        return aimRight ? rightGoalY : leftGoalY;
    }

    public double getLastServoPos() {
        return lastServoPos;
    }

    public String getSelectedGoal() {
        return aimRight ? "RIGHT" : "LEFT";
    }

    public double getRequiredAngle() {
        return requiredAngle;
    }

    public double getCommandedAngle() {
        return commandedAngle;
    }

    public boolean isAngleLimited() {
        return angleLimited;
    }

    private double lookupServoPos(double angle) {
        if (angle <= TURRET_TABLE[0][0]) {
            return TURRET_TABLE[0][1];
        }

        for (int i = 0; i < TURRET_TABLE.length - 1; i++) {
            double[] a = TURRET_TABLE[i];
            double[] b = TURRET_TABLE[i + 1];

            if (angle <= b[0]) {
                double ratio = (angle - a[0]) / (b[0] - a[0]);
                return a[1] + ratio * (b[1] - a[1]);
            }
        }

        return TURRET_TABLE[TURRET_TABLE.length - 1][1];
    }
}