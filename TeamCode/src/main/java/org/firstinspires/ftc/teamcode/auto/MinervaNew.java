package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Mechanism.AlphaFlywheelFusionController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Minerva New")
public class MinervaNew extends OpMode {
    DcMotor intakeM, intake1;
    DcMotorEx ShootMotor1, ShootMotor2;
    Servo ramp, ramp1, gate;
    Servo turret1, turret2;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private VoltageSensor batteryVoltageSensor;
    private final AlphaFlywheelFusionController fusionController = new AlphaFlywheelFusionController();
    private double flywheelTargetVelocity = 0.0;

    // =====================================================================
    // TURRET (auto-aim runs the WHOLE autonomous)
    // =====================================================================
    private static final double HIVE1_X = 87.68; // red 56.32
    private static final double HIVE1_Y = 75.8;
    private static final double TURRET_TRIM_HIVE1_DEG = 12.0;

    private static final double HIVE2_X = 86.81; // red 57.84-------
    private static final double HIVE2_Y = 52.71;
    private static final double TURRET_TRIM_HIVE2_DEG = -16;
    private static final double AUTO_TURRET_OFFSET_DEG = -4.0;

    private static final double HIVE_SPLIT_Y = 70.5; // robot Y below -> Hive 2

    // Turret pivot relative to the Pedro pose point (+X forward, +Y left)
    private static final double TURRET_OFFSET_X = 9.5;
    private static final double TURRET_OFFSET_Y = -9.3;

    // Servo calibration (position-to-degree.csv)
    private static final double MIN_ANGLE = -230.0;
    private static final double MAX_ANGLE = 125.0;

    private boolean turretAutoAim = true; // ON for the whole auto
    private boolean useHive2 = false;
    private double turretTargetDeg = 0.0; // used when auto-aim is OFF
    private double lastSentServoPosition = Double.NaN;

    // Shooting
    private static final double SHOOT_VELOCITY = 1500;
    private static final double HIVE1_VELOCITY_BOOST = 0.0;
    private static final double HIVE2_VELOCITY_BOOST = 0.0;

    // =====================================================================
    // POSES AND PATHS
    // =====================================================================
    private final Pose start = poseFactory.of(39.72, 6.8881, 90);
    private final Pose path1 = poseFactory.of(30.8762, 57.2438, 90);
    private final Pose point2Start = poseFactory.of(30.8762, 57.2438, 90);
    private final Pose point2 = poseFactory.of(52.7394, 6.3981, 90);
    private final Pose point3Start = poseFactory.of(52.7394, 6.3981, 90);
    private final Pose point3 = poseFactory.of(5.6906, 10.6431, 90);
    private final Pose point4Start = poseFactory.of(5.6906, 10.6431, 90);
    private final Pose point4 = poseFactory.of(26.0312, 6.9288, 90);
    private final Pose point5Start = poseFactory.of(26.0312, 6.9288, 90);
    private final Pose point5 = poseFactory.of(10.2962, 93.4137, 90);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    // =====================================================================
    // COMMANDS
    // =====================================================================

    // ---- Turret ----
    private Command turretAimOn() {
        return instant(() -> turretAutoAim = true);
    }

    private Command turretAimOff() {
        return instant(() -> turretAutoAim = false);
    }

    private Command turretTo(double angleDeg) {
        return instant(() -> {
            turretAutoAim = false;
            turretTargetDeg = angleDeg;
        });
    }

    // ---- Flywheels (Fusion Controller: kS + kV + kP + Bang-Bang) ----
    private Command flywheelsOn(double velocity) {
        return instant(() -> flywheelTargetVelocity = velocity);
    }

    private Command flywheelsOff() {
        return instant(() -> {
            flywheelTargetVelocity = 0.0;
            fusionController.reset();
            ShootMotor1.setPower(0);
            ShootMotor2.setPower(0);
        });
    }

    /** Finishes when the flywheel is near the target velocity. */
    private Command flywheelsAtSpeed(double velocity) {
        return waitUntil(() -> {
            double avgVel = (ShootMotor1.getVelocity() + ShootMotor2.getVelocity()) * 0.5;
            double hiveBoost = useHive2 ? HIVE2_VELOCITY_BOOST : HIVE1_VELOCITY_BOOST;
            return Math.abs(avgVel - (velocity + hiveBoost)) < 40;
        });
    }

    // ---- Intake / gate ----
    private Command intakeOn() {
        return instant(() -> {
            intakeM.setPower(1);
            intake1.setPower(1);
        });
    }

    private Command intakeOff() {
        return instant(() -> {
            intakeM.setPower(0);
            intake1.setPower(0);
        });
    }

    private Command OpenGate() {
        return instant(() -> gate.setPosition(0.14));
    }

    private Command CloseGate() {
        return instant(() -> gate.setPosition(0.44));
    }

    private Command RampDown() {
        return instant(() -> ramp.setPosition(0));
    }

    private Command RampUp() {
        return instant(() -> ramp.setPosition(0.85));
    }

    private Command shoot() {
        return sequential(
                OpenGate(),
                intakeOn(),
                waitMs(1500),
                intakeOff(),
                CloseGate());
    }

    // =====================================================================
    // AUTONOMOUS ROUTINE
    // =====================================================================
    private Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitMs(4_200),
                follow(follower, path2()),
                waitMs(3_200),
                flywheelsOn(SHOOT_VELOCITY),
                follow(follower, path3()).raceWith(waitMs(1_000)),
                waitMs(13_500),
                follow(follower, path4()),
                flywheelsAtSpeed(SHOOT_VELOCITY),
                waitMs(500),
                shoot(),
                follow(follower, path5()));
    }

    // =====================================================================
    // OPMODE
    // =====================================================================
    @Override
    public void init() {
        Scheduler.reset();
        PoseStorage.clearLastPose(hardwareMap);

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intakeM = hardwareMap.get(DcMotor.class, "intake");

        ShootMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        ShootMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        ramp = hardwareMap.get(Servo.class, "ramp");
        ramp1 = hardwareMap.get(Servo.class, "gate");
        gate = hardwareMap.get(Servo.class, "Gate");

        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeM.setPower(0);
        intake1.setPower(0);

        ShootMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        ShootMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        ShootMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ShootMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        ShootMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        ShootMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltageSensor = sensor;
            break;
        }

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
        ramp.setDirection(Servo.Direction.REVERSE);

        gate.setPosition(0.44);
        ramp.setPosition(0.85);

        turretAutoAim = true;
        updateTurret();

        telemetry.addLine("Minerva New Auto Ready (Fusion Flywheel + Turret Auto-Aim)");
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        updateTurret();
        updateFlywheel();
        Scheduler.execute();

        Pose p = follower.pose();
        telemetry.addData("X", "%.1f", p.x());
        telemetry.addData("Y", "%.1f", p.y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addData("Hive", useHive2 ? "HIVE 2" : "HIVE 1");
        telemetry.addData("Turret mode", turretAutoAim ? "AUTO-AIM" : "MANUAL");
        telemetry.addData("Turret angle", "%.1f", turretTargetDeg);
        telemetry.addData("Flywheel Target", "%.0f", flywheelTargetVelocity);
        telemetry.addData("Flywheel 1 | 2", "%.1f | %.1f",
                ShootMotor1.getVelocity(), ShootMotor2.getVelocity());
        telemetry.update();
    }

    private void updateFlywheel() {
        if (flywheelTargetVelocity <= 0.0) {
            fusionController.reset();
            ShootMotor1.setPower(0);
            ShootMotor2.setPower(0);
            return;
        }
        double voltage = (batteryVoltageSensor != null) ? batteryVoltageSensor.getVoltage() : 12.0;
        double avgVel = (ShootMotor1.getVelocity() + ShootMotor2.getVelocity()) * 0.5;
        double hiveBoost = useHive2 ? HIVE2_VELOCITY_BOOST : HIVE1_VELOCITY_BOOST;
        double effectiveTarget = Math.max(0.0, flywheelTargetVelocity + hiveBoost);
        double power = fusionController.update(effectiveTarget, avgVel, voltage);
        ShootMotor1.setPower(power);
        ShootMotor2.setPower(power);
    }

    @Override
    public void stop() {
        if (follower != null) {
            PoseStorage.saveLastPose(hardwareMap, follower.pose());
        }
        intakeM.setPower(0);
        intake1.setPower(0);
        ShootMotor1.setPower(0);
        ShootMotor2.setPower(0);
    }

    // =====================================================================
    // TURRET MATH
    // =====================================================================
    private void updateTurret() {
        Pose p = follower.pose();
        double x = p.x();
        double y = p.y();
        double headingRad = p.heading();

        useHive2 = y < HIVE_SPLIT_Y;
        double hiveX = useHive2 ? HIVE2_X : HIVE1_X;
        double hiveY = useHive2 ? HIVE2_Y : HIVE1_Y;
        double trim = (useHive2 ? TURRET_TRIM_HIVE2_DEG : TURRET_TRIM_HIVE1_DEG)
                + AUTO_TURRET_OFFSET_DEG;

        double cosH = Math.cos(headingRad);
        double sinH = Math.sin(headingRad);
        double turretX = x + TURRET_OFFSET_X * cosH - TURRET_OFFSET_Y * sinH;
        double turretY = y + TURRET_OFFSET_X * sinH + TURRET_OFFSET_Y * cosH;

        double fieldAngleToHiveDeg = Math.toDegrees(
                Math.atan2(hiveY - turretY, hiveX - turretX));
        double autoAimDeg = wrapDeg(
                Math.toDegrees(headingRad) - fieldAngleToHiveDeg + trim);

        if (turretAutoAim) {
            turretTargetDeg = chooseTurretAngle(autoAimDeg, turretTargetDeg);
        }
        turretTargetDeg = clamp(turretTargetDeg, MIN_ANGLE, MAX_ANGLE);
        applyServoPosition(angleToServo(turretTargetDeg));
    }

    private double chooseTurretAngle(double wrappedDeg, double referenceDeg) {
        double alt = wrappedDeg > 0 ? wrappedDeg - 360.0 : wrappedDeg + 360.0;
        boolean mainOk = wrappedDeg >= MIN_ANGLE && wrappedDeg <= MAX_ANGLE;
        boolean altOk = alt >= MIN_ANGLE && alt <= MAX_ANGLE;

        if (mainOk && altOk) {
            return Math.abs(wrappedDeg - referenceDeg) <= Math.abs(alt - referenceDeg)
                    ? wrappedDeg
                    : alt;
        }
        if (mainOk)
            return wrappedDeg;
        if (altOk)
            return alt;
        return clamp(wrappedDeg, MIN_ANGLE, MAX_ANGLE);
    }

    private void applyServoPosition(double pos) {
        double p = clamp(pos, 0, 1);
        if (Double.isNaN(lastSentServoPosition)
                || Math.abs(p - lastSentServoPosition) >= 1e-6) {
            turret1.setPosition(p);
            turret2.setPosition(p);
            lastSentServoPosition = p;
        }
    }

    private double angleToServo(double angleDeg) {
        double clampedDeg = clamp(angleDeg, MIN_ANGLE, MAX_ANGLE);
        double pos = 0.002823264667 * clampedDeg + 0.643900571;
        return clamp(pos, 0.0, 1.0);
    }

    private double wrapDeg(double angleDeg) {
        return ((angleDeg + 180) % 360 + 360) % 360 - 180;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
