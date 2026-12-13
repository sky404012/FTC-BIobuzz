package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class RedAuto extends OpMode {
    DcMotor intakeM, intake1;
    DcMotorEx ShootMotor1, ShootMotor2;
    Servo ramp, ramp1, gate;
    Servo turret1, turret2;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // =====================================================================
    // TURRET (auto-aim runs the WHOLE autonomous)
    // Red constants = the values from your RED TeleOp (ter2).
    // =====================================================================
    private static final double HIVE1_X = 77.48;
    private static final double HIVE1_Y = 88.08;
    private static final double TURRET_TRIM_HIVE1_DEG = 8;

    private static final double HIVE2_X = 57.84;
    private static final double HIVE2_Y = 51.82;
    private static final double TURRET_TRIM_HIVE2_DEG = 13.0;

    private static final double HIVE_SPLIT_Y = 70.5;  // robot Y below -> Hive 2

    // Turret pivot relative to the Pedro pose point (+X forward, +Y left)
    private static final double TURRET_OFFSET_X = 9.5;
    private static final double TURRET_OFFSET_Y = -9.3;

    // Servo calibration (position-to-degree.csv)
    private static final double MIN_ANGLE = -230.0;
    private static final double MAX_ANGLE = 125.0;

    private boolean turretAutoAim = true;       // ON for the whole auto
    private boolean useHive2 = false;
    private double turretTargetDeg = 0.0;       // used when auto-aim is OFF
    private double lastSentServoPosition = Double.NaN;

    // Shooting
    private static final double SHOOT_VELOCITY = 1420;


    // =====================================================================
    // POSES AND PATHS
    // These are the BLUE auto poses mirrored to red:
    //     X_red = 144 - X_blue,    heading_red = 180 - heading_blue
    // (all your headings are 90 or 270, which stay the same when mirrored).
    //
    // NOTE: the mirrored start is X = 56.44. Your red TeleOp starts at
    // X = 64.03. Set `start` to where the red robot REALLY starts.
    // =====================================================================

    private final Pose start = poseFactory.of(53.5237, 6.7619, 90);
    private final Pose point1 = poseFactory.of(15.85, 29.94, 90);
    private final Pose setting = poseFactory.of(38.03, 55.66, 270);
    private final Pose point2 = poseFactory.of(28.7, 24.41, 270);
    private final Pose point3 = poseFactory.of(28.63, 38.33, 270);
    private final Pose point4 = poseFactory.of(52.38, 145.03,270);
    private final Pose point5 = poseFactory.of(46.80, 123.412, 90);
    private final Pose point6 = poseFactory.of(46.6, 128.1, 90);
    private final Pose point7 = poseFactory.of(35.56,136.99,270);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, setting).linear(point1, setting);
    }

    public Path path3() {
        return Paths.line(setting, point2).linear(setting, point2);
    }

    public Path path4() {
        return Paths.line(point2, point3).linear(point2, point3);
    }
    public Path path5() {
        return Paths.line(point3, point2).linear(point3, point2);
    }
    public Path path6() {
        return Paths.line(point2, point4).linear(point2, point4);
    }
    public Path frontofflower() {
        return Paths.line(point4, point5).linear(point4, point5);
    }
    public Path goinflower() {
        return Paths.line(point5, point6).linear(point5, point6);
    }
    public Path outflower() {
        return Paths.line(point6, point5).linear(point6, point5);
    }
    public Path path10() {
        return Paths.line(point5, point4).linear(point5, point4);
    }
    public Path path11(){return Paths.line(point4,point7).linear(point4,point7);}








    // =====================================================================
    // COMMANDS
    // =====================================================================

    // ---- Turret ----
    /** Turn turret auto-aim ON (it is already ON from the start of auto). */
    private Command turretAimOn() {
        return instant(() -> turretAutoAim = true);
    }

    /** Turn turret auto-aim OFF and hold the last angle. */
    private Command turretAimOff() {
        return instant(() -> {
            turretAutoAim = false;
        });
    }

    /** Turn auto-aim OFF and point the turret at a fixed angle (degrees). */
    private Command turretTo(double angleDeg) {
        return instant(() -> {
            turretAutoAim = false;
            turretTargetDeg = angleDeg;
        });
    }

    // ---- Flywheels ----
    private Command flywheelsOn(double velocity) {
        return instant(() -> {
            ShootMotor1.setVelocity(velocity);
            ShootMotor2.setVelocity(velocity);
        });
    }

    private Command flywheelsOff() {
        return instant(() -> {
            ShootMotor1.setPower(0);
            ShootMotor2.setPower(0);
        });
    }

    /** Finishes when the flywheel is near the target velocity. */
    private Command flywheelsAtSpeed(double velocity) {
        return waitUntil(() -> Math.abs(ShootMotor1.getVelocity() - velocity) < 40);
    }

    // ---- Intake / gate / ramp ----
    private Command intakeOn() {
        return instant(() -> {
            intakeM.setPower(0.8);
            intake1.setPower(0.8);
        });
    }

    private Command intakeOff() {
        return instant(() -> {
            intakeM.setPower(0);
            intake1.setPower(0);
        });
    }

    private Command OpenGate() {
        return instant(() -> {
            gate.setPosition(0.14);
        });
    }

    private Command CloseGate() {
        return instant(() -> {
            gate.setPosition(0.44);
        });
    }

    private Command RampDown() {
        return instant(() -> {
            ramp.setPosition(0);
        });
    }

    private Command RampUp() {
        return instant(() -> {
            ramp.setPosition(0.85);
        });
    }

    private Command shoot() {
        return sequential(
                OpenGate(),
                intakeOn(),
                waitMs(1500),      // time to feed the balls
                intakeOff(),
                CloseGate()
        );
    }

    // =====================================================================
    // AUTONOMOUS ROUTINE (same order as your blue auto)
    // The turret needs no command here: it tracks the hive all the time.
    // =====================================================================
    private Command autoRoutine() {
        return sequential(
                flywheelsOn(SHOOT_VELOCITY),
                waitMs(1_500),
                shoot(),
                follow(follower, path1()),
                follow(follower,path2()),
                intakeOn(),
                follow(follower,path3()),
                waitMs(500),
                follow(follower,path4()),
                follow(follower,path5()),
                waitMs(500),
                follow(follower,path6()),
                waitMs(1_000),
                shoot(),
                follow(follower,frontofflower()),
                waitMs(500),
                intakeOn(),
                follow(follower,goinflower()),
                RampDown(),
                waitMs(500),
                follow(follower,outflower()),
                intakeOn(),
                follow(follower,goinflower()),
                waitMs(500),
                follow(follower,outflower()),
                follow(follower,path10()),
                RampUp(),
                waitMs(1000),
                shoot(),
                follow(follower,path11())

        );
    }

    // =====================================================================
    // OPMODE
    // =====================================================================
    @Override
    public void init() {
        Scheduler.reset();
        PoseStorage.clearLastPose(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        intakeM = hardwareMap.get(DcMotor.class, "intake");

        ShootMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        ShootMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        ramp = hardwareMap.get(Servo.class, "ramp");
        ramp1 = hardwareMap.get(Servo.class, "gate");   // same names as your TeleOp
        gate = hardwareMap.get(Servo.class, "Gate");

        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        // Same directions / flywheel setup as your blue auto
        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeM.setPower(0);
        intake1.setPower(0);

        ShootMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        ShootMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        ShootMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ShootMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidf = new PIDFCoefficients(200, 0, 0, 16.8);
        ShootMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        ShootMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
        ramp.setDirection(Servo.Direction.REVERSE);

        gate.setPosition(0.44);
        ramp.setPosition(0.85);

        // Point the turret at the hive from the start pose
        turretAutoAim = true;
        updateTurret();

        telemetry.addLine("Red auto ready. Turret auto-aim is ON.");
        telemetry.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        updateTurret();          // turret tracks the hive every loop
        Scheduler.execute();

        Pose p = follower.pose();
        telemetry.addData("X", "%.1f", p.x());
        telemetry.addData("Y", "%.1f", p.y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addData("Hive", useHive2 ? "HIVE 2" : "HIVE 1");
        telemetry.addData("Turret mode", turretAutoAim ? "AUTO-AIM" : "MANUAL");
        telemetry.addData("Turret angle", "%.1f", turretTargetDeg);
        telemetry.addData("Flywheel 1", ShootMotor1.getVelocity());
        telemetry.update();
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
    // TURRET MATH (same as your TeleOp)
    // =====================================================================
    private void updateTurret() {
        Pose p = follower.pose();
        double x = p.x();
        double y = p.y();
        double headingRad = p.heading();

        // Choose the hive from the robot's Y position
        useHive2 = y < HIVE_SPLIT_Y;
        double hiveX = useHive2 ? HIVE2_X : HIVE1_X;
        double hiveY = useHive2 ? HIVE2_Y : HIVE1_Y;
        double trim = useHive2 ? TURRET_TRIM_HIVE2_DEG : TURRET_TRIM_HIVE1_DEG;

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

    /** Picks the reachable equivalent of an angle (a or a -/+ 360). */
    private double chooseTurretAngle(double wrappedDeg, double referenceDeg) {
        double alt = wrappedDeg > 0 ? wrappedDeg - 360.0 : wrappedDeg + 360.0;
        boolean mainOk = wrappedDeg >= MIN_ANGLE && wrappedDeg <= MAX_ANGLE;
        boolean altOk = alt >= MIN_ANGLE && alt <= MAX_ANGLE;

        if (mainOk && altOk) {
            return Math.abs(wrappedDeg - referenceDeg) <= Math.abs(alt - referenceDeg)
                    ? wrappedDeg : alt;
        }
        if (mainOk) return wrappedDeg;
        if (altOk) return alt;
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
//package org.firstinspires.ftc.teamcode.auto;
//
//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.PIDFCoefficients;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.commands.Commands.waitUntil;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//@Autonomous
//public class RedAuto extends OpMode {
//    DcMotor intakeM, intake1;
//    DcMotorEx ShootMotor1, ShootMotor2;
//    Servo ramp, ramp1, gate;
//    Servo turret1, turret2;
//    private Follower follower;
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    // =====================================================================
//    // TURRET
//    // =====================================================================
//    private static final double HIVE1_X = 77.48;
//    private static final double HIVE1_Y = 88.08;
//    private static final double TURRET_TRIM_HIVE1_DEG = 8;
//
//    private static final double HIVE2_X = 57.84;
//    private static final double HIVE2_Y = 51.82;
//    private static final double TURRET_TRIM_HIVE2_DEG = 13.0;
//
//    private static final double HIVE_SPLIT_Y = 70.5;
//
//    private static final double TURRET_OFFSET_X = 9.5;
//    private static final double TURRET_OFFSET_Y = -9.3;
//
//    private static final double MIN_ANGLE = -230.0;
//    private static final double MAX_ANGLE = 125.0;
//
//    private boolean turretAutoAim = true;
//    private boolean useHive2 = false;
//    private double turretTargetDeg = 0.0;
//    private double lastSentServoPosition = Double.NaN;
//
//    private static final double SHOOT_VELOCITY = 1420;
//
//    // =====================================================================
//    // STUCK WATCHDOG SETTINGS (tune these ms values on the field)
//    // =====================================================================
//    private static final long FRONT_OF_FLOWER_TIMEOUT_MS = 2500;
//    private static final long GO_IN_FLOWER_TIMEOUT_MS = 1400;
//
//    // Set true to skip flower completely and park at point7 if frontofflower gets stuck;
//    // Set false to continue straight into goinflower from the stuck position.
//    private static final boolean SKIP_FLOWER_IF_FRONT_STUCK = false;
//
//    private enum AutoStage {
//        NONE,
//        MAIN_BEFORE_FLOWER,
//        FRONT_OF_FLOWER,
//        GO_IN_FLOWER_1,
//        BETWEEN_FLOWER_1_AND_2,
//        GO_IN_FLOWER_2,
//        FINISH_FLOWER_AND_PARK
//    }
//
//    private AutoStage currentStage = AutoStage.NONE;
//    private long stageStartMs = 0L;
//    private int recoveryCount = 0;
//
//    // =====================================================================
//    // POSES AND PATHS
//    // =====================================================================
//    private final Pose start = poseFactory.of(53.5237, 6.7619, 90);
//    private final Pose point1 = poseFactory.of(15.85, 29.94, 90);
//    private final Pose setting = poseFactory.of(38.03, 55.66, 270);
//    private final Pose point2 = poseFactory.of(28.7, 24.41, 270);
//    private final Pose point3 = poseFactory.of(28.63, 38.33, 270);
//    private final Pose point4 = poseFactory.of(52.38, 145.03, 270);
//    private final Pose point5 = poseFactory.of(46.80, 123.412, 90);
//    private final Pose point6 = poseFactory.of(46.6, 128.1, 90);
//    private final Pose point7 = poseFactory.of(35.56, 136.99, 270);
//
//    public Path path1() { return Paths.line(start, point1).linear(start, point1); }
//    public Path path2() { return Paths.line(point1, setting).linear(point1, setting); }
//    public Path path3() { return Paths.line(setting, point2).linear(setting, point2); }
//    public Path path4() { return Paths.line(point2, point3).linear(point2, point3); }
//    public Path path5() { return Paths.line(point3, point2).linear(point3, point2); }
//    public Path path6() { return Paths.line(point2, point4).linear(point2, point4); }
//    public Path frontofflower() { return Paths.line(point4, point5).linear(point4, point5); }
//    public Path goinflower() { return Paths.line(point5, point6).linear(point5, point6); }
//    public Path outflower() { return Paths.line(point6, point5).linear(point6, point5); }
//    public Path path10() { return Paths.line(point5, point4).linear(point5, point4); }
//    public Path path11() { return Paths.line(point4, point7).linear(point4, point7); }
//
//    /** Dynamic line from wherever the robot is right now to a target pose. */
//    private Path dynamicPathTo(Pose target) {
//        Pose current = follower.pose();
//        return Paths.line(current, target).linear(current, target);
//    }
//
//    // =====================================================================
//    // COMMANDS
//    // =====================================================================
//    private Command setStage(AutoStage stage) {
//        return instant(() -> {
//            currentStage = stage;
//            stageStartMs = System.currentTimeMillis();
//        });
//    }
//
//    private Command turretAimOn() { return instant(() -> turretAutoAim = true); }
//    private Command turretAimOff() { return instant(() -> turretAutoAim = false); }
//
//    private Command turretTo(double angleDeg) {
//        return instant(() -> {
//            turretAutoAim = false;
//            turretTargetDeg = angleDeg;
//        });
//    }
//
//    private Command flywheelsOn(double velocity) {
//        return instant(() -> {
//            ShootMotor1.setVelocity(velocity);
//            ShootMotor2.setVelocity(velocity);
//        });
//    }
//
//    private Command flywheelsOff() {
//        return instant(() -> {
//            ShootMotor1.setPower(0);
//            ShootMotor2.setPower(0);
//        });
//    }
//
//    private Command flywheelsAtSpeed(double velocity) {
//        return waitUntil(() -> Math.abs(ShootMotor1.getVelocity() - velocity) < 40);
//    }
//
//    private Command intakeOn() {
//        return instant(() -> {
//            intakeM.setPower(0.8);
//            intake1.setPower(0.8);
//        });
//    }
//
//    private Command intakeOff() {
//        return instant(() -> {
//            intakeM.setPower(0);
//            intake1.setPower(0);
//        });
//    }
//
//    private Command OpenGate() { return instant(() -> gate.setPosition(0.14)); }
//    private Command CloseGate() { return instant(() -> gate.setPosition(0.44)); }
//    private Command RampDown() { return instant(() -> ramp.setPosition(0)); }
//    private Command RampUp() { return instant(() -> ramp.setPosition(0.85)); }
//
//    private Command shoot() {
//        return sequential(
//                OpenGate(),
//                intakeOn(),
//                waitMs(1500),
//                intakeOff(),
//                CloseGate()
//        );
//    }
//
//    // =====================================================================
//    // SPLIT ROUTINES FOR INSTANT RECOVERY
//    // =====================================================================
//    private Command autoRoutine() {
//        return sequential(
//                setStage(AutoStage.MAIN_BEFORE_FLOWER),
//                flywheelsOn(SHOOT_VELOCITY),
//                waitMs(1_500),
//                shoot(),
//                follow(follower, path1()),
//                follow(follower, path2()),
//                intakeOn(),
//                follow(follower, path3()),
//                waitMs(500),
//                follow(follower, path4()),
//                follow(follower, path5()),
//                waitMs(500),
//                follow(follower, path6()),
//                waitMs(1_000),
//                shoot(),
//
//                // Monitored frontofflower
//                setStage(AutoStage.FRONT_OF_FLOWER),
//                follow(follower, frontofflower()),
//
//                // Normal transition into flower cycle 1
//                flowerCycle1FromCurrentPose()
//        );
//    }
//
//    private Command flowerCycle1FromCurrentPose() {
//        return sequential(
//                intakeOn(),
//                setStage(AutoStage.GO_IN_FLOWER_1),
//                follow(follower, dynamicPathTo(point6)),
//                RampDown(),
//                afterGoInFlower1()
//        );
//    }
//
//    private Command afterGoInFlower1() {
//        return sequential(
//                setStage(AutoStage.BETWEEN_FLOWER_1_AND_2),
//                waitMs(500),
//                follow(follower, dynamicPathTo(point5)),
//                intakeOn(),
//                setStage(AutoStage.GO_IN_FLOWER_2),
//                follow(follower, goinflower()),
//                afterGoInFlower2AndFinish()
//        );
//    }
//
//    private Command afterGoInFlower2AndFinish() {
//        return sequential(
//                setStage(AutoStage.FINISH_FLOWER_AND_PARK),
//                waitMs(500),
//                follow(follower, dynamicPathTo(point5)),
//                follow(follower, path10()),
//                RampUp(),
//                waitMs(1000),
//                shoot(),
//                follow(follower, path11()),
//                setStage(AutoStage.NONE)
//        );
//    }
//
//    private Command skipFlowerAndPark() {
//        return sequential(
//                setStage(AutoStage.FINISH_FLOWER_AND_PARK),
//                RampUp(),
//                intakeOff(),
//                follow(follower, dynamicPathTo(point7)),
//                setStage(AutoStage.NONE)
//        );
//    }
//
//    private void jumpTo(Command nextCommand) {
//        recoveryCount++;
//        Scheduler.reset();
//        schedule(nextCommand);
//    }
//
//    // =====================================================================
//    // OPMODE
//    // =====================================================================
//    @Override
//    public void init() {
//        Scheduler.reset();
//        currentStage = AutoStage.NONE;
//        recoveryCount = 0;
//
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//
//        intake1 = hardwareMap.get(DcMotor.class, "intake1");
//        intakeM = hardwareMap.get(DcMotor.class, "intake");
//
//        ShootMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
//        ShootMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
//
//        ramp = hardwareMap.get(Servo.class, "ramp");
//        ramp1 = hardwareMap.get(Servo.class, "gate");
//        gate = hardwareMap.get(Servo.class, "Gate");
//
//        turret1 = hardwareMap.get(Servo.class, "turret1");
//        turret2 = hardwareMap.get(Servo.class, "turret2");
//
//        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
//        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
//        intakeM.setPower(0);
//        intake1.setPower(0);
//
//        ShootMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
//        ShootMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
//        ShootMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        ShootMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        PIDFCoefficients pidf = new PIDFCoefficients(200, 0, 0, 16.8);
//        ShootMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
//        ShootMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
//
//        turret1.setDirection(Servo.Direction.FORWARD);
//        turret2.setDirection(Servo.Direction.FORWARD);
//        ramp.setDirection(Servo.Direction.REVERSE);
//
//        gate.setPosition(0.44);
//        ramp.setPosition(0.85);
//
//        turretAutoAim = true;
//        updateTurret();
//
//        telemetry.addLine("Red auto ready (with stuck recovery).");
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//        updateTurret();
//
//        // Watchdog: abort stuck path and jump immediately to next branch
//        long elapsedMs = System.currentTimeMillis() - stageStartMs;
//        if (currentStage == AutoStage.FRONT_OF_FLOWER
//                && elapsedMs > FRONT_OF_FLOWER_TIMEOUT_MS) {
//            if (SKIP_FLOWER_IF_FRONT_STUCK) {
//                jumpTo(skipFlowerAndPark());
//            } else {
//                jumpTo(flowerCycle1FromCurrentPose());
//            }
//        } else if (currentStage == AutoStage.GO_IN_FLOWER_1
//                && elapsedMs > GO_IN_FLOWER_TIMEOUT_MS) {
//            jumpTo(afterGoInFlower1());
//        } else if (currentStage == AutoStage.GO_IN_FLOWER_2
//                && elapsedMs > GO_IN_FLOWER_TIMEOUT_MS) {
//            jumpTo(afterGoInFlower2AndFinish());
//        }
//
//        Scheduler.execute();
//
//        Pose p = follower.pose();
//        telemetry.addData("Stage", currentStage);
//        telemetry.addData("Recoveries", recoveryCount);
//        telemetry.addData("X", "%.1f", p.x());
//        telemetry.addData("Y", "%.1f", p.y());
//        telemetry.addData("Heading", "%.1f", Math.toDegrees(p.heading()));
//        telemetry.addData("Hive", useHive2 ? "HIVE 2" : "HIVE 1");
//        telemetry.addData("Turret angle", "%.1f", turretTargetDeg);
//        telemetry.addData("Flywheel 1", ShootMotor1.getVelocity());
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        intakeM.setPower(0);
//        intake1.setPower(0);
//        ShootMotor1.setPower(0);
//        ShootMotor2.setPower(0);
//    }
//
//    // =====================================================================
//    // TURRET MATH
//    // =====================================================================
//    private void updateTurret() {
//        Pose p = follower.pose();
//        double x = p.x();
//        double y = p.y();
//        double headingRad = p.heading();
//
//        useHive2 = y < HIVE_SPLIT_Y;
//        double hiveX = useHive2 ? HIVE2_X : HIVE1_X;
//        double hiveY = useHive2 ? HIVE2_Y : HIVE1_Y;
//        double trim = useHive2 ? TURRET_TRIM_HIVE2_DEG : TURRET_TRIM_HIVE1_DEG;
//
//        double cosH = Math.cos(headingRad);
//        double sinH = Math.sin(headingRad);
//        double turretX = x + TURRET_OFFSET_X * cosH - TURRET_OFFSET_Y * sinH;
//        double turretY = y + TURRET_OFFSET_X * sinH + TURRET_OFFSET_Y * cosH;
//
//        double fieldAngleToHiveDeg = Math.toDegrees(
//                Math.atan2(hiveY - turretY, hiveX - turretX));
//        double autoAimDeg = wrapDeg(
//                Math.toDegrees(headingRad) - fieldAngleToHiveDeg + trim);
//
//        if (turretAutoAim) {
//            turretTargetDeg = chooseTurretAngle(autoAimDeg, turretTargetDeg);
//        }
//        turretTargetDeg = clamp(turretTargetDeg, MIN_ANGLE, MAX_ANGLE);
//        applyServoPosition(angleToServo(turretTargetDeg));
//    }
//
//    private double chooseTurretAngle(double wrappedDeg, double referenceDeg) {
//        double alt = wrappedDeg > 0 ? wrappedDeg - 360.0 : wrappedDeg + 360.0;
//        boolean mainOk = wrappedDeg >= MIN_ANGLE && wrappedDeg <= MAX_ANGLE;
//        boolean altOk = alt >= MIN_ANGLE && alt <= MAX_ANGLE;
//
//        if (mainOk && altOk) {
//            return Math.abs(wrappedDeg - referenceDeg) <= Math.abs(alt - referenceDeg)
//                    ? wrappedDeg : alt;
//        }
//        if (mainOk) return wrappedDeg;
//        if (altOk) return alt;
//        return clamp(wrappedDeg, MIN_ANGLE, MAX_ANGLE);
//    }
//
//    private void applyServoPosition(double pos) {
//        double p = clamp(pos, 0, 1);
//        if (Double.isNaN(lastSentServoPosition)
//                || Math.abs(p - lastSentServoPosition) >= 1e-6) {
//            turret1.setPosition(p);
//            turret2.setPosition(p);
//            lastSentServoPosition = p;
//        }
//    }
//
//    private double angleToServo(double angleDeg) {
//        double clampedDeg = clamp(angleDeg, MIN_ANGLE, MAX_ANGLE);
//        double pos = 0.002823264667 * clampedDeg + 0.643900571;
//        return clamp(pos, 0.0, 1.0);
//    }
//
//    private double wrapDeg(double angleDeg) {
//        return ((angleDeg + 180) % 360 + 360) % 360 - 180;
//    }
//
//    private double clamp(double value, double min, double max) {
//        return Math.max(min, Math.min(max, value));
//    }
//}