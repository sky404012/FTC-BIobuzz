
package org.firstinspires.ftc.teamcode.TeleOP.manual;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Mechanism.AlphaFlywheelFusionController;
import org.firstinspires.ftc.teamcode.Mechanism.AlphaShotCalibrationTable;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

@TeleOp(name = "Capybara999(Both Color main) New")
public class terNew extends OpMode {

    public DcMotor intakeM, intake1;
    public DcMotor LF, LB, RF, RB;
    public DcMotorEx ShootMotor1, ShootMotor2;
    public Servo turret1, turret2, gate, ramp;

    private Follower follower;
    private VoltageSensor batteryVoltageSensor;
    private final AlphaFlywheelFusionController fusionController = new AlphaFlywheelFusionController();

    public double highvelosity = 1420;
    private static final double HIVE1_VELOCITY_BOOST = 10.0;
    private static final double HIVE2_VELOCITY_BOOST = -20.0;
    private double hive1VelocityOffset = 0.0;
    private double hive2VelocityOffset = 0.0;
    private boolean autoShotFromDistance = true;
    private double shotDistanceIn = 0.0;
    private final ElapsedTime dpadTurretRepeatTimer = new ElapsedTime();
    private boolean prevGp2DpadLeft = false;
    private boolean prevGp2DpadRight = false;
    private static final double DPAD_TURRET_REPEAT_MS = 150.0;
    private double lastFlywheelPower = 0.0;

    boolean ramptung = false;
    boolean autoAimEnabled = false;
    boolean robotAutoTurnEnabled = false;

    // Robot PD Auto-Turn tuning constants
    private static final double ROBOT_TURN_KP = 0.008;
    private static final double ROBOT_TURN_KD = 0.0004;
    private static final double ROBOT_TURN_MAX_PWR = 0.40;
    private static final double ROBOT_TURN_DEADBAND_DEG = 2.5;
    private static final double DRIVER_STICK_OVERRIDE_DEADBAND = 0.15;
    // Rotates the driving direction so "stick up" = away from the driver.
    // 180 = driver stands on the opposite side from what the code assumed.
    // Try 90 or 270 only if up/down is right but left/right is wrong.
    private static final double DRIVER_FORWARD_OFFSET_DEG = 180;

    private double prevTurnErrorDeg = 0.0;
    private long prevTurnTimeNs = 0L;
    private boolean turnControllerInitialized = false;
    private boolean prevRobotAutoTurnEnabled = false;

    private static final double START_X = 81.85;
    private static final double START_Y = 1.79;
    private static final double START_HEADING_DEG = 90;

    // =====================================================================
    // CORNER RESET (gamepad1 BACK button)
    // Put the robot in the map corner, facing heading 0, then press BACK.
    // The pose is set to this value, so you can START ANYWHERE and fix the
    // coordinates later with one press.
    // =====================================================================
    private static final double RESET_X1 = 133.88;
    private static final double RESET_Y1 = 7.43;
    private static final double RESET_HEADING_DEG1 = 270;
    private static final double RESET_X2 = 98.78;
    private static final double RESET_Y2 = 51.1;
    private static final double RESET_HEADING_DEG2 = 180;
    private static final double RESET_X3 = 112.67;
    private static final double RESET_Y3 = 116.59;
    private static final double RESET_HEADING_DEG3 = 90;

    // =====================================================================
    // HIVE TARGETS
    // =====================================================================

    // Hive 1 (robot is in the upper area, high Y)

    private static final double HIVE1_X = 76;
    private static final double HIVE1_Y = 87.75;
    private static final double TURRET_TRIM_HIVE1_DEG = 6;

    // Hive 2 (robot is in the lower area, low Y)
    private static final double HIVE2_X = 82.5;
    private static final double HIVE2_Y = 53.25;
    private static final double TURRET_TRIM_HIVE2_DEG = -6;

    // Robot-Y split between Hive 1 and Hive 2.
    // Robot Y below this -> Hive 2, above -> Hive 1.
    private static final double HIVE_SPLIT_Y = (HIVE1_Y + HIVE2_Y) / 2.0; // 68.765
    private static final double HIVE_SWITCH_HYSTERESIS_IN = 1.5;

    // Turret pivot relative to the Pedro/Pinpoint pose point, in robot frame
    // (+X = robot forward, +Y = robot left). MEASURE THIS FROM CAD.
    private static final double TURRET_OFFSET_X = 9.5;
    private static final double TURRET_OFFSET_Y = -9.3;

    private boolean useHive2 = START_Y < HIVE_SPLIT_Y;
    private double activeHiveX = HIVE1_X;
    private double activeHiveY = HIVE1_Y;
    private double hive1AngleOffsetDeg = 0.0;
    private double hive2AngleOffsetDeg = 0.0;
    private double activeTrimDeg = TURRET_TRIM_HIVE1_DEG;

    private double robotX, robotY, robotHeading;
    private double turretX, turretY;
    private double fieldAngleToHiveDeg;
    private double robotTurnErrorDeg = 0.0;
    private double autoAimAngleDeg; // wrapped to -180..180
    private double autoAimChosenDeg; // after picking the reachable equivalent
    private double lastResetHeadingDeg = START_HEADING_DEG;

    private final double[] angleSteps = { 1.0, 5.0, 10.0, 15.0 };
    private int stepIndex = 1;
    private double targetAngle = 0.0;
    private double servoPosition = 0.643900571;
    private double lastSentServoPosition = Double.NaN;

    // 33:89 gear ratio calibration (position-to-degree.csv)
    private static final double MIN_ANGLE = -230.0;
    private static final double MAX_ANGLE = 125.0;

    @Override
    public void init() {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        LF = hardwareMap.get(DcMotor.class, "LF");
        LB = hardwareMap.get(DcMotor.class, "LB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        RB = hardwareMap.get(DcMotor.class, "RB");

        ShootMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        ShootMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        intakeM = hardwareMap.get(DcMotor.class, "intake");
        intake1 = hardwareMap.get(DcMotor.class, "intake1");

        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");
        gate = hardwareMap.get(Servo.class, "Gate");
        ramp = hardwareMap.get(Servo.class, "ramp");

        LF.setDirection(DcMotorSimple.Direction.FORWARD);
        LB.setDirection(DcMotorSimple.Direction.FORWARD);
        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        RB.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);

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
        targetAngle = 0;
        servoPosition = angleToServo(targetAngle);
        applyServoPosition(servoPosition);

        Pose initialPose = new Pose(
                START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        Pose savedPose = PoseStorage.loadLastPose(hardwareMap);
        boolean resetPinpoint = (savedPose == null);
        follower = resetPinpoint
                ? Constants.create(hardwareMap)
                : Constants.createNoReset(hardwareMap);
        if (savedPose != null) {
            initialPose = savedPose;
            Pose livePose = follower.pose();
            boolean hardwareWasZeroed = (livePose == null)
                    || (Math.abs(livePose.x()) < 0.05 && Math.abs(livePose.y()) < 0.05
                            && Math.abs(livePose.heading()) < 0.01);
            if (hardwareWasZeroed) {
                follower.setPose(savedPose);
            } else {
                initialPose = livePose;
            }
            telemetry.addData("Pose Source", "Auto No-Reset (%.1f, %.1f, %.1f deg)",
                    initialPose.x(), initialPose.y(), Math.toDegrees(initialPose.heading()));
        } else {
            follower.setPose(initialPose);
            telemetry.addData("Pose Source", "Default Start (%.1f, %.1f, %.0f deg)",
                    START_X, START_Y, START_HEADING_DEG);
        }
        lastResetHeadingDeg = Math.toDegrees(initialPose.heading());

        updateActiveHiveTarget(initialPose.y());

        telemetry.addLine("Turret + Pinpoint Ready (Hive 1 + Hive 2)");
        telemetry.addLine("BACK = corner reset");
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();

        Pose robotPose = follower.pose();
        robotX = robotPose.x();
        robotY = robotPose.y();

        // BACK = corner reset: set the pose to the map corner, heading 0.
        // Place the robot in the corner facing heading 0 BEFORE pressing.
        if (gamepad2.xWasPressed()) {
            resetToCorner();
            robotPose = follower.pose();
            robotX = robotPose.x();
            robotY = robotPose.y();
        }
        if (gamepad2.yWasPressed()) {
            resetToCorner1();
            robotPose = follower.pose();
            robotX = robotPose.x();
            robotY = robotPose.y();
        }
        if (gamepad2.bWasPressed()) {
            resetToCorner2();
            robotPose = follower.pose();
            robotX = robotPose.x();
            robotY = robotPose.y();
        }

        robotPose = follower.pose();
        robotX = robotPose.x();
        robotY = robotPose.y();

        double headingRad = robotPose.heading();
        robotHeading = Math.toDegrees(headingRad);

        // Auto-select active hive target by robot Y position
        updateActiveHiveTarget(robotY);

        double cosH = Math.cos(headingRad);
        double sinH = Math.sin(headingRad);

        // Turret pivot position on the field
        turretX = robotX + TURRET_OFFSET_X * cosH - TURRET_OFFSET_Y * sinH;
        turretY = robotY + TURRET_OFFSET_X * sinH + TURRET_OFFSET_Y * cosH;

        fieldAngleToHiveDeg = Math.toDegrees(
                Math.atan2(activeHiveY - turretY, activeHiveX - turretX));

        robotTurnErrorDeg = wrapDeg(robotHeading - fieldAngleToHiveDeg);
        autoAimAngleDeg = wrapDeg(
                robotHeading - fieldAngleToHiveDeg + activeTrimDeg);

        // Robot Auto-Turn active while Left Trigger is pulled (>= 0.4)
        robotAutoTurnEnabled = gamepad1.left_trigger >= 0.4;

        manualdrive();
        updateGateAndIntake();
        velositychange();
        Ramp();

        if (gamepad2.leftBumperWasPressed()) {
            autoAimEnabled = !autoAimEnabled;
        }

        if (gamepad1.yWasPressed()) {
            autoAimEnabled = false;
            targetAngle = 0;
        }
        if (gamepad2.dpad_left) {
            if (!prevGp2DpadLeft || dpadTurretRepeatTimer.milliseconds() >= DPAD_TURRET_REPEAT_MS) {
                nudgeTurret(-2.0);
                dpadTurretRepeatTimer.reset();
            }
        }
        prevGp2DpadLeft = gamepad2.dpad_left;

        if (gamepad2.dpad_right) {
            if (!prevGp2DpadRight || dpadTurretRepeatTimer.milliseconds() >= DPAD_TURRET_REPEAT_MS) {
                nudgeTurret(2.0);
                dpadTurretRepeatTimer.reset();
            }
        }
        prevGp2DpadRight = gamepad2.dpad_right;

        // Pick the reachable equivalent angle (fixes the >125 clamp bug)
        autoAimChosenDeg = chooseTurretAngle(autoAimAngleDeg, targetAngle);

        if (autoAimEnabled) {
            targetAngle = autoAimChosenDeg;
        }

        targetAngle = clamp(targetAngle, MIN_ANGLE, MAX_ANGLE);
        servoPosition = angleToServo(targetAngle);
        applyServoPosition(servoPosition);

        if (gamepad2.rightStickButtonWasPressed()) {
            autoShotFromDistance = !autoShotFromDistance;
        }

        shotDistanceIn = Math.hypot(activeHiveX - turretX, activeHiveY - turretY);
        double baseTargetVel = autoShotFromDistance
                ? AlphaShotCalibrationTable.getVelocity(shotDistanceIn)
                : highvelosity;
        double hiveBoost = useHive2 ? HIVE2_VELOCITY_BOOST : HIVE1_VELOCITY_BOOST;
        double activeVelOffset = useHive2 ? hive2VelocityOffset : hive1VelocityOffset;
        double targetVel = Math.max(0.0, baseTargetVel + hiveBoost + activeVelOffset);
        double voltage = (batteryVoltageSensor != null) ? batteryVoltageSensor.getVoltage() : 12.0;
        double avgVel = (ShootMotor1.getVelocity() + ShootMotor2.getVelocity()) * 0.5;
        lastFlywheelPower = fusionController.update(targetVel, avgVel, voltage);
        ShootMotor1.setPower(lastFlywheelPower);
        ShootMotor2.setPower(lastFlywheelPower);

        telemetry.addLine("===== ROBOT & HIVE =====");
        telemetry.addData("Robot X", "%.2f", robotX);
        telemetry.addData("Robot Y", "%.2f", robotY);
        telemetry.addData("Heading", "%.2f", robotHeading);
        telemetry.addData("Last Reset", "%.0f", lastResetHeadingDeg);
        telemetry.addData("Active Hive", useHive2 ? "HIVE 2" : "HIVE 1");
        telemetry.addData("Hive Split Y", "%.2f", HIVE_SPLIT_Y);
        telemetry.addData("Turret pivot X/Y", "(%.2f, %.2f)", turretX, turretY);
        telemetry.addData("Hive Target", "(%.2f, %.2f)", activeHiveX, activeHiveY);
        telemetry.addData("Active Trim", "%.1f deg (H1:%+.1f, H2:%+.1f)",
                activeTrimDeg, hive1AngleOffsetDeg, hive2AngleOffsetDeg);
        telemetry.addData("Field angle to hive", "%.2f", fieldAngleToHiveDeg);
        telemetry.addData("Robot Auto-Turn (LT)", robotAutoTurnEnabled ? "ACTIVE" : "OFF");
        telemetry.addData("Turn Error", "%.2f deg", robotTurnErrorDeg);
        telemetry.addData("Corner reset (BACK)", "(%.1f, %.1f) @ %.0f deg",
                RESET_X1, RESET_Y1, RESET_HEADING_DEG1);

        telemetry.addLine("===== TURRET =====");
        telemetry.addData("Mode", autoAimEnabled ? "AUTO" : "MANUAL");
        telemetry.addData("Auto Angle (wrapped)", "%.2f", autoAimAngleDeg);
        telemetry.addData("Auto Angle (chosen)", "%.2f", autoAimChosenDeg);
        telemetry.addData("Target Angle", "%.2f", targetAngle);
        telemetry.addData("Servo", "%.4f", servoPosition);
        telemetry.addData("Estimated Angle", "%.2f", servoToAngle(servoPosition));
        telemetry.addData("Step", "%.0f deg", angleSteps[stepIndex]);

        telemetry.addLine("===== INTAKE =====");
        telemetry.addData("Intake Active",
                gamepad2.a || gamepad1.right_bumper);
        telemetry.addData("Intake Power", intakeM.getPower());

        telemetry.addLine("===== FLYWHEEL (FUSION) =====");
        telemetry.addData("Shot Distance", "%.1f in (%s)", shotDistanceIn,
                autoShotFromDistance ? "AUTO TABLE" : "FIXED");
        telemetry.addData("Target Velocity", "%.0f (H1:%+.0f, H2:%+.0f)",
                targetVel, hive1VelocityOffset, hive2VelocityOffset);
        telemetry.addData("Flywheel 1 | 2", "%.1f | %.1f",
                ShootMotor1.getVelocity(), ShootMotor2.getVelocity());
        telemetry.addData("Power | Volt", "%.3f | %.2fV", lastFlywheelPower, voltage);
        telemetry.update();
    }

    /** Sets the pose to the map-corner reset point and re-picks the hive. */
    private void resetToCorner() {
        follower.setPose(new Pose(
                RESET_X1, RESET_Y1, Math.toRadians(RESET_HEADING_DEG1)));
        lastResetHeadingDeg = RESET_HEADING_DEG1;
        updateActiveHiveTarget(RESET_Y1);
    }

    private void resetToCorner1() {
        follower.setPose(new Pose(
                RESET_X2, RESET_Y2, Math.toRadians(RESET_HEADING_DEG2)));
        lastResetHeadingDeg = RESET_HEADING_DEG2;
        updateActiveHiveTarget(RESET_Y2);
    }

    private void resetToCorner2() {
        follower.setPose(new Pose(
                RESET_X3, RESET_Y3, Math.toRadians(RESET_HEADING_DEG3)));
        lastResetHeadingDeg = RESET_HEADING_DEG3;
        updateActiveHiveTarget(RESET_Y3);
    }

    /**
     * Chooses Hive 1 or Hive 2 from the robot's Y position, with hysteresis
     * so the target doesn't flicker when the robot sits near the split line.
     */
    private void updateActiveHiveTarget(double currentY) {
        if (useHive2 && currentY > 70.5) {
            useHive2 = false;
        } else if (!useHive2 && currentY < 70.5) {
            useHive2 = true;
        }

        if (useHive2) {
            activeHiveX = HIVE2_X;
            activeHiveY = HIVE2_Y;
            activeTrimDeg = TURRET_TRIM_HIVE2_DEG + hive2AngleOffsetDeg;
        } else {
            activeHiveX = HIVE1_X;
            activeHiveY = HIVE1_Y;
            activeTrimDeg = TURRET_TRIM_HIVE1_DEG + hive1AngleOffsetDeg;
        }
    }

    /**
     * The turret range is -230..125 (355 deg), so one aim direction can be
     * reached as either "a" or "a -/+ 360". Pick whichever is reachable,
     * and if both are, pick the one closest to the current target so the
     * turret doesn't flip around unnecessarily.
     */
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

    public void updateGateAndIntake() {
        boolean g1Bumper = gamepad1.right_bumper;
        boolean g2Bumper = gamepad2.right_bumper;
        boolean reverseTrigger = gamepad2.left_trigger >= 0.5;

        if (reverseTrigger) {
            intakeM.setPower(-0.5);
            intake1.setPower(-0.5);
        } else if (g2Bumper) {
            intakeM.setPower(1);
        } else if (g1Bumper) {
            intakeM.setPower(0.9);
            intake1.setPower(0.9);
        } else if (!ramptung) {
            intakeM.setPower(0.0);
            intake1.setPower(0.0);
        }

        if (gamepad1.right_trigger >= 0.4) {
            gate.setPosition(0.14);
        } else {
            gate.setPosition(0.44);
        }
    }

    public void manualdrive() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rawRx = gamepad1.right_stick_x;

        if (Math.abs(rawRx) > DRIVER_STICK_OVERRIDE_DEADBAND) {
            robotAutoTurnEnabled = false;
        }

        long nowNs = System.nanoTime();
        if (!robotAutoTurnEnabled) {
            turnControllerInitialized = false;
            prevRobotAutoTurnEnabled = false;
        } else if (!prevRobotAutoTurnEnabled || !turnControllerInitialized) {
            prevTurnErrorDeg = robotTurnErrorDeg;
            prevTurnTimeNs = nowNs;
            turnControllerInitialized = true;
            prevRobotAutoTurnEnabled = true;
        }

        double rx = rawRx * 0.6;
        if (robotAutoTurnEnabled && turnControllerInitialized) {
            double dtSec = (nowNs - prevTurnTimeNs) / 1e9;
            prevTurnTimeNs = nowNs;

            if (Math.abs(robotTurnErrorDeg) <= ROBOT_TURN_DEADBAND_DEG) {
                rx = 0.0;
                prevTurnErrorDeg = robotTurnErrorDeg;
            } else if (dtSec > 1e-4 && dtSec < 0.25) {
                double deltaError = robotTurnErrorDeg - prevTurnErrorDeg;
                double dErrorDt = (Math.abs(deltaError) < 90.0) ? (deltaError / dtSec) : 0.0;

                double pTerm = ROBOT_TURN_KP * robotTurnErrorDeg;
                double dTerm = ROBOT_TURN_KD * dErrorDt;
                rx = clamp(pTerm + dTerm, -ROBOT_TURN_MAX_PWR, ROBOT_TURN_MAX_PWR);
                prevTurnErrorDeg = robotTurnErrorDeg;
            } else {
                rx = clamp(ROBOT_TURN_KP * robotTurnErrorDeg, -ROBOT_TURN_MAX_PWR, ROBOT_TURN_MAX_PWR);
                prevTurnErrorDeg = robotTurnErrorDeg;
            }
        }

        double heading = follower.pose().heading() - Math.toRadians(DRIVER_FORWARD_OFFSET_DEG);

        double rotX = x * Math.cos(heading) + y * Math.sin(heading);
        double rotY = -x * Math.sin(heading) + y * Math.cos(heading);

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        double lf = (y + x + rx) / denominator;
        double lb = (y - x + rx) / denominator;
        double rf = (y - x - rx) / denominator;
        double rb = (y + x - rx) / denominator;

        LF.setPower(lf * 1);
        LB.setPower(lb * 1);
        RF.setPower(rf * 1);
        RB.setPower(rb * 1);

    }

    public void Ramp() {
        if (gamepad1.xWasPressed()) {
            ramptung = !ramptung;
        }

        if (ramptung) {
            ramp.setPosition(0.0);
            intakeM.setPower(1.0);
            intake1.setPower(1.0);
        } else {
            ramp.setPosition(0.85);
        }
    }

    public void velositychange() {
        if (gamepad2.dpadUpWasPressed()) {
            if (useHive2) {
                hive2VelocityOffset += 20;
            } else {
                hive1VelocityOffset += 20;
            }
        }
        if (gamepad2.dpadDownWasPressed()) {
            if (useHive2) {
                hive2VelocityOffset -= 20;
            } else {
                hive1VelocityOffset -= 20;
            }
        }
    }

    private void resetCardinalHeading(double headingDeg) {
        lastResetHeadingDeg = headingDeg;
        follower.setPose(new Pose(
                robotX, robotY, Math.toRadians(headingDeg)));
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

    private double servoToAngle(double servoPos) {
        double clampedPos = clamp(servoPos, 0.0, 1.0);
        return 353.930008625 * clampedPos - 227.944877983;
    }

    private double wrapDeg(double angleDeg) {
        return ((angleDeg + 180) % 360 + 360) % 360 - 180;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void nudgeTurret(double deltaDeg) {
        if (autoAimEnabled) {
            if (useHive2) {
                hive2AngleOffsetDeg += deltaDeg;
            } else {
                hive1AngleOffsetDeg += deltaDeg;
            }
            updateActiveHiveTarget(robotY);
            autoAimAngleDeg = wrapDeg(
                    robotHeading - fieldAngleToHiveDeg + activeTrimDeg);
        } else {
            targetAngle += deltaDeg;
        }
    }

    @Override
    public void stop() {
        intakeM.setPower(0);
        intake1.setPower(0);
        LF.setPower(0);
        LB.setPower(0);
        RF.setPower(0);
        RB.setPower(0);
        ShootMotor1.setPower(0);
        ShootMotor2.setPower(0);
    }
}