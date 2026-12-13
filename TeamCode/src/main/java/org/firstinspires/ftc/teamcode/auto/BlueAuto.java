    package org.firstinspires.ftc.teamcode.auto;

    import com.pedropathing.api.Paths;
    import com.pedropathing.api.PoseFactory;
    import com.pedropathing.follower.Follower;
    import com.pedropathing.ivy.Command;
    import com.pedropathing.ivy.Scheduler;
    import com.pedropathing.math.Pose;
    import com.pedropathing.paths.Path;
    import com.pedropathing.paths.interpolator.Interpolator;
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
    public class BlueAuto extends OpMode {
        DcMotor intakeM, intake1;
        DcMotorEx ShootMotor1, ShootMotor2;
        Servo ramp, ramp1, gate;
        Servo turret1, turret2;
        private Follower follower;
        private final PoseFactory poseFactory = PoseFactory.degrees();

        // =====================================================================
        // TURRET (auto-aim runs the WHOLE autonomous)
        //
        // !!! BLUE CONSTANTS ARE A STARTING GUESS !!!
        // They are the RED TeleOp values mirrored across the field
        // (X' = 144 - X). They were NOT measured on blue. Test the turret on
        // the blue side and tune HIVE*_X/Y and the trims.
        // The pivot offset is a robot property, so it is NOT mirrored.
        // =====================================================================
        private static final double HIVE1_X = 87.68;   // red 56.32
        private static final double HIVE1_Y = 75.8;
        private static final double TURRET_TRIM_HIVE1_DEG = 12.0;

        private static final double HIVE2_X = 86.81;   // red 57.84-------
        private static final double HIVE2_Y = 52.71;
        private static final double TURRET_TRIM_HIVE2_DEG = -16;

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
        // =========================  ============================================

        private final Pose start = poseFactory.of(87.5563, 134.52, 270);
        private final Pose point1 = poseFactory.of(129.2738, 114.12, 270);
        private final Pose point12 = poseFactory.of(129,115,90);
        private final Pose point2 = poseFactory.of(112.33, 117.2, 90);
        private final Pose point3 = poseFactory.of(112.33, 110, 90);
        private final Pose point5 = poseFactory.of(81.85, -1.79, 90);
        private final Pose point6 = poseFactory.of(92.59, 23, 270);
        private final Pose point7 = poseFactory.of(92.65, 17, 270);
        private final Pose end = poseFactory.of(108.45, 15.29, 90);
//        private final Pose point8 = poseFactory.of(94.6926, 20.538, 270);
//        private final Pose point9Start = poseFactory.of(94.6926, 20.538, 270);
//        private final Pose point9 = poseFactory.of(94.6969, 9.6374, 270);
//        private final Pose point10Start = poseFactory.of(94.6969, 9.6374, 270);
//        private final Pose point10 = poseFactory.of(94.7063, 14.3954, 270);
//        private final Pose point11Start = poseFactory.of(94.7063, 14.3954, 195);
//        private final Pose point11 = poseFactory.of(130.8865, 25.1194, 195);

        public Path path1() {
            return Paths.line(start, point1).linear(start, point1);
        }

        public Path path2() {
            return Paths.line(point12,point2).linear(point12,point2);
        }
        public Path setting(){
            return Paths.line(point1,point12).linear(point1,point12);
        }

        public Path path3() {
            return Paths.line(point2, point3).linear(point2, point3);
        }

        public Path path4() {
            return Paths.line(point3, point2).linear(point3, point2);
        }

        public Path path5() {
            return Paths.line(point2, point5).linear(point2, point5);
        }

        public Path path6() {
            return Paths.line(point5, point6).linear(point5, point6);
        }

        public Path path7() {
            return Paths.line(point6, point7).linear(point6,point7);
        }
//
        public Path path8() {
            return Paths.line(point7, point6).linear(point7, point6);
        }
//
        public Path path9() {
            return Paths.line(point5, end).linear(point5, end);
        }
//
        public Path path10() {
            return Paths.line(point6, point5).linear(point6,point5);
        }
//
//        public Path path11() {
//            return Paths.line(point11Start, point11).linear(point11Start, point11);
//        }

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
        private Command OpenGate(){
            return instant(()->{
                gate.setPosition(0.14);
            });
        }
        private Command CloseGate(){
            return instant(()->{
                gate.setPosition(0.44);
            });
        }
        private Command RampDown(){
            return instant(()->{
                ramp.setPosition(0);
            });
        }
        private Command RampUp(){
            return instant(()->{
                ramp.setPosition(0.85);
            });
        }

        private Command shoot() {
            return sequential(
                    OpenGate(),   // open gate (TeleOp value)
                    intakeOn(),
                    waitMs(1500),                            // time to feed the balls
                    intakeOff(),
                    CloseGate()    // close gate
            );
        }

        // =====================================================================
        // AUTONOMOUS ROUTINE
        // The turret needs no command here: it tracks the hive all the time.
        // Use turretTo(...) / turretAimOff() / turretAimOn() only if you want
        // to override it for part of the auto.
        // =====================================================================
        private Command autoRoutine() {
            return sequential(
                    flywheelsOn(SHOOT_VELOCITY),
                    waitMs(3_000),
                    shoot(),
                    follow(follower, path1()),
                    follow(follower,setting()),
                    waitMs(200),
                    intakeOn(),
                    follow(follower, path2()),
                    waitMs(1_000),
                    follow(follower, path3()),
                    follow(follower,path4()),
                    waitMs(1_000),
                    follow(follower,path5()),
                    waitMs(750),
                    shoot(),
                    follow(follower,path6()),
                    waitMs(500),
                    RampDown(),
                    intakeOn(),
                    follow(follower,path7()),
                    waitMs(750),
                    follow(follower,path8()),
                    intakeOn(),
                    follow(follower,path7()),
                    waitMs(1_000),
                    follow(follower,path8()),
                    follow(follower,path10()),
                    waitMs(1_000),
                    shoot(),
                    RampUp(),
                    follow(follower,path9())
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

            // Same directions / flywheel setup as your TeleOp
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

            telemetry.addLine("Blue auto ready. Turret auto-aim is ON.");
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