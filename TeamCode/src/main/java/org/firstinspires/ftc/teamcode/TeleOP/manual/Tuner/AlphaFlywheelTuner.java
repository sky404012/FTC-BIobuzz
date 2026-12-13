package org.firstinspires.ftc.teamcode.TeleOP.manual.Tuner;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanism.AlphaFlywheelFusionController;

import java.util.List;

/**
 * 4-Stage Guided Flywheel Fusion Tuner for Alpha Cosmos (kS -> kV -> kP ->
 * Bang-Bang).
 * Adapted to Alpha Cosmos hardware (dual flywheel1/flywheel2, intake/intake1,
 * Gate, ramp, no hood).
 *
 * Gamepad 1:
 * X: Cycle Tuning Stage (1: kS -> 2: kV -> 3: kP -> 4: Full Fusion Bang-Bang)
 * A: Toggle Flywheels ON / OFF
 * Y: Cycle Target Velocity (1600 -> 1420 -> 1250) & start Spin-Up timer
 * B: Cycle Step Size (0.1 -> 0.01 -> 0.001 -> 0.0001 -> 0.00001)
 * RB / LB: Target Velocity +/- 20 ticks/s
 * Left Stick Up / Down: Adjust kS by Step Size
 * D-Pad Right / Left: Adjust kV by Step Size
 * D-Pad Up / Down: Adjust kP by Step Size
 * Right Stick Up / Down: Adjust Bang-Bang Threshold (+/- 5 ticks/s)
 *
 * Gamepad 2 (Test Firing 4 Balls):
 * D-Pad Up / Down: Cycle Intake (IN / STOP / OUT)
 * RT (hold) or B (toggle): Open Gate (0.14) + Feed with Intake (1.0)
 * X: Toggle Ramp (UP 0.85 / DOWN 0.0)
 */
@TeleOp(name = "Alpha Flywheel Fusion Tuner", group = "Tuner")
public class AlphaFlywheelTuner extends OpMode {

    public enum TuningStage {
        STAGE_1_KS("1. kS ONLY (หาแรงเริ่มหมุน — ปิด kV/kP/Bang-Bang)"),
        STAGE_2_KV("2. kV FEEDFORWARD (kS + kV*target — ปิด kP/Bang-Bang)"),
        STAGE_3_KP_PVS("3. kP PVS (kS + kV*target + kP*err — ปิด Bang-Bang)"),
        STAGE_4_FUSION_BANG_BANG("4. FULL FUSION (PVS + Bang-Bang + Voltage Comp)");

        public final String label;

        TuningStage(String label) {
            this.label = label;
        }

        public TuningStage next() {
            TuningStage[] values = values();
            return values[(ordinal() + 1) % values.length];
        }
    }

    public enum IntakeStage {
        IN("IN (ดูดเข้า)", 1.0),
        STOP("STOP (หยุด)", 0.0),
        OUT("OUT (คายออก)", -1.0);

        public final String label;
        public final double power;

        IntakeStage(String label, double power) {
            this.label = label;
            this.power = power;
        }
    }

    private DcMotorEx shootMotor1, shootMotor2;
    private DcMotor intakeM, intake1;
    private Servo gate, ramp, turret1, turret2;
    private VoltageSensor batteryVoltageSensor;

    private final AlphaFlywheelFusionController fusionController = new AlphaFlywheelFusionController();
    private TuningStage tuningStage = TuningStage.STAGE_1_KS;
    private IntakeStage currentIntakeStage = IntakeStage.STOP;

    private boolean motorEnabled = false;
    private boolean gateToggleOpen = false;
    private boolean rampDown = false;

    private double curTargetVelocity = 1420.0;
    private final double[] presetVelocities = { 1600.0, 1420.0, 1250.0 };
    private int velocityPresetIdx = 1;

    private final double[] stepSizes = { 0.1, 0.01, 0.001, 0.0001, 0.00001 };
    private int stepIndex = 2; // start at 0.001

    // Spin-up & overshoot tracking
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private boolean spinUpMeasuring = false;
    private double measuredSpinUpMs = 0.0;
    private double peakVelocity = 0.0;

    // Input edge/repeat tracking
    private boolean gp1_lastX = false, gp1_lastA = false, gp1_lastY = false, gp1_lastB = false;
    private boolean gp1_lastRB = false, gp1_lastLB = false;
    private boolean gp1_lastDpadUp = false, gp1_lastDpadDown = false;
    private boolean gp1_lastDpadLeft = false, gp1_lastDpadRight = false;
    private boolean gp1_lastLeftStickUp = false, gp1_lastLeftStickDown = false;
    private boolean gp1_lastRightStickUp = false, gp1_lastRightStickDown = false;

    private boolean gp2_lastDpadUp = false, gp2_lastDpadDown = false;
    private boolean gp2_lastB = false, gp2_lastX = false;

    @Override
    public void init() {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shootMotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        shootMotor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        intakeM = hardwareMap.get(DcMotor.class, "intake");
        intake1 = hardwareMap.get(DcMotor.class, "intake1");
        gate = hardwareMap.get(Servo.class, "Gate");
        ramp = hardwareMap.get(Servo.class, "ramp");
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");

        shootMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        shootMotor2.setDirection(DcMotorSimple.Direction.FORWARD);
        shootMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shootMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shootMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shootMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeM.setPower(0);
        intake1.setPower(0);

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
        turret1.setPosition(0.643900571);
        turret2.setPosition(0.643900571);

        ramp.setDirection(Servo.Direction.REVERSE);
        ramp.setPosition(0.85);
        gate.setPosition(0.44);

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltageSensor = sensor;
            break;
        }

        telemetry.addLine("Alpha Flywheel Fusion Tuner Ready");
        telemetry.addLine("Stage 1: kS -> Stage 2: kV -> Stage 3: kP -> Stage 4: Bang-Bang");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleGamepad1();
        handleGamepad2();

        double voltage = (batteryVoltageSensor != null) ? batteryVoltageSensor.getVoltage() : 12.0;
        double v1 = shootMotor1.getVelocity();
        double v2 = shootMotor2.getVelocity();
        double avgVel = (v1 + v2) * 0.5;

        double power = 0.0;
        if (motorEnabled) {
            switch (tuningStage) {
                case STAGE_1_KS:
                    power = fusionController.calculateKsOnly(voltage);
                    break;
                case STAGE_2_KV:
                    power = fusionController.calculateFeedforwardOnly(curTargetVelocity, voltage);
                    break;
                case STAGE_3_KP_PVS:
                    power = fusionController.calculatePVS(curTargetVelocity, avgVel, voltage);
                    break;
                case STAGE_4_FUSION_BANG_BANG:
                    power = fusionController.update(curTargetVelocity, avgVel, voltage);
                    break;
            }

            if (avgVel > peakVelocity) {
                peakVelocity = avgVel;
            }
            if (spinUpMeasuring && avgVel >= curTargetVelocity - 30.0) {
                measuredSpinUpMs = spinUpTimer.milliseconds();
                spinUpMeasuring = false;
            }
        } else {
            fusionController.reset();
            spinUpMeasuring = false;
        }

        shootMotor1.setPower(power);
        shootMotor2.setPower(power);

        // Gate & Intake
        boolean feeding = gateToggleOpen || gamepad2.right_trigger >= 0.4;
        gate.setPosition(feeding ? 0.14 : 0.44);
        double intakePower = feeding ? 1.0 : currentIntakeStage.power;
        intakeM.setPower(intakePower);
        intake1.setPower(intakePower);

        ramp.setPosition(rampDown ? 0.0 : 0.85);

        telemetry.addLine("=== " + tuningStage.label + " ===");
        telemetry.addData("Motor", motorEnabled ? "ON" : "OFF (Press A)");
        telemetry.addData("Target Vel (Y/LB/RB)", "%.0f ticks/s", curTargetVelocity);
        telemetry.addData("Actual Vel (Avg | M1 | M2)", "%.1f | %.1f | %.1f", avgVel, v1, v2);
        telemetry.addData("Error", "%.1f ticks/s", curTargetVelocity - avgVel);
        telemetry.addData("Applied Power", "%.4f (Volt: %.2fV)", power, voltage);
        telemetry.addData("Spin-Up Time", "%.0f ms | Peak: %.1f (Over: %.1f)",
                measuredSpinUpMs, peakVelocity, Math.max(0.0, peakVelocity - curTargetVelocity));
        telemetry.addLine("=== CONSTANTS (Step: " + stepSizes[stepIndex] + " [B]) ===");
        telemetry.addData("kS (L-Stick Y)", "%.5f", AlphaFlywheelFusionController.kS);
        telemetry.addData("kV (D-Pad L/R)", "%.7f", AlphaFlywheelFusionController.kV);
        telemetry.addData("kP (D-Pad U/D)", "%.6f", AlphaFlywheelFusionController.kP);
        telemetry.addData("BangBang Thr (R-Stick Y)", "%.0f ticks/s", AlphaFlywheelFusionController.bangBangThreshold);
        telemetry.addLine("=== GP2 FEED / RAMP ===");
        telemetry.addData("Gate (Hold RT / B)", feeding ? "OPEN (FIRING)" : "CLOSED");
        telemetry.addData("Intake (D-Pad U/D)", currentIntakeStage.label);
        telemetry.addData("Ramp (X)", rampDown ? "DOWN (0.0)" : "UP (0.85)");
        telemetry.update();
    }

    private void handleGamepad1() {
        double step = stepSizes[stepIndex];

        if (gamepad1.x && !gp1_lastX) {
            tuningStage = tuningStage.next();
            fusionController.reset();
        }
        gp1_lastX = gamepad1.x;

        if (gamepad1.a && !gp1_lastA) {
            motorEnabled = !motorEnabled;
            if (motorEnabled) {
                startSpinUpMeasure();
            } else {
                fusionController.reset();
            }
        }
        gp1_lastA = gamepad1.a;

        if (gamepad1.y && !gp1_lastY) {
            velocityPresetIdx = (velocityPresetIdx + 1) % presetVelocities.length;
            curTargetVelocity = presetVelocities[velocityPresetIdx];
            if (motorEnabled) {
                startSpinUpMeasure();
            }
        }
        gp1_lastY = gamepad1.y;

        if (gamepad1.b && !gp1_lastB) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        gp1_lastB = gamepad1.b;

        if (gamepad1.right_bumper && !gp1_lastRB) {
            curTargetVelocity += 20.0;
        }
        gp1_lastRB = gamepad1.right_bumper;

        if (gamepad1.left_bumper && !gp1_lastLB) {
            curTargetVelocity = Math.max(0.0, curTargetVelocity - 20.0);
        }
        gp1_lastLB = gamepad1.left_bumper;

        // Left Stick Y -> kS
        boolean lsUp = gamepad1.left_stick_y < -0.5;
        boolean lsDown = gamepad1.left_stick_y > 0.5;
        if (lsUp && !gp1_lastLeftStickUp) {
            AlphaFlywheelFusionController.kS = Math.min(1.0, AlphaFlywheelFusionController.kS + step);
        }
        if (lsDown && !gp1_lastLeftStickDown) {
            AlphaFlywheelFusionController.kS = Math.max(0.0, AlphaFlywheelFusionController.kS - step);
        }
        gp1_lastLeftStickUp = lsUp;
        gp1_lastLeftStickDown = lsDown;

        // D-Pad Left / Right -> kV
        if (gamepad1.dpad_right && !gp1_lastDpadRight) {
            AlphaFlywheelFusionController.kV += step;
        }
        if (gamepad1.dpad_left && !gp1_lastDpadLeft) {
            AlphaFlywheelFusionController.kV = Math.max(0.0, AlphaFlywheelFusionController.kV - step);
        }
        gp1_lastDpadRight = gamepad1.dpad_right;
        gp1_lastDpadLeft = gamepad1.dpad_left;

        // D-Pad Up / Down -> kP
        if (gamepad1.dpad_up && !gp1_lastDpadUp) {
            AlphaFlywheelFusionController.kP += step;
        }
        if (gamepad1.dpad_down && !gp1_lastDpadDown) {
            AlphaFlywheelFusionController.kP = Math.max(0.0, AlphaFlywheelFusionController.kP - step);
        }
        gp1_lastDpadUp = gamepad1.dpad_up;
        gp1_lastDpadDown = gamepad1.dpad_down;

        // Right Stick Y -> Bang-Bang Threshold
        boolean rsUp = gamepad1.right_stick_y < -0.5;
        boolean rsDown = gamepad1.right_stick_y > 0.5;
        if (rsUp && !gp1_lastRightStickUp) {
            AlphaFlywheelFusionController.bangBangThreshold += 5.0;
        }
        if (rsDown && !gp1_lastRightStickDown) {
            AlphaFlywheelFusionController.bangBangThreshold = Math.max(5.0,
                    AlphaFlywheelFusionController.bangBangThreshold - 5.0);
        }
        gp1_lastRightStickUp = rsUp;
        gp1_lastRightStickDown = rsDown;
    }

    private void handleGamepad2() {
        if (gamepad2.dpad_up && !gp2_lastDpadUp) {
            currentIntakeStage = (currentIntakeStage == IntakeStage.IN) ? IntakeStage.STOP : IntakeStage.IN;
        }
        gp2_lastDpadUp = gamepad2.dpad_up;

        if (gamepad2.dpad_down && !gp2_lastDpadDown) {
            currentIntakeStage = (currentIntakeStage == IntakeStage.OUT) ? IntakeStage.STOP : IntakeStage.OUT;
        }
        gp2_lastDpadDown = gamepad2.dpad_down;

        if (gamepad2.b && !gp2_lastB) {
            gateToggleOpen = !gateToggleOpen;
        }
        gp2_lastB = gamepad2.b;

        if (gamepad2.x && !gp2_lastX) {
            rampDown = !rampDown;
        }
        gp2_lastX = gamepad2.x;
    }

    private void startSpinUpMeasure() {
        spinUpTimer.reset();
        spinUpMeasuring = true;
        measuredSpinUpMs = 0.0;
        peakVelocity = 0.0;
    }

    @Override
    public void stop() {
        shootMotor1.setPower(0);
        shootMotor2.setPower(0);
        intakeM.setPower(0);
        intake1.setPower(0);
    }
}
