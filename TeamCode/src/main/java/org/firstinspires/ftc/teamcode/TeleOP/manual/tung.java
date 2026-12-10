
package org.firstinspires.ftc.teamcode.TeleOP.manual;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "tung")
public class tung extends LinearOpMode {

    // Drive motors
    DcMotor leftFront, leftBack, rightFront, rightBack;

    // Mechanisms
    DcMotor intakeM,intake2;
    DcMotorEx Shootmotor1,Shootmotor2;
    Servo GateservoBIG,GateservoSmall,ramp,ramp1;
    Servo turret1,turret2;

    // Pedro Pathing
    Follower follower;

    // Drive variables
    double forward = 0;
    double strafe = 0;
    double rotate = 0;

    // Intake
    boolean intakeOn = false;
    boolean ramptung = false;
    int intakedirection = 1;

    // Shooter
    boolean shooter10n = false;
     double Smallshootervelocity = 1380;

    // Gate
    boolean gateopen = false;
    double servoPosition = 0;

    // Shooter PIDF
    double P1 = 250;
    double F1 = 12.9;
    // 2. Turret range and individual servo trim constants
    final double TARGET_X = 72.0;   // Target X in inches
    final double TARGET_Y = 144.0;  // Target Y in inches

    final double MIN_TURRET_DEG = -135.0; // Left limit in degrees
    final double MAX_TURRET_DEG = 135.0;  // Right limit in degrees
    final double MIN_SERVO_POS = 0.05;    // Servo position at MIN_TURRET_DEG
    final double MAX_SERVO_POS = 0.95;    // Servo position at MAX_TURRET_DEG

    // Fine-tune these small offsets (+/- 0.01 to 0.05) so both servos align without buzzing
    final double TURRET1_TRIM = 0.0;
    final double TURRET2_TRIM = 0.0;

    @Override
    public void runOpMode() {

        // Hardware initialization
        leftFront = hardwareMap.get(DcMotor.class, "LF");
        leftBack = hardwareMap.get(DcMotor.class, "LB");
        rightFront = hardwareMap.get(DcMotor.class, "RF");
        rightBack = hardwareMap.get(DcMotor.class, "RB");

        Shootmotor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        Shootmotor2 = hardwareMap.get(DcMotorEx.class,"flywheel2");
        intakeM = hardwareMap.get(DcMotor.class, "intake");
        intake2 = hardwareMap.get(DcMotor.class,"intake1");
        GateservoSmall = hardwareMap.get(Servo.class, "Gate");
        turret1 = hardwareMap.get(Servo.class,"turret1");
        turret2 = hardwareMap.get(Servo.class,"turret2");
        ramp = hardwareMap.get(Servo.class,"ramp");
        ramp1 = hardwareMap.get(Servo.class,"gate");

        // Initialize Pedro Pathing
        follower = Constants.create(hardwareMap);

        // Motor directions
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        Shootmotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeM.setDirection(DcMotorSimple.Direction.REVERSE);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
        ramp.setDirection(Servo.Direction.REVERSE);

        // Motor modes
        Shootmotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Brake
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        Shootmotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeM.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Shooter PIDF
        PIDFCoefficients smallpidf = new PIDFCoefficients(P1,0,0,F1);

        Shootmotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,smallpidf);

        // Initial gate position
        GateservoSmall.setPosition(0.24);
        turret1.setPosition(0.5);
        turret2.setPosition(0.5);

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // Field-centric driving
            manualdrive();

            // Intake
            intake();

            //turret


            if (gamepad1.bWasPressed()){
                shooter10n = !shooter10n;
            }

            if (shooter10n){
                Shootmotor1.setVelocity(Smallshootervelocity);
            } else {
                Shootmotor1.setPower(0);
            }

            // Gate toggle using D-pad UP
            if (gamepad1.dpadUpWasPressed()) {
                gateopen = !gateopen;
            }

//            if (gamepad1.dpad_left){
//                servoPosition += 0.01;
//            } else if (gamepad1.dpad_right) {
//                servoPosition -= 0.01;
//            } else if (gamepad1.dpadDownWasPressed()) {
//                servoPosition -= 0.01;
//            } else if (gamepad1.dpadUpWasPressed()) {
//                servoPosition +=0.01;
//            }
            if (gamepad1.right_trigger >= 0.9) {
                servoPosition = 0.14;
            } else {
                servoPosition = 0.44;
            }

            GateservoSmall.setPosition(servoPosition);

            // Shooter telemetry

            telemetry.addData("Target Small Ball Velocity", Smallshootervelocity);
            telemetry.addData(
                    "Current Small Ball Velocity",
                    "%.2f",
                    Shootmotor1.getVelocity()
            );

            telemetry.addData(
                    "Error Small",
                    "%.2f",
                    Smallshootervelocity - Shootmotor1.getVelocity()
            );
            telemetry.addData("Servoposition","%.2f",servoPosition);

            telemetry.update();
        }
    }

    // FIELD CENTRIC DRIVE
    public void manualdrive() {

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0
        );

        double lf = (y + x + rx) / denominator;
        double lb = (y - x + rx) / denominator;
        double rf = (y - x - rx) / denominator;
        double rb = (y + x - rx) / denominator;

        leftFront.setPower(lf * 1);
        leftBack.setPower(lb * 1);
        rightFront.setPower(rf * 1);
        rightBack.setPower(rb * 1);
    }

    // INTAKE
    public void intake() {

        // Y toggles intake ON/OFF
        if (gamepad1.yWasPressed()) {
            intakeOn = !intakeOn;
        }

        // X reverses intake direction
        if (gamepad1.xWasPressed()) {
            intakedirection *= -1;
        }

        if (intakeOn) {
            intakeM.setPower(intakedirection);
            intake2.setPower(intakedirection);
        } else {
            intakeM.setPower(0);
            intake2.setPower(0);
        }
    }
    public void Ramp(){
        if (gamepad1.rightBumperWasPressed()){
            ramptung = !ramptung;
        }
        if (ramptung){
            ramp.setPosition(0.65);
            ramp1.setPosition(0.65);
        } else{
            ramp.setPosition(0.04);
            ramp1.setPosition(0.04);
        }
    }
}
