package org.firstinspires.ftc.teamcode.TeleOP.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "test_drive")
public class test_drive extends LinearOpMode {

    DcMotor LF, LB, RF, RB;
    Servo ramp,ramp1,turret1,turret2;
    double servoPosition = 0 ;
    double servoPosi = 0.5;
    boolean ramptung = false;

    @Override
    public void runOpMode() {

        LF = hardwareMap.get(DcMotor.class, "LF");
        LB = hardwareMap.get(DcMotor.class, "LB");
        RF = hardwareMap.get(DcMotor.class, "RF");
        RB = hardwareMap.get(DcMotor.class, "RB");
        ramp = hardwareMap.get(Servo.class,"ramp");
        ramp1 = hardwareMap.get(Servo.class,"gate");
        turret1 = hardwareMap.get(Servo.class,"turret1");
        turret2 = hardwareMap.get(Servo.class,"turret2");

        LF.setDirection(DcMotorSimple.Direction.FORWARD);
        LB.setDirection(DcMotorSimple.Direction.FORWARD);
        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        RB.setDirection(DcMotorSimple.Direction.REVERSE);
        ramp.setDirection(Servo.Direction.REVERSE);


        LF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        LB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        RB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret1.setPosition(servoPosi);
        turret2.setPosition(servoPosi);

        waitForStart();

        while (opModeIsActive()) {
            mecanumDrive();
            if (gamepad1.aWasPressed()) {
                servoPosition += 0.01;
            }
//            0.04

//0.65
            if (gamepad1.yWasPressed()) {
                servoPosition -= 0.01;
            }

            servoPosition = Math.max(-1, Math.min(1.0, servoPosition));

            ramp.setPosition(servoPosition);
            ramp1.setPosition(servoPosition);

            telemetry.addData("Servo Position", "%.2f", servoPosition);
            telemetry.update();
        }
    }

    public void mecanumDrive() {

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

        LF.setPower(lf * 1);
        LB.setPower(lb * 1);
        RF.setPower(rf * 1);
        RB.setPower(rb * 1);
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