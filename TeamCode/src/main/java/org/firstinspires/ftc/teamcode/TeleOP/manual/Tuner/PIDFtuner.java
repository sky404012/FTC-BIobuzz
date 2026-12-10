package org.firstinspires.ftc.teamcode.TeleOP.manual.Tuner;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class  PIDFtuner extends OpMode {
    public DcMotor intakeM,intake1;
    public DcMotorEx ShootMotor1,ShootMotor2;
    public Servo Gateservosmall,turret1,turret2;

    public double highvelosity = 1500;
    public double lowervelosity = 900;

    double curTargetVelosity = highvelosity;

    double F = 0;
    double P = 0;

    double[] stepSizes = {10.0,1.0,0.1,0.001,0.0001};

    int stepIndex = 1;

    @Override
    public void init(){
        ShootMotor1=hardwareMap.get(DcMotorEx.class,"flywheel1");
        intakeM = hardwareMap.get(DcMotor.class,"intake");
        intake1 = hardwareMap.get(DcMotor.class,"intake1");
        Gateservosmall = hardwareMap.get(Servo.class,"Gate");
//        turret1 = hardwareMap.get(Servo.class,"turret1");
//        turret2 = hardwareMap.get(Servo.class,"turret2");
        ShootMotor2=hardwareMap.get(DcMotorEx.class,"flywheel2");

        ShootMotor1.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeM.setDirection(DcMotorSimple.Direction.FORWARD);
        intake1.setDirection(DcMotorSimple.Direction.REVERSE);
        ShootMotor2.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeM.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        ShootMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        ShootMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        telemetry.addLine("init Complete");
    }
    @Override
    public void loop(){

        if(gamepad1.x){
            intakeM.setPower(1);
            intake1.setPower(1);
        }else {
            intakeM.setPower(0);
            intake1.setPower(0);
        }
        if (gamepad1.yWasPressed()){
            if (curTargetVelosity == highvelosity) {
                curTargetVelosity = lowervelosity;
            } else {curTargetVelosity = highvelosity; }
        }
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.left_trigger >= 0.5){
            Gateservosmall.setPosition(0.14);
        } else {
            Gateservosmall.setPosition(0.44);
        }
        if (gamepad1.dpadLeftWasPressed()){
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()){
            F += stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()){
            P -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.leftBumperWasPressed()){
            curTargetVelosity += 20;
        }
        if (gamepad1.rightBumperWasPressed()){
            curTargetVelosity -= 20;
        }

        // Set new PIDF coefficient
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        ShootMotor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        ShootMotor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        // Set vel
        ShootMotor1.setVelocity(curTargetVelosity);
        ShootMotor2.setVelocity(curTargetVelosity);

        double curVel = ShootMotor1.getVelocity();
        double error = curTargetVelosity - curVel;

        double curVel1 = ShootMotor2.getVelocity();

        telemetry.addData("Target Velocity", curTargetVelosity);
        telemetry.addData("Current Velocity","%.2f",curVel);
        telemetry.addData("Current Velocity","%.2f",curVel1);
        telemetry.addData("Error","%.2f", error);
        telemetry.addLine("--------------------------------");
        telemetry.addData("Tuning P","%.4f(D-Pad U/D)",P);
        telemetry.addData("Tuning F","%.4f(D-Pad L/R)",F);
        telemetry.addData("Step Size","%.4f (B Button)",stepSizes[stepIndex]);

    }

}
