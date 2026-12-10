package org.firstinspires.ftc.teamcode.TeleOP.manual.Tuner;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "angle")
public class angle_servo extends OpMode {



    public Servo turret1,turret2;
    double[] sidestep={ 0.1,0.05,0.01,0.001 };
    double servoposition = 0.5;
    int stepindex = 1;
    @Override
    public void init() {
        turret1 = hardwareMap.get(Servo.class,"turret1");
        turret2 = hardwareMap.get(Servo.class,"turret2");

        turret1.setDirection(Servo.Direction.FORWARD);
        turret2.setDirection(Servo.Direction.FORWARD);
    }

    @Override
    public void loop() {

        if (gamepad1.aWasPressed()) {
            stepindex = (stepindex + 1) % sidestep.length;
        }

        if (gamepad1.xWasPressed()){
            servoposition += sidestep[stepindex];
        }
        if (gamepad1.bWasPressed()){
            servoposition -= sidestep[stepindex];
        }

        turret1.setPosition(servoposition);
        turret2.setPosition(servoposition);

        telemetry.addData("turret position",servoposition);
        telemetry.addData("Step Size",sidestep[stepindex]);

    }
}