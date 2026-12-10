package org.firstinspires.ftc.teamcode.TeleOP.manual.Tuner;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Ramp tune")
public class ramp_tune extends OpMode {



    public Servo Ramp,Ramp1;
    double[] sidestep={ 0.1,0.05,0.01,0.001 };
    double servoposition = 0.5;
    int stepindex = 1;
    @Override
    public void init() {
        Ramp = hardwareMap.get(Servo.class,"ramp");
        Ramp1 = hardwareMap.get(Servo.class,"gate");

        Ramp.setDirection(Servo.Direction.FORWARD);
        Ramp1.setDirection(Servo.Direction.REVERSE
        );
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

        Ramp.setPosition(servoposition);
        Ramp1.setPosition(servoposition);

        telemetry.addData("turret position",servoposition);
        telemetry.addData("Step Size",sidestep[stepindex]);

    }
}