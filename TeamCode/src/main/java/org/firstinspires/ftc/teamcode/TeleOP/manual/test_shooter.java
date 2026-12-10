package org.firstinspires.ftc.teamcode.TeleOP.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "test_shooter")
public class test_shooter extends LinearOpMode {

    CRServo turret1, turret2;
    AnalogInput turretEnc;
    double turretposition = 0.0;

    @Override
    public void runOpMode() {
        turret1 = hardwareMap.get(CRServo.class, "turret1");
        turret2 = hardwareMap.get(CRServo.class, "turret2");
        turretEnc = hardwareMap.get(AnalogInput.class, "turretEnc");

        telemetry.addLine("Turret Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            turretControl();
        }
    }

    public void turretControl() {
        if (gamepad1.right_bumper) {
            turretposition += 0.001;
        } else if (gamepad1.left_bumper) {
            turretposition -= 0.001;
        }

        if (gamepad1.y) {
            turretposition = 0.0;
        }

        turretposition = Math.max(-1.0, Math.min(1.0, turretposition));

        turret1.setPower(turretposition);
        turret2.setPower(turretposition);

        telemetry.addData("Turret Power", "%.3f", turretposition);
        telemetry.addData("Turret voltage", "%.3f", turretEnc.getVoltage());
        telemetry.update();
    }
}