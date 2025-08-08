package org.firstinspires.ftc.teamcode.andy;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(group = "TeleOp")
public class olivia extends LinearOpMode {

    DcMotor frontLeftMotor;
    DcMotor frontRightMotor;
    DcMotor backLeftMotor;
    DcMotor backRightMotor;
    double power = 0;
    @Override
    public void runOpmode() {
        frontLeftMotor = hardwareMap.get(DcMotor.class, "flmotor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "frmotor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "blmotor");
        backRightMotor = hardwareMap.get(DcMotor.class, "brmotor");
        waitForStart();
        while(opModeIsActive()){

        }


    }
}
