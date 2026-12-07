package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous
public class DriveForwardAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        waitForStart();
        Pose2d initialPose = new Pose2d(0, 63, Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap,initialPose);
        drive.leftBack.setPower(-1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(-1.0);
        sleep(50);
        drive.leftBack.setPower(1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(1.0);
        sleep(125);
        drive.leftBack.setPower(0.0);
        drive.leftFront.setPower(0.0);
        drive.rightBack.setPower(0.0);
        drive.rightFront.setPower(0.0);
    }
}
