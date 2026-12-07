package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous
public class BasicBlueAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        waitForStart();
        sleep(15000);
        Pose2d initialPose = new Pose2d(0, 63, Math.toRadians(90));
        MecanumDrive drive = new MecanumDrive(hardwareMap,initialPose);
        drive.launcherOne.setVelocity(1900);//583
        sleep(200);
        drive.intakeOne.setPower(-1.0);
        drive.intakeThree.setPower(-1.0);
        drive.intakeTwo.setPower(-1.0);
        sleep(8000);
        drive.leftBack.setPower(1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(1.0);
        sleep(350);
        drive.leftBack.setPower(-1.0);
        drive.leftFront.setPower(1.0);
        drive.rightBack.setPower(1.0);
        drive.rightFront.setPower(-1.0);
        sleep(1000);
        drive.leftBack.setPower(0);
        drive.leftFront.setPower(0);
        drive.rightBack.setPower(0);
        drive.rightFront.setPower(0);
    }
}
