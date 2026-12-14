package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;


@Config
public class DriveCodeCommon extends LinearOpMode{



    int GREEN_GREEN_MIN = 80;
    int GREEN_RED_MAX = 70;
    int GREEN_BLUE_MAX = 70;

    double speed = 1.0;
    boolean turretManual = true;


    @Override
    public void runOpMode() throws InterruptedException {
    }

    public void LIGHTS(MecanumDrive drive){
        drive.lights.clearAllAnimations();

        drive.lights.setStripLength(24);
        PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.BLUE);
        solid.setBrightness(100);
        solid.setIndexes(0, 23);           // first LED to last LED
        drive.lights.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);

        drive.lights.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        drive.lights.setDefaultBootArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
        drive.lights.enableDefaultBootArtboard(true);
    }
    public void drives(MecanumDrive drive){
        if (gamepad1.right_bumper) {
            speed = 0.5;
        } else {
            speed = 1.0;
        }
        drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(
                        -gamepad1.left_stick_y*speed,
                        -gamepad1.left_stick_x*speed
                ),
                -gamepad1.right_stick_x*speed
        ));
    }

    public void intake(MecanumDrive drive){
        if(gamepad2.right_trigger_pressed){
            drive.intakeTwo.setPower(-1.0);
        }
        else if(gamepad2.x){
            drive.intakeTwo.setPower(0.5);
        }
        else {
            drive.intakeTwo.setPower(0);
        }
        if(gamepad2.y){
            drive.intakeOne.setPower(-1.0);
            drive.intakeThree.setPower(-1.0);
        }
        else if(gamepad2.x){
            drive.intakeOne.setPower(0.5);
            drive.intakeThree.setPower(0.5);
        }
        else {
            drive.intakeOne.setPower(0);
            drive.intakeThree.setPower(0);
        }
    }
    public void shooter(MecanumDrive drive){
        final int position1 = 0;      // up    = front
        final int position2 = -355;   // right -370
        final int position3 = 739;    // down  = back
        final int position4 = 355;    // left 370
        final int variance = 150;
        if(gamepad2.left_trigger > 0.5){
            if (drive.turret.getCurrentPosition()%1479 > (position1 - variance) && drive.turret.getCurrentPosition()%1479 < (position1 + variance)){
                drive.launcherOne.setVelocity(900);//583
                drive.launcherTwo.setVelocity(1900);
                drive.launcherThree.setVelocity(-1900);
            }
            if ((drive.turret.getCurrentPosition()%1479 > (position2 - variance) && drive.turret.getCurrentPosition()%1479 < (position2 + variance) ) || (drive.turret.getCurrentPosition()%1479 > (position4-variance) && drive.turret.getCurrentPosition()%1479 < (position4+variance))){
                drive.launcherOne.setVelocity(3200);
            }
        } else if (gamepad2.x) {
            drive.launcherOne.setVelocity(-500);
        } else{
            drive.launcherOne.setPower(0.0);
        }
        int presetTarget = -1;
        if (gamepad2.dpad_up) {
            presetTarget = position1;
        } else if (gamepad2.dpad_down) {
            presetTarget = position3;
        } else if (gamepad2.dpad_right) {
            presetTarget = position2;
        } else if (gamepad2.dpad_left) {
            presetTarget = position4;
        }

        if (presetTarget != -1) {
            // target first, then mode, then power: order matters
            drive.turret.setTargetPosition(presetTarget);
            drive.turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            drive.turret.setPower(0.4);
            turretManual = false;
        } else if (gamepad2.left_stick_x > 0.5) {
            drive.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive.turret.setPower(-0.3);
            turretManual = true;
        } else if (gamepad2.left_stick_x < -0.5) {
            drive.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            drive.turret.setPower(0.3);
            turretManual = true;
        } else if (turretManual) {
            // stick just released: hold where it is
            drive.turret.setTargetPosition(drive.turret.getCurrentPosition());
            drive.turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            drive.turret.setPower(0.4);
            turretManual = false;
        }
// no final else: leaving it alone lets it keep moving to the presetx`x`
        /*if (gamepad2.left_bumper){
            drive.hood.setPosition(drive.hood.getPosition() - .1);
        } else if (gamepad2.right_bumper) {
            drive.hood.setPosition(drive.hood.getPosition()+1);
        }*/
    }
}