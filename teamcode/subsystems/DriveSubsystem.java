package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;

import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtils;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.utils.PIDController;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;


@TeleOp
public class DriveSubsystem {
    //Hardware
    private DcMotorEx fl, fr, bl, br;


    public void initialize(HardwareMap hwMap) {
        fl = hwMap.get(DcMotorEx.class, "left_front_motor");
        fr = hwMap.get(DcMotorEx.class, "right_front_motor");
        bl = hwMap.get(DcMotorEx.class, "left_back_motor");
        br = hwMap.get(DcMotorEx.class, "right_back_motor");

        fl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        fl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        br.setDirection(DcMotorEx.Direction.REVERSE);
        fl.setDirection(DcMotorEx.Direction.REVERSE);
        bl.setDirection(DcMotorEx.Direction.REVERSE);
        fr.setDirection(DcMotorEx.Direction.REVERSE);
    }
    /**
     * Helper method to consolidate the motor power math
     *
     */
    private void applyMotorPower(double y, double x, double rx) {
//        double currentVoltage = batteryVoltageSensor.getVoltage();
        // We cap the voltage at 12 to ensure we don't try to "overdrive"
        // when the battery is low, which could cause brownouts.
//        double voltageScale = 12.0 / currentVoltage;
//        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
//        double scale = voltageScale / denominator;

        fl.setPower((y + x + rx));
        fr.setPower((y - x - rx));
        bl.setPower((y - x + rx));
        br.setPower((y + x - rx));
    }

    public void gamepadDrive(Gamepad controller) {
        // Get raw values and apply deadband/cubing
        double rawX = (Math.abs(controller.left_stick_x) > 0.05) ? controller.left_stick_x : 0;
        double rawY = (Math.abs(controller.left_stick_y) > 0.05) ? -controller.left_stick_y : 0;
        double rawRx = (Math.abs(controller.right_stick_x) > 0.05) ? controller.right_stick_x : 0;
        // Exponential Shaping (Cubing the inputs) to make robot nicer to drive
        // Cubing preserves the negative/positive sign automatically
        double x = Math.pow(rawX, 3);
        double y = Math.pow(rawY, 3);
        double rx = Math.pow(rawRx, 3);
//        if (acceleration) {
//            x = x/2;
//            y = y/2;
//        }

//        double currentHeadingDeg = Math.toDegrees(getHeading());

//        // Heading Lock Logic
//        if (Math.abs(rx) > 0.01) {
//            // Driver is actively turning: Update target to current heading
//            targetHeading = currentHeadingDeg;
//            isLocking = false;
//        } else if (Math.abs(x) > 0.01 || Math.abs(y) > 0.01) {
//            // Driver is moving but NOT turning: Use PID to maintain heading
//            double error = angleWrap(targetHeading - currentHeadingDeg);
//            rx = headingPID.calculate(error);
//            isLocking = true;
//        } else {
//            isLocking = false;
//        }

//        if (FieldOriented) {
//            double botHeading = getHeading();
//            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading); // rotated X
//            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading); // rotated Y
//            // Slightly increase rotation power to counteract added friction during strafing
//            applyMotorPower(rotY, rotX * 1.1, rx);
//        } else {
            applyMotorPower(y, x, rx);
//        }
//        TelemetryUtils.addData("Heading Lock", isLocking ? "ON" : "OFF");
//        TelemetryUtils.addData("Target Heading", targetHeading);

    }

}