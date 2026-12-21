package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.data.Hardware;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.sensors.NextIMU;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.robot.drive.DriveCommands;

public class Drivetrain implements Mechanism {
    private final NextMotor frontLeft = Hardware.frontLeft;
    private final NextMotor frontRight = Hardware.frontRight;
    private final NextMotor backLeft = Hardware.backLeft;
    private final NextMotor backRight = Hardware.backRight;

    private final NextIMU imu = Hardware.imu;

    public Drivetrain() {
        frontLeft.setDirection(NextMotor.Direction.REVERSE);
        frontRight.setDirection(NextMotor.Direction.FORWARD);
        backLeft.setDirection(NextMotor.Direction.REVERSE);
        backRight.setDirection(NextMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));    }

    public void resetHeading() {
        // Robot should face away from driver
        imu.resetYaw();
    }

    public void startFieldCentricDrive(Gamepad gamepad) {
        DriveCommands.mecanumDriveFieldCentric(
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                gamepad,
                () -> imu.getYaw() + Math.PI / 2
        ).schedule();
    }

    public void startDrive(Gamepad gamepad) {
        DriveCommands.mecanumDrive(
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                gamepad
        ).schedule();
    }

    public void debug() {
        Telemetry.log("FL -", frontLeft.getThrottle());
        Telemetry.log("FR -", frontRight.getThrottle());
        Telemetry.log("BL -", backLeft.getThrottle());
        Telemetry.log("BR -", backRight.getThrottle());
    }
}