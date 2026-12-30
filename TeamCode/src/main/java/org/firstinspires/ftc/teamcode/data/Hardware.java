package org.firstinspires.ftc.teamcode.data;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.hardware.sensors.NextDigitalSensor;
import dev.nextftc.hardware.sensors.NextIMU;

public class Hardware {
	private static final double SERVO_CACHE_TOLERANCE = 0.001;
	public static final String fl = "frontLeft";
	public static final String fr = "frontRight";
	public static final String bl = "backLeft";
	public static final String br = "backRight";

	public static final NextMotor frontLeft = new NextMotor(fl);
	public static final NextMotor frontRight = new NextMotor(fr);
	public static final NextMotor backLeft = new NextMotor(bl);
	public static final NextMotor backRight = new NextMotor(br);

	public static final NextMotor intakeMotor = new NextMotor(RobotController.controlHub(), 0);
	public static final NextMotor transferMotor = new NextMotor(RobotController.controlHub(), 0);
	public static final NextMotor leftLauncherMotor = new NextMotor(RobotController.controlHub(), 0);
	public static final NextMotor rightLauncherMotor = new NextMotor(RobotController.controlHub(), 0);

	public static final NextServo leftIntakeRampServo = new NextServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);
	public static final NextServo rightIntakeRampServo = new NextServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);
	public static final NextServo launcherGateServo = new NextServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);
	public static final NextCRServo turretServo1 = new NextCRServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);
	public static final NextCRServo turretServo2 = new NextCRServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);

	public static final NextCRServo turretServo3 = new NextCRServo(
		RobotController.controlHub(), 0, SERVO_CACHE_TOLERANCE
	);

	public static final NextDigitalSensor beamBreak1 = new NextDigitalSensor(RobotController.controlHub(), 0, false);
	public static final NextDigitalSensor beamBreak2 = new NextDigitalSensor(RobotController.controlHub(), 0, false);
	public static final NextDigitalSensor beamBreak3 = new NextDigitalSensor(RobotController.controlHub(), 0, false);
	public static final NextDigitalSensor beamBreak4 = new NextDigitalSensor(RobotController.controlHub(), 0, false);

	public static final RevBlinkinLedDriver led = new RevBlinkinLedDriver(
		RobotController.controlHub().getServoController(), 0
	);

	public static final NextIMU imu = new NextIMU("imu");

}
