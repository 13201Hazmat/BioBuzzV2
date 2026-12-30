package org.firstinspires.ftc.teamcode.opmodes.teleops;

import static com.pedropathing.ivy.commands.Commands.instant;

import org.firstinspires.ftc.teamcode.data.PoseStorage;
import org.firstinspires.ftc.teamcode.HazmatRobot;

import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;
@NextTeleop(name = "TeleOp")
public class TeleOp extends NextOpMode {
	private final HazmatRobot robot;
	private boolean set = false;

	public TeleOp(HazmatRobot robot) {
		super(robot, BulkReadHook.INSTANCE);
		this.robot = robot;

		robot.setActiveOpMode(this);

		robot.setAutoAim(true);
		Trigger.Companion.getDefaultEventLoop().clear();
	}

	@Override
	public void disabledPeriodic() {
		if (!set) {
			robot.setPose(PoseStorage.get());
			set = true;
		}
	}

	@Override
	public void start() {
		robot.init().schedule();
		gp1();
		gp2();
	}

	private void gp1() {
		CommandGamepad gp1 = new CommandGamepad(gamepad1);

		robot.getDrivetrain().startFieldCentricDrive(gamepad1);

		gp1.rightBumper().onTrue(robot.quickReverse());
		gp1.leftStickButton().onTrue(instant(robot::toggleManualTransfer));
		gp1.rightStickButton().onTrue(robot.getIntake().toggleRamp());
		gp1.square().onTrue(instant(robot::relocalize));
		gp1.triangle().onTrue(instant(robot.getDrivetrain()::resetHeading));
		gp1.rightTrigger().isOver(0.2).onTrue(robot.launch());
	}

	private void gp2() {
		CommandGamepad gp2 = new CommandGamepad(gamepad2);

		gp2.rightBumper().onTrue(instant(() -> robot.getLauncher().adjustOffset(true)));
		gp2.leftBumper().onTrue(instant(() -> robot.getLauncher().adjustOffset(false)));

		gp2.rightTrigger().isOver(0.2).onTrue(robot.getLauncher().closeGate());

		gp2.dpadDown().onTrue(instant(robot::toggleAutoAim));

	}

	@Override
	public void periodic() {

		robot.setDebugEnabled(
			gamepad1.left_trigger > 0.2 || gamepad2.left_trigger > 0.2
		);

		if (robot.getTransfer().isFull()){
			gamepad1.rumble(200);
		}
	}
}