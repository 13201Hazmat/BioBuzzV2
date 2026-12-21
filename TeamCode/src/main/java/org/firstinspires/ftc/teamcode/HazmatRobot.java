package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.onInterrupt;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.data.math.Calc.TurretPoses;
import org.firstinspires.ftc.teamcode.mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Launcher;
import org.firstinspires.ftc.teamcode.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.mechanisms.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Set;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextUtility;

public class HazmatRobot implements NextRobot {

	private Follower follower;
	private final Intake intake;
	private final Transfer transfer;
	private final Turret turret;
	private final Launcher launcher;
	private final Drivetrain drivetrain;

	private boolean isLaunching = false;
	private boolean isTransferManual = false;
	private boolean autoAim = true;
	private boolean debugEnabled = false;

	private NextOpMode activeOpMode = null;
	private static final PoseFactory f = PoseFactory.degrees();
	public final Pose hpCorner = f.of(7.9, 132, -90);

	private static final double HIVE_THRESHOLD = 70.5;
	private static final double HIVE_DEADZONE = 2.0;

	@Nullable
	public NextOpMode getActiveOpMode() {
		return activeOpMode;
	}

	public void setActiveOpMode(@Nullable NextOpMode activeOpMode) {
		if (activeOpMode != null) {
			offAll();
		}
		this.activeOpMode = activeOpMode;
	}

	public HazmatRobot() {
		drivetrain = new Drivetrain();
		intake = new Intake();
		transfer = new Transfer(() -> isLaunching);
		launcher = new Launcher();
		turret = new Turret();
	}

	public Intake getIntake() {
		return intake;
	}

	public Turret getTurret() {
		return turret;
	}

	public Transfer getTransfer() {
		return transfer;
	}

	public Launcher getLauncher() {
		return launcher;
	}

	public Drivetrain getDrivetrain() {
		return drivetrain;
	}

	public Follower getFollower() {
		if (follower == null) {
			follower = Constants.create(RobotController.hardwareMap());
		}
		return follower;
	}

	public Command moveToPoint(com.pedropathing.paths.Path path) {
		return follow(getFollower(), path);
	}

	public Pose getPose() {
		return getFollower().pose();
	}

	public Velocity getVelocity() {
		return getFollower().velocity();
	}

	public void setPose(Pose pose) {
		getFollower().setPose(pose);
	}

	@NonNull
	@Override
	public Set<Mechanism> getMechanisms() {
		return Set.of(intake, transfer, launcher, turret, drivetrain);
	}

	public void toggleManualTransfer() {
		isTransferManual = !isTransferManual;
	}

	public void setManualTransferTrue() {
		isTransferManual = true;
	}

	public void setDebugEnabled(boolean on) {
		debugEnabled = on;
	}

	public void setAutoAim(boolean enabled) {
		autoAim = enabled;

		if (!enabled) {
			turret.stop();
		}
	}

	public void toggleAutoAim() {
		setAutoAim(!autoAim);
	}

	public boolean isUtilityOpMode() {
		return activeOpMode != null && activeOpMode.getClass().isAnnotationPresent(NextUtility.class);
	}

	public void relocalize() {
		setPose(hpCorner);
	}
	public void setTargetPose(Pose current) {
		if (current.y() > HIVE_THRESHOLD + HIVE_DEADZONE) {
			TurretPoses.targetPose = TurretPoses.farHive;
		} else if (current.y() < HIVE_THRESHOLD - HIVE_DEADZONE) {
			TurretPoses.targetPose = TurretPoses.audienceHive;
		}
	}

	public Command init() {
		return parallel(
			intake.init(),
			launcher.init()
		);
	}

	public void offAll() {
		intake.off();
		transfer.off();
	}

	public Command launch() {
		return sequential(
			instant(() -> isLaunching = true),
			launcher.openGate(),
			waitMs(250),
			transfer.setForward(),
			intake.setForward(),
			waitMs(1500),
			transfer.setOff(),
			launcher.closeGate(),
			instant(() -> isLaunching = false)
		).raceWith(onInterrupt(() -> {
			isLaunching = false;
		}));
	}

	public void debugAll() {
		transfer.debug();
		intake.debug();
		launcher.debug();
		turret.debug();
	}

	public void updateStates() {
		if (isLaunching || isUtilityOpMode())
			return;

		int count = transfer.getBallCount();

		if (count >= 2) {
			launcher.autoSetVelocity(getPose());
		} else {
			launcher.setIdle();
		}

		if (!isTransferManual) {
			transfer.off();

			if (count == 4) {
				intake.off();
			} else {
				intake.forward();
			}
		}
	}

	public Command quickReverse() {
		return sequential(
			instant(() -> isTransferManual = true),
			intake.setReverse(),
			waitMs(500),
			instant(() -> isTransferManual = false)
		).raceWith(onInterrupt(() -> isTransferManual = false));
	}

	@Override
	public void periodic() {
		getFollower().update();

		if (!isUtilityOpMode()) {
			setTargetPose(getPose());
			updateStates();

			if (autoAim) {
				turret.trackGoal(TurretPoses.targetPose, getPose());
			}
		}

		if (debugEnabled) {
			debugAll();
		}
	}
}