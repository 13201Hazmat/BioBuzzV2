/*
 * package org.firstinspires.ftc.teamcode.opmodes.autos.executables;
 * 
 * import com.pedropathing.ivy.Command; import com.pedropathing.ivy.Scheduler;
 * import com.pedropathing.math.Pose;
 * 
 * import org.firstinspires.ftc.teamcode.HazmatRobot; import
 * org.firstinspires.ftc.teamcode.data.PoseStorage; import
 * org.firstinspires.ftc.teamcode.opmodes.auto.setup.Runnables;
 * 
 * import java.util.function.Function;
 * 
 * import dev.nextftc.robot.opmode.NextOpMode;
 * 
 * public abstract class BaseAuto extends NextOpMode {
 * 
 * protected final HazmatRobot robot; protected final Runnables runnables;
 * protected final Pose startingPose;
 * 
 * private final Function<Runnables, Command> autoFactory; private Command auto;
 * private boolean initialized = false;
 * 
 * public BaseAuto( HazmatRobot robot, Function<Runnables, Pose> startingPose,
 * Function<Runnables, Command> autoFactory ) { super(robot);
 * 
 * this.robot = robot; this.runnables = new Runnables(robot); this.startingPose
 * = startingPose.apply(runnables); this.autoFactory = autoFactory;
 * 
 * robot.setAutoAim(false); }
 * 
 * @Override public void start() { auto = autoFactory.apply(runnables);
 * auto.schedule(); }
 * 
 * @Override public void disabledPeriodic() { if (!initialized) {
 * robot.init().schedule(); robot.getFollower().setPose(startingPose);
 * initialized = true; } }
 * 
 * @Override public void periodic() { telemetry.addData("POSE",
 * robot.getFollower().pose()); telemetry.update(); }
 * 
 * @Override public void end() { PoseStorage.save(robot.getFollower().pose());
 * 
 * if (auto != null) { Scheduler.cancel(auto); }
 * 
 * robot.getFollower().stop(); } }
 */
