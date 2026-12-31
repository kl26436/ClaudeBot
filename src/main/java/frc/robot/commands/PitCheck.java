package frc.robot.commands;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;
import frc.robot.config.RobotConstants.DriveK;
import frc.robot.subsystems.Superstructure.Wanted;
import frc.robot.subsystems.climber.Climber;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * Checks the whole robot between matches while one button is held, for someone who neither drives nor
 * programs. The robot is on blocks with room above it. It reads every device, then runs the wheels,
 * arm, claw and coral rollers in turn, and says on the dashboard what it is doing and what it found:
 *
 * <ul>
 *   <li>{@code Pit check/Now}: what it is doing, or what the person has to do
 *   <li>{@code Pit check/Result}: {@link #READY}, {@link #NOT_READY}, or why it has no answer yet
 *   <li>{@code Pit check/Problems}: one line for each problem found
 * </ul>
 *
 * <p>Letting go of the button stops the wheels and stows. If a device is silent or an axis is not
 * trusted, nothing is moved at all. The climber is never moved: that would open the funnel for good.
 */
public class PitCheck extends Command {
    public static final String READY = "READY TO PLAY";
    public static final String NOT_READY = "NOT READY";
    public static final String RUNNING = "Checking. Keep holding A";
    public static final String STOPPED = "NOT FINISHED. Hold A until it is done";

    /** A rested battery below this will not last a match. */
    static final double MIN_BATTERY_V = 12.3; // PLACEHOLDER(tuning)

    static final double WHEEL_SPEED_MPS = 0.6; // PLACEHOLDER(tuning)
    /** Turning on the spot, as a fraction of full rotation stick. */
    static final double TURN_STICK = 0.15; // PLACEHOLDER(tuning)

    /** A wheel may be off its target velocity, in speed and direction together, by this fraction of it. */
    static final double WHEEL_TOLERANCE = 0.35; // PLACEHOLDER(tuning)

    /** Rollers turning at least this fast are running. */
    static final double ROLLER_MIN_RPS = 2; // PLACEHOLDER(tuning)

    /** How long a wheel or roller has to look right to count. */
    static final double HOLD_S = 0.3;

    /** Quiet devices get this long to be heard from before they count as missing. */
    static final double LISTEN_S = 0.6;

    /** Homing gets this long after enabling. */
    static final double HOME_WAIT_S = 8;

    static final double FEED_WAIT_S = 20;

    private static final String[] WHEELS = {"Front-left", "Front-right", "Rear-left", "Rear-right"};

    /**
     * One thing to try. It passes as soon as {@code good} is true and fails with {@code problem} after
     * {@code timeoutS}. After a failed step with {@code stopIfBad}, nothing more is moved.
     */
    private record Step(
            String say,
            double timeoutS,
            Runnable start,
            BooleanSupplier good,
            Supplier<String> problem,
            boolean stopIfBad) {}

    private final RobotContainer r;
    private final List<Step> steps = new ArrayList<>();
    private final List<String> problems = new ArrayList<>();
    private Debouncer steady = new Debouncer(HOLD_S);
    private int at;
    private double stepStartS;
    private boolean done;

    public PitCheck(RobotContainer r) {
        this.r = r;
        addRequirements(r.drive(), r.superstructure(), r.climber());
        setName("Pit check");
        var s = r.superstructure();

        steps.add(new Step(
                "Reading every motor and sensor", HOME_WAIT_S, () -> {},
                () -> inStep() >= LISTEN_S && r.elevator().isHomed() && r.wrist().isTrusted()
                        && DeviceCheck.silentNow().isEmpty(),
                () -> "", false)); // what is wrong is worked out by readSensors()
        wheels("Wheels: forward", WHEEL_SPEED_MPS / DriveK.MAX_SPEED_MPS, 0, 0);
        wheels("Wheels: sideways", 0, WHEEL_SPEED_MPS / DriveK.MAX_SPEED_MPS, 0);
        wheels("Wheels: turning", 0, 0, TURN_STICK);
        steps.add(new Step(
                "Arm: low", 4,
                () -> {
                    r.drive().stopDriving();
                    s.setWanted(Wanted.PROCESSOR);
                },
                s::atPose, () -> "Arm did not reach its low position", true));
        steps.add(new Step(
                "Claw rollers", 2, () -> s.requestRelease(true),
                () -> steady.calculate(r.claw().velocityRps() < -ROLLER_MIN_RPS),
                () -> "Claw rollers did not spin", false));
        steps.add(new Step(
                "LOOK UP. It goes to full height next", 3, () -> s.requestRelease(false),
                () -> inStep() >= 2.5, () -> "", false));
        steps.add(new Step(
                "Arm: full height", 5, () -> s.setWanted(Wanted.NET),
                s::atPose, () -> "Elevator or wrist did not reach full height", true));
        steps.add(new Step(
                "Arm: folding away", 5, () -> s.setWanted(Wanted.STOW),
                s::atPose, () -> "Arm did not fold away", true));
        steps.add(new Step(
                "Coral rollers", 4, () -> s.setWanted(Wanted.STATION_INTAKE),
                () -> s.hasCoral() || (s.atPose() && steady.calculate(r.coral().velocityRps() > ROLLER_MIN_RPS)),
                () -> "Coral rollers did not spin", true));
        steps.add(new Step(
                "Slide a coral in from the back", FEED_WAIT_S, () -> {}, s::hasCoral,
                () -> "Coral sensor never saw a coral", false));
        steps.add(new Step(
                "Arm: folding away", 5, () -> s.setWanted(Wanted.STOW),
                s::atPose, () -> "Arm did not fold away", true));
    }

    private void wheels(String say, double x, double y, double omega) {
        steps.add(new Step(
                say, 3, () -> r.drive().setTeleopInput(x, y, omega),
                () -> steady.calculate(wrongWheels(r.drive().moduleStates(), r.drive().moduleTargets()).isEmpty()),
                () -> say + ": check " + String.join(", ", wrongWheels(r.drive().moduleStates(), r.drive().moduleTargets())),
                false));
    }

    /** The wheels that are not doing what they were asked to, in speed or in direction, by name. */
    static List<String> wrongWheels(SwerveModuleState[] states, SwerveModuleState[] targets) {
        List<String> wrong = new ArrayList<>();
        for (int i = 0; i < WHEELS.length; i++) {
            double tv = targets[i].speedMetersPerSecond;
            double sv = states[i].speedMetersPerSecond;
            double ex = sv * states[i].angle.getCos() - tv * targets[i].angle.getCos();
            double ey = sv * states[i].angle.getSin() - tv * targets[i].angle.getSin();
            boolean asked = Math.abs(tv) >= 0.1; // still speeding up otherwise
            if (!asked || !(Math.hypot(ex, ey) <= WHEEL_TOLERANCE * Math.abs(tv))) {
                wrong.add(WHEELS[i]);
            }
        }
        return wrong;
    }

    static Optional<String> batteryProblem(double volts) {
        return volts < MIN_BATTERY_V
                ? Optional.of(String.format("Change the battery: %.1f V", volts))
                : Optional.empty();
    }

    private double inStep() {
        return Timer.getFPGATimestamp() - stepStartS;
    }

    /** Everything that can be read without moving. Returns whether it is safe to go on and move. */
    private boolean readSensors() {
        int before = problems.size();
        for (String name : DeviceCheck.silentNow()) {
            problems.add("Not answering: " + name);
        }
        if (!r.elevator().isHomed()) {
            problems.add("Elevator does not know its height");
        }
        if (!r.wrist().isTrusted()) {
            problems.add("Wrist encoder not trusted");
        }
        if (r.climber().committed() || r.climber().state() != Climber.State.STOWED) {
            problems.add("Climber needs its pit reset");
        }
        if (r.superstructure().hasAlgae()) {
            problems.add("Take the ball out of the claw, then start again");
        }
        boolean safe = problems.size() == before;

        batteryProblem(RobotController.getBatteryVoltage()).ifPresent(problems::add);
        if (!r.vision().cameraConnected()) {
            problems.add("Camera not answering: check its cable");
        }
        if (!r.elevator().homeSwitchSeen()) {
            problems.add("Elevator home switch not seen");
        }
        if (!r.superstructure().coralSensorOnline()) {
            problems.add("Coral sensor offline");
        }
        if (!r.superstructure().algaeSensorOnline()) {
            problems.add("Algae sensor offline");
        }
        return safe;
    }

    @Override
    public void initialize() {
        problems.clear();
        done = false;
        if (DriverStation.isFMSAttached()) {
            finish("Not on a field");
            return;
        }
        // Battery sag from moving would read as a bad battery, so nothing moves before readSensors().
        r.superstructure().setWanted(Wanted.STOW);
        publish(RUNNING);
        startStep(0);
    }

    private void startStep(int n) {
        at = n;
        stepStartS = Timer.getFPGATimestamp();
        steady = new Debouncer(HOLD_S);
        Step step = steps.get(n);
        step.start().run();
        say(String.format("%d of %d. %s", n + 1, steps.size(), step.say()));
    }

    @Override
    public void execute() {
        if (done) {
            return;
        }
        Step step = steps.get(at);
        boolean good = step.good().getAsBoolean();
        if (!good && inStep() < step.timeoutS()) {
            return;
        }
        boolean goOn = true;
        if (at == 0) {
            goOn = readSensors();
        } else if (!good) {
            problems.add(step.problem().get());
            goOn = !step.stopIfBad();
        }
        publish(RUNNING);
        if (!goOn) {
            finish("Stopped early. Fix this, then start again");
        } else if (at + 1 == steps.size()) {
            finish("Done. Press Enter to disable it");
        } else {
            startStep(at + 1);
        }
    }

    private void finish(String now) {
        done = true;
        say(now);
        publish(problems.isEmpty() && at + 1 == steps.size() ? READY : NOT_READY);
    }

    @Override
    public boolean isFinished() {
        return done;
    }

    @Override
    public void end(boolean interrupted) {
        r.drive().stopDriving();
        r.superstructure().requestRelease(false);
        r.superstructure().setWanted(Wanted.STOW);
        if (interrupted) {
            say("Stopped");
            publish(STOPPED);
        }
    }

    private static void say(String now) {
        SmartDashboard.putString("Pit check/Now", now);
        Logger.recordOutput("PitCheck/Now", now);
    }

    private void publish(String result) {
        String[] list = problems.toArray(new String[0]);
        SmartDashboard.putString("Pit check/Result", result);
        SmartDashboard.putStringArray("Pit check/Problems", list);
        Logger.recordOutput("PitCheck/Result", result);
        Logger.recordOutput("PitCheck/Problems", list);
    }
}
