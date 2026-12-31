package frc.robot.match;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.RobotContainer;
import frc.robot.commands.PitCheck;
import frc.robot.subsystems.Superstructure.Wanted;
import frc.robot.testutil.AlertProbe;
import frc.robot.testutil.RobotFixture;
import frc.robot.testutil.SimHarness;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

/** The pit check, run the way a person runs it: Test mode, and A held on the controller. */
@Tag("sim")
class PitCheckTest {
    private static final Pose2d OPEN_FIELD = new Pose2d(2.5, 6.5, Rotation2d.kZero);

    private XboxControllerSim pad;
    private RobotContainer r;

    @BeforeEach
    void setUp() {
        r = RobotFixture.reset(OPEN_FIELD, false);
        pad = new XboxControllerSim(0); // needs the HAL, which the fixture starts
        DriverStationSim.setTest(true);
        DriverStationSim.notifyNewData();
        SimHarness.run(0.1);
    }

    @AfterEach
    void tearDown() {
        holdA(false);
        r.sim().setCoralSensorConnected(true);
        r.sim().setWristEncoderConnected(true);
        r.simCamera().setConnected(true);
        CommandScheduler.getInstance().cancelAll();
        SimHarness.enable();
        SimHarness.run(0.2);
    }

    private void holdA(boolean down) {
        pad.setAButton(down);
        pad.notifyNewData();
    }

    private static String result() {
        return SmartDashboard.getString("Pit check/Result", "");
    }

    private static String now() {
        return SmartDashboard.getString("Pit check/Now", "");
    }

    private static String[] problems() {
        return SmartDashboard.getStringArray("Pit check/Problems", new String[0]);
    }

    /** Hold A until the check has an answer, feeding a coral when asked (if {@code feed}). Returns the greatest height. */
    private double runCheck(boolean feed) {
        double highest = 0;
        boolean fed = false;
        holdA(true);
        for (int i = 0; i < 60 / SimHarness.DT; i++) {
            SimHarness.run(SimHarness.DT);
            highest = Math.max(highest, r.sim().trueCarriageIn());
            if (feed && !fed && now().contains("Slide a coral")) {
                r.sim().preloadCoral();
                fed = true;
            }
            if (i > 5 && !result().equals(PitCheck.RUNNING)) {
                break;
            }
        }
        return highest;
    }

    @Test
    void aHealthyRobotIsReady() {
        double highest = runCheck(true);
        assertArrayEquals(new String[0], problems());
        assertEquals(PitCheck.READY, result());
        assertTrue(highest > 64, "it went to full height, not " + highest);
        assertTrue(r.superstructure().hasCoral(), "the coral stays in for the match");
        assertEquals(Wanted.STOW, r.superstructure().wanted());
        assertFalse(r.climber().committed(), "the funnel stayed shut");
    }

    @Test
    void anUnpluggedCameraIsReportedAndRaisesAnAlert() {
        assertFalse(AlertProbe.active("Camera not answering: check its cable"));
        r.simCamera().setConnected(false);
        SimHarness.run(1.3);
        assertTrue(AlertProbe.active("Camera not answering: check its cable"));
        runCheck(true);
        assertArrayEquals(new String[] {"Camera not answering: check its cable"}, problems());
        assertEquals(PitCheck.NOT_READY, result());
        r.simCamera().setConnected(true);
        SimHarness.run(0.2);
        assertFalse(AlertProbe.active("Camera not answering: check its cable"), "clears by itself");
    }

    @Test
    void aBadWristEncoderMeansNothingMoves() {
        r.sim().setWristEncoderConnected(false);
        SimHarness.run(0.3);
        var before = r.sim().truePose().getTranslation();
        double highest = runCheck(false);
        assertEquals(PitCheck.NOT_READY, result());
        assertTrue(java.util.List.of(problems()).contains("Wrist encoder not trusted"));
        assertTrue(highest < 1, "the arm stayed down, not " + highest);
        assertTrue(r.sim().truePose().getTranslation().getDistance(before) < 0.02, "the wheels stayed still");
    }

    @Test
    void lettingGoHalfWayStopsAndStows() {
        holdA(true);
        for (int i = 0; i < 40 / SimHarness.DT && r.sim().trueCarriageIn() < 30; i++) {
            SimHarness.run(SimHarness.DT);
        }
        assertTrue(r.sim().trueCarriageIn() >= 30, "precondition: on its way up");
        holdA(false);
        SimHarness.run(0.1);
        assertEquals(PitCheck.STOPPED, result());
        assertEquals(Wanted.STOW, r.superstructure().wanted());
        SimHarness.run(3);
        assertTrue(r.superstructure().atPose());
    }

    @Test
    void otherButtonsDoNothingInTestMode() {
        pad.setLeftY(-1);
        pad.setRightBumperButton(true);
        pad.setPOV(0);
        pad.notifyNewData();
        var before = r.sim().truePose().getTranslation();
        SimHarness.run(1);
        assertEquals(Wanted.STOW, r.superstructure().wanted());
        assertTrue(r.sim().truePose().getTranslation().getDistance(before) < 0.02);
        pad.setLeftY(0);
        pad.setRightBumperButton(false);
        pad.setPOV(-1);
        pad.notifyNewData();
    }

    @Test
    void inTeleopTheSameButtonOnlyPicksALevel() {
        SimHarness.enable();
        SimHarness.run(0.1);
        SmartDashboard.putString("Pit check/Result", "untouched");
        holdA(true);
        SimHarness.run(0.3);
        assertEquals("untouched", result());
        assertEquals(Wanted.L1, frc.robot.RobotState.get().selectedLevel());
    }
}
