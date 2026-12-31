package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import java.util.List;
import org.junit.jupiter.api.Test;

class PitCheckRulesTest {
    private static SwerveModuleState at(double mps, double deg) {
        return new SwerveModuleState(mps, Rotation2d.fromDegrees(deg));
    }

    private static SwerveModuleState[] all(double mps, double deg) {
        return new SwerveModuleState[] {at(mps, deg), at(mps, deg), at(mps, deg), at(mps, deg)};
    }

    @Test
    void wheelsDoingAsAskedAreFine() {
        assertEquals(List.of(), PitCheck.wrongWheels(all(0.55, 3), all(0.6, 0)));
        // Turned the other way round and running backward is the same motion.
        assertEquals(List.of(), PitCheck.wrongWheels(all(-0.6, 180), all(0.6, 0)));
    }

    @Test
    void theWheelThatIsWrongIsNamed() {
        var states = all(0.6, 0);
        states[1] = at(0, 0);
        assertEquals(List.of("Front-right"), PitCheck.wrongWheels(states, all(0.6, 0)));
        states[1] = at(-0.6, 0);
        assertEquals(List.of("Front-right"), PitCheck.wrongWheels(states, all(0.6, 0)));
        states[1] = at(0.6, 90);
        assertEquals(List.of("Front-right"), PitCheck.wrongWheels(states, all(0.6, 0)));
    }

    @Test
    void notYetAskedIsNotAPass() {
        assertEquals(4, PitCheck.wrongWheels(all(0, 0), all(0, 0)).size());
    }

    /** maple-sim sets the simulated battery itself, so a flat one is checked here and not in the simulator. */
    @Test
    void aFlatBatteryIsReported() {
        assertEquals(List.of("Change the battery: 11.9 V"), PitCheck.batteryProblem(11.9).stream().toList());
        assertEquals(List.of(), PitCheck.batteryProblem(12.8).stream().toList());
    }
}
