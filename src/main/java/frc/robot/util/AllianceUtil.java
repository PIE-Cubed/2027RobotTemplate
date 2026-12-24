package frc.robot.util;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import java.util.Optional;

/**
 * REBUILT hub activation helper.
 *
 * matchTime behavior:
 * - Autonomous: counts down from ~20 to 0
 * - Teleop: counts down from ~140 to 0
 */
public final class AllianceUtil {

    // Prevent construction
    public AllianceUtil() {}
    // private AllianceUtil() {}

    // CONSTANTS
    private static final double ENDGAME_SECONDS = 30.0;

    /**
     * Checks if we are the red alliance
     *
     * @return isRedAlliance
     */
    public static boolean isRedAlliance() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        return alliance.isPresent() && alliance.get() == Alliance.RED;
    }

    public static boolean isEndgame(double matchTime) {
        if (matchTime <= ENDGAME_SECONDS) {
            return true;
        } else {
            return false;
        }
    }
}
