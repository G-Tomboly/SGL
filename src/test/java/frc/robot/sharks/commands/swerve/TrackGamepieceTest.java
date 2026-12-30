package frc.robot.sharks.commands.swerve;

import frc.robot.sharks.sgl.SglCoreChecks;
import org.junit.jupiter.api.Test;

/** Runs the same dependency-free regression suite in normal Gradle CI. */
class TrackGamepieceTest {
  @Test
  void liveTrackingMemoryFallbackAndGeometry() {
    SglCoreChecks.main(new String[0]);
  }
}
