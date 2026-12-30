package frc.robot.sharks.autonomous;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class PathCorrectionTrackerTest {
  private static final Pose2d A = new Pose2d(2, 3, Rotation2d.fromDegrees(80));
  private static final Pose2d B = new Pose2d(3, 5, Rotation2d.fromDegrees(20));

  private void finish(PathCorrectionTracker tracker, String name, Pose2d goal, double time) {
    tracker.begin(name, goal, 0, 1);
    tracker.sample(goal);
    tracker.followerOutput("", new ChassisSpeeds(), time, 1);
    tracker.end();
  }

  @Test void singleNamedCommandUsesEachActualEndpointOnce() {
    var tracker = new PathCorrectionTracker();
    finish(tracker, "Path A", A, 2);
    assertEquals(A, tracker.take(2.02, 1).orElseThrow().pose());
    assertTrue(tracker.take(2.03, 1).isEmpty());
    finish(tracker, "Path B", B, 3);
    var target = tracker.take(3.02, 1).orElseThrow();
    assertEquals("Path B", target.pathName());
    assertEquals(B, target.pose());
  }

  @Test void neverUsesCancelledMovingOrUnfinishedPath() {
    var tracker = new PathCorrectionTracker();
    tracker.begin("A", A, 0, 1);
    tracker.sample(A);
    tracker.followerOutput("A", new ChassisSpeeds(), 1, 1); // zero during path, not finish
    tracker.end(); // interrupted
    assertTrue(tracker.take(1.02, 1).isEmpty());

    tracker.begin("B", B, 1, 1); // nonzero goal velocity
    tracker.sample(B);
    tracker.followerOutput("", new ChassisSpeeds(), 2, 1);
    tracker.end();
    assertTrue(tracker.take(2.02, 1).isEmpty());

    tracker.begin("B", B, 0, 1);
    tracker.sample(A); // stale/far sample
    tracker.followerOutput("", new ChassisSpeeds(), 3, 1);
    tracker.end();
    assertTrue(tracker.take(3.02, 1).isEmpty());
  }

  @Test void rejectsOldGoalAndPoseRevisionAndClearsOnNewPath() {
    var tracker = new PathCorrectionTracker();
    finish(tracker, "A", A, 2);
    assertTrue(tracker.take(3.1, 1).isEmpty());
    finish(tracker, "A", A, 4);
    assertTrue(tracker.take(4.02, 2).isEmpty());
    finish(tracker, "A", A, 5);
    tracker.begin("B", B, 0, 1);
    tracker.end();
    assertTrue(tracker.take(5.02, 1).isEmpty());
  }
}
