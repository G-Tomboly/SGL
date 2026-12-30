package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.sharks.sgl.FieldOverlay;
import frc.robot.sharks.sgl.Localizer;
import org.junit.jupiter.api.Test;

class FieldOverlayTest {
  @Test
  void cameraOutlineUsesFieldHeadingAndNominalRange() {
    Pose2d robot = new Pose2d(2, 3, Rotation2d.fromDegrees(90));
    var outline = FieldOverlay.cameraOutline(robot);
    assertEquals(robot, outline.get(0));
    assertEquals(robot, outline.get(outline.size() - 1));
    for (var point : outline.subList(1, outline.size() - 1)) {
      assertEquals(Localizer.RANGE, point.getTranslation().getDistance(robot.getTranslation()), 1e-9);
      assertTrue(point.getY() > robot.getY());
    }
    var center = outline.get(outline.size() / 2);
    assertEquals(2, center.getX(), 1e-9);
    assertEquals(8, center.getY(), 1e-9);
  }

  @Test
  void trailIsBoundedAndClearedBetweenScenarios() {
    FieldOverlay overlay = new FieldOverlay();
    for (int i = 0; i < 150; i++) {
      overlay.updateTrail(new Pose2d(i * 0.1, 2, new Rotation2d()));
    }
    var last = new Pose2d(14.9, 2, new Rotation2d());
    assertEquals(120, overlay.updateTrail(last).size());
    assertEquals(last, overlay.updateTrail(last).get(119));
    overlay.reset();
    assertEquals(1, overlay.updateTrail(new Pose2d()).size());
  }

  @Test
  void missingTargetClearsBearing() {
    assertTrue(FieldOverlay.targetBearing(new Pose2d(), null).isEmpty());
    var track = new Localizer.Track(1, new Localizer.Point(5, 4), 1, 3);
    var line = FieldOverlay.targetBearing(new Pose2d(), track);
    assertEquals(2, line.size());
    assertEquals(5, line.get(1).getX(), 1e-9);
    assertEquals(4, line.get(1).getY(), 1e-9);
  }
}
