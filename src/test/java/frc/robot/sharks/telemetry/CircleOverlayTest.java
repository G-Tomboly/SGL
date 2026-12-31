package frc.robot.sharks.telemetry;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

class CircleOverlayTest {
  private static Pose2d at(double x, double y) { return new Pose2d(x, y, Rotation2d.kZero); }

  @Test void circleUsesPhysicalRadiusAndClosesWithoutJoiningObjects() {
    Pose2d center = at(3.6, 4);
    var points = CircleOverlay.outline(center, AdvantageScopeView.FUEL_RADIUS_M);
    assertEquals(CircleOverlay.SEGMENTS + 1, points.length);
    assertEquals(points[0], points[points.length - 1]);
    for (var point : points)
      assertEquals(0.075, point.getTranslation().getDistance(center.getTranslation()), 1e-9);
    assertEquals(0, CircleOverlay.outline(at(Double.NaN, 4), 0.075).length);
  }

  @Test void slotsAppearAtStartupAndDisappearWhenPhysicalPiecesAreRemoved() {
    var layer = new CircleOverlay("Fuel", 0.075, 6);
    Map<String, Pose2d[]> data = new LinkedHashMap<>();
    layer.publish(List.of(at(2, 2), at(4, 4)), 1, data::put);
    assertEquals(6, data.size());
    assertEquals(17, data.get("Fuel/001").length);
    assertEquals(17, data.get("Fuel/002").length);
    assertEquals(0, data.get("Fuel/003").length);
    layer.publish(List.of(at(4, 4)), 1.02, data::put);
    assertEquals(4.075, data.get("Fuel/001")[0].getX(), 1e-9);
    assertEquals(0, data.get("Fuel/002").length);
    layer.publish(List.of(), 1.04, data::put);
    assertTrue(data.values().stream().allMatch(points -> points.length == 0));
  }

  @Test void competitionOverlayExpandsAndClearsEvenDuringRateLimit() {
    var layer = new CircleOverlay("Fuel", 0.075, 6);
    var pieces = new ArrayList<Pose2d>();
    for (int i = 0; i < 120; i++) pieces.add(at(i * 0.1, 4));
    Map<String, Pose2d[]> data = new LinkedHashMap<>();
    layer.publish(pieces, 1, data::put);
    assertEquals(120, data.size());
    assertEquals(17, data.get("Fuel/120").length);
    data.clear();
    layer.publish(pieces, 1.02, data::put);
    assertTrue(data.isEmpty(), "Large overlays are rate-limited");
    layer.publish(List.of(at(2, 2)), 1.03, data::put);
    assertEquals(120, data.size());
    assertEquals(0, data.get("Fuel/120").length);
  }
}
