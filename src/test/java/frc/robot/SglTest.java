package frc.robot;

import static frc.robot.sharks.sgl.Localizer.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sharks.sgl.*;
import java.util.List;
import org.junit.jupiter.api.Test;

class SglTest {
  final Localizer map = new Localizer();
  final Pose robot = new Pose(new Point(2, 4), 0);
  final List<Reading> frame = List.of(new Reading(3, 0));

  @Test
  void requiresTwoDistinctFrames() {
    map.frame(0, robot, frame);
    map.frame(0, robot, frame);
    assertNull(map.best(robot, 0, true));
    map.frame(.1, robot, frame);
    assertEquals(1, map.best(robot, .1, true).id());
  }

  @Test
  void rotationAndTranslationPreserveId() {
    map.frame(0, robot, frame);
    map.frame(.1, new Pose(new Point(5, 2), Math.PI / 2), List.of(new Reading(2, 0)));
    assertEquals(1, map.tracks().size());
    assertEquals(2, map.get(1).hits());
    assertEquals(5, map.get(1).p().x(), 1e-6);
  }

  @Test
  void distinctNearbyPiecesAndInvalidReadings() {
    map.frame(
        0,
        robot,
        List.of(
            new Reading(3, 0),
            new Reading(3.1, 0),
            new Reading(-1, 0),
            new Reading(3, 1),
            new Reading(Double.NaN, 0)));
    assertEquals(2, map.tracks().size());
  }

  @Test
  void decayThenExpiration() {
    map.frame(0, robot, frame);
    assertTrue(map.get(1).confidence(10) < map.get(1).confidence(0));
    map.expire(15);
    assertNull(map.get(1));
  }

  @Test
  void noBlindTranslation() {
    map.frame(0, robot, frame);
    map.frame(.1, robot, frame);
    map.frame(.2, robot, List.of());
    assertNull(map.best(robot, .2, false));
    Search search = new Search();
    search.begin(.2, true);
    assertEquals(0, search.update(map, robot, .2).forward());
    assertEquals("Ausente", search.update(map, robot, 1).phase());
    assertTrue(map.tracks().isEmpty());
  }

  @Test
  void newFrameRequiredAfterTrigger() {
    map.frame(0, robot, frame);
    map.frame(.1, robot, frame);
    Search search = new Search();
    search.begin(.1, true);
    assertEquals(0, search.update(map, robot, .1).forward());
    map.frame(.2, robot, frame);
    assertTrue(search.update(map, robot, .2).forward() > 0);
    assertEquals(0, search.update(map, robot, .5).forward());
    assertTrue(search.update(map, robot, 10).done());
  }
}
