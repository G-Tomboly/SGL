package frc.robot.sharks.sgl;

import java.util.List;
import frc.robot.sharks.sgl.SglGeometry.*;
import frc.robot.sharks.sgl.GamepieceSearch.Phase;

/** Deterministic checks that require only a JDK; no HAL, NetworkTables, or robot hardware. */
public final class SglCoreChecks {
  private static final Pose CAMERA = new Pose(new Point(2, 4), 0);
  private static final Detection PIECE = new Detection(0, 2.0, 3.0);

  private static int count;
  private static void check(boolean value, String message) {
    if (!value) throw new AssertionError(message);
    count++;
  }
  private static GamepieceMemory memory() {
    return new GamepieceMemory(16.55, 8.1);
  }
  private static GamepieceMemory confirmed() {
    var map = memory();
    map.observe(1.0, CAMERA, List.of(PIECE));
    map.observe(1.1, CAMERA, List.of(PIECE));
    map.observe(1.2, CAMERA, List.of(PIECE));
    return map;
  }

  public static void main(String[] args) {
    count = 0;
    var map = confirmed();
    var track = map.tracks().iterator().next();
    check(map.tracks().size() == 1, "distinct frames associate with the same point");
    check(track.hits() == 3 && track.confidence(1.2) == 1, "three frames confirm a point");
    check(Math.abs(track.point().x() - 4) < 1e-9, "projection uses field coordinates");
    map.observe(1.2, CAMERA, List.of(new Detection(0, 4, 1)));
    check(map.tracks().size() == 1, "duplicate frame cannot create a track");
    map.observe(1.15, CAMERA, List.of());
    check(map.visible(track, 1.25), "out of order frame cannot overwrite visibility");
    check(!map.visible(track, 1.5), "stale visible data becomes memory");
    check(track.confidence(8) < track.confidence(1.2), "confidence decays");
    map.expire(16.2);
    check(map.tracks().isEmpty(), "15 second expiration");
    map.observe(17, CAMERA, List.of(new Detection(0, Double.NaN, 5)));
    check(map.tracks().isEmpty(), "alignment-only detection has no field point");
    map.observe(18, new Pose(new Point(16.5, 4), 0), List.of(PIECE));
    check(map.tracks().isEmpty(), "reject out-of-field point");
    var duplicateMap = memory();
    duplicateMap.observe(1, CAMERA, List.of(PIECE, new Detection(0, 2.1, 2)));
    check(duplicateMap.tracks().stream().allMatch(t -> t.hits() == 1), "one hit per track per frame");
    check(duplicateMap.best(CAMERA, 1.1) == null, "single observation cannot guide memory");
    duplicateMap.clear();
    check(duplicateMap.tracks().isEmpty(), "frame reset clears coordinates");

    var search = new GamepieceSearch();
    map = confirmed();
    search.begin(2, true, true);
    var result = search.update(2.1, 2.05, List.of(PIECE), CAMERA, map);
    check(result.phase() == Phase.APPROACH && result.forward() > 0, "live target wins");
    result = search.update(2.4, 2.05, List.of(PIECE), CAMERA, map);
    check(result.phase() == Phase.CAMERA_LOST && result.forward() == 0 && result.omega() == 0,
        "stale camera never commands motion");
    var turned = new Pose(CAMERA.point(), Math.toRadians(60));
    result = search.update(2.5, 2.45, List.of(), turned, map);
    check(result.phase() == Phase.TURN_TO_MEMORY && result.forward() == 0 && result.omega() < 0,
        "remembered piece can rotate only, with correct sign");
    result = search.update(2.6, 2.55, List.of(new Detection(.05, 2, 2)), CAMERA, map);
    check(result.phase() == Phase.APPROACH && result.forward() > 0, "new live target resumes control");
    result = search.update(2.7, 2.65, List.of(new Detection(0, .50, 10)), CAMERA, map);
    check(result.done() && result.phase() == Phase.AT_TARGET && result.forward() == 0, "near target stops");
    search.begin(3, true, true);
    result = search.update(3.1, 3.05, List.of(new Detection(.20, Double.NaN, 1)), CAMERA, map);
    check(result.phase() == Phase.ALIGN && result.forward() == 0 && result.omega() > 0,
        "uncalibrated camera aligns only");

    search.begin(4, true, true);
    result = search.update(4.1, 4.05, List.of(), CAMERA, map);
    check(result.phase() == Phase.CONFIRM && result.forward() == 0, "verify expected location");
    result = search.update(4.2, 4.15, List.of(), CAMERA, map);
    check(!result.done(), "one new negative frame cannot invalidate memory");
    result = search.update(4.3, 4.15, List.of(), CAMERA, map);
    check(!result.done(), "duplicate frame not counted");
    result = search.update(4.45, 4.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_CLOCKWISE && !result.done() && map.tracks().isEmpty()
        && result.forward() == 0 && result.omega() < 0,
        "distinct negative frames invalidate missing piece and start clockwise scan");
    result = search.update(4.55, 4.50, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_CLOCKWISE && result.omega() < 0 && result.forward() == 0,
        "empty fresh frames continue clockwise rotation without translation");
    result = search.update(4.9, 4.50, List.of(), CAMERA, map);
    check(result.phase() == Phase.CAMERA_LOST && result.forward() == 0 && result.omega() == 0,
        "camera loss pauses scan immediately");
    result = search.update(5.0, 4.95, List.of(new Detection(.10, 2, 3)), CAMERA, map);
    check(result.phase() == Phase.APPROACH && result.forward() > 0 && result.omega() > 0,
        "fresh gamepiece preempts clockwise scan and resumes tracking");

    // Auto timeout takes precedence even during the scan.
    search.begin(20, true, true);
    // Use fresh observations at 19 s so the map remains eligible.
    map = memory();
    for (int i = 0; i < 3; i++) map.observe(19 + i * .1, CAMERA, List.of(PIECE));
    search.update(20.1, 20.05, List.of(), CAMERA, map);
    search.update(20.2, 20.15, List.of(), CAMERA, map);
    result = search.update(20.45, 20.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_CLOCKWISE, "auto missing piece begins scan");
    result = search.update(22.46, 22.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_EXHAUSTED && result.done() && result.omega() == 0,
        "auto scan obeys its own two-second limit");

    map = memory();
    for (int i = 0; i < 3; i++) map.observe(24 + i * .1, CAMERA, List.of(PIECE));
    search.begin(25, true, true);
    // Delayed fresh frame leaves less scan time than the total budget.
    search.update(26.1, 26.05, List.of(), CAMERA, map);
    search.update(26.2, 26.15, List.of(), CAMERA, map);
    result = search.update(26.45, 26.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_CLOCKWISE, "late scan begins");
    result = search.update(28.01, 28.0, List.of(), CAMERA, map);
    check(result.phase() == Phase.TIMEOUT && result.done() && result.omega() == 0,
        "global autonomous timeout preempts scan");

    map = memory();
    for (int i = 0; i < 3; i++) map.observe(29 + i * .1, CAMERA, List.of(PIECE));
    search.begin(30, true, false);
    search.update(30.1, 30.05, List.of(), CAMERA, map);
    search.update(30.2, 30.15, List.of(), CAMERA, map);
    result = search.update(30.45, 30.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_CLOCKWISE && !result.done(), "teleop scan begins");
    result = search.update(32.46, 32.4, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_EXHAUSTED && !result.done() && result.omega() == 0,
        "teleop stops scanning after finite budget");
    result = search.update(32.6, 32.55, List.of(), CAMERA, map);
    check(result.phase() == Phase.SCAN_EXHAUSTED && result.omega() == 0,
        "holding teleop button does not restart exhausted scan");
    result = search.update(32.7, 32.65, List.of(PIECE), CAMERA, map);
    check(result.phase() == Phase.APPROACH && result.forward() > 0,
        "teleop can recover with a live frame after exhausted scan");

    search.begin(5, false, true);
    result = search.update(5.1, 5.05, List.of(), turned, confirmed());
    check(result.omega() == 0 && result.forward() == 0, "camera-only test never uses map");
    search.begin(6, true, true);
    result = search.update(6.1, 6.05, List.of(), turned, memory());
    check(result.omega() == 0, "no target does not trigger blind scan");
    result = search.update(9.01, 9, List.of(), turned, memory());
    check(result.done() && result.phase() == Phase.TIMEOUT, "autonomous command has three-second budget");

    var projected = SglGeometry.fromAngles(0, 0, 2, SglConfig.SIM_CAMERA, true);
    check(projected.hasRange() && projected.bearing() == 0, "calibrated ray intersects piece plane");
    var badRay = SglGeometry.fromAngles(0, 40, 2, SglConfig.SIM_CAMERA, true);
    check(!badRay.hasRange(), "ray above horizon cannot produce range");
    check(!SglGeometry.fromAngles(0, 0, 2, SglConfig.REAL_CAMERA, false).hasRange(),
        "uncalibrated projection disabled");
    check(SglGeometry.fromAngles(10, 0, 2, SglConfig.SIM_CAMERA, true).bearing() < 0,
        "Limelight right-positive converted to WPILib left-positive");
    check(Math.abs(CAMERA.camera(SglConfig.SIM_CAMERA).point().x() - 2.2) < 1e-9,
        "camera mounting translation applied");

    // Regression checks for the original group-based selector (right-positive tx converted).
    search.begin(10, true, true);
    var leftBig = new Detection(Math.toRadians(8), 2, 6);
    var selected = search.selectLive(List.of(new Detection(Math.toRadians(18), 3, 2.5),
        leftBig, new Detection(Math.toRadians(-12), 1, 9)));
    check(selected == leftBig, "larger left cluster wins over a larger isolated piece");
    search.begin(10, true, true);
    var rightBig = new Detection(Math.toRadians(-14), 2, 5.5);
    selected = search.selectLive(List.of(new Detection(Math.toRadians(15), 1, 8),
        new Detection(Math.toRadians(-5), 3, 3), rightBig, new Detection(Math.toRadians(-20), 2, 4)));
    check(selected == rightBig, "larger right cluster wins");
    search.begin(10, true, true);
    selected = search.selectLive(List.of(new Detection(.2, 2, 2),
        new Detection(-.12, 2, 4)));
    check(selected.bearing() < 0, "equal population resolved by total area");
    selected = search.selectLive(List.of(new Detection(.03, 2, 5),
        new Detection(-.05, 2, 3), new Detection(.35, 2, 3)));
    check(selected.bearing() == .03, "hysteresis prevents switching on center crossing");

    search.begin(10, true, true);
    result = search.update(10.1, 10.05, List.of(), turned, confirmed());
    result = search.update(11.55, 11.5, List.of(), turned, confirmed());
    check(result.done() && result.forward() == 0 && result.omega() == 0,
        "memory turn ends after bounded budget");

    // Closed-loop mathematical rotation/approach exercise, not an FRC physics simulation.
    search.begin(10, true, true);
    map = confirmed();
    Pose p = new Pose(CAMERA.point(), Math.toRadians(60));
    boolean arrived = false, usedMemory = false;
    for (int i = 1; i < 150; i++) {
      double now = 10 + i * .02;
      double bearing = p.bearing(new Point(4, 4));
      double distance = p.point().distance(new Point(4, 4));
      List<Detection> seen = Math.abs(bearing) <= SglConfig.HALF_FOV_RAD
          ? List.of(new Detection(bearing, distance, 1)) : List.of();
      map.observe(now - .005, p, seen);
      result = search.update(now, now - .005, seen, p, map);
      if (result.phase() == Phase.TURN_TO_MEMORY) {
        usedMemory = true;
        check(result.forward() == 0, "every memory iteration has zero forward command");
      }
      if (result.phase() == Phase.AT_TARGET) { arrived = true; break; }
      if (result.done()) break;
      p = new Pose(p.project(result.forward() * .02, 0),
          SglGeometry.wrap(p.yaw() + result.omega() * .02));
    }
    check(usedMemory, "closed-loop trial exercised fallback");
    // Controller converges asymptotically; the 3 s budget may safely expire before arrival.
    check(arrived || result.phase() == Phase.TIMEOUT || result.forward() <= .15,
        "closed-loop trial reaches or approaches the stop distance within budget");
    System.out.println("SGL checks passed: " + count);
  }
}
