package frc.robot.sharks.simulation;

/** Runs without vendor dependencies: verifies the timebase contract used by all five sensors. */
public final class MapleTimingChecks {
  private static int checks;
  private static void check(boolean result, String description) {
    if (!result) throw new AssertionError(description);
    checks++;
  }
  private static boolean near(double a, double b) { return Math.abs(a - b) < 1e-9; }

  public static void main(String[] args) {
    checks = 0;
    var clock = new MapleOdometryClock(4, 0.020);
    check(near(clock.substepSeconds(), 0.005), "20 ms / 4 = 5 ms, not 1.25 ms");
    check(clock.timestamps().length == 0, "no synthetic samples before first physics step");
    clock.recordStep(1.0);
    var frame = clock.timestamps();
    check(frame.length == 4 && near(frame[0], .985) && near(frame[3], 1), "four cached sample times");
    for (int i = 1; i < frame.length; i++)
      check(near(frame[i] - frame[i - 1], .005), "5 ms normal spacing");
    frame[0] = 999;
    check(near(clock.timestamps()[0], .985), "consumer cannot mutate shared timestamps");
    clock.recordStep(1.02);
    check(clock.timestamps()[0] > 1, "next frame is newer");
    clock.recordStep(1.025);
    frame = clock.timestamps();
    check(frame[0] > 1.02 && near(frame[3], 1.025), "host jitter does not duplicate timestamps");
    clock.recordStep(1.025);
    check(clock.timestamps().length == 0, "duplicate step time cannot be fused twice");
    clock.recordStep(Double.NaN);
    check(clock.latestTimestamp() < 0, "invalid timestamp has no sample");
    clock.recordStep(1.045);
    clock.clearBatch();
    check(clock.timestamps().length == 0, "teleport clears old samples");
    clock.recordStep(1.065);
    check(clock.timestamps()[0] > 1.045, "fresh physical frame after reset");
    System.out.println("MapleSim timing checks passed: " + checks);
  }
}
