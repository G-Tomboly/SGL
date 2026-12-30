package frc.robot.sharks.sgl;

import org.littletonrobotics.junction.AutoLog;

/** Captured observations, not field positions. Replay receives exactly the same inputs. */
public interface GamepieceIO {
  @AutoLog
  class GamepieceIOInputs {
    public double captureTimestamp = -1;
    /** Repeating tuple: bearing radians (left-positive), horizontal range meters, area percent. */
    public double[] detections = new double[0];
  }

  default void updateInputs(GamepieceIOInputs inputs) {}
}
