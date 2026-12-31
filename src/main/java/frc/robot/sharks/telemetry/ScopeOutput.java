package frc.robot.sharks.telemetry;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.Publisher;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

/**
 * Publishes the curated view twice: direct, typed NT topics for live dashboards,
 * and normal AdvantageKit outputs for log playback. Publishers are retained for
 * the life of the view so empty arrays (including removed Fuel) never unpublish.
 */
final class ScopeOutput implements AutoCloseable {
  private final NetworkTableInstance nt;
  private final Map<String, Publisher> publishers = new HashMap<>();

  ScopeOutput(NetworkTableInstance nt) { this.nt = nt; }

  @SuppressWarnings("unchecked")
  void put(String key, Pose2d pose) {
    var publisher = (StructPublisher<Pose2d>) publishers.computeIfAbsent(key,
        k -> nt.getStructTopic("/" + k, Pose2d.struct).publish());
    publisher.set(pose);
    Logger.recordOutput(key, pose);
  }

  @SuppressWarnings("unchecked")
  void put(String key, Pose2d[] poses) {
    var publisher = (StructArrayPublisher<Pose2d>) publishers.computeIfAbsent(key,
        k -> nt.getStructArrayTopic("/" + k, Pose2d.struct).publish());
    publisher.set(poses);
    Logger.recordOutput(key, poses);
  }

  void put(String key, double value) {
    var publisher = (DoublePublisher) publishers.computeIfAbsent(key,
        k -> nt.getDoubleTopic("/" + k).publish());
    publisher.set(value);
    Logger.recordOutput(key, value);
  }

  void put(String key, boolean value) {
    var publisher = (BooleanPublisher) publishers.computeIfAbsent(key,
        k -> nt.getBooleanTopic("/" + k).publish());
    publisher.set(value);
    Logger.recordOutput(key, value);
  }

  void put(String key, String value) {
    var publisher = (StringPublisher) publishers.computeIfAbsent(key,
        k -> nt.getStringTopic("/" + k).publish());
    publisher.set(value);
    Logger.recordOutput(key, value);
  }

  @Override public void close() {
    publishers.values().forEach(Publisher::close);
    publishers.clear();
  }
}
