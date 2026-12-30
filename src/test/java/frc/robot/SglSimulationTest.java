package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.PS5ControllerSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.junit.jupiter.api.Test;

/** Full scheduler + DCMotorSim. Run in its own JVM because Logger and AutoBuilder are global. */
class SglSimulationTest {
  private void tick(Robot robot, int cycles) {
    for (int i = 0; i < cycles; i++) {
      SimHooks.stepTimingAsync(.02);
      DriverStationSim.notifyNewData();
      robot.robotPeriodic();
      SmartDashboard.updateValues();
    }
  }

  private double[] pose() {
    return SmartDashboard.getNumberArray("SGL/Campo/Robot", new double[0]);
  }

  @Test
  void bench() {
    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    try (Robot robot = new Robot()) {
      RobotController.setTimeSource(RobotController::getFPGATime);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setAutonomous(true);
      for (int angle : new int[] {115, -115, 60, -60, 90, -90, 150, -150}) {
        SmartDashboard.putNumber("SGL/GiroInicialGraus", angle);
        for (String option :
            new String[] {
              "SGL | Memoria",
              "SGL | So camera",
              "SGL | Peca retirada",
              "TrackingFuel",
              "AutoSquare"
            }) {
          if (angle != 115 && !option.equals("SGL | Memoria") && !option.equals("SGL | So camera"))
            continue;
          DriverStationSim.setEnabled(false);
          SmartDashboard.putString("SGL/Autonomo/selected", option);
          tick(robot, 15);
          DriverStationSim.setEnabled(true);
          DriverStationSim.notifyNewData();
          robot.autonomousInit();
          for (int i = 0; i < 150; i++) {
            tick(robot, 5);
            if (angle == 115 && System.getenv("SGL_REPLAY") != null) {
              System.out.println(
                  "FRAME;"
                      + option
                      + ";"
                      + SmartDashboard.getString("SGL/Estado", "")
                      + ";"
                      + SmartDashboard.getNumber("SGL/TempoBusca_s", 0)
                      + ";"
                      + java.util.Arrays.toString(pose())
                      + ";"
                      + java.util.Arrays.toString(
                          SmartDashboard.getNumberArray("SGL/Mapa", new double[0]))
                      + ";"
                      + SmartDashboard.getNumber("SGL/AlvoID", 0)
                      + ";"
                      + SmartDashboard.getNumberArray("SGL/Campo/Gabarito", new double[0]).length
                          / 3);
            }
          }
          String state = SmartDashboard.getString("SGL/Estado", "");
          double[] p = pose();
          System.out.printf(
              java.util.Locale.ROOT,
              "TRIAL,%d,%s,%s,%.2f,%.3f,%.3f,%.2f%n",
              angle,
              option,
              state,
              SmartDashboard.getNumber("SGL/TempoBusca_s", 0),
              p[0],
              p[1],
              p[2]);
          if (option.contains("retirada")) {
            assertEquals("Ausente", state);
            assertTrue(Math.hypot(p[0] - 2, p[1] - 4) < .05);
          } else if (option.equals("AutoSquare")) {
            assertTrue(Math.hypot(p[0] - 1.257, p[1] - 7.38) < .15);
          } else {
            assertEquals("Chegou", state, option);
            double distance =
                option.equals("TrackingFuel")
                    ? Math.hypot(p[0] - 4, p[1] - 7.15)
                    : Math.hypot(p[0] - 5, p[1] - 4);
            if (angle == 60) distance = Math.min(distance, Math.hypot(p[0] - 4, p[1] - 7.15));
            assertTrue(distance < .65, option);
          }
          robot.autonomousExit();
        }
      }
      DriverStationSim.setAutonomous(false);
      var pad = new PS5ControllerSim(0);
      pad.setLeftY(-.85);
      double x = pose()[0];
      tick(robot, 50);
      assertTrue(pose()[0] > x + .4, "Virtual DualSense: forward");
      pad.setLeftY(0);
      double y = pose()[1];
      pad.setLeftX(-.85);
      tick(robot, 40);
      assertTrue(pose()[1] > y + .25, "DualSense: left increases field Y");
      pad.setLeftX(0);
      // Axis 2 was used by the previous profile; it must no longer command yaw.
      double yawBefore = pose()[2];
      DriverStationSim.setJoystickAxis(0, 2, -.85);
      tick(robot, 30);
      assertEquals(yawBefore, pose()[2], 2.0, "Axis 2 must not rotate the robot");
      DriverStationSim.setJoystickAxis(0, 2, 0);
      DriverStationSim.setJoystickAxis(0, 3, -.75);
      tick(robot, 30);
      assertTrue(pose()[2] > 15, "Virtual DualSense: axis 3 rotates counterclockwise");
      DriverStationSim.setJoystickAxis(0, 3, 0);
      tick(robot, 20);
      pad.setTriangleButton(true);
      tick(robot, 10);
      pad.setTriangleButton(false);
      tick(robot, 10);
      assertEquals(2, pose()[0], .05);
      assertEquals(4, pose()[1], .05);
      boolean slow = SmartDashboard.getBoolean("SGL/ModoLento", false);
      pad.setCrossButton(true);
      tick(robot, 10);
      pad.setCrossButton(false);
      assertNotEquals(slow, SmartDashboard.getBoolean("SGL/ModoLento", false));
      pad.setR1Button(true);
      tick(robot, 15);
      assertTrue(SmartDashboard.getNumber("SGL/AlvoID", 0) > 0);
      pad.setR1Button(false);
      tick(robot, 10);
      assertEquals("Cancelado", SmartDashboard.getString("SGL/Estado", ""));
      pad.setCircleButton(true);
      tick(robot, 15);
      pad.setCircleButton(false);
      assertEquals(0, SmartDashboard.getNumber("SGL/Visiveis", -1));
      pad.setL1Button(true);
      tick(robot, 10);
      assertEquals("Varredura", SmartDashboard.getString("SGL/Estado", ""));
      DriverStationSim.setJoystickAxisCount(0, 0);
      tick(robot, 30);
      assertFalse(SmartDashboard.getBoolean("SGL/ControleTeleop", true));
      assertEquals("Cancelado", SmartDashboard.getString("SGL/Estado", ""));
      robot.disabledInit();
    } finally {
      SimHooks.resumeTiming();
    }
  }
}
