package com.therekrab.autopilot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.wpilib.units.Units.MetersPerSecond;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class AutopilotTest {
  @Test
  void calculatesFieldRelativeVelocityFromRobotRelativeVelocity() {
    var autopilot = new Autopilot(new APProfile(new APConstraints(3.0, 2.0, 10.0)));
    var current = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0));
    var speeds = new ChassisVelocities(1.0, 0.0, 0.0);
    var target = new APTarget(new Pose2d(0.0, 2.0, Rotation2d.ZERO));

    var result = autopilot.calculate(current, speeds, target);

    assertEquals(0.0, result.vx().in(MetersPerSecond), 1e-9);
    assertEquals(1.04, result.vy().in(MetersPerSecond), 1e-9);
    assertEquals(Rotation2d.ZERO, result.targetAngle());
  }
}
