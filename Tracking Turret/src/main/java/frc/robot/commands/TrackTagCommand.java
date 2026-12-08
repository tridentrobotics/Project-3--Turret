// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.TrackingConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import java.util.OptionalDouble;

/**
 * Rotates the turret to drive the AprilTag's yaw (as seen by the turret-mounted camera) to zero.
 * Because the camera rides on the turret, the yaw reading is directly the pointing error.
 *
 * <p>Tracking turns in intervals: move a short step toward the tag, stop, wait for a camera frame
 * taken after stopping, then decide the next step from that frame. The camera image always lags
 * behind the turret, so acting on it while moving made the turret overshoot the tag; with
 * intervals, every decision is made from a picture of where the turret really is.
 */
public class TrackTagCommand extends Command {
  /** Where the turret is in the move / stop / look cycle while following a tag. */
  private enum Phase {
    /** Stopped, waiting for a camera frame taken after the stop. */
    SETTLING,
    /** Stopped on the tag (within tolerance) until it drifts past the re-engage band. */
    HOLDING,
    /** Driving one step toward the tag. */
    STEPPING
  }

  private final TurretSubsystem m_turret;
  private final VisionSubsystem m_vision;
  private final PIDController m_pid =
      new PIDController(TrackingConstants.kP, TrackingConstants.kI, TrackingConstants.kD);

  /** True while following a visible tag (as opposed to searching, wrapping, or at a limit). */
  private boolean m_tracking = false;

  private Phase m_phase = Phase.SETTLING;

  /** Robot time the turret last stopped, for the settle wait. */
  private double m_settleStartSeconds = 0.0;

  /** Robot time the current step started and ends. */
  private double m_stepStartSeconds = 0.0;

  private double m_stepEndSeconds = 0.0;

  /** Average output wanted for the current step (may be below kMinMoveOutput: see driveStep). */
  private double m_stepOutput = 0.0;

  /** True if the motor actually got output during the current step (not blocked at a limit). */
  private boolean m_stepDrove = false;

  /** Tag yaw (from a settled frame) when the current step started, or NaN if unknown. */
  private double m_yawBeforeStep = Double.NaN;

  /** Steps in a row that barely changed the tag's yaw even though the motor was driven. */
  private int m_stuckSteps = 0;

  /**
   * True while wrapping around: the tag moved past a limit switch, where the turret can't follow,
   * so the turret spins fast the other way all the way to the other switch, then searches slowly
   * back to meet the tag coming around from that side. Only used when kWrapEnabled is true.
   */
  private boolean m_wrapping = false;

  /** Wrap direction: -1 = left (away from the forward switch), +1 = right. */
  private double m_wrapDirection = 0.0;

  /**
   * True after a wrap reached the far switch without the tag in view. Until a tag is seen again,
   * switches just reverse the slow search instead of starting another fast wrap.
   */
  private boolean m_sweptWithoutTag = false;

  public TrackTagCommand(TurretSubsystem turret, VisionSubsystem vision) {
    m_turret = turret;
    m_vision = vision;
    // Only the turret is required; the vision subsystem is read-only.
    addRequirements(turret);
  }

  @Override
  public void initialize() {
    m_wrapping = false;
    m_sweptWithoutTag = false;
    stopTracking();
  }

  @Override
  public void execute() {
    OptionalDouble yaw = m_vision.getYawDegrees();
    // Stall checks: with the tag in view, each tracking step shows whether the turret is turning
    // (see finishStep). Without it (searching or wrapping), the motor current check is used.
    m_turret.setCurrentStallCheckEnabled(yaw.isEmpty() || m_wrapping);
    // Which way the turret can't go because it's at an end of travel (limit switch or stall). A
    // stall (not turning even though it's being driven) is treated like a switch press.
    double blocked = m_turret.getBlockedDirection();
    if (yaw.isPresent()) {
      m_sweptWithoutTag = false;
    }

    if (m_wrapping) {
      // Spin fast all the way to the other end without stopping for the tag (the image is too
      // blurry at this speed anyway). Only the far limit switch (or a stall there) ends it.
      boolean reachedFarSwitch = blocked == m_wrapDirection;
      if (!reachedFarSwitch) {
        stopTracking();
        showState("Wrapping", 0.0);
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
      // At the other end: search slowly back the way it came, to meet the tag coming around. If
      // the tag is already in view, tracking takes over below.
      m_wrapping = false;
      m_sweptWithoutTag = yaw.isEmpty();
      m_vision.setSearchDirection(-m_wrapDirection);
    } else if (blocked != 0.0 && wantedDirection(yaw) == blocked) {
      // At an end of travel and still trying to go further that way.
      double away = -blocked;
      if (!TrackingConstants.kWrapEnabled || m_sweptWithoutTag) {
        if (yaw.isEmpty()) {
          // Tag lost past this end: turn the slow search around. (Also used after a wrap searched
          // back without seeing the tag, instead of wrapping again.)
          m_vision.setSearchDirection(away);
        } else {
          // Tag still in view but past the end of travel: wait at the limit, pointing as close to
          // it as the turret can. Tracking resumes as soon as the tag comes back toward center.
          stopTracking();
          showState("At limit", yaw.getAsDouble());
          m_turret.stop();
          return;
        }
      } else {
        // The tag went past the end of travel, where the turret can't follow. Spin fast the other
        // way to the other end, then search back to meet it from that side.
        m_wrapping = true;
        m_wrapDirection = away;
        stopTracking();
        showState("Wrapping", 0.0);
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
    }

    if (yaw.isEmpty()) {
      // No tag in view: sweep toward the side it was last seen leaving (left if never seen).
      stopTracking();
      showState("Searching", 0.0);
      m_turret.set(m_vision.getSearchDirection() * TrackingConstants.kSearchOutput);
      return;
    }

    track(yaw.getAsDouble());
  }

  /** Follows a visible tag with the move / stop / look cycle. */
  private void track(double yawDegrees) {
    double now = Timer.getFPGATimestamp();
    if (!m_tracking) {
      // Just found the tag (e.g. while searching). The turret was moving, so this picture is
      // already out of date: stop and take a fresh look before the first step.
      m_tracking = true;
      startSettling(now);
    }

    if (m_phase == Phase.STEPPING) {
      if (now < m_stepEndSeconds) {
        driveStep(now);
        showState("Stepping", yawDegrees);
        SmartDashboard.putNumber("Tracking/Output", m_stepOutput);
        return;
      }
      // Step done: stop and wait for a picture of where the turret ended up.
      startSettling(now);
    }

    if (m_phase == Phase.SETTLING) {
      // Frames arriving soon after stopping were taken while the turret was still moving.
      boolean settled =
          m_vision.getLastSeenSeconds() - m_settleStartSeconds >= TrackingConstants.kSettleSeconds;
      if (!settled) {
        m_turret.stop();
        showState("Settling", yawDegrees);
        return;
      }
      finishStep(yawDegrees);
      if (Math.abs(yawDegrees) >= TrackingConstants.kToleranceDegrees) {
        startStep(yawDegrees, now);
        return;
      }
      m_phase = Phase.HOLDING;
    }

    // HOLDING: stay still until the tag drifts past the re-engage band. The turret is stopped,
    // so every new frame shows exactly where the tag is.
    if (Math.abs(yawDegrees) < TrackingConstants.kReengageDegrees) {
      m_turret.stop();
      showState("Centered", yawDegrees);
      return;
    }
    startStep(yawDegrees, now);
  }

  /**
   * Starts one step toward the tag, using a settled (up-to-date) yaw. The PID sets the speed and
   * the step lasts longer the farther off the tag is, so far-off tags are caught up quickly and
   * small corrections stay small.
   */
  private void startStep(double yawDegrees, double now) {
    // Measurement is the tag's yaw, setpoint is 0. Negate so a tag to the right (positive yaw)
    // gives a positive output, which turns the turret right.
    double pidOutput = -m_pid.calculate(yawDegrees, 0.0);
    // Start from the slowest tracking speed, then let the PID add speed on top as the tag gets
    // farther from center.
    double output = Math.copySign(TrackingConstants.kTrackMinOutput, yawDegrees) + pidOutput;
    output = MathUtil.clamp(output, -TrackingConstants.kMaxOutput, TrackingConstants.kMaxOutput);
    double stepSeconds =
        MathUtil.clamp(
            Math.abs(yawDegrees) * TrackingConstants.kStepSecondsPerDegree,
            TrackingConstants.kMinStepSeconds,
            TrackingConstants.kMaxStepSeconds);

    m_phase = Phase.STEPPING;
    m_stepOutput = output;
    m_stepStartSeconds = now;
    m_stepEndSeconds = now + stepSeconds;
    m_yawBeforeStep = yawDegrees;
    m_stepDrove = false;
    driveStep(now);
    showState("Stepping", yawDegrees);
    SmartDashboard.putNumber("Tracking/Output", output);
    SmartDashboard.putNumber("Tracking/StepSeconds", stepSeconds);
  }

  /**
   * Drives the motor for the current step. At or above kMinMoveOutput (the lowest output that
   * turns the turret steadily) it's a steady output. Below that, a steady output wouldn't move the
   * turret, so it drives in bursts: kBurstOnSeconds at kMinMoveOutput, then a pause sized so the
   * average equals the wanted speed. Every step starts with a burst.
   */
  private void driveStep(double now) {
    double speed = Math.abs(m_stepOutput);
    double minMove = TurretConstants.kMinMoveOutput;
    if (speed >= minMove) {
      m_turret.set(m_stepOutput);
    } else {
      double duty = speed / minMove; // Fraction of the time the motor is on.
      double onSeconds = TrackingConstants.kBurstOnSeconds;
      double periodSeconds = onSeconds / duty;
      boolean burstOn = (now - m_stepStartSeconds) % periodSeconds < onSeconds;
      m_turret.set(burstOn ? Math.copySign(minMove, m_stepOutput) : 0.0);
    }
    m_stepDrove |= m_turret.isDriving();
  }

  /** Stops the turret and starts waiting for a fresh camera frame. */
  private void startSettling(double now) {
    m_phase = Phase.SETTLING;
    m_settleStartSeconds = now;
    m_turret.stop();
  }

  /**
   * Stall check, judged once per step from settled pictures taken before and after it. If the
   * motor was driven during the step but the tag barely moved in the image, the turret didn't turn
   * (e.g. jammed against the end of travel without enough force to press the switch). After
   * several such steps in a row it's marked as a stall, which does the same as a limit switch. A
   * turret holding still on a tag that isn't moving is never judged: only driven steps count.
   */
  private void finishStep(double yawDegrees) {
    boolean drove = m_stepDrove;
    double yawBefore = m_yawBeforeStep;
    m_stepDrove = false;
    m_yawBeforeStep = Double.NaN;
    if (!drove || Double.isNaN(yawBefore)) {
      return; // No step was driven since the last look, so there's nothing to judge.
    }
    if (Math.abs(yawDegrees - yawBefore) >= TrackingConstants.kStallStepDegrees) {
      m_stuckSteps = 0; // The tag moved in the image, so the turret turned.
      return;
    }
    m_stuckSteps++;
    if (m_stuckSteps >= TrackingConstants.kStallSteps) {
      m_stuckSteps = 0;
      m_turret.markStalled(
          Math.signum(m_stepOutput),
          String.format(
              "camera: %d steps toward the tag in a row each moved it less than %.1f deg",
              TrackingConstants.kStallSteps, TrackingConstants.kStallStepDegrees));
    }
  }

  /** Leaves tracking (searching, wrapping, at a limit); the next sighting starts fresh. */
  private void stopTracking() {
    m_tracking = false;
    m_phase = Phase.SETTLING;
    m_yawBeforeStep = Double.NaN;
    m_stepDrove = false;
    m_stuckSteps = 0;
    m_pid.reset();
  }

  /** Shows what the turret is doing on the dashboard, to help with tuning. */
  private void showState(String state, double error) {
    SmartDashboard.putString("Tracking/State", state);
    SmartDashboard.putNumber("Tracking/Yaw Error", error);
    if (!state.equals("Stepping")) {
      SmartDashboard.putNumber("Tracking/Output", 0.0);
    }
    SmartDashboard.putNumber("Tracking/StuckSteps", m_stuckSteps);
  }

  /**
   * Direction the turret would drive this loop: toward the tag if it's off-center, the search
   * direction if there's no tag, or 0 if the tag is centered (holding still).
   */
  private double wantedDirection(OptionalDouble yaw) {
    if (yaw.isEmpty()) {
      return m_vision.getSearchDirection();
    }
    double error = yaw.getAsDouble();
    return Math.abs(error) < TrackingConstants.kToleranceDegrees ? 0.0 : Math.signum(error);
  }

  @Override
  public void end(boolean interrupted) {
    m_turret.stop();
  }
}
