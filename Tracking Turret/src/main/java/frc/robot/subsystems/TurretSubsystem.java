// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.LimitSwitchNormal;
import com.ctre.phoenix.motorcontrol.LimitSwitchSource;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitValue;
import com.ctre.phoenix6.signals.ReverseLimitValue;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TurretConstants;

/** Open-loop turret: a motor on a Talon SRX rotating the camera about a vertical axis. */
public class TurretSubsystem extends SubsystemBase {
  private final WPI_TalonSRX m_motor = new WPI_TalonSRX(TurretConstants.kMotorCanId);

  /**
   * Separate Falcon 500 that the limit switches are wired into. Only its limit pins are read; this
   * code never drives or configures its motor.
   */
  private final TalonFX m_limitFalcon = new TalonFX(TurretConstants.kLimitSwitchCanId);

  /** Last output requested by the code, before the limit switch check (for the dashboard). */
  private double m_requestedOutput = 0.0;

  /** True while both switches read pressed, so the warning prints once instead of every loop. */
  private boolean m_reportedLimitFault = false;

  /** Direction of the last nonzero output actually sent: +1 = right, -1 = left, 0 = none yet. */
  private double m_lastDirection = 0.0;

  /**
   * Direction blocked by a pressed limit switch: the way the turret was moving when the switch
   * closed. Using the travel direction (not which Talon port the switch is on) means a press always
   * sends the turret back the way it came, even if the switches are plugged into swapped ports.
   */
  private double m_switchBlockedDirection = 0.0;

  /**
   * Direction blocked by a detected stall. Cleared once the turret drives the other way or stops,
   * so a stall only makes the turret turn around or pause, and never locks out a direction.
   */
  private double m_stallBlockedDirection = 0.0;

  /** Output actually sent to the motor by the last set()/stop(), after limit blocking. */
  private double m_appliedOutput = 0.0;

  /** Whether the motor-current stall check runs (see setCurrentStallCheckEnabled). */
  private boolean m_currentStallCheckEnabled = true;

  /** Running averages of motor current and applied voltage for the stall check. */
  private final LinearFilter m_currentFilter =
      LinearFilter.movingAverage(TurretConstants.kStallSamples);

  private final LinearFilter m_voltageFilter =
      LinearFilter.movingAverage(TurretConstants.kStallSamples);

  /** Readings taken since the motor last started or changed direction. */
  private int m_stallSamples = 0;

  /** Latest stall ratio (0 = spinning freely, 1 = not turning), for the dashboard. */
  private double m_stallRatio = 0.0;

  public TurretSubsystem() {
    m_motor.configFactoryDefault();
    m_motor.setInverted(TurretConstants.kMotorInverted);
    m_motor.setNeutralMode(NeutralMode.Brake);
    // Default deadband (4%) would swallow the very slow search output.
    m_motor.configNeutralDeadband(0.001);
    m_motor.configSupplyCurrentLimit(
        new com.ctre.phoenix.motorcontrol.SupplyCurrentLimitConfiguration(
            true, TurretConstants.kCurrentLimitAmps, TurretConstants.kCurrentLimitAmps, 0.0));
    // Nothing is plugged into this Talon's limit switch port; the switches are on the Falcon.
    m_motor.configForwardLimitSwitchSource(
        LimitSwitchSource.Deactivated, LimitSwitchNormal.NormallyOpen);
    m_motor.configReverseLimitSwitchSource(
        LimitSwitchSource.Deactivated, LimitSwitchNormal.NormallyOpen);

    // Read the switch pins often; the default rate is too slow to stop the turret in time.
    BaseStatusSignal.setUpdateFrequencyForAll(
        100.0, m_limitFalcon.getForwardLimit(), m_limitFalcon.getReverseLimit());

    if (m_motor.getFirmwareVersion() < 0) {
      DriverStation.reportError(
          "Turret Talon SRX not found on CAN ID "
              + TurretConstants.kMotorCanId
              + ". Check CAN wiring and the ID in Phoenix Tuner.",
          false);
    }
  }

  /** True when the switch on the Falcon's forward limit pin is pressed. */
  public boolean isForwardLimitHit() {
    return TurretConstants.kLimitSwitchesEnabled
        && isPressed(m_limitFalcon.getForwardLimit().getValue() == ForwardLimitValue.ClosedToGround);
  }

  /** True when the switch on the Falcon's reverse limit pin is pressed. */
  public boolean isReverseLimitHit() {
    return TurretConstants.kLimitSwitchesEnabled
        && isPressed(m_limitFalcon.getReverseLimit().getValue() == ReverseLimitValue.ClosedToGround);
  }

  /** A normally open switch closes the pin to ground when pressed; normally closed opens it. */
  private static boolean isPressed(boolean pinClosedToGround) {
    return TurretConstants.kLimitSwitchesNormallyClosed ? !pinClosedToGround : pinClosedToGround;
  }

  /**
   * Direction the turret can't go because it's at an end of travel (+1 = right, -1 = left), or 0
   * when it isn't at an end. Set by a pressed limit switch or by a stall against the end.
   */
  public double getBlockedDirection() {
    updateSwitchBlock();
    return m_switchBlockedDirection != 0.0 ? m_switchBlockedDirection : m_stallBlockedDirection;
  }

  /** Positive output rotates the turret in the direction of increasing camera yaw (to the right). */
  public void set(double output) {
    m_requestedOutput = output;
    // Never drive further into an end of travel (protects the camera cable). Both switches
    // pressed at once is a wiring fault, so don't move at all then.
    double blocked = getBlockedDirection();
    boolean limitFault = isForwardLimitHit() && isReverseLimitHit();
    if (limitFault || (blocked != 0.0 && Math.signum(output) == blocked)) {
      output = 0.0;
    }
    // Below the stiction threshold a steady output does nothing, so raise any nonzero request
    // to the lowest output that still turns the turret (steady, no pulsing).
    if (output != 0.0 && Math.abs(output) < TurretConstants.kMinMoveOutput) {
      output = Math.copySign(TurretConstants.kMinMoveOutput, output);
    }
    if (output != 0.0) {
      double direction = Math.signum(output);
      if (direction != m_lastDirection) {
        // Changed direction: the turret has backed away from any stall, so forget it.
        m_stallBlockedDirection = 0.0;
        resetStallCheck();
      }
      m_lastDirection = direction;
    }
    m_appliedOutput = output;
    m_motor.set(ControlMode.PercentOutput, output);
  }

  /**
   * True if the last command actually sent the motor a nonzero output. False when stopped, or when
   * a limit switch or stall blocked the requested direction.
   */
  public boolean isDriving() {
    return m_appliedOutput != 0.0;
  }

  public void stop() {
    m_requestedOutput = 0.0;
    m_appliedOutput = 0.0;
    // A stall only means "stop pushing this way right now". Once stopped, forget it so the next
    // move can try again. Otherwise a single false stall (e.g. a slow start from rest) blocks that
    // direction until the turret happens to move the other way, and it can't follow the tag.
    // Limit switch blocks are separate and stay until the switch is released.
    m_stallBlockedDirection = 0.0;
    resetStallCheck();
    m_motor.stopMotor();
  }

  /**
   * Turns the motor-current stall check on or off. TrackTagCommand runs it only while there's no
   * tag in view (searching). While following a tag the camera check is used instead: at slow
   * tracking speeds the motor turns so slowly against friction that its current looks almost like
   * a stall even while it's moving, which caused false stalls.
   */
  public void setCurrentStallCheckEnabled(boolean enabled) {
    if (!enabled) {
      resetStallCheck();
    }
    m_currentStallCheckEnabled = enabled;
  }

  /** Latches the blocked direction when a switch closes, and clears it once both are released. */
  private void updateSwitchBlock() {
    boolean forward = isForwardLimitHit();
    boolean reverse = isReverseLimitHit();
    if (!forward && !reverse) {
      m_switchBlockedDirection = 0.0;
    } else if (m_switchBlockedDirection == 0.0) {
      if (m_lastDirection != 0.0) {
        // Block whichever way the turret was going when the switch closed.
        m_switchBlockedDirection = m_lastDirection;
      } else {
        // Hasn't moved yet (e.g. started up sitting on a switch): fall back to the port.
        m_switchBlockedDirection = forward ? 1.0 : -1.0;
      }
    }
  }

  /**
   * Marks the turret as stuck in the given direction, like a limit switch press: that direction
   * is blocked until the turret drives the other way or stops. Used when the turret jams short of
   * the switch (not enough force to press it).
   */
  public void markStalled(double direction, String reason) {
    if (!TurretConstants.kStallDetectionEnabled
        || direction == 0.0
        || m_stallBlockedDirection == Math.signum(direction)) {
      return;
    }
    m_stallBlockedDirection = Math.signum(direction);
    resetStallCheck();
    m_appliedOutput = 0.0;
    m_motor.stopMotor();
    SmartDashboard.putString("Turret/LastStall", reason);
    DriverStation.reportWarning(
        "Turret stalled (" + reason + "); treating it as the end of travel.", false);
  }

  /** Starts the stall check's averages over, e.g. when the motor stops or changes direction. */
  private void resetStallCheck() {
    m_currentFilter.reset();
    m_voltageFilter.reset();
    m_stallSamples = 0;
    m_stallRatio = 0.0;
  }

  /**
   * Detects that the motor isn't turning even though it's being driven, without a sensor or a
   * timer. A turning motor generates back-voltage that holds its current down; a motor that isn't
   * turning draws the full applied volts / winding resistance. So measured current divided by
   * that "not turning" current shows how stuck it is, at any output and in every mode.
   */
  private void updateStall() {
    double volts = Math.abs(m_motor.getMotorOutputVoltage());
    if (!m_currentStallCheckEnabled || volts < 0.1) {
      // Not being driven, so there's nothing to check.
      resetStallCheck();
      return;
    }
    double avgVolts = m_voltageFilter.calculate(volts);
    double avgAmps = m_currentFilter.calculate(m_motor.getStatorCurrent());
    m_stallSamples++;
    // Wait until the average holds only readings from after the brief surge when the motor
    // starts, so that surge isn't mistaken for a stall.
    if (m_stallSamples < 2 * TurretConstants.kStallSamples) {
      m_stallRatio = 0.0;
      return;
    }
    double notTurningAmps = avgVolts / TurretConstants.kMotorResistanceOhms;
    m_stallRatio = avgAmps / notTurningAmps;
    if (m_stallRatio >= TurretConstants.kStallCurrentRatio) {
      markStalled(
          m_lastDirection,
          String.format(
              "motor not turning: drawing %.1f A of a %.1f A stall at %.2f V, ratio %.2f",
              avgAmps, notTurningAmps, avgVolts, m_stallRatio));
    }
  }

  @Override
  public void periodic() {
    updateSwitchBlock();
    updateStall();
    boolean forward = isForwardLimitHit();
    boolean reverse = isReverseLimitHit();
    // The turret can't be at both ends at once, so both pressed means a wiring or setting problem.
    // In that state every direction is blocked and the turret won't move at all.
    boolean limitFault = forward && reverse;
    if (limitFault && !m_reportedLimitFault) {
      DriverStation.reportWarning(
          "Turret: BOTH limit switches read pressed, so the turret is blocked in both directions. "
              + "If neither switch is actually pressed, flip "
              + "TurretConstants.kLimitSwitchesNormallyClosed in Constants.java.",
          false);
    }
    m_reportedLimitFault = limitFault;

    SmartDashboard.putNumber("Turret/Requested", m_requestedOutput);
    SmartDashboard.putNumber("Turret/Output", m_motor.get());
    SmartDashboard.putNumber("Turret/TalonOutput", m_motor.getMotorOutputPercent());
    SmartDashboard.putBoolean("Turret/ForwardLimit", forward);
    SmartDashboard.putBoolean("Turret/ReverseLimit", reverse);
    SmartDashboard.putBoolean("Turret/LimitFault", limitFault);
    // False means the switches can't be read: check the Falcon's CAN wiring, ID, and that it runs
    // Phoenix 6 firmware (update it in Phoenix Tuner X).
    SmartDashboard.putBoolean("Turret/LimitFalconConnected", m_limitFalcon.isConnected());
    SmartDashboard.putNumber("Turret/StatorCurrent", m_motor.getStatorCurrent());
    SmartDashboard.putNumber("Turret/BlockedDirection", getBlockedDirection());
    SmartDashboard.putBoolean("Turret/Stalled", m_stallBlockedDirection != 0.0);
    // 0 = spinning freely, 1 = not turning at all; at TurretConstants.kStallCurrentRatio or above
    // it counts as stalled.
    SmartDashboard.putNumber("Turret/StallRatio", m_stallRatio);
  }
}
