package frc.robot.platforms.reefscape2025.sibling.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.endEffector.arm.EndEffectorArm;
import frc.robot.subsystems.siblingElevator.SiblingElevator;
import frc.robot.util.Log;

public class CoralScoringPositionCommand extends Command {
  private final SiblingElevator elevator;
  private final EndEffectorArm arm;
  private final String level; // Level to score the coral at, e.g., "L1", "L2", "L3", "L4"

  boolean finished;
  int elvL1Height = 18;
  int elvL2Height = 32;
  int elvL3Height = 48;
  int elvL4Height = 72;
  int effL1Tilt = 35;
  int effL2Tilt = 35;
  int effL3Tilt = 35;
  int effL4Tilt = 20;

  public CoralScoringPositionCommand(SiblingElevator elevator, EndEffectorArm arm, String level) {
    this.elevator = elevator;
    this.arm = arm;
    this.level = level;
    addRequirements(elevator, arm);
  }

  public enum State {
    FAILED,
    L1_POSITIONING,
    L2_POSITIONING,
    L3_POSITIONING,
    L4_POSITIONING,
    FINISHED
  }

  private State state;

  @Override
  public void initialize() {
    int waitCount = 750; // 15 seconds at 20ms per iteration
    if (level == "L1") {
      state = State.L1_POSITIONING;
    } else if (level == "L2") {
      state = State.L2_POSITIONING;
    } else if (level == "L3") {
      state = State.L3_POSITIONING;
    } else if (level == "L4") {
      state = State.L4_POSITIONING;
    } else {
      state = State.FAILED; // Invalid level
    }
  }

  @Override
  public void execute() {
    switch (state) {
      case FAILED:
        SmartDashboard.putString("CoralScoringPositionCommand", "FAILED");
        break;
      case L1_POSITIONING:
        elevator.MoveToPositionCommand(elvL1Height)
            .alongWith(
                new WaitUntilCommand(() -> elevator.getPositionInInches() >= 15.0)
                    .andThen(arm.MoveToPositionCommand(effL1Tilt)));
        state = State.FINISHED;
        break;
      case L2_POSITIONING:
        elevator.MoveToPositionCommand(elvL2Height)
            .alongWith(
                new WaitUntilCommand(() -> elevator.getPositionInInches() >= 15.0)
                    .andThen(arm.MoveToPositionCommand(effL2Tilt)));
        state = State.FINISHED;
        break;
      case L3_POSITIONING:
        elevator.MoveToPositionCommand(elvL3Height)
            .alongWith(
                new WaitUntilCommand(() -> elevator.getPositionInInches() >= 15.0)
                    .andThen(arm.MoveToPositionCommand(effL3Tilt)));
        state = State.FINISHED;
        break;
      case L4_POSITIONING:
        elevator.MoveToPositionCommand(elvL4Height)
            .alongWith(
                new WaitUntilCommand(() -> elevator.getPositionInInches() >= 15.0)
                    .andThen(arm.MoveToPositionCommand(effL4Tilt)));
        state = State.FINISHED;
        break;
      case FINISHED:
        SmartDashboard.putString("CoralScoringPositionCommand", "FINISHED");
        finished = true;
        break;
    }
  }

  @Override
  public void end(boolean interrupted) {
    Log.logf("Intake command end\n");
    elevator.StopMoving();
    arm.stopTilt();
  }

  @Override
  public boolean isFinished() {
    return finished;
  }
}
