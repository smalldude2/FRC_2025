package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.Log;

public class Elevator extends SubsystemBase {
    private final ElevatorIO elevatorIO;
    private final ElevatorIOInputsAutoLogged elevatorInputs = new ElevatorIOInputsAutoLogged();
    private final Alert badHomeAlert = new Alert(
            "Hit current limit while homing elevator. Home may be set incorrectly.", AlertType.kWarning);

    private State state = State.Homing;
    private int currentLimitCycles = 0;

    private enum State {
        Homing,
        Ready
    }

    public Elevator(
            ElevatorIO elevatorIO) {
        this.elevatorIO = elevatorIO;
    }

    @Override
    public void periodic() {
        elevatorIO.updateInputs(elevatorInputs);
        Logger.processInputs("Elevator/Observation", elevatorInputs);

        // Stop moving when disabled
        if (DriverStation.isDisabled()) {
            stop();
            state = State.Homing;
            badHomeAlert.set(false);

            // ---- No other code in periodic below this runs while disabled ----
            return;
        }

        if (elevatorInputs.connected) {
            double currentLimit = state == State.Homing ? ElevatorConstants.maxHomingCurrent
                    : ElevatorConstants.maxCurrentSoft;
            if (elevatorInputs.currentAmps > currentLimit) {
                currentLimitCycles += 1;
            } else {
                currentLimitCycles = 0;
            }
            boolean currentLimitHit = currentLimitCycles > ElevatorConstants.currentLimitMaxCycles;

            if (state == State.Homing) {
                elevatorIO.setOpenLoop(ElevatorConstants.homeOpenLoopPower);

                if (currentLimitHit) {
                    badHomeAlert.set(true);
                }

                if (elevatorInputs.lowerLimitSwitch || currentLimitHit) {
                    elevatorIO.setHome();
                    stop();
                    state = State.Ready;
                } else {
                    // Not yet homed
                }
            }

            if (currentLimitHit) {
                Log.log("Elevator hit current limit");
            }
            Logger.recordOutput("Elevator/CurrentLimitHit", currentLimitHit);
        } else {
            currentLimitCycles = 0;
        }
    }

    public void setHeightMeters(double meters) {
        elevatorIO.setHeightMeters(meters);
    }

    public void stop() {
        elevatorIO.setOpenLoop(0.0);
    }

    public void home() {
        state = State.Homing;
    }
}
