// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.WristSubsystem;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class PROgrammers extends SequentialCommandGroup {
  /** Creates a new PROgrammers. */
  private ElevatorSubsystem elevatorSubsystem;
  private WristSubsystem wristSubsystem;
  private IntakeSubsystem intakeSubsystem;

    public PROgrammers(ElevatorSubsystem elevator, 
    WristSubsystem wrist, IntakeSubsystem intake) {
      elevatorSubsystem = elevator;
      wristSubsystem = wrist;
      intakeSubsystem = intake;
    // Add your commands in the a
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
      elevatorSubsystem.setElevatorPositionCommand(67),
      wristSubsystem.setAngle(67),
      intakeSubsystem.setIntakeSpeed(.67),
      new WaitCommand(5),
      intakeSubsystem.setIntakeSpeed(0),
      wristSubsystem.setAngle(0),
      elevatorSubsystem.setElevatorPositionCommand(0)
      );

  }
}
