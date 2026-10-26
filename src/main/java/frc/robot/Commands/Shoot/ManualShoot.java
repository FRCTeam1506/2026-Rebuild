// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Commands.Shoot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.HopperConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.FieldConstants;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Hopper;
import frc.robot.subsystems.Shooter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ManualShoot extends Command {
  Shooter shooter;  
  Hopper hopper;
  Hood hood;
  double RPS;
  /** Creates a new Shoot. */
  public ManualShoot(Shooter shooter, Hopper hopper, Hood hood, double RPS) {
    this.shooter = shooter;
    this.hopper = hopper;
    this.RPS = RPS;
    this.hood = hood;
    addRequirements(shooter, hopper, hood);
    // Use addRequirements() here to declare subsystem dependencies.
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    shooter.setShooterRPS(RPS);
    if (shooter.isAtVelocity(RPS, ShooterConstants.kRPSTolerancePassing)) {
      hopper.runHopper(HopperConstants.hopperSpeed);
    } else {
      hopper.stopHopper();
    }
    // if (FieldConstants.passing) {
    //   hood.moveHood(HoodConstants.Hood_Max_Position);
    // } else {
    //   hood.moveHood(HoodConstants.Hood_Min_Position);
    // }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    shooter.stopAllShooters();
    hopper.stopHopper();
    //hood.moveHood(HoodConstants.Hood_Min_Position);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
