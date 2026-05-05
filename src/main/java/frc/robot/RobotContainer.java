/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CameraSubsystem;
// import frc.robot.subsystems.DepthCameraSubsystem;
import frc.robot.subsystems.DepthCamera;

// import frc.robot.subsystems.DepthCamera;

/**
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer 
{
  // The robot's subsystems and commands are defined here...
  // private final DepthCamera camera;

  /**
   * The container for the robot.  Contains subsystems, OI devices, and commands.
   */

   public static CameraSubsystem camera1;
   private final DepthCamera camera ;

  //  public static DepthCameraSubsystem depthCameraSubsystem;
  public RobotContainer() 
  {
    // camera = new CameraSubsystem();
    // depthCameraSubsystem = new DepthCameraSubsystem();
    // camera = new DepthCamera();
    camera = new DepthCamera();
    camera1 = new CameraSubsystem();

  }

public Command getAutonomousCommand() {
	return null;
}

}