/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.Auto;
import frc.robot.subsystems.CameraStreamer;
import frc.robot.subsystems.CameraSubsystem;
import frc.robot.subsystems.DepthCamera;
import frc.robot.subsystems.DriveTrain;
import frc.robot.subsystems.FruitDetSubscriber;
import frc.robot.subsystems.Sensor;
import frc.robot.subsystems.VisionFruit;

/**
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {


  public static Sensor sensor;
  public static DriveTrain driveTrain;
  public static VisionFruit visionFruit;
  public static DepthCamera depthCamera;
  public static CameraStreamer cameraStreamer;
  public static FruitDetSubscriber fruitDetSubscriber;
  public static CameraSubsystem cameraSubsystem;

  
  /**
   * The container for the robot.  Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();
    sensor = new Sensor();
    driveTrain = new DriveTrain();
    visionFruit = new VisionFruit();
    depthCamera = new DepthCamera();
    cameraStreamer = new CameraStreamer();
    fruitDetSubscriber = new FruitDetSubscriber();
    cameraSubsystem = new CameraSubsystem();
  }
  
  /**
   * Use this method to define your button->command mappings.  Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a
   * {@link edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
  }


  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An ExampleCommand will run in autonomous
    return new Auto();
  }
}
