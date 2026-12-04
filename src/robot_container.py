import math

from commands2 import Command, cmd, DeferredCommand
from pathplannerlib.auto import NamedCommands, PathPlannerAuto, AutoBuilder
from commands2.cmd import runOnce
from pathplannerlib.auto import PathPlannerAuto
from pathplannerlib.logging import PathPlannerLogging
from pathplannerlib.path import PathConstraints
from wpilib import DriverStation, Field2d, Joystick
from wpimath.estimator import MecanumDrivePoseEstimator3d
from wpimath.geometry import Rotation2d, Translation3d, Pose2d
from wpimath.kinematics import MecanumDriveKinematics, MecanumDriveWheelPositions
from wpimath.controller import PIDController

import src.constants as consts
import src.subsystems.drive.drive_train_constants as drive_consts
from src.commands.drive_telop import DriveTelop
from src.commands.intake_balls import IntakeBalls
from src.commands.operate_telop import OperateTelop
from src.commands.turn_to import TurnToCommand
from src.commands.stop import StopCommand
from src.commands.fire import FireCommand
from src.navx.navx import Navx
from src.network_server.network_server import NetworkServer
from src.subsystems.drive.drive_train_mecanum import DriveTrainMecanum
from src.subsystems.mechanisms.feed import Feed
from src.subsystems.mechanisms.intake import Intake
from src.subsystems.mechanisms.kicker import Kicker
from src.subsystems.mechanisms.shooter import Shooter
from src.subsystems.drive.drive_handler import DriveHandler


class RobotContainer:
    def __init__(self):
        self.kinematics = MecanumDriveKinematics(
            drive_consts.FRONT_LEFT_LOCATION,
            drive_consts.FRONT_RIGHT_LOCATION,
            drive_consts.REAR_LEFT_LOCATION,
            drive_consts.REAR_RIGHT_LOCATION,
        )
        
        self.navx = Navx()
        
        self.pose_estimator = MecanumDrivePoseEstimator3d(
            self.kinematics,
            self.navx.get_full_rotation(),
            MecanumDriveWheelPositions(),
            consts.STARTING_POSE,
        )
        
        self.field = Field2d()
        
        self.drive_handler = DriveHandler(DriveTrainMecanum(self.pose_estimator, self.navx, self.field))
        self.intake = Intake()
        self.feed = Feed()
        self.kicker = Kicker()
        self.shooter = Shooter()
        
        self.controller_drive = Joystick(0)
        self.controller_operate = Joystick(1)
        
        self.field = Field2d()
        
        self.drive_handler.get_dummy_translation().setDefaultCommand(DriveTelop(self.drive_handler, self.controller_drive))
        self.shooter.setDefaultCommand(OperateTelop(
            self.intake,
            self.feed,
            self.kicker,
            self.shooter,
            self.controller_operate,
            self.get_shoot_sequence(),
        ))
        
        self.autonomous_command = cmd.none()
        
        NamedCommands.registerCommand("intake-balls", IntakeBalls(self.intake))
        
        NetworkServer.getInstance().set_string_list("auto-list", ["Drive Forward 1m and Turn 90 Clockwise", "Drive Forward 1m", "Drive With Turn", "Turn 90 Clockwise"])
        
        PathPlannerLogging.setLogActivePathCallback(lambda poses: self.field.getObject("trajectory").setPoses(poses))
    
    def get_autonomous_command(self) -> Command:
        
        command_str = NetworkServer.getInstance().get_string("selected-auto")
        
        print(command_str)
        
        if command_str != "":
            self.autonomous_command = PathPlannerAuto(command_str)
            self.autonomous_command = self.autonomous_command.beforeStarting(lambda *args: NetworkServer.getInstance().set_bool("is-in-auto", True))
            self.autonomous_command = self.autonomous_command.finallyDo(lambda *args: NetworkServer.getInstance().set_bool("is-in-auto", False))
        else:
            self.autonomous_command = cmd.none()
        return self.autonomous_command
    
    def shot_possible(self, relative_target) -> bool:
        return FireCommand.calculate_rpm(relative_target).is_possible
    
    def get_relative_target(self, target) -> Translation3d:
        return target - self.pose_estimator.getEstimatedPosition().translation()
    
    def get_shoot_sequence(self) -> Command:
        target = Translation3d(4, 0, 0)
        shoot_sequence = cmd.either(
            cmd.sequence(
                StopCommand(self.feed, self.kicker, self.shooter, self.drive_handler, self.intake),
                DeferredCommand(lambda: TurnToCommand(
                    self.get_relative_target(target).toTranslation2d().angle().degrees(),
                    self.drive_handler,
                    self.pose_estimator,
                    PIDController(0.005, 0, 0),
                )),
                FireCommand(target, self.feed, self.kicker, self.shooter, self.drive_handler, self.pose_estimator),
            ),
            cmd.none(),
            lambda: self.shot_possible(self.get_relative_target(target)),
        )
        
        return shoot_sequence
    
    def zero_pose(self) -> None:
        self.pose_estimator.resetPose(consts.STARTING_POSE)
        self.navx.zero_yaw()
        self.drive_handler.zero_encoder_positions()
    
    def periodic(self) -> None:
        self.field.setRobotPose(self.pose_estimator.getEstimatedPosition().toPose2d())
        self.field.getObject("velocity").setPose(
            self.drive_handler.get_relative_speeds().vx,
            self.drive_handler.get_relative_speeds().vy,
            Rotation2d(self.drive_handler.get_relative_speeds().omega),
        )
        
        if not DriverStation.isAutonomous():
            self.field.getObject("trajectory").setPoses([])
        
        NetworkServer.getInstance().set_field("field", self.field)
        
        self.drive_handler.periodic()
    
    def autonomus_enable(self) -> None:
        self.drive_handler.drive.autonomous_enable()
    
    def autonomus_disable(self) -> None:
        self.drive_handler.drive.autonomous_disable()
