import telemetry
from ntcore import NetworkTableInstance
from phoenix6 import SignalLogger, swerve, units
from wpilib import (
    Mechanism2d,
    MechanismLigament2d,
)
from wpimath import (
    ChassisVelocities,
    Pose2d,
    SwerveModulePosition,
    SwerveModuleVelocity,
)
from wpiutil import Color, Color8Bit


class Telemetry:
    def __init__(self, max_speed: units.meters_per_second, signal_logger: SignalLogger):
        """
        Construct a telemetry object with the specified max speed of the robot.

        :param max_speed: Maximum speed
        :type max_speed: units.meters_per_second
        """
        self._max_speed = max_speed
        self.signal_logger = signal_logger

        # What to publish over networktables for telemetry
        self._inst = NetworkTableInstance.get_default()

        # Robot swerve drive state
        self._drive_state_table = self._inst.get_table("DriveState")
        self._drive_pose = self._drive_state_table.get_struct_topic(
            "Pose", Pose2d
        ).publish()
        self._drive_velocity = self._drive_state_table.get_struct_topic(
            "Velocity", ChassisVelocities
        ).publish()
        self._drive_module_positions = self._drive_state_table.get_struct_array_topic(
            "ModulePositions", SwerveModulePosition
        ).publish()
        self._drive_module_velocities = self._drive_state_table.get_struct_array_topic(
            "ModuleVelocities", SwerveModuleVelocity
        ).publish()
        self._drive_module_targets = self._drive_state_table.get_struct_array_topic(
            "ModuleTargets", SwerveModuleVelocity
        ).publish()
        self._drive_timestamp = self._drive_state_table.get_double_topic(
            "Timestamp"
        ).publish()
        self._drive_odometry_frequency = self._drive_state_table.get_double_topic(
            "OdometryFrequency"
        ).publish()

        # Robot pose for field positioning
        self._table = self._inst.get_table("Pose")
        self._field_pub = self._table.get_double_array_topic("Robot").publish()
        self._field_type_pub = self._table.get_string_topic(".type").publish()

        # Mechanisms to represent the swerve module states
        self._module_mechanisms: list[Mechanism2d] = [
            Mechanism2d(1, 1),
            Mechanism2d(1, 1),
            Mechanism2d(1, 1),
            Mechanism2d(1, 1),
        ]
        # A direction and length changing ligament for speed representation
        self._module_speeds: list[MechanismLigament2d] = [
            self._module_mechanisms[0]
            .get_root("RootSpeed", 0.5, 0.5)
            .append_ligament("Speed", 0.5, 0),
            self._module_mechanisms[1]
            .get_root("RootSpeed", 0.5, 0.5)
            .append_ligament("Speed", 0.5, 0),
            self._module_mechanisms[2]
            .get_root("RootSpeed", 0.5, 0.5)
            .append_ligament("Speed", 0.5, 0),
            self._module_mechanisms[3]
            .get_root("RootSpeed", 0.5, 0.5)
            .append_ligament("Speed", 0.5, 0),
        ]
        # A direction changing and length constant ligament for module direction
        self._module_directions: list[MechanismLigament2d] = [
            self._module_mechanisms[0]
            .get_root("RootDirection", 0.5, 0.5)
            .append_ligament("Direction", 0.1, 0, 0, Color8Bit(Color.WHITE)),
            self._module_mechanisms[1]
            .get_root("RootDirection", 0.5, 0.5)
            .append_ligament("Direction", 0.1, 0, 0, Color8Bit(Color.WHITE)),
            self._module_mechanisms[2]
            .get_root("RootDirection", 0.5, 0.5)
            .append_ligament("Direction", 0.1, 0, 0, Color8Bit(Color.WHITE)),
            self._module_mechanisms[3]
            .get_root("RootDirection", 0.5, 0.5)
            .append_ligament("Direction", 0.1, 0, 0, Color8Bit(Color.WHITE)),
        ]

    def telemeterize(self, state: swerve.SwerveDrivetrain.SwerveDriveState):
        """
        Accept the swerve drive state and telemeterize it to SmartDashboard and SignalLogger.
        """
        # Telemeterize the swerve drive state
        self._drive_pose.set(state.pose)
        self._drive_velocity.set(state.velocity)
        self._drive_module_positions.set(state.module_positions)
        self._drive_module_velocities.set(state.module_velocities)
        self._drive_module_targets.set(state.module_targets)
        self._drive_timestamp.set(state.timestamp)
        self._drive_odometry_frequency.set(1.0 / state.odometry_period)

        # Also write to log file
        self.signal_logger.write_struct("DriveState/Pose", Pose2d, state.pose)
        self.signal_logger.write_struct(
            "DriveState/Velocity", ChassisVelocities, state.velocity
        )
        self.signal_logger.write_struct_array(
            "DriveState/ModulePositions", SwerveModulePosition, state.module_positions
        )
        self.signal_logger.write_struct_array(
            "DriveState/ModuleVelocities", SwerveModuleVelocity, state.module_velocities
        )
        self.signal_logger.write_struct_array(
            "DriveState/ModuleTargets", SwerveModuleVelocity, state.module_targets
        )
        self.signal_logger.write_double(
            "DriveState/OdometryPeriod", state.odometry_period, "seconds"
        )
        self.signal_logger.write_integer("DriveState/FailedDaqs", state.failed_daqs)

        # Telemeterize the pose to a Field2d
        self._field_type_pub.set("Field2d")

        pose_array: list = [state.pose.x, state.pose.y, state.pose.rotation().degrees()]
        self._field_pub.set(pose_array)

        # Telemeterize each module state to a Mechanism2d
        for i, module_state in enumerate(state.module_velocities):
            self._module_speeds[i].set_angle(module_state.angle.degrees())
            self._module_directions[i].set_angle(module_state.angle.degrees())
            self._module_speeds[i].set_length(
                module_state.velocity / (2 * self._max_speed)
            )

        # Set up the module state Mechanism2d telemetry
        for i, module_mechanism in enumerate(self._module_mechanisms):
            telemetry.log(f"Module {i}", module_mechanism)
