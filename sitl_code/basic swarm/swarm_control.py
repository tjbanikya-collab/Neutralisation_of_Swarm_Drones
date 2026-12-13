#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from sensor_msgs.msg import LaserScan

class SwarmController(Node):

    def __init__(self) -> None:
        super().__init__('swarm_offboard_controller')

        # Configure standard PX4 sensor-comms QoS profile
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ----------------------------------------------------------------------
        # DRONE 1 CONFIGURATION (System ID 1)
        # ----------------------------------------------------------------------
        self.d1_mode_pub = self.create_publisher(OffboardControlMode, '/px4_1/fmu/in/offboard_control_mode', qos_profile)
        self.d1_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/px4_1/fmu/in/trajectory_setpoint', qos_profile)
        self.d1_cmd_pub = self.create_publisher(VehicleCommand, '/px4_1/fmu/in/vehicle_command', qos_profile)
        
        self.d1_lidar_sub = self.create_subscription(
            LaserScan, '/world/default/model/x500_1/link/lidar_link/sensor/lidar_2d/scan', 
            self.d1_lidar_callback, 10)

        # ----------------------------------------------------------------------
        # DRONE 2 CONFIGURATION (System ID 2)
        # ----------------------------------------------------------------------
        self.d2_mode_pub = self.create_publisher(OffboardControlMode, '/px4_2/fmu/in/offboard_control_mode', qos_profile)
        self.d2_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/px4_2/fmu/in/trajectory_setpoint', qos_profile)
        self.d2_cmd_pub = self.create_publisher(VehicleCommand, '/px4_2/fmu/in/vehicle_command', qos_profile)
        
        self.d2_lidar_sub = self.create_subscription(
            LaserScan, '/world/default/model/x500_2/link/lidar_link/sensor/lidar_2d/scan', 
            self.d2_lidar_callback, 10)

        # Track state initialization
        self.heartbeat_counter = 0
        self.d1_closest_object = float('inf')
        self.d2_closest_object = float('inf')

        # Run control loop at 10Hz (PX4 requires offboard heartbeats at > 2Hz)
        self.timer = self.create_timer(0.1, self.timer_callback)

    # ----------------------------------------------------------------------
    # LIDAR DATA DATA PROCESSING
    # ----------------------------------------------------------------------
    def d1_lidar_callback(self, msg: LaserScan):
        # Filter out invalid reading infinity/zeros, grab closest physical return
        valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid_ranges:
            self.d1_closest_object = min(valid_ranges)

    def d2_lidar_callback(self, msg: LaserScan):
        valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid_ranges:
            self.d2_closest_object = min(valid_ranges)

    # ----------------------------------------------------------------------
    # SWARM COMMAND UTILITIES
    # ----------------------------------------------------------------------
    def send_vehicle_command(self, publisher, sys_id, command, param1=0.0, param2=0.0):
        """Sends a scoped MAVLink command directly targeted at a specific drone ID."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = sys_id  # CRITICAL: Ensures correct vehicle executes it
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        publisher.publish(msg)

    def publish_heartbeats(self):
        """Streams continuous synchronization modes required by offboard mechanics."""
        mode = OffboardControlMode()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        self.d1_mode_pub.publish(mode)
        self.d2_mode_pub.publish(mode)

    def publish_setpoints(self, d1_pos, d2_pos):
        """Publishes individual physical 3D coordinate trajectories (In local NED)."""
        # Drone 1 Setpoint
        s1 = TrajectorySetpoint()
        s1.position = d1_pos
        s1.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.d1_setpoint_pub.publish(s1)

        # Drone 2 Setpoint
        s2 = TrajectorySetpoint()
        s2.position = d2_pos
        s2.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.d2_setpoint_pub.publish(s2)

    # ----------------------------------------------------------------------
    # MAIN EXECUTION TIMED LOOP
    # ----------------------------------------------------------------------
    def timer_callback(self):
        # Step A: Maintain the mandatory stream of control parameters
        self.publish_heartbeats()

        # Step B: Log live diagnostic tracking of obstacles
        self.get_logger().info(
            f"Obstacle Distances -> D1: {self.d1_closest_object:.2f}m | D2: {self.d2_closest_object:.2f}m",
            throttle_duration_sec=1.0
        )

        # Step C: Standard Flight Phase Sequencer
        if self.heartbeat_counter == 10:
            # Change both vehicles to Offboard Flight Mode
            self.send_vehicle_command(self.d1_cmd_pub, sys_id=1, command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            self.send_vehicle_command(self.d2_cmd_pub, sys_id=2, command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            
            # Request explicit system safety arming sequence
            self.send_vehicle_command(self.d1_cmd_pub, sys_id=1, command=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self.send_vehicle_command(self.d2_cmd_pub, sys_id=2, command=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

        # Step D: Route active trajectories (Remember: Z is negative for altitude in NED)
        # Drone 1 hovers at 3 meters altitude directly above origin
        # Drone 2 hovers at 5 meters altitude, offset by 2 meters along Y axis
        self.publish_setpoints(
            d1_pos=[0.0, 0.0, -3.0],
            d2_pos=[0.0, 2.0, -5.0]
        )

        if self.heartbeat_counter < 11:
            self.heartbeat_counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = SwarmController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
