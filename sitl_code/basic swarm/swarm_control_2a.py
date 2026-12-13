#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition

# ─── SWARM CONFIGURATION ─────────────────────────────────────────────────────
TAKEOFF_ALT       = -5.0   # NED meters (Negative is UP)

# Timings (Loop runs at 10Hz, so 1 tick = 0.1 seconds)
TICKS_BEFORE_ARM  = 15     # 1.5 seconds of heartbeat before arming
HOVER_TICKS       = 50     # 5.0 seconds of hovering before moving
LEADER_MOVE_TICK  = TICKS_BEFORE_ARM + HOVER_TICKS + 20

class SwarmController(Node):
    def __init__(self):
        super().__init__('swarm_controller')

        # ─── QoS PROFILE (Crucial for PX4 Communication) ──────────────────────
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL, 
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ─── PUBLISHERS: DRONE 0 (Leader) ─────────────────────────────────────
        self.d0_offboard_pub = self.create_publisher(OffboardControlMode, '/px4_0/fmu/in/offboard_control_mode', qos_profile)
        self.d0_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/px4_0/fmu/in/trajectory_setpoint', qos_profile)
        self.d0_command_pub  = self.create_publisher(VehicleCommand, '/px4_0/fmu/in/vehicle_command', qos_profile)

        # ─── PUBLISHERS: DRONE 1 (Follower) ───────────────────────────────────
        self.d1_offboard_pub = self.create_publisher(OffboardControlMode, '/px4_1/fmu/in/offboard_control_mode', qos_profile)
        self.d1_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/px4_1/fmu/in/trajectory_setpoint', qos_profile)
        self.d1_command_pub  = self.create_publisher(VehicleCommand, '/px4_1/fmu/in/vehicle_command', qos_profile)

        # ─── SUBSCRIBERS ──────────────────────────────────────────────────────
        self.create_subscription(VehicleLocalPosition, '/px4_0/fmu/out/vehicle_local_position', self.d0_pos_cb, qos_profile)
        self.create_subscription(VehicleLocalPosition, '/px4_1/fmu/out/vehicle_local_position', self.d1_pos_cb, qos_profile)

        # ─── STATE VARIABLES ──────────────────────────────────────────────────
        self.d0_pos = VehicleLocalPosition()
        self.d1_pos = VehicleLocalPosition()
        
        self.tick = 0
        self.dt = 0.1 # 10Hz timer

        # Initial Target Positions (Local to each drone)
        self.d0_target_x = 0.0
        self.d0_target_y = 0.0
        self.d1_target_x = 0.0
        self.d1_target_y = 0.0

        # Start 10Hz Control Loop
        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Swarm Controller Started! Pumping heartbeats...')

    # ─── CALLBACKS ────────────────────────────────────────────────────────────
    def d0_pos_cb(self, msg): self.d0_pos = msg
    def d1_pos_cb(self, msg): self.d1_pos = msg

    # ─── HELPER FUNCTIONS ─────────────────────────────────────────────────────
    def publish_offboard_heartbeat(self, pub):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        pub.publish(msg)

    def publish_setpoint(self, pub, x, y, z):
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        pub.publish(msg)

    def send_command(self, pub, command, target_sys, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = target_sys    # 1 for d0, 2 for d1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        pub.publish(msg)

    # ─── MAIN CONTROL LOOP ────────────────────────────────────────────────────
    def control_loop(self):
        # 1. ALWAYS publish heartbeats first (Crucial for PX4)
        self.publish_offboard_heartbeat(self.d0_offboard_pub)
        self.publish_offboard_heartbeat(self.d1_offboard_pub)

        # 2. ARM AND TAKEOFF TRIGGER
        if self.tick == TICKS_BEFORE_ARM:
            self.get_logger().info('Heartbeat established. Arming and switching to Offboard!')
            # Drone 0 (target_system=1)
            self.send_command(self.d0_command_pub, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 1.0, 6.0)
            self.send_command(self.d0_command_pub, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1, 1.0)
            # Drone 1 (target_system=2)
            self.send_command(self.d1_command_pub, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 2, 1.0, 6.0)
            self.send_command(self.d1_command_pub, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 2, 1.0)

        # 3. SWARM MOVEMENT LOGIC
        if self.tick >= LEADER_MOVE_TICK:
            # LEADER VELOCITY INSTRUCTION 
            leader_vx = 1   
            self.d0_target_x += (leader_vx * self.dt)

            # FOLLOWER MOVEMENT INSTRUCTION 
            self.d1_target_x = self.d0_target_x
            self.d1_target_y = self.d0_target_y

            if self.tick % 20 == 0:
                self.get_logger().info(f"Moving! Leader X: {self.d0_pos.x:.2f} | Follower X: {self.d1_pos.x:.2f}")

        # 4. PUBLISH SETPOINTS (Always running to keep drones alive)
        self.publish_setpoint(self.d0_setpoint_pub, self.d0_target_x, self.d0_target_y, TAKEOFF_ALT)
        self.publish_setpoint(self.d1_setpoint_pub, self.d1_target_x, self.d1_target_y, TAKEOFF_ALT)

        self.tick += 1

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
