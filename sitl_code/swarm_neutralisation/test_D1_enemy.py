import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import math
import random
import itertools

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition


# SECTION 1: TACTICAL MATH

class Params:
    DT = 0.1  # Adjusted to match the ROS 10Hz Timer constraint
    v_max = 5.0
    a_max = 0.4
    ae_max = a_max
    ve_max = v_max
    rho_det = 15.0
    rho_kill = 2.5
    rho_safe = 3.0
    formation_d = 5.0
    lambda_d = 0.35

class IntruderMemory:
    def __init__(self):
        self.detected_latch = False
        self.patrol_target = None
        self.safe_ticks = 0

def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5: return (v / nm) * limit
    return v.copy()

def get_line_projection(p, a, b):
    ap = p - a
    ab = b - a
    ab_nm = np.linalg.norm(ab)
    if ab_nm < 1e-5: return a.copy(), 0.0
    t = max(0.0, min(1.0, np.dot(ap, ab) / (ab_nm ** 2)))
    proj = a + t * ab
    return proj, np.linalg.norm(p - proj)

def intruder_brain(t, epos, evel, dpos_2d, enemy_active, p, mem):
    if not enemy_active: return np.zeros(2), "NEUTRALIZED"

    if sum(1 for i in range(p.NUM_DRONES) if np.linalg.norm(epos - dpos_2d[:, i]) < p.rho_det) >= 1:
        mem.detected_latch = True
        mem.safe_ticks = 0
    else:
        mem.safe_ticks += 1
        if mem.safe_ticks > (3.0 / p.DT): mem.detected_latch = False

    if mem.detected_latch:
        flee_vec = epos - np.mean(dpos_2d, axis=1)
        a_repel = np.zeros(2)
        for i in range(p.NUM_DRONES):
            d_vec = epos - dpos_2d[:, i]
            d_mag = np.linalg.norm(d_vec)
            if 0 < d_mag < 15.0: a_repel += (d_vec / d_mag) * math.exp(-d_mag / 4.0)
        return saturate(p.ae_max * (flee_vec / max(np.linalg.norm(flee_vec), 1e-5)) + a_repel, p.ae_max), "FLEEING"
    else:
        if mem.patrol_target is None or np.linalg.norm(epos - mem.patrol_target) < 3.0:
            ang, rad = random.uniform(0, 2 * math.pi), random.uniform(0, 60.0)
            mem.patrol_target = np.array([-5.0, 5.0]) + np.array([rad * math.cos(ang), rad * math.sin(ang)])
        nav = mem.patrol_target - epos
        return saturate(0.65 * p.ae_max * (nav / max(np.linalg.norm(nav), 1e-5)), p.ae_max), "PATROLLING"


# SECTION 2: ROS 2 / PX4 INTEGRATION
class CodeD1SwarmNode(Node):
    def __init__(self):
        super().__init__('code_d1_swarm_node')
        
        self.p = Params()
        self.drones = [f'px4_{i}' for i in range(self.p.NUM_DRONES)]
        self.drone_states = {d: {'pos': np.zeros(2), 'vel': np.zeros(2)} for d in self.drones}
        self.pubs = {}
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        for drone in self.drones:
            # Subscribe to the local position (NED frame)
            self.create_subscription(
                VehicleLocalPosition,
                f'/{drone}/fmu/out/vehicle_local_position',
                lambda msg, d=drone: self.pos_callback(msg, d),
                qos_profile
            )
            
            # Setup publishers
            self.pubs[drone] = {
                'offboard_mode': self.create_publisher(OffboardControlMode, f'/{drone}/fmu/in/offboard_control_mode', 10),
                'trajectory': self.create_publisher(TrajectorySetpoint, f'/{drone}/fmu/in/trajectory_setpoint', 10),
                'command': self.create_publisher(VehicleCommand, f'/{drone}/fmu/in/vehicle_command', 10)
            }

        # Simulate the Intruder entirely inside this node (Since there is no Gazebo enemy yet)
        self.epos_2d = np.array([-20.0, 10.0])
        self.evel_2d = np.zeros(2)
        self.enemy_active = True
        self.mem = IntruderMemory()
        
        # State Tracking
        self.active_wps = np.zeros(self.p.NUM_DRONES, dtype=int)
        self.t = 0.0

        self.timer = self.create_timer(self.p.DT, self.timer_callback)
        self.counter = 0

    def pos_callback(self, msg, drone):
        # Gazebo/PX4 uses the NED coordinate frame (X=North, Y=East)
        self.drone_states[drone]['pos'] = np.array([msg.x, msg.y])
        self.drone_states[drone]['vel'] = np.array([msg.vx, msg.vy])

    def publish_vehicle_command(self, drone, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = int(drone.split('_')[1]) + 1  # Maps px4_0 -> sys_id 1
        msg.target_component = 1
        msg.source_system = 255
        self.pubs[drone]['command'].publish(msg)

    def timer_callback(self):
        dpos_2d = np.zeros((2, self.p.NUM_DRONES))
        dvel_2d = np.zeros((2, self.p.NUM_DRONES))
        
        for i, drone in enumerate(self.drones):
            dpos_2d[:, i] = self.drone_states[drone]['pos']
            dvel_2d[:, i] = self.drone_states[drone]['vel']
            
            idx = self.active_wps[i]
            if np.linalg.norm(dpos_2d[:, i] - SWARM_CHECKPOINTS[:, (idx + 1) % NUM_WPS]) < 6.0:
                self.active_wps[i] = (idx + 1) % NUM_WPS

        if self.enemy_active:
            for i in range(self.p.NUM_DRONES):
                if np.linalg.norm(dpos_2d[:, i] - self.epos_2d) <= self.p.rho_kill:
                    self.enemy_active = False
                    self.evel_2d = np.zeros(2)
                    self.get_logger().info("ENEMY NEUTRALIZED!")
                    break

        # Calculate Logic
        a_enemy, e_state = intruder_brain(self.t, self.epos_2d, self.evel_2d, dpos_2d, self.enemy_active, self.p, self.mem)
        accel_cmds, roles, r_trail, slots = swarm_tactical_coordinator(dpos_2d, dvel_2d, self.epos_2d, self.evel_2d, self.active_wps, self.enemy_active, self.p)
        
        # Move the simulated ghost enemy
        self.evel_2d = saturate(self.evel_2d + (a_enemy - self.p.lambda_d * self.evel_2d) * self.p.DT, self.p.ve_max)
        self.epos_2d += self.evel_2d * self.p.DT

        # Command the Gazebo drones
        for i, drone in enumerate(self.drones):
            offboard_msg = OffboardControlMode()
            offboard_msg.position = False
            offboard_msg.velocity = True  # Tell PX4 we are commanding lateral velocity
            offboard_msg.acceleration = False
            offboard_msg.attitude = False
            offboard_msg.body_rate = False
            self.pubs[drone]['offboard_mode'].publish(offboard_msg)

            # Integrate required acceleration into desired velocity
            desired_vel = dvel_2d[:, i] + (accel_cmds[:, i] * self.p.DT)
            spd = np.linalg.norm(desired_vel)
            if spd > self.p.v_max:
                desired_vel = (desired_vel / spd) * self.p.v_max

            traj_msg = TrajectorySetpoint()
            # Set target altitude to 10m (PX4 Z is down, so -10.0 is up)
            traj_msg.position = [float('nan'), float('nan'), -10.0] 
            # Send our tactical velocity commands
            traj_msg.velocity = [float(desired_vel[0]), float(desired_vel[1]), float('nan')] 
            traj_msg.yaw = float('nan') 
            self.pubs[drone]['trajectory'].publish(traj_msg)

            # Standard ROS 2 Offboard Arming Sequence
            if self.counter == 50:
                self.get_logger().info(f"Arming {drone}...")
                self.publish_vehicle_command(drone, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            if self.counter == 60:
                self.get_logger().info(f"Switching {drone} to Offboard Mode...")
                self.publish_vehicle_command(drone, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)

        self.t += self.p.DT
        self.counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = CodeD1SwarmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
