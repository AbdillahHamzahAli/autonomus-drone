"""Pengendali utama: arm, lepas landas, melewati gate, mendarat. Mengirim setpoint offboard ke PX4."""
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected,
                          VehicleLocalPosition, VehicleStatus)
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from vision_msgs.msg import Detection3DArray

from .course import Course
from .geometry import ned_enu, wrap, yaw_ned_enu
from .messages import LATCHED, PX4_QOS, msg_to_gates, px4_topic
from .planner import plan_through_gates, plan_to_point

RATE = 50.0
SCAN_RATE = 0.8     # rad/s saat mencari gate
YAW_RATE = 2.5      # rad/s maksimum
POSITION_TIMEOUT = 0.3   # detik tanpa posisi valid sebelum lomba dihentikan
COMMIT_DISTANCE = 4.0   # sedekat ini, target tidak diganti lagi


class Racer(Node):
    def __init__(self):
        super().__init__('racer')
        self.v_max = self.declare_parameter('speed', 5.0).value
        self.a_max = self.declare_parameter('max_accel', 6.0).value
        # Drone butuh waktu untuk miring, jadi percepatan dikirim sedikit lebih awal
        self.lead = self.declare_parameter('accel_lead', 0.2).value
        self.height = self.declare_parameter('takeoff_height', 1.8).value
        self.course = Course(self.declare_parameter('gate_count', 6).value,
                             self.declare_parameter('laps', 1).value)

        self.gates = {}
        self.pos = self.vel = None
        self.pos_time = 0.0
        self.yaw_measured = 0.0
        self.status = None
        self.landed = True

        self.state = 'WAIT'
        self.ref_pos = self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
        self.yaw = self.yaw_rate = 0.0
        self.traj = None
        self.traj_start = 0.0
        self.plan_ids, self.plan_key = [], None
        self.last_plan = self.last_request = -10.0
        self.ticks = 0
        self.approaching = None
        self.scan_started = None
        self.scan_direction = 1.0

        self.create_subscription(VehicleLocalPosition, px4_topic('out', 'vehicle_local_position', VehicleLocalPosition),
                                 self.on_position, PX4_QOS)
        self.create_subscription(VehicleStatus, px4_topic('out', 'vehicle_status', VehicleStatus),
                                 lambda m: setattr(self, 'status', m), PX4_QOS)
        self.create_subscription(VehicleLandDetected, px4_topic('out', 'vehicle_land_detected', VehicleLandDetected),
                                 lambda m: setattr(self, 'landed', m.landed), PX4_QOS)
        self.create_subscription(Detection3DArray, 'gates', lambda m: setattr(self, 'gates', msg_to_gates(m)), LATCHED)

        self.mode_pub = self.create_publisher(OffboardControlMode,
                                              px4_topic('in', 'offboard_control_mode', OffboardControlMode), 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint,
                                                  px4_topic('in', 'trajectory_setpoint', TrajectorySetpoint), 10)
        self.command_pub = self.create_publisher(VehicleCommand, px4_topic('in', 'vehicle_command', VehicleCommand), 10)
        self.path_pub = self.create_publisher(Path, 'planned_path', 1)
        self.state_pub = self.create_publisher(String, 'racer_state', LATCHED)
        self.done_pub = self.create_publisher(Empty, 'race_finished', LATCHED)
        self.set_state('WAIT')
        self.create_timer(1.0 / RATE, self.tick)

    # --- PX4 ---

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_position(self, msg):
        # Saat dead_reckoning, PX4 masih menyebut posisinya valid selama 5 detik padahal hanya menebak dari IMU
        if not (msg.xy_valid and msg.z_valid and msg.v_xy_valid) or msg.dead_reckoning:
            return
        self.pos, self.vel = ned_enu([msg.x, msg.y, msg.z]), ned_enu([msg.vx, msg.vy, msg.vz])
        self.yaw_measured = yaw_ned_enu(msg.heading)
        self.pos_time = self.now()

    def command(self, command, **params):
        msg = VehicleCommand(command=command, target_system=1, target_component=1, source_system=1,
                             source_component=1, from_external=True)
        for key, value in params.items():
            setattr(msg, key, float(value))
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        self.command_pub.publish(msg)

    def send_setpoint(self):
        stamp = self.get_clock().now().nanoseconds // 1000
        self.mode_pub.publish(OffboardControlMode(timestamp=stamp, position=True, velocity=True, acceleration=True))
        msg = TrajectorySetpoint(timestamp=stamp, yaw=float(yaw_ned_enu(self.yaw)),
                                 yawspeed=float(-self.yaw_rate))
        msg.position = ned_enu(self.ref_pos).astype(np.float32)
        msg.velocity = ned_enu(self.ref_vel).astype(np.float32)
        msg.acceleration = ned_enu(self.lead_acc).astype(np.float32)
        msg.jerk = np.full(3, np.nan, dtype=np.float32)
        self.setpoint_pub.publish(msg)

    # --- Alur ---

    def set_state(self, state):
        self.state = state
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f'status: {state}')

    def tick(self):
        if self.pos is None or self.status is None:
            return
        if self.state in ('TAKEOFF', 'RACE') and self.now() - self.pos_time > POSITION_TIMEOUT:
            self.get_logger().error('posisi hilang, mendarat')
            self.land()
        previous_yaw = self.yaw
        getattr(self, f'do_{self.state.lower()}')()
        self.yaw_rate += 0.3 * (wrap(self.yaw - previous_yaw) * RATE - self.yaw_rate)
        if self.state != 'DONE':
            self.send_setpoint()

    def do_wait(self):
        """Kirim setpoint dulu, lalu minta offboard dan arm sampai PX4 menerima."""
        self.ref_pos, self.yaw = self.pos.copy(), self.yaw_measured
        self.ticks += 1
        if self.ticks < RATE:
            return
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if offboard and armed:
            self.start(plan_to_point(self.pos, np.zeros(3), np.zeros(3),
                                     [self.pos[0], self.pos[1], self.height], speed=1.5))
            self.set_state('TAKEOFF')
        elif self.now() - self.last_request > 1.0:
            self.last_request = self.now()
            if not offboard:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1, param2=6)
            else:
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1)

    def do_takeoff(self):
        if self.follow() and np.linalg.norm(self.pos - self.ref_pos) < 0.3:
            self.set_state('RACE')

    def do_race(self):
        finished = self.follow()
        if self.course.finished:
            if finished:
                self.done_pub.publish(Empty())
                self.land()
            return
        self.check_gate()
        if self.now() - self.last_plan > 0.1:
            self.replan()
        if self.plan_ids:
            self.scan_started = None
            self.look_ahead()
        elif finished or self.traj is None:
            self.scan()

    def land(self):
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.set_state('LAND')

    def do_land(self):
        self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
        if self.landed or self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.set_state('DONE')

    def do_done(self):
        pass

    # --- Lintasan ---

    def start(self, traj):
        self.traj, self.traj_start = traj, self.now()

    def follow(self):
        """Majukan titik acuan. True jika lintasan sudah habis."""
        if self.traj is None:
            return True
        t = self.now() - self.traj_start
        self.ref_pos, self.ref_vel, self.ref_acc = self.traj.sample(t)
        self.lead_acc = self.traj.sample(t + self.lead)[2]
        if t >= self.traj.duration:
            self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
            return True
        return False

    def replan(self):
        """Rencana ulang hanya jika urutan gate berubah atau perkiraan posisinya bergeser."""
        self.last_plan = self.now()
        heading = np.array([math.cos(self.yaw), math.sin(self.yaw), 0.0])
        committed = None
        if self.plan_ids and self.plan_ids[0] in self.gates and \
                np.linalg.norm(self.gates[self.plan_ids[0]].center - self.ref_pos) < COMMIT_DISTANCE:
            committed = self.plan_ids[0]
        ids = self.course.upcoming(self.gates, self.ref_pos, heading, committed=committed)
        if not ids:
            self.plan_ids = []
            return
        gates = [self.gates[i] for i in ids]
        key = np.array([[*g.center, g.yaw] for g in gates])
        if ids == self.plan_ids and np.abs(key - self.plan_key).max() < 0.04:
            return
        # Terlalu dekat untuk mengubah arah: pertahankan jalur ke gate ini
        if self.plan_ids and ids[0] == self.plan_ids[0] and \
                np.linalg.norm(gates[0].center - self.ref_pos) < 0.35 * max(np.linalg.norm(self.ref_vel), 1.0):
            return
        self.start(plan_through_gates(self.ref_pos, self.ref_vel, self.ref_acc, gates, self.v_max, self.a_max))
        self.plan_ids, self.plan_key = ids, key
        self.publish_path()

    def check_gate(self):
        """Gate dihitung lewat saat titik acuan menembus bidangnya dari depan ke belakang."""
        if not self.plan_ids or self.plan_ids[0] not in self.gates:
            return
        gate_id = self.plan_ids[0]
        gate = self.gates[gate_id]
        ahead = float((self.ref_pos - gate.center) @ gate.normal)
        if ahead < -0.1:
            self.approaching = gate_id
        if ahead < 0 or self.approaching != gate_id or np.linalg.norm(self.ref_pos - gate.center) > 1.5:
            return
        self.approaching = None
        self.course.passed.append(gate_id)
        self.plan_ids, self.plan_key = self.plan_ids[1:], self.plan_key[1:]
        self.get_logger().info(f'gate #{gate_id} dilewati '
                               f'({len(self.course.passed)}/{self.course.gate_count * self.course.laps})')

    def look_ahead(self):
        """Hadapkan kamera ke gate berikutnya."""
        target = None
        for gate_id in self.plan_ids:
            offset = self.gates[gate_id].center - self.ref_pos if gate_id in self.gates else np.zeros(3)
            if np.linalg.norm(offset[:2]) > 2.0:
                target = math.atan2(offset[1], offset[0])
                break
        if target is None and self.plan_ids[0] in self.gates:
            target = self.gates[self.plan_ids[0]].yaw
        if target is not None:
            step = np.clip(wrap(target - self.yaw), -YAW_RATE / RATE, YAW_RATE / RATE)
            self.yaw = wrap(self.yaw + step)

    def scan(self):
        """Belum ada gate: menoleh kiri-kanan dengan sapuan yang makin lebar."""
        if self.scan_started is None:
            self.scan_started, self.scan_center, self.scan_span = self.now(), self.yaw, 0.7
            self.get_logger().info('mencari gate...')
        self.yaw = wrap(self.yaw + self.scan_direction * SCAN_RATE / RATE)
        if wrap(self.yaw - self.scan_center) * self.scan_direction > self.scan_span:
            self.scan_direction *= -1
            self.scan_span = min(self.scan_span + 0.4, 2.8)

    def publish_path(self):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for t in np.arange(0, self.traj.duration, 0.1):
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, self.traj.sample(t)[0])
            path.poses.append(pose)
        self.path_pub.publish(path)


def main():
    rclpy.init()
    try:
        rclpy.spin(Racer())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
