#!/usr/bin/env python3
import math
import re

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener


# =========================================================
# Quaternion / Rotation Helpers
# =========================================================
def euler_to_quaternion(roll, pitch, yaw):
    """
    Convert roll, pitch, yaw (rad) to quaternion (x, y, z, w)
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    return qx, qy, qz, qw


def quat_multiply(q1x, q1y, q1z, q1w, q2x, q2y, q2z, q2w):
    """
    Quaternion multiply: q = q1 * q2
    """
    x = q1w * q2x + q1x * q2w + q1y * q2z - q1z * q2y
    y = q1w * q2y - q1x * q2z + q1y * q2w + q1z * q2x
    z = q1w * q2z + q1x * q2y - q1y * q2x + q1z * q2w
    w = q1w * q2w - q1x * q2x - q1y * q2y - q1z * q2z
    return x, y, z, w


def quat_conjugate(qx, qy, qz, qw):
    """
    Quaternion conjugate
    """
    return -qx, -qy, -qz, qw


def quat_normalize(qx, qy, qz, qw):
    """
    Normalize quaternion
    """
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return qx / n, qy / n, qz / n, qw / n


def rotate_vector_by_quaternion(vx, vy, vz, qx, qy, qz, qw):
    """
    Rotate vector v by quaternion q
    """
    cx, cy, cz, cw = quat_conjugate(qx, qy, qz, qw)

    # q * v
    rx, ry, rz, rw = quat_multiply(qx, qy, qz, qw, vx, vy, vz, 0.0)

    # (q * v) * q_conj
    fx, fy, fz, fw = quat_multiply(rx, ry, rz, rw, cx, cy, cz, cw)

    return fx, fy, fz


class LogicalPickObjectNode(Node):
    def __init__(self):
        super().__init__('logical_pick_object_node')

        # =========================================================
        # Parameters
        # =========================================================
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('gripper_frame', 'tool0')
        self.world_frame = self.get_parameter('world_frame').value
        self.gripper_frame = self.get_parameter('gripper_frame').value

        # =========================================================
        # Pick threshold (m)
        # =========================================================
        self.pick_threshold = 0.30

        # =========================================================
        # Pick tuning: separate for TOP / SIDE
        # ปรับแยกกันได้คนละชุด
        # =========================================================

        # ---------- TOP ----------
        self.top_attach_offset_x = -0.02
        self.top_attach_offset_y = 0.01
        self.top_attach_offset_z = 0.215

        self.top_pick_lift_x = 0.02
        self.top_pick_lift_y = 0.00
        self.top_pick_lift_z = 0.05

        # ---------- SIDE ----------
        self.side_attach_offset_x = 0.10
        self.side_attach_offset_y = 0.04
        self.side_attach_offset_z = 0.07

        self.side_pick_lift_x = 0.02
        self.side_pick_lift_y = 0.01
        self.side_pick_lift_z = 0.05

        # =========================================================
        # Desired world orientation while attached:
        # Bottle upright in world (default)
        # =========================================================
        self.upright_world_qx, self.upright_world_qy, self.upright_world_qz, self.upright_world_qw = (
            euler_to_quaternion(0.0, 0.0, 0.0)
        )

        # =========================================================
        # Bottle dimensions (meters)
        # =========================================================
        # Body
        self.body_diameter = 0.075
        self.body_height = 0.160

        # Rounded neck (3 levels)
        self.neck1_diameter = 0.050
        self.neck1_height = 0.018

        self.neck2_diameter = 0.040
        self.neck2_height = 0.016

        self.neck3_diameter = 0.030
        self.neck3_height = 0.014

        # Cap
        self.cap_diameter = 0.032
        self.cap_height = 0.025

        # =========================================================
        # Relative local offsets from bottle body center
        # IMPORTANT:
        # These are LOCAL bottle offsets, and will be rotated correctly.
        # =========================================================
        body_top = self.body_height / 2.0

        self.neck1_z_offset = body_top + (self.neck1_height / 2.0) - 0.004
        self.neck2_z_offset = body_top + self.neck1_height + (self.neck2_height / 2.0) - 0.006
        self.neck3_z_offset = body_top + self.neck1_height + self.neck2_height + (self.neck3_height / 2.0) - 0.008

        self.cap_z_offset = (
            body_top
            + self.neck1_height
            + self.neck2_height
            + self.neck3_height
            + (self.cap_height / 2.0)
            - 0.010
        )

        self.text_z_offset = (
            body_top
            + self.neck1_height
            + self.neck2_height
            + self.neck3_height
            + self.cap_height
            + 0.06
        )

        # =========================================================
        # Default place target
        # =========================================================
        self.current_place_key = "TOP_VIEW:1"

        # =========================================================
        # Place targets
        #
        # IMPORTANT:
        # - TOP_VIEW = upright
        # - SIDE_VIEW = upright too (NOT laying down)
        #
        # surface_z = support surface height (table height)
        # z center will be computed automatically to avoid "disappearing"
        # =========================================================
        self.place_targets = {
            # POS 1
            "TOP_VIEW:1": {
                "x": 0.61, "y": -0.08, "surface_z": 0.85,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            "SIDE_VIEW:1": {
                "x": 0.65, "y": -0.20, "surface_z": 0.91,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            
            # POS 2
            "TOP_VIEW:2": {
                "x": 0.00, "y": 0.78, "surface_z": 0.91,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            "SIDE_VIEW:2": {
                "x": 0.00, "y": 0.90, "surface_z": 0.91,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },

            # POS 3
            "TOP_VIEW:3": {
                "x": -0.61, "y": -0.08, "surface_z": 0.85,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            "SIDE_VIEW:3": {
                "x": -0.65, "y": -0.20, "surface_z": 0.91,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },

            # POS 4
            "TOP_VIEW:4": {
                "x": -0.65, "y": 0.27, "surface_z": 0.71,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            "SIDE_VIEW:4": {
                "x": -0.65, "y": 0.27, "surface_z": 0.71,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },

            # POS 5
            "TOP_VIEW:5": {
                "x": 0.65, "y": 0.27, "surface_z": 0.71,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
            "SIDE_VIEW:5": {
                "x": 0.65, "y": 0.27, "surface_z": 0.71,
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0
            },
        }

        # =========================================================
        # Anti-overlap placement slots (persistent slot memory)
        # วางตำแหน่งเดิมแล้วไม่ซ้อนกันแบบ "จำ slot จริง"
        # =========================================================
        self.place_slot_count = 3
        self.place_slot_spacing = 0.09  # 9 cm

        # Persistent slot occupancy: place_key -> list of bottle indices or None
        self.place_occupancy = {
            key: [None] * self.place_slot_count
            for key in self.place_targets.keys()
        }

        # =========================================================
        # Bottle list
        # z = center of bottle body
        # roll/pitch/yaw = world orientation when NOT attached
        # attach_q* = orientation relative to gripper while attached
        # attach_base_* = actual attached position per bottle (TOP/SIDE profile)
        # placed_key / placed_slot = remember real slot occupancy
        # =========================================================
        self.boxes = [
            {
                "name": "BOTTLE1",
                "x": 0.65,
                "y": -0.18,
                "z": 0.945,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "attach_qx": 0.0,
                "attach_qy": 0.0,
                "attach_qz": 0.0,
                "attach_qw": 1.0,
                "attach_base_x": 0.0,
                "attach_base_y": 0.0,
                "attach_base_z": 0.0,
                "attached": False,
                "placed_key": None,
                "placed_slot": None,
                "color": (0.25, 0.65, 1.0),
            },
            {
                "name": "BOTTLE2",
                "x": -0.65,
                "y": -0.20,
                "z": 0.945,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "attach_qx": 0.0,
                "attach_qy": 0.0,
                "attach_qz": 0.0,
                "attach_qw": 1.0,
                "attach_base_x": 0.0,
                "attach_base_y": 0.0,
                "attach_base_z": 0.0,
                "attached": False,
                "placed_key": None,
                "placed_slot": None,
                "color": (0.20, 0.85, 0.50),
            },
            {
                "name": "BOTTLE3",
                "x": 0.00,
                "y": 0.70,
                "z": 1.00,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "attach_qx": 0.0,
                "attach_qy": 0.0,
                "attach_qz": 0.0,
                "attach_qw": 1.0,
                "attach_base_x": 0.0,
                "attach_base_y": 0.0,
                "attach_base_z": 0.0,
                "attached": False,
                "placed_key": None,
                "placed_slot": None,
                "color": (0.85, 0.90, 1.00),
            },
        ]

        self.attached_box_index = None

        # =========================================================
        # ROS interfaces
        # =========================================================
        self.pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.cmd_sub = self.create_subscription(String, '/logic_pick_cmd', self.cmd_callback, 10)
        self.voice_cmd_sub = self.create_subscription(String, '/Neural_parser/cmd_group', self.voice_cmd_callback, 10)
        self.mapper_cmd_sub = self.create_subscription(String, '/mapper/high_level_cmd', self.mapper_cmd_callback, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.15, self.publish_markers)

        # =========================================================
        # Logs
        # =========================================================
        self.get_logger().info(
            f'LogicalPickObjectNode started. '
            f'world_frame={self.world_frame}, gripper_frame={self.gripper_frame}'
        )
        self.get_logger().info(f'Default place target = {self.current_place_key}')

        self.get_logger().info(
            f'TOP attach  = ({self.top_attach_offset_x:.3f}, {self.top_attach_offset_y:.3f}, {self.top_attach_offset_z:.3f})'
        )
        self.get_logger().info(
            f'TOP lift    = ({self.top_pick_lift_x:.3f}, {self.top_pick_lift_y:.3f}, {self.top_pick_lift_z:.3f})'
        )

        self.get_logger().info(
            f'SIDE attach = ({self.side_attach_offset_x:.3f}, {self.side_attach_offset_y:.3f}, {self.side_attach_offset_z:.3f})'
        )
        self.get_logger().info(
            f'SIDE lift   = ({self.side_pick_lift_x:.3f}, {self.side_pick_lift_y:.3f}, {self.side_pick_lift_z:.3f})'
        )

        for box in self.boxes:
            self.get_logger().info(
                f'{box["name"]} initial pose = '
                f'({box["x"]:.3f}, {box["y"]:.3f}, {box["z"]:.3f}), '
                f'rpy=({box["roll"]:.3f}, {box["pitch"]:.3f}, {box["yaw"]:.3f})'
            )

    # =========================================================
    # Callbacks
    # =========================================================
    def mapper_cmd_callback(self, msg: String):
        raw = msg.data.strip().upper()

        if re.fullmatch(r'(SIDE_VIEW|TOP_VIEW):[1-5]', raw):
            if raw in self.place_targets:
                self.current_place_key = raw
                target = self.place_targets[raw]
                self.get_logger().info(
                    f'Updated place target from mapper = {raw} -> '
                    f'({target["x"]:.3f}, {target["y"]:.3f}, surface_z={target["surface_z"]:.3f}), '
                    f'rpy=({target["roll"]:.3f}, {target["pitch"]:.3f}, {target["yaw"]:.3f})'
                )
            else:
                self.get_logger().warn(f'Mapper cmd valid format but no target configured: {raw}')
        else:
            self.get_logger().info(f'Mapper cmd ignored: {raw}')

    def voice_cmd_callback(self, msg: String):
        cmd = msg.data.strip().upper()

        if cmd == 'PICK':
            self.get_logger().info('Voice/NLU -> PICK')
            self.handle_pick()
        elif cmd == 'PLACE':
            self.get_logger().info('Voice/NLU -> PLACE')
            self.handle_place()
        else:
            self.get_logger().info(f'Voice/NLU ignored: {cmd}')

    def cmd_callback(self, msg: String):
        cmd = msg.data.strip().lower()

        if cmd == 'pick':
            self.handle_pick()
        elif cmd == 'place':
            self.handle_place()
        elif cmd == 'toggle':
            if self.attached_box_index is not None:
                self.handle_place()
            else:
                self.handle_pick()
        else:
            self.get_logger().warn(f'Unknown command: {cmd} (use pick / place / toggle)')

    # =========================================================
    # Logic helpers
    # =========================================================
    def get_gripper_pose_in_world(self):
        try:
            tf: TransformStamped = self.tf_buffer.lookup_transform(
                self.world_frame,
                self.gripper_frame,
                rclpy.time.Time()
            )

            gx = tf.transform.translation.x
            gy = tf.transform.translation.y
            gz = tf.transform.translation.z

            return gx, gy, gz

        except Exception as e:
            self.get_logger().warn(
                f'Cannot get TF {self.world_frame} <- {self.gripper_frame}: {e}'
            )
            return None

    def get_gripper_transform_in_world(self):
        """
        Return full transform world <- gripper
        """
        try:
            tf: TransformStamped = self.tf_buffer.lookup_transform(
                self.world_frame,
                self.gripper_frame,
                rclpy.time.Time()
            )
            return tf
        except Exception as e:
            self.get_logger().warn(
                f'Cannot get TF {self.world_frame} <- {self.gripper_frame}: {e}'
            )
            return None

    def get_pick_profile(self):
        """
        Return pick tuning based on current logical view:
        - TOP_VIEW:*  -> use TOP profile
        - SIDE_VIEW:* -> use SIDE profile
        """
        if self.current_place_key.startswith("TOP_VIEW"):
            return {
                "attach_x": self.top_attach_offset_x,
                "attach_y": self.top_attach_offset_y,
                "attach_z": self.top_attach_offset_z,
                "lift_x": self.top_pick_lift_x,
                "lift_y": self.top_pick_lift_y,
                "lift_z": self.top_pick_lift_z,
                "name": "TOP"
            }
        else:
            return {
                "attach_x": self.side_attach_offset_x,
                "attach_y": self.side_attach_offset_y,
                "attach_z": self.side_attach_offset_z,
                "lift_x": self.side_pick_lift_x,
                "lift_y": self.side_pick_lift_y,
                "lift_z": self.side_pick_lift_z,
                "name": "SIDE"
            }

    def find_pickable_box(self):
        gripper_pose = self.get_gripper_pose_in_world()
        if gripper_pose is None:
            return None

        gx, gy, gz = gripper_pose
        best_idx = None
        best_dist = float('inf')

        for i, box in enumerate(self.boxes):
            if box["attached"]:
                continue

            dx = gx - box["x"]
            dy = gy - box["y"]
            dz = gz - box["z"]
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

            self.get_logger().info(
                f'{box["name"]}: distance = {dist:.3f} m '
                f'(gx={gx:.3f}, gy={gy:.3f}, gz={gz:.3f})'
            )

            if dist < best_dist:
                best_dist = dist
                best_idx = i

        if best_idx is not None and best_dist < self.pick_threshold:
            return best_idx, best_dist

        return None

    def compute_attach_quaternion_for_world_upright(self):
        """
        Compute bottle orientation relative to gripper so that:
        world_q_gripper * attach_q = desired_world_upright_q
        => attach_q = inverse(world_q_gripper) * desired_world_upright_q
        """
        tf = self.get_gripper_transform_in_world()
        if tf is None:
            return 0.0, 0.0, 0.0, 1.0

        tqx = tf.transform.rotation.x
        tqy = tf.transform.rotation.y
        tqz = tf.transform.rotation.z
        tqw = tf.transform.rotation.w

        tqx, tqy, tqz, tqw = quat_normalize(tqx, tqy, tqz, tqw)

        inv_tqx, inv_tqy, inv_tqz, inv_tqw = quat_conjugate(tqx, tqy, tqz, tqw)

        aqx, aqy, aqz, aqw = quat_multiply(
            inv_tqx, inv_tqy, inv_tqz, inv_tqw,
            self.upright_world_qx, self.upright_world_qy,
            self.upright_world_qz, self.upright_world_qw
        )

        aqx, aqy, aqz, aqw = quat_normalize(aqx, aqy, aqz, aqw)
        return aqx, aqy, aqz, aqw

    def compute_center_z_for_placement(self, roll, pitch, yaw, surface_z):
        """
        Compute bottle body center z so bottle sits on support surface.
        Since in this version TOP_VIEW and SIDE_VIEW are both upright,
        we use upright center height by default.
        """
        is_sideways = abs(abs(pitch) - math.pi / 2.0) < 0.2 or abs(abs(roll) - math.pi / 2.0) < 0.2

        if is_sideways:
            return surface_z + (self.body_diameter / 2.0)
        else:
            return surface_z + (self.body_height / 2.0)

    def get_slot_offset_from_index(self, slot_index):
        """
        Convert slot index -> (dx, dy)
        slot_count=3 => offsets = [-1, 0, +1] * spacing
        """
        center_index = (self.place_slot_count - 1) / 2.0
        relative_index = slot_index - center_index

        dx = 0.0
        dy = relative_index * self.place_slot_spacing

        return dx, dy

    def find_free_place_slot(self, place_key):
        """
        Return first free slot index for given place_key, or None if full.
        """
        if place_key not in self.place_occupancy:
            return None

        slots = self.place_occupancy[place_key]
        for i, occ in enumerate(slots):
            if occ is None:
                return i

        return None

    def release_place_slot(self, idx):
        """
        Release previous occupied slot for a bottle (if any)
        """
        prev_key = self.boxes[idx].get("placed_key")
        prev_slot = self.boxes[idx].get("placed_slot")

        if prev_key is None or prev_slot is None:
            return

        if prev_key in self.place_occupancy:
            if 0 <= prev_slot < self.place_slot_count:
                if self.place_occupancy[prev_key][prev_slot] == idx:
                    self.place_occupancy[prev_key][prev_slot] = None
                    self.get_logger().info(
                        f'Released slot -> {self.boxes[idx]["name"]} from {prev_key} slot={prev_slot}'
                    )

        self.boxes[idx]["placed_key"] = None
        self.boxes[idx]["placed_slot"] = None

    # =========================================================
    # Logic
    # =========================================================
    def handle_pick(self):
        if self.attached_box_index is not None:
            self.get_logger().warn('PICK ignored -> a bottle is already attached')
            return

        result = self.find_pickable_box()
        if result is None:
            self.get_logger().warn('PICK denied -> no bottle close enough to gripper')
            return

        idx, dist = result

        # IMPORTANT: release previous placement slot if bottle was already placed
        self.release_place_slot(idx)

        # Attach bottle to gripper
        self.boxes[idx]["attached"] = True
        self.attached_box_index = idx

        # Compute attached orientation so bottle stays upright in world
        aqx, aqy, aqz, aqw = self.compute_attach_quaternion_for_world_upright()
        self.boxes[idx]["attach_qx"] = aqx
        self.boxes[idx]["attach_qy"] = aqy
        self.boxes[idx]["attach_qz"] = aqz
        self.boxes[idx]["attach_qw"] = aqw

        # Pick profile by TOP / SIDE
        profile = self.get_pick_profile()

        final_x = profile["attach_x"] + profile["lift_x"]
        final_y = profile["attach_y"] + profile["lift_y"]
        final_z = profile["attach_z"] + profile["lift_z"]

        # Store actual attached base position for this bottle
        self.boxes[idx]["attach_base_x"] = final_x
        self.boxes[idx]["attach_base_y"] = final_y
        self.boxes[idx]["attach_base_z"] = final_z

        self.get_logger().info(
            f'PICK success -> {self.boxes[idx]["name"]} attached to gripper '
            f'(distance={dist:.3f} m), profile={profile["name"]}, attached_pose='
            f'({final_x:.3f}, {final_y:.3f}, {final_z:.3f}) in {self.gripper_frame}, '
            f'attach_q=({aqx:.3f}, {aqy:.3f}, {aqz:.3f}, {aqw:.3f}), '
            f'current_place_key={self.current_place_key}'
        )

    def handle_place(self):
        if self.attached_box_index is None:
            self.get_logger().warn('PLACE ignored -> no bottle is attached')
            return

        idx = self.attached_box_index

        if self.current_place_key in self.place_targets:
            target = self.place_targets[self.current_place_key]

            roll = target.get("roll", 0.0)
            pitch = target.get("pitch", 0.0)
            yaw = target.get("yaw", 0.0)
            surface_z = target.get("surface_z", 0.91)

            # Find first free slot for this place key
            slot_index = self.find_free_place_slot(self.current_place_key)
            if slot_index is None:
                self.get_logger().warn(
                    f'PLACE failed -> all slots full at {self.current_place_key}'
                )
                return

            dx, dy = self.get_slot_offset_from_index(slot_index)

            # Set world position
            self.boxes[idx]["x"] = target["x"] + dx
            self.boxes[idx]["y"] = target["y"] + dy
            self.boxes[idx]["z"] = self.compute_center_z_for_placement(
                roll, pitch, yaw, surface_z
            )

            # Set world orientation
            self.boxes[idx]["roll"] = roll
            self.boxes[idx]["pitch"] = pitch
            self.boxes[idx]["yaw"] = yaw

            # Reserve slot
            self.place_occupancy[self.current_place_key][slot_index] = idx
            self.boxes[idx]["placed_key"] = self.current_place_key
            self.boxes[idx]["placed_slot"] = slot_index

            # Detach
            self.boxes[idx]["attached"] = False
            self.attached_box_index = None

            self.get_logger().info(
                f'PLACE target={self.current_place_key} -> {self.boxes[idx]["name"]} placed at '
                f'({self.boxes[idx]["x"]:.3f}, {self.boxes[idx]["y"]:.3f}, {self.boxes[idx]["z"]:.3f}), '
                f'surface_z={surface_z:.3f}, slot={slot_index}, '
                f'slot_offset=({dx:.3f}, {dy:.3f}), '
                f'rpy=({roll:.3f}, {pitch:.3f}, {yaw:.3f})'
            )
        else:
            self.get_logger().warn(
                f'PLACE failed -> current_place_key not configured: {self.current_place_key}'
            )

    # =========================================================
    # Marker helpers
    # =========================================================
    def _set_marker_pose(self, marker: Marker, box: dict, local_offset=(0.0, 0.0, 0.0)):
        """
        local_offset = offset in bottle LOCAL frame
        This fixes bottle parts staying together when rotated.
        """
        lx, ly, lz = local_offset

        if box["attached"]:
            # Attached to gripper frame
            marker.header.frame_id = self.gripper_frame

            # IMPORTANT:
            # Use per-bottle attached position (TOP/SIDE profile)
            base_x = box.get("attach_base_x", 0.0)
            base_y = box.get("attach_base_y", 0.0)
            base_z = box.get("attach_base_z", 0.0)

            qx = box.get("attach_qx", 0.0)
            qy = box.get("attach_qy", 0.0)
            qz = box.get("attach_qz", 0.0)
            qw = box.get("attach_qw", 1.0)

        else:
            # In world frame
            marker.header.frame_id = self.world_frame

            base_x = box["x"]
            base_y = box["y"]
            base_z = box["z"]

            qx, qy, qz, qw = euler_to_quaternion(
                box.get("roll", 0.0),
                box.get("pitch", 0.0),
                box.get("yaw", 0.0)
            )

        # Rotate local offset by current marker orientation
        ox, oy, oz = rotate_vector_by_quaternion(lx, ly, lz, qx, qy, qz, qw)

        marker.pose.position.x = base_x + ox
        marker.pose.position.y = base_y + oy
        marker.pose.position.z = base_z + oz

        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw

        marker.header.stamp.sec = 0
        marker.header.stamp.nanosec = 0

        marker.frame_locked = True
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

    def make_bottle_body_marker(self, idx: int, box: dict) -> Marker:
        marker = Marker()
        self._set_marker_pose(marker, box, local_offset=(0.0, 0.0, 0.0))

        marker.ns = 'workcell_bottle_body'
        marker.id = 100 + idx
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD

        marker.scale.x = self.body_diameter
        marker.scale.y = self.body_diameter
        marker.scale.z = self.body_height

        # Keep original color even when attached
        marker.color.r = box["color"][0]
        marker.color.g = box["color"][1]
        marker.color.b = box["color"][2]
        marker.color.a = 1.0

        return marker

    def make_bottle_neck1_marker(self, idx: int, box: dict) -> Marker:
        neck = Marker()
        self._set_marker_pose(neck, box, local_offset=(0.0, 0.0, self.neck1_z_offset))

        neck.ns = 'workcell_bottle_neck1'
        neck.id = 300 + idx
        neck.type = Marker.CYLINDER
        neck.action = Marker.ADD

        neck.scale.x = self.neck1_diameter
        neck.scale.y = self.neck1_diameter
        neck.scale.z = self.neck1_height

        neck.color.r = box["color"][0]
        neck.color.g = box["color"][1]
        neck.color.b = box["color"][2]
        neck.color.a = 1.0

        return neck

    def make_bottle_neck2_marker(self, idx: int, box: dict) -> Marker:
        neck = Marker()
        self._set_marker_pose(neck, box, local_offset=(0.0, 0.0, self.neck2_z_offset))

        neck.ns = 'workcell_bottle_neck2'
        neck.id = 400 + idx
        neck.type = Marker.CYLINDER
        neck.action = Marker.ADD

        neck.scale.x = self.neck2_diameter
        neck.scale.y = self.neck2_diameter
        neck.scale.z = self.neck2_height

        neck.color.r = box["color"][0]
        neck.color.g = box["color"][1]
        neck.color.b = box["color"][2]
        neck.color.a = 1.0

        return neck

    def make_bottle_neck3_marker(self, idx: int, box: dict) -> Marker:
        neck = Marker()
        self._set_marker_pose(neck, box, local_offset=(0.0, 0.0, self.neck3_z_offset))

        neck.ns = 'workcell_bottle_neck3'
        neck.id = 500 + idx
        neck.type = Marker.CYLINDER
        neck.action = Marker.ADD

        neck.scale.x = self.neck3_diameter
        neck.scale.y = self.neck3_diameter
        neck.scale.z = self.neck3_height

        neck.color.r = box["color"][0]
        neck.color.g = box["color"][1]
        neck.color.b = box["color"][2]
        neck.color.a = 1.0

        return neck

    def make_bottle_cap_marker(self, idx: int, box: dict) -> Marker:
        cap = Marker()
        self._set_marker_pose(cap, box, local_offset=(0.0, 0.0, self.cap_z_offset))

        cap.ns = 'workcell_bottle_cap'
        cap.id = 600 + idx
        cap.type = Marker.CYLINDER
        cap.action = Marker.ADD

        cap.scale.x = self.cap_diameter
        cap.scale.y = self.cap_diameter
        cap.scale.z = self.cap_height

        # Blue cap always
        cap.color.r = 0.10
        cap.color.g = 0.20
        cap.color.b = 0.85
        cap.color.a = 1.0

        return cap

    def make_label_marker(self, idx: int, box: dict) -> Marker:
        label = Marker()
        self._set_marker_pose(label, box, local_offset=(0.0, 0.0, self.text_z_offset))

        label.ns = 'workcell_bottle_text'
        label.id = 900 + idx
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        label.scale.z = 0.04

        # Keep label same even when attached
        label.text = box["name"]
        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0

        return label

    # =========================================================
    # Publish
    # =========================================================
    def publish_markers(self):
        marker_array = MarkerArray()

        for i, box in enumerate(self.boxes):
            marker_array.markers.append(self.make_bottle_body_marker(i, box))
            marker_array.markers.append(self.make_bottle_neck1_marker(i, box))
            marker_array.markers.append(self.make_bottle_neck2_marker(i, box))
            marker_array.markers.append(self.make_bottle_neck3_marker(i, box))
            marker_array.markers.append(self.make_bottle_cap_marker(i, box))
            marker_array.markers.append(self.make_label_marker(i, box))

        self.pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = LogicalPickObjectNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()