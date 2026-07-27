#!/usr/bin/env python3

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Accel, Point, Quaternion, TransformStamped
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from continuum_twin.continuum_math import compute_two_segment_backbone


Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # w, x, y, z
WORLD_UP: Vec3 = (0.0, 0.0, 1.0)


def normalize(vec: Vec3) -> Vec3:
    norm = math.sqrt(vec[0] ** 2 + vec[1] ** 2 + vec[2] ** 2)
    if norm < 1e-9:
        return WORLD_UP
    return (vec[0] / norm, vec[1] / norm, vec[2] / norm)


def dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def vec_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vec_scale(v: Vec3, s: float) -> Vec3:
    return (v[0] * s, v[1] * s, v[2] * s)


def vec_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def quat_normalize(q: Quat) -> Quat:
    norm = math.sqrt(q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if norm < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm)


def quat_conjugate(q: Quat) -> Quat:
    return (q[0], -q[1], -q[2], -q[3])


def quat_multiply(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return quat_normalize((
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ))


def quat_from_axis_angle(axis: Vec3, angle: float) -> Quat:
    axis = normalize(axis)
    half = angle * 0.5
    s = math.sin(half)
    return (math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)


def quat_from_two_vectors(src: Vec3, dst: Vec3) -> Quat:
    src_n = normalize(src)
    dst_n = normalize(dst)
    d = max(-1.0, min(1.0, dot(src_n, dst_n)))

    if d > 0.999999:
        return (1.0, 0.0, 0.0, 0.0)
    if d < -0.999999:
        axis = normalize((1.0, 0.0, 0.0) if abs(src_n[0]) < 0.9 else (0.0, 1.0, 0.0))
        return quat_from_axis_angle(axis, math.pi)

    cross = (
        src_n[1] * dst_n[2] - src_n[2] * dst_n[1],
        src_n[2] * dst_n[0] - src_n[0] * dst_n[2],
        src_n[0] * dst_n[1] - src_n[1] * dst_n[0],
    )
    return quat_normalize((1.0 + d, cross[0], cross[1], cross[2]))


def quat_rotate(q: Quat, vec: Vec3) -> Vec3:
    w, x, y, z = quat_normalize(q)
    vx, vy, vz = vec
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def quat_average(samples: List[Quat]) -> Quat:
    if not samples:
        return (1.0, 0.0, 0.0, 0.0)

    ref = quat_normalize(samples[0])
    accum = [0.0, 0.0, 0.0, 0.0]
    for sample in samples:
        q = quat_normalize(sample)
        if ref[0] * q[0] + ref[1] * q[1] + ref[2] * q[2] + ref[3] * q[3] < 0.0:
            q = (-q[0], -q[1], -q[2], -q[3])
        accum[0] += q[0]
        accum[1] += q[1]
        accum[2] += q[2]
        accum[3] += q[3]
    return quat_normalize(tuple(accum))


def quat_to_msg(q: Quat):
    from geometry_msgs.msg import Quaternion

    qn = quat_normalize(q)
    msg = Quaternion()
    msg.w, msg.x, msg.y, msg.z = qn[0], qn[1], qn[2], qn[3]
    return msg


def arc_position(s: float, kappa: float, t0: Vec3, bend_dir: Vec3) -> Vec3:
    if abs(kappa) < 1e-8:
        return vec_scale(t0, s)
    ks = kappa * s
    return vec_add(vec_scale(t0, math.sin(ks) / kappa), vec_scale(bend_dir, (1.0 - math.cos(ks)) / kappa))


def arc_tangent(s: float, kappa: float, t0: Vec3, bend_dir: Vec3) -> Vec3:
    if abs(kappa) < 1e-8:
        return t0
    ks = kappa * s
    return normalize(vec_add(vec_scale(t0, math.cos(ks)), vec_scale(bend_dir, math.sin(ks))))


def compute_constant_curvature_arc(
    arc_length: float,
    tip_tangent: Vec3,
    num_samples: int,
) -> Tuple[List[Vec3], List[Vec3]]:
    t0 = WORLD_UP
    t1 = normalize(tip_tangent)
    cos_theta = max(-1.0, min(1.0, dot(t0, t1)))
    theta = math.acos(cos_theta)

    if theta < 1e-4:
        points = [vec_scale(t0, arc_length * i / max(num_samples - 1, 1)) for i in range(num_samples)]
        tangents = [t0 for _ in range(num_samples)]
        return points, tangents

    kappa = theta / arc_length
    sin_theta = math.sin(theta)
    bend_dir = normalize(vec_sub(t1, vec_scale(t0, cos_theta))) if sin_theta > 1e-6 else (1.0, 0.0, 0.0)

    points: List[Vec3] = []
    tangents: List[Vec3] = []
    for i in range(num_samples):
        s = arc_length * i / max(num_samples - 1, 1)
        points.append(arc_position(s, kappa, t0, bend_dir))
        tangents.append(arc_tangent(s, kappa, t0, bend_dir))
    return points, tangents


def vec_lerp(a: Vec3, b: Vec3, t: float) -> Vec3:
    return vec_add(vec_scale(a, 1.0 - t), vec_scale(b, t))


def vec_average(samples: List[Vec3]) -> Vec3:
    if not samples:
        return WORLD_UP
    accum = [0.0, 0.0, 0.0]
    for sample in samples:
        accum[0] += sample[0]
        accum[1] += sample[1]
        accum[2] += sample[2]
    return normalize(tuple(accum))


@dataclass
class TipOrientationEstimator:
    stationary_gyro_thresh_mdps: float = 120.0
    smooth_beta_stationary: float = 0.30
    smooth_beta_moving: float = 0.10

    accel_ref: Vec3 = WORLD_UP
    gyro_bias_mdps: Vec3 = (0.0, 0.0, 0.0)
    tangent_smooth: Vec3 = WORLD_UP

    def set_calibration(self, accel_samples: List[Vec3], gyro_samples: List[Vec3]) -> None:
        self.accel_ref = vec_average(accel_samples)
        if gyro_samples:
            self.gyro_bias_mdps = (
                sum(g[0] for g in gyro_samples) / len(gyro_samples),
                sum(g[1] for g in gyro_samples) / len(gyro_samples),
                sum(g[2] for g in gyro_samples) / len(gyro_samples),
            )
        self.tangent_smooth = WORLD_UP

    def update(self, accel_mg: Vec3, gyro_mdps: Vec3) -> Tuple[Vec3, Quat]:
        gyro_corrected = vec_sub(gyro_mdps, self.gyro_bias_mdps)
        gyro_mag = math.sqrt(dot(gyro_corrected, gyro_corrected))

        accel_now = normalize(accel_mg)
        q_delta = quat_from_two_vectors(self.accel_ref, accel_now)
        tangent_meas = normalize(quat_rotate(q_delta, WORLD_UP))

        beta = (
            self.smooth_beta_stationary
            if gyro_mag < self.stationary_gyro_thresh_mdps
            else self.smooth_beta_moving
        )
        self.tangent_smooth = normalize(vec_lerp(self.tangent_smooth, tangent_meas, beta))
        q_tip = quat_from_two_vectors(WORLD_UP, self.tangent_smooth)
        return self.tangent_smooth, q_tip


@dataclass
class ImuSample:
    accel_mg: Vec3 = (0.0, 0.0, 1000.0)
    gyro_mdps: Vec3 = (0.0, 0.0, 0.0)
    stamp_sec: float = 0.0
    received: bool = False


class ContinuumTwinNode(Node):
    def __init__(self) -> None:
        super().__init__('continuum_twin_node')

        self.declare_parameter('robot_length_m', 0.50)
        self.declare_parameter('visual_length_scale', 1.0)
        self.declare_parameter('robot_radius_m', 0.018)
        self.declare_parameter('imu_topic_prefix', '/teensy_hub/imu_data_')
        self.declare_parameter('rotation_topic_prefix', '/teensy_hub/imu_rotation_data_')
        self.declare_parameter('use_hardware_fusion', True)
        self.declare_parameter('use_dual_imu', False)
        self.declare_parameter('tip_imu_index', 3)
        self.declare_parameter('mid_imu_index', 1)
        self.declare_parameter('mid_imu_arc_fraction', 0.5)
        self.declare_parameter('num_visual_segments', 4)
        self.declare_parameter('arc_samples', 40)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('calibration_duration_sec', 3.0)
        self.declare_parameter('stationary_gyro_thresh_mdps', 120.0)
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('base_frame', 'continuum_base')
        self.declare_parameter('cad_mesh_uri', '')
        self.declare_parameter('cad_mesh_scale', 1.0)
        self.declare_parameter('cad_mesh_xyz', [0.0, 0.0, 0.0])
        self.declare_parameter('cad_mesh_rpy', [0.0, 0.0, 0.0])
        self.declare_parameter('use_bent_segment_meshes', False)
        self.declare_parameter(
            'segment_mesh_uri_template',
            'package://continuum_twin/meshes/segment_{index}.stl',
        )
        self.declare_parameter('segment_mesh_scale', 1.0)
        self.declare_parameter('segment_mesh_nominal_length_m', 0.0)
        self.declare_parameter('show_primitive_segments', True)

        self.robot_length = float(self.get_parameter('robot_length_m').value)
        self.visual_length_scale = float(self.get_parameter('visual_length_scale').value)
        self.display_length = self.robot_length * self.visual_length_scale
        self.robot_radius = float(self.get_parameter('robot_radius_m').value)
        self.topic_prefix = str(self.get_parameter('imu_topic_prefix').value)
        self.rotation_topic_prefix = str(self.get_parameter('rotation_topic_prefix').value)
        self.use_hardware_fusion = bool(self.get_parameter('use_hardware_fusion').value)
        self.use_dual_imu = bool(self.get_parameter('use_dual_imu').value)
        self.tip_imu_index = int(self.get_parameter('tip_imu_index').value)
        self.mid_imu_index = int(self.get_parameter('mid_imu_index').value)
        self.mid_imu_arc_fraction = float(self.get_parameter('mid_imu_arc_fraction').value)
        self.num_visual_segments = int(self.get_parameter('num_visual_segments').value)
        self.arc_samples = int(self.get_parameter('arc_samples').value)
        self.calibration_duration = float(self.get_parameter('calibration_duration_sec').value)
        self.world_frame = str(self.get_parameter('world_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.cad_mesh_uri = str(self.get_parameter('cad_mesh_uri').value)
        self.cad_mesh_scale = float(self.get_parameter('cad_mesh_scale').value)
        self.cad_mesh_xyz = list(self.get_parameter('cad_mesh_xyz').value)
        self.cad_mesh_rpy = list(self.get_parameter('cad_mesh_rpy').value)
        self.use_bent_segment_meshes = bool(self.get_parameter('use_bent_segment_meshes').value)
        self.segment_mesh_scale = float(self.get_parameter('segment_mesh_scale').value)
        nominal_length = float(self.get_parameter('segment_mesh_nominal_length_m').value)
        self.segment_mesh_nominal_length_m = (
            nominal_length
            if nominal_length > 1e-6
            else self.display_length / self.num_visual_segments
        )
        self.show_primitive_segments = bool(self.get_parameter('show_primitive_segments').value)
        mesh_template = str(self.get_parameter('segment_mesh_uri_template').value)
        self.segment_mesh_uris = [
            mesh_template.replace('{index}', str(index + 1))
            for index in range(self.num_visual_segments)
        ]

        stationary_thresh = float(self.get_parameter('stationary_gyro_thresh_mdps').value)
        self.estimator = TipOrientationEstimator(stationary_gyro_thresh_mdps=stationary_thresh)
        self.mid_estimator = TipOrientationEstimator(stationary_gyro_thresh_mdps=stationary_thresh)
        self.sample = ImuSample()
        self.mid_sample = ImuSample()

        self.calibrated = False
        self.calibration_started: Optional[float] = None
        self.calibration_accel: List[Vec3] = []
        self.calibration_gyro: List[Vec3] = []
        self.calibration_mid_accel: List[Vec3] = []
        self.calibration_mid_gyro: List[Vec3] = []
        self.calibration_quats: List[Quat] = []
        self.q_reference: Quat = (1.0, 0.0, 0.0, 0.0)
        self.fusion_received = False
        self.fusion_quat: Quat = (1.0, 0.0, 0.0, 0.0)
        self.shape_estimator_ready = False

        self.tf_broadcaster = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, 'continuum/markers', 10)
        self.create_service(Trigger, '/calibrate', self._calibrate_service)
        self.create_subscription(Bool, '/continuum/shape/calibrated', self._shape_ready_callback, 10)

        tip_accel_topic = f'{self.topic_prefix}{self.tip_imu_index + 1}'
        self.create_subscription(Accel, tip_accel_topic, self._accel_callback, 10)

        tip_rotation_topic = f'{self.rotation_topic_prefix}{self.tip_imu_index + 1}'
        self.create_subscription(Quaternion, tip_rotation_topic, self._rotation_callback, 10)

        if self.use_dual_imu:
            mid_accel_topic = f'{self.topic_prefix}{self.mid_imu_index + 1}'
            self.create_subscription(Accel, mid_accel_topic, self._mid_accel_callback, 10)

        mode = 'dual IMU (tip fusion + IMU2)' if self.use_dual_imu else 'single tip IMU'
        fusion_mode = 'hardware fusion quaternion' if self.use_hardware_fusion else 'accel/gyro fallback'
        self.get_logger().info(
            f'{mode} ({fusion_mode}): tip accel={tip_accel_topic}, rotation={tip_rotation_topic}'
        )

        publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(1.0 / publish_rate, self._publish_visualization)

        self.get_logger().info(
            f'Hold robot straight for {self.calibration_duration:.1f}s to zero IMUs'
        )

    def _shape_ready_callback(self, msg: Bool) -> None:
        self.shape_estimator_ready = bool(msg.data)

    def _calibrate_service(self, request, response):
        del request
        self._reset_calibration()
        response.success = True
        response.message = (
            f'Calibration restarted — hold straight for {self.calibration_duration:.1f}s'
        )
        return response

    def _reset_calibration(self) -> None:
        self.calibrated = False
        self.calibration_started = None
        self.calibration_accel = []
        self.calibration_gyro = []
        self.calibration_mid_accel = []
        self.calibration_mid_gyro = []
        self.calibration_quats = []
        self.q_reference = (1.0, 0.0, 0.0, 0.0)
        self.estimator.tangent_smooth = WORLD_UP
        self.mid_estimator.tangent_smooth = WORLD_UP

    def _maybe_finish_calibration(self, stamp: float) -> None:
        if self.calibrated:
            return
        if self.use_dual_imu and not self.mid_sample.received:
            return
        if self.calibration_started is None:
            self.calibration_started = stamp
        if stamp - self.calibration_started < self.calibration_duration:
            return

        if self.use_hardware_fusion and len(self.calibration_quats) > 5:
            self.q_reference = quat_average(self.calibration_quats)
            self.get_logger().info('Tip calibrated using hardware fusion quaternion')
        elif len(self.calibration_accel) > 5:
            self.estimator.set_calibration(self.calibration_accel, self.calibration_gyro)
            self.get_logger().info('Tip calibrated using accel/gyro fallback')
        else:
            return

        if self.use_dual_imu and len(self.calibration_mid_accel) > 5:
            self.mid_estimator.set_calibration(self.calibration_mid_accel, self.calibration_mid_gyro)
            self.get_logger().info('Mid IMU (IMU2) calibrated using accel/gyro')

        self.calibrated = True

    def _accel_callback(self, msg: Accel) -> None:
        stamp = self.get_clock().now().nanoseconds * 1e-9
        self.sample.accel_mg = (msg.linear.x, msg.linear.y, msg.linear.z)
        self.sample.gyro_mdps = (msg.angular.x, msg.angular.y, msg.angular.z)
        self.sample.stamp_sec = stamp
        self.sample.received = True

        if not self.calibrated:
            self.calibration_accel.append(self.sample.accel_mg)
            self.calibration_gyro.append(self.sample.gyro_mdps)
            self._maybe_finish_calibration(stamp)

    def _rotation_callback(self, msg: Quaternion) -> None:
        stamp = self.get_clock().now().nanoseconds * 1e-9
        self.fusion_quat = quat_normalize((msg.w, msg.x, msg.y, msg.z))
        self.fusion_received = True

        if not self.calibrated:
            self.calibration_quats.append(self.fusion_quat)
            self._maybe_finish_calibration(stamp)

    def _mid_accel_callback(self, msg: Accel) -> None:
        stamp = self.get_clock().now().nanoseconds * 1e-9
        self.mid_sample.accel_mg = (msg.linear.x, msg.linear.y, msg.linear.z)
        self.mid_sample.gyro_mdps = (msg.angular.x, msg.angular.y, msg.angular.z)
        self.mid_sample.stamp_sec = stamp
        self.mid_sample.received = True

        if not self.calibrated:
            self.calibration_mid_accel.append(self.mid_sample.accel_mg)
            self.calibration_mid_gyro.append(self.mid_sample.gyro_mdps)
            self._maybe_finish_calibration(stamp)

    def _tip_state(self) -> Tuple[Vec3, Quat]:
        if not self.calibrated:
            return WORLD_UP, (1.0, 0.0, 0.0, 0.0)

        if self.use_hardware_fusion and self.fusion_received:
            q_cal = quat_multiply(quat_conjugate(self.q_reference), self.fusion_quat)
            tangent = normalize(quat_rotate(q_cal, WORLD_UP))
            return tangent, q_cal

        if self.sample.received:
            return self.estimator.update(self.sample.accel_mg, self.sample.gyro_mdps)

        return WORLD_UP, (1.0, 0.0, 0.0, 0.0)

    def _mid_state(self) -> Tuple[Vec3, Quat]:
        if not self.calibrated or not self.mid_sample.received:
            return WORLD_UP, (1.0, 0.0, 0.0, 0.0)
        tangent, q_mid = self.mid_estimator.update(self.mid_sample.accel_mg, self.mid_sample.gyro_mdps)
        return tangent, q_mid

    def _compute_backbone(self) -> Tuple[List[Vec3], List[Vec3], List[Tuple[Vec3, Vec3]], Quat, Optional[Vec3]]:
        tip_tangent, q_tip = self._tip_state()

        if self.use_dual_imu and self.calibrated and self.mid_sample.received:
            mid_tangent, _ = self._mid_state()
            mid_length = self.display_length * self.mid_imu_arc_fraction
            arc_points, arc_tangents, joint_pos = compute_two_segment_backbone(
                self.display_length, mid_length, mid_tangent, tip_tangent, self.arc_samples,
            )
        else:
            joint_pos = None
            arc_points, arc_tangents = compute_constant_curvature_arc(
                self.display_length, tip_tangent, self.arc_samples,
            )

        segments: List[Tuple[Vec3, Vec3]] = []
        for index in range(self.num_visual_segments):
            s0 = self.display_length * index / self.num_visual_segments
            s1 = self.display_length * (index + 1) / self.num_visual_segments
            sample_idx_0 = int(round(s0 / self.display_length * (self.arc_samples - 1)))
            sample_idx_1 = int(round(s1 / self.display_length * (self.arc_samples - 1)))
            segments.append((arc_points[sample_idx_0], arc_points[sample_idx_1]))

        return arc_points, arc_tangents, segments, q_tip, joint_pos

    def _compute_tip_arc(self) -> Tuple[List[Vec3], List[Vec3], List[Tuple[Vec3, Vec3]], Quat]:
        arc_points, arc_tangents, segments, q_tip, _joint = self._compute_backbone()
        return arc_points, arc_tangents, segments, q_tip

    def _publish_visualization(self) -> None:
        if not self.fusion_received and not self.sample.received:
            return

        arc_points, arc_tangents, segments, q_tip, joint_pos = self._compute_backbone()
        tip_pos = arc_points[-1]
        stamp = self.get_clock().now().to_msg()

        base_tf = TransformStamped()
        base_tf.header.stamp = stamp
        base_tf.header.frame_id = self.world_frame
        base_tf.child_frame_id = self.base_frame
        self.tf_broadcaster.sendTransform(base_tf)

        tip_tf = TransformStamped()
        tip_tf.header.stamp = stamp
        tip_tf.header.frame_id = self.world_frame
        tip_tf.child_frame_id = 'continuum_tip'
        tip_tf.transform.translation.x = tip_pos[0]
        tip_tf.transform.translation.y = tip_pos[1]
        tip_tf.transform.translation.z = tip_pos[2]
        tip_tf.transform.rotation = quat_to_msg(q_tip)
        self.tf_broadcaster.sendTransform(tip_tf)

        markers = MarkerArray()
        if self.cad_mesh_uri:
            markers.markers.append(self._make_cad_mesh_marker(stamp))

        if not self.calibrated:
            markers.markers.append(self._make_calibration_marker(stamp))
        else:
            markers.markers.append(self._make_delete_marker('continuum_calibrating', 0))

        markers.markers.append(self._make_hud_marker(stamp))

        markers.markers.append(self._make_backbone_marker(arc_points, stamp))
        markers.markers.append(self._make_base_marker(stamp))

        for index, (start, end) in enumerate(segments):
            if self.use_bent_segment_meshes:
                markers.markers.append(self._make_segment_mesh_marker(index, start, end, stamp))
            elif self.show_primitive_segments:
                markers.markers.append(self._make_segment_marker(index, start, end, stamp))

        for index in range(self.num_visual_segments):
            s = self.display_length * (index + 0.5) / self.num_visual_segments
            sample_idx = int(round(s / self.display_length * (self.arc_samples - 1)))
            markers.markers.append(
                self._make_imu_slot_marker(index, arc_points[sample_idx], arc_tangents[sample_idx], stamp)
            )

        if joint_pos is not None:
            mid_idx = int(round(self.mid_imu_arc_fraction * (self.arc_samples - 1)))
            markers.markers.append(self._make_mid_imu_marker(joint_pos, arc_tangents[mid_idx], stamp))

        markers.markers.append(self._make_tip_marker(tip_pos, stamp))
        self.marker_pub.publish(markers)

    def _make_delete_marker(self, namespace: str, marker_id: int) -> Marker:
        marker = Marker()
        marker.action = Marker.DELETE
        marker.ns = namespace
        marker.id = marker_id
        return marker

    def _make_calibration_marker(self, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_calibrating'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.z = self.display_length + 0.08
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.04
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.85, 0.2, 1.0
        marker.text = 'Hold robot straight: calibrating IMUs...'
        return marker

    def _make_hud_marker(self, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_hud'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = -0.12
        marker.pose.position.z = self.display_length + 0.12
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.028
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.9, 0.95, 1.0, 0.95

        viz_state = 'ready' if self.calibrated else 'calibrating...'
        shape_state = 'ready' if self.shape_estimator_ready else 'waiting'
        imu_mode = 'dual' if self.use_dual_imu else 'tip'
        marker.text = f'Viz:{viz_state}  Shape:{shape_state}  IMU:{imu_mode}'
        return marker

    def _make_cad_mesh_marker(self, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_cad'
        marker.id = 100
        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD
        marker.mesh_resource = self.cad_mesh_uri
        marker.mesh_use_embedded_materials = True
        marker.pose.position.x = self.cad_mesh_xyz[0]
        marker.pose.position.y = self.cad_mesh_xyz[1]
        marker.pose.position.z = self.cad_mesh_xyz[2]
        roll, pitch, yaw = self.cad_mesh_rpy
        marker.pose.orientation = quat_to_msg(quat_multiply(
            quat_from_axis_angle((1.0, 0.0, 0.0), roll),
            quat_multiply(
                quat_from_axis_angle((0.0, 1.0, 0.0), pitch),
                quat_from_axis_angle((0.0, 0.0, 1.0), yaw),
            ),
        ))
        marker.scale.x = marker.scale.y = marker.scale.z = self.cad_mesh_scale
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.75, 0.78, 0.82, 0.35
        return marker

    def _make_base_marker(self, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_base'
        marker.id = 0
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.pose.position.z = -0.01
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = self.robot_radius * 2.4
        marker.scale.z = 0.02
        marker.color.r = marker.color.g = marker.color.b = 0.35
        marker.color.a = 1.0
        return marker

    def _make_backbone_marker(self, points: List[Vec3], stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_backbone'
        marker.id = 1
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = self.robot_radius * 0.85
        marker.color.r = marker.color.g = 0.95
        marker.color.b = 0.98
        marker.color.a = 1.0
        for pos in points:
            p = Point()
            p.x, p.y, p.z = pos
            marker.points.append(p)
        return marker

    def _make_segment_marker(self, index: int, start: Vec3, end: Vec3, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_segment'
        marker.id = index + 40
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        center = vec_scale(vec_add(start, end), 0.5)
        axis = normalize(vec_sub(end, start))
        length = math.sqrt(dot(vec_sub(end, start), vec_sub(end, start)))
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = center
        marker.pose.orientation = quat_to_msg(quat_from_two_vectors(WORLD_UP, axis))
        marker.scale.x = marker.scale.y = self.robot_radius * 2.0
        marker.scale.z = max(length, 1e-4)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.55, 0.58, 0.62, 0.85
        return marker

    def _make_segment_mesh_marker(self, index: int, start: Vec3, end: Vec3, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_segment_mesh'
        marker.id = index + 40
        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD
        marker.mesh_resource = self.segment_mesh_uris[index]
        marker.mesh_use_embedded_materials = True

        center = vec_scale(vec_add(start, end), 0.5)
        axis = normalize(vec_sub(end, start))
        delta = vec_sub(end, start)
        length = math.sqrt(dot(delta, delta))
        stretch = length / self.segment_mesh_nominal_length_m

        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = center
        marker.pose.orientation = quat_to_msg(quat_from_two_vectors(WORLD_UP, axis))
        marker.scale.x = self.segment_mesh_scale
        marker.scale.y = self.segment_mesh_scale
        marker.scale.z = self.segment_mesh_scale * stretch
        marker.color.r = marker.color.g = marker.color.b = 1.0
        marker.color.a = 1.0
        return marker

    def _make_imu_slot_marker(self, index: int, pos: Vec3, tangent: Vec3, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_imu_slots'
        marker.id = index + 2
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pos
        marker.pose.orientation = quat_to_msg(quat_from_two_vectors(WORLD_UP, tangent))
        marker.scale.x = marker.scale.y = marker.scale.z = self.robot_radius * 1.2
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.5, 0.5, 0.5, 0.35
        return marker

    def _make_mid_imu_marker(self, pos: Vec3, tangent: Vec3, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_mid_imu'
        marker.id = 20
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pos
        marker.pose.orientation = quat_to_msg(quat_from_two_vectors(WORLD_UP, tangent))
        marker.scale.x = marker.scale.y = marker.scale.z = self.robot_radius * 1.6
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.75, 0.15, 0.95
        return marker

    def _make_tip_marker(self, pos: Vec3, stamp) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.world_frame
        marker.header.stamp = stamp
        marker.ns = 'continuum_tip'
        marker.id = 10
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pos
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = self.robot_radius * 2.0
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.92, 0.25, 0.30, 1.0
        return marker


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ContinuumTwinNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
