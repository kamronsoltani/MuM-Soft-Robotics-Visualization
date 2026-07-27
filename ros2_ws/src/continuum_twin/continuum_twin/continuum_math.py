from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple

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


def vec_sub(a: Vec3, b: Vec3) -> Vec3:
  return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vec_add(a: Vec3, b: Vec3) -> Vec3:
  return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vec_scale(v: Vec3, s: float) -> Vec3:
  return (v[0] * s, v[1] * s, v[2] * s)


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
  cos_theta = max(-1.0, min(1.0, dot(WORLD_UP, t1)))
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


def compute_constant_curvature_arc_from_pose(
    start_pos: Vec3,
    start_tangent: Vec3,
    arc_length: float,
    end_tangent: Vec3,
    num_samples: int,
) -> Tuple[List[Vec3], List[Vec3]]:
  t0 = normalize(start_tangent)
  t1 = normalize(end_tangent)
  cos_theta = max(-1.0, min(1.0, dot(t0, t1)))
  theta = math.acos(cos_theta)

  if theta < 1e-4:
    points = [
        vec_add(start_pos, vec_scale(t0, arc_length * i / max(num_samples - 1, 1)))
        for i in range(num_samples)
    ]
    tangents = [t0 for _ in range(num_samples)]
    return points, tangents

  kappa = theta / arc_length
  sin_theta = math.sin(theta)
  bend_dir = normalize(vec_sub(t1, vec_scale(t0, cos_theta))) if sin_theta > 1e-6 else (1.0, 0.0, 0.0)

  points: List[Vec3] = []
  tangents: List[Vec3] = []
  for i in range(num_samples):
    s = arc_length * i / max(num_samples - 1, 1)
    points.append(vec_add(start_pos, arc_position(s, kappa, t0, bend_dir)))
    tangents.append(arc_tangent(s, kappa, t0, bend_dir))
  return points, tangents


def compute_two_segment_backbone(
    total_length: float,
    mid_length: float,
    mid_tangent: Vec3,
    tip_tangent: Vec3,
    num_samples: int,
) -> Tuple[List[Vec3], List[Vec3], Vec3]:
  mid_length = max(1e-4, min(total_length - 1e-4, mid_length))
  tip_length = total_length - mid_length
  half_samples = max(2, num_samples // 2)

  seg1_points, seg1_tangents = compute_constant_curvature_arc(mid_length, mid_tangent, half_samples)
  joint_pos = seg1_points[-1]
  joint_tangent = seg1_tangents[-1]

  seg2_points, seg2_tangents = compute_constant_curvature_arc_from_pose(
      joint_pos, joint_tangent, tip_length, tip_tangent, num_samples - half_samples + 1,
  )

  points = seg1_points + seg2_points[1:]
  tangents = seg1_tangents + seg2_tangents[1:]
  return points, tangents, joint_pos


def segment_kappa(start_tangent: Vec3, end_tangent: Vec3, arc_length: float) -> float:
  t0 = normalize(start_tangent)
  t1 = normalize(end_tangent)
  cos_theta = max(-1.0, min(1.0, dot(t0, t1)))
  theta = math.acos(cos_theta)
  return theta / arc_length if arc_length > 1e-6 else 0.0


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


@dataclass
class ShapeState:
  tilt_x_rad: float
  tilt_y_rad: float
  kappa: float
  phi_rad: float
  bend_angle_rad: float
  tangent_x: float
  tangent_y: float
  tangent_z: float

  def as_delta(self, reference: ShapeState) -> Tuple[float, float, float, float]:
    return (
        self.tilt_x_rad - reference.tilt_x_rad,
        self.tilt_y_rad - reference.tilt_y_rad,
        self.kappa - reference.kappa,
        self.phi_rad - reference.phi_rad,
    )


@dataclass
class ServoZero:
  u1: float
  u2: float
  u3: float

  @classmethod
  def from_json_file(cls, path: Path) -> ServoZero:
    data = json.loads(path.read_text())
    return cls(u1=float(data['x']), u2=float(data['y']), u3=float(data['z']))

  def as_tuple(self) -> Tuple[float, float, float]:
    return (self.u1, self.u2, self.u3)


def tangent_from_calibrated_quat(q_meas: Quat, q_reference: Quat) -> Vec3:
  q_cal = quat_multiply(quat_conjugate(q_reference), quat_normalize(q_meas))
  return normalize(quat_rotate(q_cal, WORLD_UP))


def shape_from_tangent(tangent: Vec3, robot_length_m: float) -> ShapeState:
  t1 = normalize(tangent)
  cos_theta = max(-1.0, min(1.0, dot(WORLD_UP, t1)))
  bend_angle = math.acos(cos_theta)
  kappa = bend_angle / robot_length_m if robot_length_m > 1e-6 else 0.0

  tilt_x = math.atan2(t1[0], max(t1[2], 1e-9))
  tilt_y = math.atan2(t1[1], max(t1[2], 1e-9))
  phi = math.atan2(t1[1], t1[0]) if bend_angle > 1e-6 else 0.0

  return ShapeState(
      tilt_x_rad=tilt_x,
      tilt_y_rad=tilt_y,
      kappa=kappa,
      phi_rad=phi,
      bend_angle_rad=bend_angle,
      tangent_x=t1[0],
      tangent_y=t1[1],
      tangent_z=t1[2],
  )


def shape_from_calibrated_quat(q_meas: Quat, q_reference: Quat, robot_length_m: float) -> ShapeState:
  return shape_from_tangent(tangent_from_calibrated_quat(q_meas, q_reference), robot_length_m)


def servo_delta_us(servo_us: Tuple[float, float, float], zero: ServoZero) -> Tuple[float, float, float]:
  return (servo_us[0] - zero.u1, servo_us[1] - zero.u2, servo_us[2] - zero.u3)


def load_json(path: Path) -> dict:
  return json.loads(path.read_text())


def save_json(path: Path, payload: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  path.write_text(json.dumps(payload, indent=2) + '\n')
