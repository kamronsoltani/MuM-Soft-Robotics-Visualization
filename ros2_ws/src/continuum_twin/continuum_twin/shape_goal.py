"""Polar shape goals and Jacobian IK helpers."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Optional, Tuple

import numpy as np

from continuum_twin.continuum_math import ShapeState, normalize, shape_from_tangent
from continuum_twin.fit_servo_jacobian import default_jacobian_path

Vec3 = Tuple[float, float, float]


def tangent_from_polar(tilt_deg: float, angle_deg: float) -> Vec3:
  """Spherical goal: tilt from vertical + compass angle around Z."""
  tilt = math.radians(max(0.0, tilt_deg))
  angle = math.radians(angle_deg % 360.0)
  return normalize((
      math.sin(tilt) * math.cos(angle),
      math.sin(tilt) * math.sin(angle),
      math.cos(tilt),
  ))


def goal_delta_arc(
    tilt_deg: float,
    angle_deg: float,
    shape_zero: ShapeState,
    robot_length_m: float,
) -> Tuple[float, float, float, float]:
  """Smooth 360° arc in tilt_x/tilt_y — avoids phi wrap jumps at 0/360°."""
  tilt_rad = math.radians(max(0.0, tilt_deg))
  angle_rad = math.radians(angle_deg % 360.0)
  target_tilt_x = tilt_rad * math.cos(angle_rad)
  target_tilt_y = tilt_rad * math.sin(angle_rad)
  target_kappa = tilt_rad / robot_length_m if robot_length_m > 1e-6 else 0.0
  return (
      target_tilt_x - shape_zero.tilt_x_rad,
      target_tilt_y - shape_zero.tilt_y_rad,
      target_kappa - shape_zero.kappa,
      0.0,
  )


def goal_delta_from_polar(
    tilt_deg: float,
    angle_deg: float,
    robot_length_m: float,
    shape_zero: ShapeState,
) -> Tuple[float, float, float, float]:
  shape = shape_from_tangent(tangent_from_polar(tilt_deg, angle_deg), robot_length_m)
  return shape.as_delta(shape_zero)


def load_shape_zero(path: Path) -> ShapeState:
  if not path.exists():
    return ShapeState(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
  data = json.loads(path.read_text())
  return ShapeState(
      tilt_x_rad=float(data['tilt_x_rad']),
      tilt_y_rad=float(data['tilt_y_rad']),
      kappa=float(data['kappa']),
      phi_rad=float(data['phi_rad']),
      bend_angle_rad=float(data.get('bend_angle_rad', 0.0)),
      tangent_x=float(data.get('tangent_x', 0.0)),
      tangent_y=float(data.get('tangent_y', 0.0)),
      tangent_z=float(data.get('tangent_z', 1.0)),
  )


def load_jacobian_pinv(path: Optional[Path] = None) -> Optional[np.ndarray]:
  jacobian_path = path or default_jacobian_path()
  if not jacobian_path.exists():
    return None
  from continuum_twin.continuum_math import load_json

  data = load_json(jacobian_path)
  pinv = np.array(data.get('jacobian_pseudoinverse', []), dtype=float)
  if pinv.size:
    return pinv
  jacobian = np.array(data['jacobian'], dtype=float)
  return np.linalg.pinv(jacobian)


def absolute_delta_u_from_goal(
    goal_delta: np.ndarray,
    jacobian_pinv: np.ndarray,
) -> np.ndarray:
  return jacobian_pinv @ goal_delta


def ramp_us_toward(
    current: np.ndarray,
    target: np.ndarray,
    max_step_us: float,
    min_us: float,
    max_us: float,
) -> np.ndarray:
  step = np.clip(target - current, -max_step_us, max_step_us)
  return clamp_us(current + step, min_us, max_us)


def delta_u_from_goal(
    goal_delta: np.ndarray,
    current_delta: np.ndarray,
    jacobian_pinv: np.ndarray,
    max_goal_du_us: float = 120.0,
) -> np.ndarray:
  delta_q = goal_delta - current_delta
  delta_u = jacobian_pinv @ delta_q
  norm = float(np.linalg.norm(delta_u))
  if norm > max_goal_du_us and norm > 1e-9:
    delta_u *= max_goal_du_us / norm
  return delta_u


def clamp_us(values: np.ndarray, min_us: float, max_us: float) -> np.ndarray:
  return np.clip(values, min_us, max_us)
