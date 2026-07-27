#!/usr/bin/env python3
"""Fit servo Jacobian from calibration CSV: delta_q ≈ J @ delta_u."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

from continuum_twin.continuum_math import save_json


def default_jacobian_path() -> Path:
  return Path.home() / 'continuum_calibration' / 'servo_jacobian.json'

OUTPUT_NAMES = ['dtilt_x_rad', 'dtilt_y_rad', 'dkappa', 'dphi_rad']
INPUT_NAMES = ['du1_us', 'du2_us', 'du3_us']


def load_csv(path: Path) -> Dict[str, np.ndarray]:
  with path.open(newline='') as handle:
    reader = csv.DictReader(handle)
    rows = list(reader)

  if not rows:
    raise ValueError(f'No rows in {path}')

  def col(name: str) -> np.ndarray:
    return np.array([float(row[name]) for row in rows], dtype=float)

  payload = {
      'du1_us': col('du1_us'),
      'du2_us': col('du2_us'),
      'du3_us': col('du3_us'),
      'dtilt_x_rad': col('dtilt_x_rad'),
      'dtilt_y_rad': col('dtilt_y_rad'),
      'dkappa': col('dkappa'),
      'dphi_rad': col('dphi_rad'),
      'sample_tag': np.array([row.get('sample_tag', '') for row in rows]),
  }
  return payload


def select_rows(data: Dict[str, np.ndarray], min_du: float, exclude_zero_tag: bool) -> np.ndarray:
  du = np.column_stack([data['du1_us'], data['du2_us'], data['du3_us']])
  du_norm = np.linalg.norm(du, axis=1)
  mask = du_norm >= min_du
  if exclude_zero_tag:
    mask &= data['sample_tag'] != 'zero'
  return mask


def fit_jacobian(
    delta_u: np.ndarray,
    delta_q: np.ndarray,
    ridge: float = 1e-6,
) -> Tuple[np.ndarray, Dict[str, float]]:
  if delta_u.shape[0] < 6:
    raise ValueError('Need at least 6 samples after filtering to fit Jacobian.')

  # J^T = (U^T U + ridge I)^-1 U^T Q
  utu = delta_u.T @ delta_u + ridge * np.eye(delta_u.shape[1])
  jt = np.linalg.solve(utu, delta_u.T @ delta_q)
  jacobian = jt.T

  predicted = delta_u @ jacobian.T
  residual = delta_q - predicted
  rmse = float(np.sqrt(np.mean(residual ** 2)))
  per_output_rmse = np.sqrt(np.mean(residual ** 2, axis=0))

  metrics = {
      'rmse_total': rmse,
      'rmse_dtilt_x': float(per_output_rmse[0]),
      'rmse_dtilt_y': float(per_output_rmse[1]),
      'rmse_dkappa': float(per_output_rmse[2]),
      'rmse_dphi': float(per_output_rmse[3]),
      'num_samples': int(delta_u.shape[0]),
  }
  return jacobian, metrics


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('csv_file', type=Path, help='Calibration CSV from calibration_logger')
  parser.add_argument(
      '--output',
      type=Path,
      default=None,
      help='Output JSON path (default: package config/servo_jacobian.json)',
  )
  parser.add_argument('--min-du', type=float, default=10.0, help='Minimum |du| in us to include')
  parser.add_argument('--ridge', type=float, default=1e-6, help='Ridge regularization')
  parser.add_argument('--include-zero-tag', action='store_true', help='Include rows tagged zero')
  args = parser.parse_args()

  data = load_csv(args.csv_file)
  mask = select_rows(data, args.min_du, exclude_zero_tag=not args.include_zero_tag)
  if np.count_nonzero(mask) < 6:
    raise SystemExit(
        f'Only {np.count_nonzero(mask)} samples after filtering. '
        'Sweep each servo more (±25 to ±100 us) while logging.'
    )

  delta_u = np.column_stack([data['du1_us'][mask], data['du2_us'][mask], data['du3_us'][mask]])
  delta_q = np.column_stack([
      data['dtilt_x_rad'][mask],
      data['dtilt_y_rad'][mask],
      data['dkappa'][mask],
      data['dphi_rad'][mask],
  ])

  jacobian, metrics = fit_jacobian(delta_u, delta_q, ridge=args.ridge)

  if args.output is None:
    args.output = default_jacobian_path()

  payload = {
      'version': 1,
      'source_csv': str(args.csv_file.resolve()),
      'inputs': INPUT_NAMES,
      'outputs': OUTPUT_NAMES,
      'jacobian': jacobian.tolist(),
      'jacobian_pseudoinverse': np.linalg.pinv(jacobian).tolist(),
      'metrics': metrics,
      'fit_settings': {
          'min_du_us': args.min_du,
          'ridge': args.ridge,
      },
  }
  save_json(args.output, payload)

  print(f'Wrote Jacobian to {args.output}')
  print(f'Samples used: {metrics["num_samples"]}')
  print(f'RMSE total: {metrics["rmse_total"]:.6f}')
  print('Jacobian (delta_q = J @ delta_u):')
  for row, name in zip(jacobian, OUTPUT_NAMES):
    print(f'  {name}: {row}')


if __name__ == '__main__':
  main()
