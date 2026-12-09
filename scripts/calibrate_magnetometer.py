"""Fit a magnetometer ellipsoid; reject inadequate captures before writing coefficients."""

import argparse
import json
from pathlib import Path

import numpy as np


def ellipsoid(points):
    origin = np.mean(points, axis=0)
    scale = np.std(points)
    if not np.isfinite(scale) or scale < 1e-6:
        raise ValueError("No useful motion in the recording.")
    u = (points - origin) / scale
    x, y, z = u.T
    design = np.column_stack((x*x, y*y, z*z, 2*x*y, 2*x*z, 2*y*z, 2*x, 2*y, 2*z))
    coefficients, _, rank, _ = np.linalg.lstsq(design, np.ones(len(points)), rcond=None)
    if rank < 9 or np.linalg.cond(design) > 1e4:
        raise ValueError("Insufficient 3D rotation; a flat turn cannot calibrate all axes.")
    a, b, c, d, e, f, g, h, i = coefficients
    q = np.array([[a, d, e], [d, b, f], [e, f, c]])
    center = -np.linalg.solve(q, np.array([g, h, i]))
    denominator = 1.0 + center @ q @ center
    q = q / denominator / scale**2
    eigenvalues, eigenvectors = np.linalg.eigh(q)
    if not np.all(np.isfinite(eigenvalues)) or np.min(eigenvalues) <= 0:
        raise ValueError("The fitted shape is not a valid ellipsoid.")
    radius = float(np.prod(eigenvalues)**(-1.0/6.0))
    matrix = radius * (eigenvectors @ np.diag(np.sqrt(eigenvalues)) @ eigenvectors.T)
    return origin + scale * center, matrix, radius


def fit_calibration(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 600:
        raise ValueError("Need at least 600 XYZ samples; record about 60 seconds.")
    if not np.all(np.isfinite(points)):
        raise ValueError("Capture contains non-finite measurements.")
    if np.any(np.abs(points) >= 4915.0):
        raise ValueError("Sensor saturation detected; remove strong magnetic sources.")
    split = int(len(points) * 0.75)
    training, validation = points[:split], points[split:]
    retained = np.ones(len(training), dtype=bool)
    for _ in range(4):
        offset, matrix, radius = ellipsoid(training[retained])
        residual = np.linalg.norm((training - offset) @ matrix.T, axis=1) / radius - 1
        mad = np.median(np.abs(residual - np.median(residual)))
        retained = np.abs(residual) < max(0.04, 5 * 1.4826 * mad)
        if np.mean(retained) < 0.9:
            raise ValueError("Too many inconsistent measurements; keep magnetic surroundings stable.")
    offset, matrix, radius = ellipsoid(training[retained])
    if not 10 <= radius <= 100 or np.linalg.cond(matrix) > 5 or np.linalg.norm(offset) > 1000:
        raise ValueError("Implausible field or excessive distortion; relocate and repeat.")
    corrected = (training[retained] - offset) @ matrix.T
    directions = corrected / np.linalg.norm(corrected, axis=1)[:, None]
    coverage = np.linalg.eigvalsh(directions.T @ directions / len(directions))
    octants = (directions > 0).astype(int) @ np.array([1, 2, 4])
    counts = np.bincount(octants, minlength=8)
    if coverage[0] / coverage[-1] < 0.2 or np.min(counts) < 5:
        raise ValueError("Poor orientation coverage; point all six faces up and sweep between them.")
    train_error = np.linalg.norm(corrected, axis=1) / radius - 1
    validation_error = np.linalg.norm((validation - offset) @ matrix.T, axis=1) / radius - 1
    rms_train = float(np.sqrt(np.mean(train_error**2)))
    rms_validation = float(np.sqrt(np.mean(validation_error**2)))
    p95 = float(np.percentile(np.abs(validation_error), 95))
    if rms_train > 0.03 or rms_validation > 0.05 or p95 > 0.10:
        raise ValueError("Fit fails held-out consistency checks; do not use these coefficients.")
    return {
        "state": "FITTED_NEEDS_TURN_TEST",
        "offset_microtesla": offset.tolist(),
        "correction_matrix": matrix.tolist(),
        "fitted_radius_microtesla": radius,
        "training_samples": int(np.sum(retained)),
        "validation_samples": len(validation),
        "training_relative_rms": rms_train,
        "validation_relative_rms": rms_validation,
        "validation_relative_p95": p95,
        "orientation_eigenvalues": coverage.tolist(),
        "octant_counts": counts.tolist(),
        "limitations": "Norm consistency does not prove heading accuracy. Validate known level turns. "
                       "No declination or sensor-to-body rotation is inferred. Absolute field scale "
                       "is preserved by a determinant-one correction, not independently calibrated.",
    }


def header_text(result):
    def number(value):
        return f"{value:.9e}f"
    offset = ", ".join(number(v * 1000) for v in result["offset_microtesla"])
    matrix = ", ".join("{" + ", ".join(number(v) for v in row) + "}"
                       for row in result["correction_matrix"])
    return ("#ifndef LIS2MDL_CALIBRATION_H\n#define LIS2MDL_CALIBRATION_H\n\n"
            "#define LIS2MDL_CALIBRATION_STATE 1U\n"
            "// Generated calibration coefficients: preserve layout across formatter versions.\n"
            "// clang-format off\n"
            f"#define LIS2MDL_CALIBRATION_OFFSET_NT {{{offset}}}\n"
            f"#define LIS2MDL_CALIBRATION_MATRIX {{{matrix}}}\n// clang-format on\n\n#endif\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--header", type=Path)
    parser.add_argument("--report", type=Path, default=Path("build/magnetometer-calibration.json"))
    args = parser.parse_args()
    data = np.genfromtxt(args.capture, delimiter=",", names=True)
    points = np.column_stack([data[name] for name in ("x_nt", "y_nt", "z_nt")]) / 1000
    try:
        result = fit_calibration(points)
    except (ValueError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"Calibration rejected: {error}\nNo coefficient header was written.\n")
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if args.header is not None:
        args.header.parent.mkdir(parents=True, exist_ok=True)
        args.header.write_text(header_text(result), encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
