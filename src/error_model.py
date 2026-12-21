"""Fit a geometric error model to the encoder measurements of a calibration run.

The per-axis mean delta can't tell a shifted fixture from a wrong steps/mm
setting: both move the average. Four (or more) points can. This module fits
an affine map from where GRBL *thinks* the tool is to where the encoder says
it really is::

    measured = A @ commanded + t

and turns it into numbers a machinist can act on:

- **scale error per axis** (from the column lengths of ``A``): the axis travels
  too far or too short. Fixed in GRBL by multiplying ``$100`` / ``$101``
  (steps/mm) by ``1 / scale``.
- **squareness error** (from the angle between the columns): X and Y are not
  at 90 degrees. Mechanical, so it is reported, not corrected in firmware.
- **offset** at work zero: fixed by shifting the work offset (``G54``).
- **rotation** of the whole pattern: usually the encoder or fixture is mounted
  slightly turned. It does not affect the scale or squareness numbers.
- **residuals**: what a straight-line model can't explain (backlash, a missed
  step at one point). Large residuals mean the corrections above are not the
  whole story.

Every estimate comes with a 95% interval. An estimate whose interval includes
zero is reported as "within noise": correcting it would mostly move the machine
by the encoder's noise. If the encoder's repeatability is known (``sigma_mm``,
from its datasheet or from repeated readings at one spot), the interval uses it.
Otherwise the noise is estimated from the residuals; with the default 4 corners
that leaves only 2 degrees of freedom, so that estimate swings a lot from run to
run. More calibration points, or a known ``sigma_mm``, fix that.

The fit needs at least 3 points that don't lie on one line (4 for intervals
without a known ``sigma_mm``).
Pure Python, no numpy.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Two-sided 95% critical values of Student's t (no scipy dependency).
_T95 = {
    1: 12.706,
    2: 4.303,
    3: 3.182,
    4: 2.776,
    5: 2.571,
    6: 2.447,
    7: 2.365,
    8: 2.306,
    9: 2.262,
    10: 2.228,
    12: 2.179,
    15: 2.131,
    20: 2.086,
    30: 2.042,
}


def t95(dof: int) -> float:
    """95% two-sided t value, rounded toward the conservative side between table rows."""
    if dof < 1:
        raise ValueError("need at least 1 degree of freedom")
    for k in sorted(_T95):
        if dof <= k:
            return _T95[k]
    return 1.96


class DegenerateLayoutError(ValueError):
    """Points are too few or all on one line, so the error model can't be fitted."""


@dataclass
class ErrorModel:
    # measured = A @ commanded + t, with A = [[a, b], [c, d]]
    a: float
    b: float
    c: float
    d: float
    offset_x_mm: float  # measured - commanded at work zero (0, 0)
    offset_y_mm: float
    residuals_mm: list[tuple[float, float]]
    n_points: int
    # 95% interval half-widths; None when there are no degrees of freedom left (3 points)
    ci_scale_x_pct: float | None = None
    ci_scale_y_pct: float | None = None
    ci_squareness_deg: float | None = None
    noise_source: str | None = None  # "known" (sigma_mm given), "residuals", or None

    @property
    def dof(self) -> int:
        return 2 * self.n_points - 6

    @property
    def scale_x_significant(self) -> bool | None:
        return (
            None
            if self.ci_scale_x_pct is None
            else abs(self.scale_x_error_pct) > self.ci_scale_x_pct
        )

    @property
    def scale_y_significant(self) -> bool | None:
        return (
            None
            if self.ci_scale_y_pct is None
            else abs(self.scale_y_error_pct) > self.ci_scale_y_pct
        )

    @property
    def squareness_significant(self) -> bool | None:
        return (
            None
            if self.ci_squareness_deg is None
            else abs(self.squareness_error_deg) > self.ci_squareness_deg
        )

    @property
    def scale_x(self) -> float:
        return math.hypot(self.a, self.c)

    @property
    def scale_y(self) -> float:
        return math.hypot(self.b, self.d)

    @property
    def scale_x_error_pct(self) -> float:
        return (self.scale_x - 1.0) * 100.0

    @property
    def scale_y_error_pct(self) -> float:
        return (self.scale_y - 1.0) * 100.0

    @property
    def steps_per_mm_factor_x(self) -> float:
        """Multiply GRBL's $100 by this to make X travel the commanded distance."""
        return 1.0 / self.scale_x

    @property
    def steps_per_mm_factor_y(self) -> float:
        """Multiply GRBL's $101 by this."""
        return 1.0 / self.scale_y

    @property
    def axis_angle_deg(self) -> float:
        """Real angle between the X and Y axes (90 on a square machine)."""
        dot = self.a * self.b + self.c * self.d
        cos = max(-1.0, min(1.0, dot / (self.scale_x * self.scale_y)))
        return math.degrees(math.acos(cos))

    @property
    def squareness_error_deg(self) -> float:
        """Positive: axes open wider than 90 degrees."""
        return self.axis_angle_deg - 90.0

    @property
    def squareness_mm_per_100mm(self) -> float:
        """Squareness as the sideways error after 100 mm of travel."""
        return math.tan(math.radians(self.squareness_error_deg)) * 100.0

    @property
    def rotation_deg(self) -> float:
        """Rotation of the measured X axis; usually encoder or fixture mounting."""
        return math.degrees(math.atan2(self.c, self.a))

    @property
    def residual_rms_mm(self) -> float:
        if not self.residuals_mm:
            return 0.0
        return math.sqrt(
            sum(rx * rx + ry * ry for rx, ry in self.residuals_mm) / len(self.residuals_mm)
        )

    def predict(self, x: float, y: float) -> tuple[float, float]:
        return (
            self.a * x + self.b * y + self.offset_x_mm,
            self.c * x + self.d * y + self.offset_y_mm,
        )

    def to_dict(self) -> dict:
        return {
            "n_points": self.n_points,
            "scale_x_error_pct": self.scale_x_error_pct,
            "scale_y_error_pct": self.scale_y_error_pct,
            "steps_per_mm_factor_x": self.steps_per_mm_factor_x,
            "steps_per_mm_factor_y": self.steps_per_mm_factor_y,
            "squareness_error_deg": self.squareness_error_deg,
            "squareness_mm_per_100mm": self.squareness_mm_per_100mm,
            "rotation_deg": self.rotation_deg,
            "offset_at_work_zero_mm": {"x": self.offset_x_mm, "y": self.offset_y_mm},
            "residual_rms_mm": self.residual_rms_mm,
            "degrees_of_freedom": self.dof,
            "noise_source": self.noise_source,
            "ci95": {
                "scale_x_pct": self.ci_scale_x_pct,
                "scale_y_pct": self.ci_scale_y_pct,
                "squareness_deg": self.ci_squareness_deg,
            },
            "significant": {
                "scale_x": self.scale_x_significant,
                "scale_y": self.scale_y_significant,
                "squareness": self.squareness_significant,
            },
            "matrix": [[self.a, self.b], [self.c, self.d]],
        }


def _solve3(m: list[list[float]], v: list[float]) -> list[float]:
    """Solve a 3x3 linear system with partial pivoting."""
    aug = [[*row, rhs] for row, rhs in zip(m, v, strict=True)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) < 1e-12:
            raise DegenerateLayoutError("calibration points lie on one line")
        aug[col], aug[pivot] = aug[pivot], aug[col]
        for r in range(col + 1, 3):
            f = aug[r][col] / aug[col][col]
            for k in range(col, 4):
                aug[r][k] -= f * aug[col][k]
    out = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        out[r] = (aug[r][3] - sum(aug[r][k] * out[k] for k in range(r + 1, 3))) / aug[r][r]
    return out


def fit_error_model(
    commanded: list[tuple[float, float]],
    measured: list[tuple[float, float]],
    sigma_mm: float | None = None,
) -> ErrorModel:
    """Least-squares affine fit of measured positions against commanded ones (mm).

    ``sigma_mm`` is the encoder's known per-axis noise (1 standard deviation).
    When given it sets the intervals; when None they come from the residuals.
    """
    if sigma_mm is not None and not (math.isfinite(sigma_mm) and sigma_mm > 0):
        raise ValueError(f"sigma_mm must be a positive number, got {sigma_mm!r}")
    if len(commanded) != len(measured):
        raise ValueError("commanded and measured must have the same length")
    n = len(commanded)
    if n < 3:
        raise DegenerateLayoutError(f"need at least 3 points to fit the error model, got {n}")

    # Centre the commanded points: keeps the normal equations well conditioned.
    cx = sum(p[0] for p in commanded) / n
    cy = sum(p[1] for p in commanded) / n
    rows = [(x - cx, y - cy, 1.0) for x, y in commanded]
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]

    # Relative degeneracy check: the spread in the weaker direction must not vanish.
    sxx, sxy, syy = ata[0][0], ata[0][1], ata[1][1]
    det, trace = sxx * syy - sxy * sxy, sxx + syy
    if trace == 0 or det / (trace * trace) < 1e-9:
        raise DegenerateLayoutError("calibration points lie on one line")

    ax, bx, tx = _solve3(
        ata, [sum(r[i] * m[0] for r, m in zip(rows, measured, strict=True)) for i in range(3)]
    )
    ay, by, ty = _solve3(
        ata, [sum(r[i] * m[1] for r, m in zip(rows, measured, strict=True)) for i in range(3)]
    )

    residuals = []
    for (x, y), (mx, my) in zip(commanded, measured, strict=True):
        px = ax * (x - cx) + bx * (y - cy) + tx
        py = ay * (x - cx) + by * (y - cy) + ty
        residuals.append((mx - px, my - py))

    model = ErrorModel(
        a=ax,
        b=bx,
        c=ay,
        d=by,
        offset_x_mm=tx - ax * cx - bx * cy,
        offset_y_mm=ty - ay * cx - by * cy,
        residuals_mm=residuals,
        n_points=n,
    )

    dof = 2 * n - 6
    if sigma_mm is not None:
        sigma, t = sigma_mm, 1.96
        model.noise_source = "known"
    elif dof >= 1:
        # Noise estimated from the residuals of both axes (same encoder, same noise).
        sigma, t = math.sqrt(sum(rx * rx + ry * ry for rx, ry in residuals) / dof), t95(dof)
        model.noise_source = "residuals"
    else:
        return model
    inv_xx = _solve3(ata, [1.0, 0.0, 0.0])[0]  # diagonal of (A^T A)^-1
    inv_yy = _solve3(ata, [0.0, 1.0, 0.0])[1]
    # Small-error linearisation: scale_x ~ a, scale_y ~ d, squareness ~ -(b + c) rad.
    # b comes from the X equation and c from the Y equation, so their variances add.
    model.ci_scale_x_pct = t * sigma * math.sqrt(inv_xx) * 100.0
    model.ci_scale_y_pct = t * sigma * math.sqrt(inv_yy) * 100.0
    model.ci_squareness_deg = math.degrees(t * sigma * math.sqrt(inv_xx + inv_yy))
    return model
