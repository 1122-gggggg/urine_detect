"""Compare CCM models on the existing boxed samples (no GUI, reuses stored boxes).

  raw         : camera vs digital truth, no correction
  affine      : 3x4 affine in sRGB space
  lin+3x3     : per-channel linearization LUT fitted from the neutral row
                (removes black-lift + tone curve), then a 3x3 matrix in
                linear light, then re-encode to sRGB.

Prints per-patch dE76 and means so the better model is obvious.
"""
from __future__ import annotations

import cv2
import numpy as np

from build_ccm import sample_grid, de76, NAMES, HERE, DEFAULT_REF

REF_BOX = (86, 73, 1868, 1236)
SHOT_BOX = (224, 241, 211, 144)
NEUTRALS = list(range(18, 24))  # White, LtGray, Gray, MdGray, DkGray, Black


def s2l(u: np.ndarray) -> np.ndarray:
    u = u / 255.0
    return np.where(u <= 0.04045, u / 12.92, ((u + 0.055) / 1.055) ** 2.4)


def l2s(v: np.ndarray) -> np.ndarray:
    v = np.clip(v, 0.0, 1.0)
    return np.where(v <= 0.0031308, 12.92 * v, 1.055 * np.power(v, 1 / 2.4) - 0.055) * 255.0


def main() -> None:
    ref_img = cv2.imread(str(DEFAULT_REF))
    shot = cv2.imread(str(HERE / "cc_shot.jpg"))
    ref = sample_grid(ref_img, REF_BOX)
    meas = sample_grid(shot, SHOT_BOX)

    # affine in sRGB
    A = np.hstack([meas, np.ones((24, 1))])
    x, *_ = np.linalg.lstsq(A, ref, rcond=None)
    corr_aff = (A @ x).clip(0, 255)

    # per-channel linearization LUT from neutrals
    ref_lin = s2l(ref)
    meas_lin = np.zeros_like(meas)
    for c in range(3):
        xs, ys = meas[NEUTRALS, c], s2l(ref[NEUTRALS, c])
        o = np.argsort(xs)
        meas_lin[:, c] = np.interp(meas[:, c], xs[o], ys[o])

    # lin + 3x3 (no bias)
    Mt, *_ = np.linalg.lstsq(meas_lin, ref_lin, rcond=None)
    corr_lin3 = l2s(meas_lin @ Mt)

    # lin + affine 3x4 (bias in linear space)
    Al = np.hstack([meas_lin, np.ones((24, 1))])
    xl, *_ = np.linalg.lstsq(Al, ref_lin, rcond=None)
    corr_linaff = l2s(Al @ xl)

    # root-polynomial in sRGB (exposure-robust), with bias
    def rootpoly(m):
        R, G, B = m[:, 0], m[:, 1], m[:, 2]
        return np.column_stack([R, G, B,
                                np.sqrt(R * G), np.sqrt(G * B), np.sqrt(B * R),
                                np.ones(len(m))])
    Pr = rootpoly(meas)
    xr, *_ = np.linalg.lstsq(Pr, ref, rcond=None)
    corr_rp = (Pr @ xr).clip(0, 255)

    models = [
        ("raw", meas), ("affine", corr_aff), ("lin+3x3", corr_lin3),
        ("lin+aff", corr_linaff), ("rootpoly", corr_rp),
    ]
    de = {n: de76(c, ref) for n, c in models}

    hdr = "patch".ljust(11) + "".join(f"{n:>9s}" for n, _ in models)
    print(hdr)
    for i, name in enumerate(NAMES):
        print(name.ljust(11) + "".join(f"{de[n][i]:9.1f}" for n, _ in models))

    sat = [4, 5, 13, 14, 16, 17, 2, 11]  # saturated/dark patches urine never hits
    pastel = [i for i in range(24) if i not in sat]
    print()
    print("mean all".ljust(11) + "".join(f"{de[n].mean():9.1f}" for n, _ in models))
    print("max  all".ljust(11) + "".join(f"{de[n].max():9.1f}" for n, _ in models))
    print("mean past".ljust(11) + "".join(f"{de[n][pastel].mean():9.1f}" for n, _ in models)
          + "  <- urine-relevant")
    print("max  past".ljust(11) + "".join(f"{de[n][pastel].max():9.1f}" for n, _ in models))


if __name__ == "__main__":
    main()
