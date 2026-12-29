# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Unit tests for DMpsfCalib pure-C oversampled MFT forward & reverse-mode adjoint core."""

from __future__ import annotations

import ctypes
import math
import os
from pathlib import Path

import numpy as np
import pytest


DMPSF_NP_NWEIGHTS = 25 * 25


class DmpsfAbiParams(ctypes.Structure):
    _fields_ = [
        ("dmx", ctypes.c_uint32),
        ("dmy", ctypes.c_uint32),
        ("np", ctypes.c_uint32),
        ("os_per_act", ctypes.c_uint32),
        ("camx", ctypes.c_uint32),
        ("camy", ctypes.c_uint32),
        ("nlambda", ctypes.c_uint32),
        ("if_model", ctypes.c_int32),
        ("lambda_um", ctypes.c_double),
        ("bw_frac", ctypes.c_double),
        ("refl_factor", ctypes.c_double),
        ("dm_sign", ctypes.c_double),
        ("s0_x", ctypes.c_double),
        ("s0_y", ctypes.c_double),
        ("M", ctypes.c_double * 4),
        ("rc_x", ctypes.c_double),
        ("rc_y", ctypes.c_double),
        ("eta0", ctypes.c_double),
        ("k_nl", ctypes.c_double),
        ("sig_x", ctypes.c_double),
        ("sig_y", ctypes.c_double),
        ("theta", ctypes.c_double),
        ("beta", ctypes.c_double),
        ("k2", ctypes.c_double),
        ("k4", ctypes.c_double),
        ("sig_g", ctypes.c_double),
    ]


class DmpsfAbiScalarGrad(ctypes.Structure):
    _fields_ = [
        ("loss", ctypes.c_double),
        ("d_flux", ctypes.c_double),
        ("d_s0_x", ctypes.c_double),
        ("d_s0_y", ctypes.c_double),
        ("d_M", ctypes.c_double * 4),
        ("d_rc_x", ctypes.c_double),
        ("d_rc_y", ctypes.c_double),
        ("d_k_nl", ctypes.c_double),
        ("d_sig_x", ctypes.c_double),
        ("d_sig_y", ctypes.c_double),
        ("d_theta", ctypes.c_double),
        ("d_beta", ctypes.c_double),
        ("d_k2", ctypes.c_double),
        ("d_k4", ctypes.c_double),
        ("d_sig_g", ctypes.c_double),
    ]


def _load_lib() -> ctypes.CDLL:
    candidates = []
    milk_root = os.environ.get("MILK_INSTALL_ROOT") or os.environ.get("MILK_ROOT")
    if milk_root:
        candidates.append(Path(milk_root) / "lib" / "libcacaoDMpsfCalib.so")
    candidates.extend([
        Path("/home/guyon/src/milk/_build/plugins/cacao-src/DMpsfCalib/libcacaoDMpsfCalib.so"),
        Path("/home/guyon/src/milk/_install/milk-1.03.00/lib/libcacaoDMpsfCalib.so"),
    ])
    for cand in candidates:
        if cand.exists():
            lib = ctypes.CDLL(str(cand))
            break
    else:
        raise FileNotFoundError(f"libcacaoDMpsfCalib.so not found in {candidates}")

    dbl_p = ctypes.POINTER(ctypes.c_double)
    flt_p = ctypes.POINTER(ctypes.c_float)

    lib.dmpsf_abi_forward_batch.argtypes = [
        ctypes.POINTER(DmpsfAbiParams),
        dbl_p, dbl_p, dbl_p, dbl_p,
        flt_p, dbl_p, ctypes.c_uint32, dbl_p,
    ]
    lib.dmpsf_abi_forward_batch.restype = ctypes.c_int

    lib.dmpsf_abi_eval_grad_batch.argtypes = [
        ctypes.POINTER(DmpsfAbiParams),
        dbl_p, dbl_p, dbl_p, dbl_p,
        flt_p, flt_p, flt_p, dbl_p, ctypes.c_uint32,
        ctypes.POINTER(DmpsfAbiScalarGrad),
        dbl_p, dbl_p, dbl_p, dbl_p, dbl_p,
    ]
    lib.dmpsf_abi_eval_grad_batch.restype = ctypes.c_int
    return lib


@pytest.fixture(scope="module")
def dmpsf_lib() -> ctypes.CDLL:
    return _load_lib()


def _make_problem(if_model: int, bw_frac: float = 0.12, nlambda: int = 3, seed: int = 42):
    rng = np.random.default_rng(seed)
    dmx, dmy = 8, 8
    os_per_act = 4
    np_grid = 48
    camx, camy = 40, 36
    nframes = 3

    # Non-trivial rotated + flipped + anamorphic M
    ang = math.radians(37.0)
    c, s = math.cos(ang), math.sin(ang)
    sx, sy = 26.0, 28.5
    M = np.array([
        sx * c, -sy * s,
        -(sx * s), -(sy * c),  # negative determinant (parity flip)
    ], dtype=np.float64)
    det = abs(M[0] * M[3] - M[1] * M[2])
    eta0 = 1.0 / (os_per_act * math.sqrt(det))

    p = DmpsfAbiParams(
        dmx=dmx,
        dmy=dmy,
        np=np_grid,
        os_per_act=os_per_act,
        camx=camx,
        camy=camy,
        nlambda=nlambda,
        if_model=if_model,
        lambda_um=1.65,
        bw_frac=bw_frac,
        refl_factor=2.0,
        dm_sign=-1.0,
        s0_x=20.3,
        s0_y=17.6,
        M=(ctypes.c_double * 4)(*M),
        rc_x=0.35,
        rc_y=-0.42,
        eta0=eta0,
        k_nl=0.18,
        sig_x=0.58,
        sig_y=0.49,
        theta=0.42,
        beta=1.65 if if_model == 1 else 2.0,
        k2=0.06,
        k4=0.004,
        sig_g=0.35,
    )

    # Smooth circular pupil + static NCPA + heterogeneous actuator gains
    yy, xx = np.mgrid[0:np_grid, 0:np_grid]
    cp = 0.5 * (np_grid - 1)
    rr = np.hypot(xx - cp, yy - cp) / (0.36 * np_grid)
    pup_amp = np.clip(1.0 - np.maximum(rr - 0.85, 0.0) / 0.15, 0.0, 1.0).astype(np.float64)
    opd0 = (0.08 * np.sin(0.18 * (xx - cp)) + 0.05 * np.cos(0.14 * (yy - cp))).astype(np.float64)
    act_gain = (1.0 + 0.15 * rng.standard_normal(dmx * dmy)).astype(np.float64)

    # Non-parametric B-spline control weights (slightly anisotropic Gaussian)
    gy, gx = np.mgrid[0:25, 0:25]
    dx = (gx - 12.0) * 0.25
    dy = (gy - 12.0) * 0.25
    np_c = np.exp(-0.5 * ((dx / 0.56) ** 2 + (dy / 0.48) ** 2)).astype(np.float64).ravel()

    dm_cube = (0.35 * rng.standard_normal((nframes, dmy, dmx))).astype(np.float32)
    fluxes = np.array([1200.0, 950.0, 1450.0], dtype=np.float64)
    weights = (0.5 + rng.random((nframes, camy, camx))).astype(np.float32)
    psf_meas = np.zeros((nframes, camy, camx), dtype=np.float32)

    return p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes


def _eval_grad(lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes):
    nframes = dm_cube.shape[0]
    sgrad = DmpsfAbiScalarGrad()
    d_pup = np.zeros_like(pup_amp)
    d_opd = np.zeros_like(opd0)
    d_act = np.zeros_like(act_gain)
    d_npc = np.zeros(DMPSF_NP_NWEIGHTS, dtype=np.float64)
    d_flx = np.zeros(nframes, dtype=np.float64)

    rc = lib.dmpsf_abi_eval_grad_batch(
        ctypes.byref(p),
        pup_amp.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        opd0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        act_gain.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        dm_cube.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        psf_meas.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        weights.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        fluxes.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        ctypes.c_uint32(nframes),
        ctypes.byref(sgrad),
        d_pup.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        d_opd.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        d_act.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        d_npc.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        d_flx.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    return sgrad, d_pup, d_opd, d_act, d_npc, d_flx


def _eval_loss(lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes) -> float:
    sgrad, *_ = _eval_grad(lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
    return float(sgrad.loss)


@pytest.mark.parametrize("if_model", [0, 1, 2, 3])
def test_adjoint_gradients_match_finite_diff(dmpsf_lib: ctypes.CDLL, if_model: int):
    p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes = _make_problem(
        if_model=if_model, bw_frac=0.12, nlambda=3, seed=100 + if_model
    )
    # Create non-zero measured PSF from a perturbed model so residuals are realistic
    p_meas = DmpsfAbiParams()
    ctypes.memmove(ctypes.byref(p_meas), ctypes.byref(p), ctypes.sizeof(DmpsfAbiParams))
    p_meas.s0_x += 0.25
    p_meas.rc_y -= 0.12
    psf_d = np.zeros((dm_cube.shape[0], p.camy, p.camx), dtype=np.float64)
    rc = dmpsf_lib.dmpsf_abi_forward_batch(
        ctypes.byref(p_meas),
        pup_amp.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        opd0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        (act_gain * 1.07).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        dm_cube.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        fluxes.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        ctypes.c_uint32(dm_cube.shape[0]),
        psf_d.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    psf_meas[:] = psf_d.astype(np.float32)

    sgrad, d_pup, d_opd, d_act, d_npc, d_flx = _eval_grad(
        dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes
    )

    eps = 1e-6

    def check_rel(name: str, analytic: float, fd: float, tol: float = 1e-5):
        scale = max(abs(analytic), abs(fd), 1e-8)
        rel = abs(analytic - fd) / scale
        assert rel < tol, f"[if={if_model}] {name}: analytic={analytic:.10e} fd={fd:.10e} rel={rel:.3e}"

    # 1. Scalar geometry & nonlinearity parameters
    for field, gfield in [
        ("s0_x", "d_s0_x"),
        ("s0_y", "d_s0_y"),
        ("rc_x", "d_rc_x"),
        ("rc_y", "d_rc_y"),
        ("k_nl", "d_k_nl"),
    ]:
        orig = getattr(p, field)
        setattr(p, field, orig + eps)
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        setattr(p, field, orig - eps)
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        setattr(p, field, orig)
        check_rel(field, getattr(sgrad, gfield), (lp - lm) / (2.0 * eps), tol=2e-5)

    for m_idx in range(4):
        orig = p.M[m_idx]
        p.M[m_idx] = orig + eps
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        p.M[m_idx] = orig - eps
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        p.M[m_idx] = orig
        check_rel(f"M[{m_idx}]", sgrad.d_M[m_idx], (lp - lm) / (2.0 * eps), tol=2e-5)

    # 2. Flux gradients
    for k in range(dm_cube.shape[0]):
        orig = fluxes[k]
        fluxes[k] = orig + eps
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        fluxes[k] = orig - eps
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        fluxes[k] = orig
        check_rel(f"flux[{k}]", d_flx[k], (lp - lm) / (2.0 * eps), tol=1e-6)

    # 3. Influence-function model-specific parameters
    if if_model == 0:
        if_checks = [("sig_x", "d_sig_x"), ("sig_y", "d_sig_y"), ("theta", "d_theta")]
    elif if_model == 1:
        if_checks = [("sig_x", "d_sig_x"), ("sig_y", "d_sig_y"), ("theta", "d_theta"), ("beta", "d_beta")]
    elif if_model == 2:
        if_checks = [("k2", "d_k2"), ("k4", "d_k4"), ("sig_g", "d_sig_g")]
    else:
        if_checks = []

    for field, gfield in if_checks:
        orig = getattr(p, field)
        h_eps = 1e-6 if field != "k4" else 1e-7
        setattr(p, field, orig + h_eps)
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        setattr(p, field, orig - h_eps)
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        setattr(p, field, orig)
        tol = 5e-5 if if_model == 2 else 1e-5
        check_rel(field, getattr(sgrad, gfield), (lp - lm) / (2.0 * h_eps), tol=tol)

    if if_model == 3:
        for knot in [12 * 25 + 12, 13 * 25 + 11, 10 * 25 + 14]:
            orig = np_c[knot]
            np_c[knot] = orig + eps
            lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
            np_c[knot] = orig - eps
            lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
            np_c[knot] = orig
            check_rel(f"np_c[{knot}]", d_npc[knot], (lp - lm) / (2.0 * eps), tol=1e-5)

    # 4. Dense arrays: pup_amp, opd0, act_gain
    for idx in [(24, 24), (20, 27), (26, 19)]:
        orig = pup_amp[idx]
        pup_amp[idx] = orig + eps
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        pup_amp[idx] = orig - eps
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        pup_amp[idx] = orig
        check_rel(f"pup_amp{idx}", d_pup[idx], (lp - lm) / (2.0 * eps), tol=1e-6)

        orig = opd0[idx]
        opd0[idx] = orig + eps
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        opd0[idx] = orig - eps
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        opd0[idx] = orig
        check_rel(f"opd0{idx}", d_opd[idx], (lp - lm) / (2.0 * eps), tol=1e-6)

    for a_idx in [18, 27, 36]:
        orig = act_gain[a_idx]
        act_gain[a_idx] = orig + eps
        lp = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        act_gain[a_idx] = orig - eps
        lm = _eval_loss(dmpsf_lib, p, pup_amp, opd0, act_gain, np_c, dm_cube, psf_meas, weights, fluxes)
        act_gain[a_idx] = orig
        check_rel(f"act_gain[{a_idx}]", d_act[a_idx], (lp - lm) / (2.0 * eps), tol=1e-6)


def test_optical_physics_speckle_and_tiptilt(dmpsf_lib: ctypes.CDLL):
    """Verify exact affine speckle positions, Jacobi-Anger J1/J0 photometry, and tip-tilt sign."""
    dmx, dmy = 16, 16
    os_per_act = 6
    np_grid = 120
    camx, camy = 96, 96
    ang = math.radians(28.0)
    c, s = math.cos(ang), math.sin(ang)
    sx, sy = 56.0, 62.0
    M = np.array([[sx * c, -sy * s], [sx * s, sy * c]], dtype=np.float64)
    det = abs(np.linalg.det(M))
    eta0 = 1.0 / (os_per_act * math.sqrt(det))

    coupling = 0.15
    sig = 1.0 / math.sqrt(2.0 * math.log(1.0 / coupling))
    lam_um = 1.65
    gamma_opd = 1.25  # [um OPD / cmd]
    dm_sign = -1.0

    p = DmpsfAbiParams(
        dmx=dmx, dmy=dmy, np=np_grid, os_per_act=os_per_act,
        camx=camx, camy=camy, nlambda=1, if_model=0,
        lambda_um=lam_um, bw_frac=0.0, refl_factor=2.0, dm_sign=dm_sign,
        s0_x=47.7, s0_y=48.3,
        M=(ctypes.c_double * 4)(M[0, 0], M[0, 1], M[1, 0], M[1, 1]),
        rc_x=0.0, rc_y=0.0, eta0=eta0, k_nl=0.0,
        sig_x=sig, sig_y=sig, theta=0.0, beta=2.0,
        k2=0.0, k4=0.0, sig_g=sig,
    )

    yy, xx = np.mgrid[0:np_grid, 0:np_grid]
    cp = 0.5 * (np_grid - 1)
    # Pupil spanning ~12 actuators inside the 16x16 DM so edge roll-off is negligible
    r_act = np.hypot((xx - cp) / os_per_act, (yy - cp) / os_per_act)
    pup_amp = (r_act <= 5.5).astype(np.float64)
    opd0 = np.zeros((np_grid, np_grid), dtype=np.float64)
    act_gain = np.full(dmx * dmy, gamma_opd, dtype=np.float64)
    np_c = np.zeros(DMPSF_NP_NWEIGHTS, dtype=np.float64)

    # Build 7 frames: ref, 4-phase sine (0, pi/2, pi, 3pi/2), +tip, +tilt
    ay, ax = np.mgrid[0:dmy, 0:dmx]
    x_act = ax - 0.5 * (dmx - 1)
    y_act = ay - 0.5 * (dmy - 1)

    fx, fy = 0.28, -0.17
    amp_sine = 0.10
    gx_tt = 0.08
    gy_tt = -0.06
    dm_cube = np.zeros((7, dmy, dmx), dtype=np.float32)
    dm_cube[0] = 0.0
    for k in range(4):
        psi = 0.5 * math.pi * k
        dm_cube[1 + k] = (
            amp_sine * np.cos(2.0 * math.pi * (fx * x_act + fy * y_act) + psi)
        ).astype(np.float32)
    dm_cube[5] = (gx_tt * x_act).astype(np.float32)
    dm_cube[6] = (gy_tt * y_act).astype(np.float32)

    fluxes = np.ones(7, dtype=np.float64)
    psfs = np.zeros((7, camy, camx), dtype=np.float64)
    rc = dmpsf_lib.dmpsf_abi_forward_batch(
        ctypes.byref(p),
        pup_amp.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        opd0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        act_gain.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        dm_cube.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        fluxes.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        ctypes.c_uint32(7),
        psfs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0

    def local_centroid(img: np.ndarray, cx_est: float, cy_est: float, rad: int = 5):
        cx, cy = float(cx_est), float(cy_est)
        ix0, iy0 = int(round(cx)), int(round(cy))
        sub = img[iy0 - rad : iy0 + rad + 1, ix0 - rad : ix0 + rad + 1]
        sy_g, sx_g = np.mgrid[iy0 - rad : iy0 + rad + 1, ix0 - rad : ix0 + rad + 1]
        pos = np.maximum(sub, 0.0)
        tot = float(pos.sum())
        sig_w = 2.0
        for _ in range(8):
            g = np.exp(-0.5 * ((sx_g - cx) ** 2 + (sy_g - cy) ** 2) / (sig_w ** 2))
            w = pos * g
            wsum = float(w.sum())
            cx = float((w * sx_g).sum() / wsum)
            cy = float((w * sy_g).sum() / wsum)
        return cx, cy, tot

    # 1. Verify optical axis core position
    c0x, c0y, f0 = local_centroid(psfs[0], p.s0_x, p.s0_y, rad=8)
    assert abs(c0x - p.s0_x) < 0.01
    assert abs(c0y - p.s0_y) < 0.01

    # 2. Verify 4-phase speckle position s0 +- M * f and exact Jacobi-Anger J1/J0 photometry
    psf_4avg = 0.25 * (psfs[1] + psfs[2] + psfs[3] + psfs[4])
    _, _, f0_att = local_centroid(psf_4avg, p.s0_x, p.s0_y, rad=8)
    j0_sq_meas = f0_att / f0
    psf_spk = psf_4avg - j0_sq_meas * psfs[0]
    ds = M @ np.array([fx, fy])
    sp_x, sp_y, fp = local_centroid(psf_spk, p.s0_x + ds[0], p.s0_y + ds[1], rad=8)
    sm_x, sm_y, fm = local_centroid(psf_spk, p.s0_x - ds[0], p.s0_y - ds[1], rad=8)
    assert math.hypot(sp_x - (p.s0_x + ds[0]), sp_y - (p.s0_y + ds[1])) < 0.01
    assert math.hypot(sm_x - (p.s0_x - ds[0]), sm_y - (p.s0_y - ds[1])) < 0.01

    # Expected phase amplitude alpha = (2pi / lam) * gamma_opd * h_hat(f) * amp_sine
    mtf_expected = math.exp(-2.0 * (math.pi * sig) ** 2 * (fx * fx + fy * fy))
    alpha_expected = (2.0 * math.pi / lam_um) * gamma_opd * mtf_expected * amp_sine
    j0 = 1.0 - 0.25 * alpha_expected ** 2 + (alpha_expected ** 4) / 64.0
    j1 = 0.5 * alpha_expected * (1.0 - (alpha_expected ** 2) / 8.0 + (alpha_expected ** 4) / 192.0)
    assert abs(j0_sq_meas - j0 * j0) < 0.005
    ratio_meas = 0.5 * (fp + fm) / f0
    assert abs(ratio_meas - j1 * j1) / (j1 * j1) < 0.02

    # 3. Verify tip-tilt shift Delta s = dm_sign * (gamma_opd / lam) * M * g
    ds_ttx_exp = dm_sign * (gamma_opd / lam_um) * (M @ np.array([gx_tt, 0.0]))
    ds_tty_exp = dm_sign * (gamma_opd / lam_um) * (M @ np.array([0.0, gy_tt]))
    tx, ty, _ = local_centroid(psfs[5], p.s0_x + ds_ttx_exp[0], p.s0_y + ds_ttx_exp[1], rad=8)
    ux, uy, _ = local_centroid(psfs[6], p.s0_x + ds_tty_exp[0], p.s0_y + ds_tty_exp[1], rad=8)
    assert math.hypot((tx - c0x) - ds_ttx_exp[0], (ty - c0y) - ds_ttx_exp[1]) < 0.01
    assert math.hypot((ux - c0x) - ds_tty_exp[0], (uy - c0y) - ds_tty_exp[1]) < 0.01
