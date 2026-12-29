# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
"""End-to-end synthetic Phase-1 recovery and 2-pass iterative refinement tests for dmpsfcal."""

from __future__ import annotations

import ctypes
import json
import math
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits

from test_dmpsf_core import DMPSF_NP_NWEIGHTS, DmpsfAbiParams, _load_lib


def _short_link(target: Path, tag: str) -> Path:
    """Create short /tmp symlink (<= 50 chars) so FPS 63-char string limit is respected."""
    lnk = Path(f"/tmp/dp_{os.getpid()}_{tag}")
    if lnk.is_symlink() or lnk.exists():
        lnk.unlink()
    lnk.symlink_to(target.resolve())
    return lnk


def _make_ground_truth(if_model: int = 0, bw_frac: float = 0.08, seed: int = 7):
    rng = np.random.default_rng(seed)
    dmx, dmy = 12, 12
    os_per_act = 6
    np_grid = 96
    camx, camy = 72, 72
    nlambda = 5 if bw_frac > 1e-4 else 1

    # Rotated (33 deg), parity-flipped (det < 0), anamorphic (46 vs 50 px/(cyc/act))
    ang = math.radians(33.0)
    c, s = math.cos(ang), math.sin(ang)
    sx, sy = 46.0, 50.0
    M = np.array([sx * c, -sy * s, -(sx * s), -(sy * c)], dtype=np.float64)
    det = abs(M[0] * M[3] - M[1] * M[2])
    eta0 = 1.0 / (os_per_act * math.sqrt(det))

    lam_um = 1.65
    gamma_nom = 1.35  # [um OPD / cmd]

    p = DmpsfAbiParams(
        dmx=dmx, dmy=dmy, np=np_grid, os_per_act=os_per_act,
        camx=camx, camy=camy, nlambda=nlambda, if_model=if_model,
        lambda_um=lam_um, bw_frac=bw_frac, refl_factor=2.0, dm_sign=-1.0,
        s0_x=36.8, s0_y=34.4,
        M=(ctypes.c_double * 4)(*M),
        rc_x=0.40, rc_y=-0.35, eta0=eta0, k_nl=0.0,
        sig_x=0.56, sig_y=0.49, theta=math.radians(22.0),
        beta=2.7 if if_model == 1 else 2.0,
        k2=0.08, k4=0.005, sig_g=0.35,
    )

    # Annular entrance pupil with 4 spiders (in camera-aligned pupil coords)
    yy, xx = np.mgrid[0:np_grid, 0:np_grid]
    cp = 0.5 * (np_grid - 1)
    qx = (xx - cp) / os_per_act
    qy = (yy - cp) / os_per_act
    rr = np.hypot(qx, qy)
    pup = ((rr <= 4.6) & (rr >= 1.1)).astype(np.float64)
    # 4 diagonal spiders at +-45 deg (width ~0.22 act)
    sp1 = np.abs(qx - qy) / math.sqrt(2.0) < 0.14
    sp2 = np.abs(qx + qy) / math.sqrt(2.0) < 0.14
    pup[sp1 | sp2] = 0.0

    # Static NCPA (~0.09 um OPD RMS -> ~0.34 rad at 1.65 um): astigmatism + coma + trefoil
    rn = rr / 4.6
    ang_p = np.arctan2(qy, qx)
    opd0 = (
        0.075 * (rn ** 2) * np.cos(2.0 * ang_p + 0.4)
        + 0.055 * (3.0 * rn ** 3 - 2.0 * rn) * np.sin(ang_p - 0.3)
        + 0.045 * (rn ** 3) * np.cos(3.0 * ang_p)
    )
    # Remove piston & tip-tilt over illuminated pupil for clean gauge comparison
    w_p = pup * pup
    opd0 -= (w_p * opd0).sum() / w_p.sum()
    opd0 -= ((w_p * qx * opd0).sum() / (w_p * qx * qx).sum()) * qx
    opd0 -= ((w_p * qy * opd0).sum() / (w_p * qy * qy).sum()) * qy
    opd0 *= (rr <= 5.2)

    # Heterogeneous per-actuator gains (+-15%) + 2 dead actuators well inside illuminated pupil
    act_gain = (gamma_nom * (1.0 + 0.12 * rng.standard_normal((dmy, dmx)))).astype(np.float64)
    dead_coords = [(4, 6), (7, 5)]  # (iy, ix) well inside radius 4.6 around (5.5, 5.5)
    for dy_i, dx_i in dead_coords:
        act_gain[dy_i, dx_i] = 0.0

    np_c = np.zeros(DMPSF_NP_NWEIGHTS, dtype=np.float64)
    return p, pup, opd0, act_gain.ravel(), np_c, dead_coords


def _build_probe_cube(
    dmx: int,
    dmy: int,
    amp_sine: float = 0.07,
    amp_tt: float = 0.06,
    amp_defoc: float = 0.035,
    amp_act: float = 0.18,
    mtf_boost_sig: float = 0.0,
    base_offset: np.ndarray | None = None,
):
    """Generate structured Phase-1 probe sequence: refs, tip-tilt, 4-phase sines, defocus, sparse grids."""
    ay, ax = np.mgrid[0:dmy, 0:dmx]
    x_act = ax - 0.5 * (dmx - 1)
    y_act = ay - 0.5 * (dmy - 1)
    r2 = x_act ** 2 + y_act ** 2
    r2 -= r2.mean()

    frames = []
    meta = []

    def add(u: np.ndarray, ptype: int, fx: float = 0.0, fy: float = 0.0, ph: float = 0.0, amp: float = 0.0):
        net = u.astype(np.float64)
        if base_offset is not None:
            net = net + base_offset
        frames.append(net.astype(np.float32))
        meta.append([float(ptype), fx, fy, ph, amp, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

    # 1. References
    add(np.zeros((dmy, dmx)), 1)

    # 2. Tip-tilt ramps (+-x, +-y)
    for gx, gy in [(amp_tt, 0.0), (-amp_tt, 0.0), (0.0, amp_tt), (0.0, -amp_tt)]:
        add(gx * x_act + gy * y_act, 2, fx=gx, fy=gy, amp=math.hypot(gx, gy))

    # 3. 4-phase sinusoidal speckle grid (multiple radii and azimuths)
    freqs = [
        (0.18, 0.00), (0.00, 0.18), (0.14, 0.14), (-0.14, 0.14),
        (0.32, 0.00), (0.00, 0.32), (0.24, 0.24), (-0.24, 0.24),
        (0.42, 0.05), (-0.05, 0.42),
    ]
    for fx, fy in freqs:
        a = amp_sine
        if mtf_boost_sig > 0.0:
            mtf = math.exp(-2.0 * (math.pi * mtf_boost_sig) ** 2 * (fx * fx + fy * fy))
            a = min(amp_sine / max(mtf, 0.2), 3.0 * amp_sine)
        for p_idx in range(4):
            psi = 0.5 * math.pi * p_idx
            u = a * np.cos(2.0 * math.pi * (fx * x_act + fy * y_act) + psi)
            add(u, 3, fx=fx, fy=fy, ph=psi, amp=a)

    # 4. Phase-diversity defocus (+-d1, +-d2)
    for d in [amp_defoc, -amp_defoc, 1.7 * amp_defoc, -1.7 * amp_defoc]:
        add(d * r2, 4, amp=d)

    # 5. Defocused sparse 4x4 actuator grids (+-amp_act on +defocus bias -> 32 frames)
    u_bias = 1.4 * amp_defoc * r2
    for sy in range(4):
        for sx in range(4):
            mask = np.zeros((dmy, dmx), dtype=np.float64)
            mask[sy::4, sx::4] = 1.0
            add(u_bias + amp_act * mask, 5, amp=amp_act)
            add(u_bias - amp_act * mask, 5, amp=-amp_act)

    # Closing reference
    add(np.zeros((dmy, dmx)), 1)
    return np.stack(frames, axis=0), np.array(meta, dtype=np.float64)


def _simulate_tlm_dir(
    lib: ctypes.CDLL,
    out_dir: Path,
    p: DmpsfAbiParams,
    pup: np.ndarray,
    opd0: np.ndarray,
    act_gain: np.ndarray,
    np_c: np.ndarray,
    dm_cube: np.ndarray,
    meta: np.ndarray | None,
    flux_photons: float = 2.0e6,
    ron: float = 2.0,
    seed: int = 123,
    drift_xy: tuple[float, float] = (0.0, 0.0),
):
    rng = np.random.default_rng(seed)
    nframes = dm_cube.shape[0]
    p_sim = DmpsfAbiParams()
    ctypes.memmove(ctypes.byref(p_sim), ctypes.byref(p), ctypes.sizeof(DmpsfAbiParams))
    p_sim.s0_x += drift_xy[0]
    p_sim.s0_y += drift_xy[1]

    # Varying per-frame flux (+-12%) to test VarPro flux immunity
    flux_raw = (flux_photons / (pup.sum() ** 2 / p.np ** 2)) * (1.0 + 0.12 * rng.uniform(-1.0, 1.0, nframes))
    psfs = np.zeros((nframes, p.camy, p.camx), dtype=np.float64)
    rc = lib.dmpsf_abi_forward_batch(
        ctypes.byref(p_sim),
        pup.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        opd0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        act_gain.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        dm_cube.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        flux_raw.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        ctypes.c_uint32(nframes),
        psfs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0

    # Add realistic Poisson photon noise + Gaussian readout noise
    noisy = rng.poisson(np.maximum(psfs, 0.0)).astype(np.float64)
    if ron > 0.0:
        noisy += rng.normal(0.0, ron, size=noisy.shape)

    out_dir.mkdir(parents=True, exist_ok=True)
    fits.writeto(out_dir / "dm_cube.fits", dm_cube.astype(np.float32), overwrite=True)
    fits.writeto(out_dir / "psf_cube.fits", noisy.astype(np.float32), overwrite=True)
    if meta is not None:
        fits.writeto(out_dir / "frame_meta.fits", meta.astype(np.float64), overwrite=True)


def _run_dmpsfcal(args: list[str]) -> subprocess.CompletedProcess:
    env = os.environ.copy()
    milk_bin = Path(env.get("MILK_INSTALL_ROOT", "/home/guyon/src/milk/_install/milk-1.03.00")) / "bin"
    exe = str(milk_bin / "cacao-fpsexec-dmpsfcal")
    cmd = [exe, "--no-procinfo", "exec", *args]
    res = subprocess.run(cmd, capture_output=True, text=True, check=False, env=env)
    if res.returncode != 0:
        raise AssertionError(f"dmpsfcal failed ({res.returncode}):\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
    return res


@pytest.mark.parametrize("with_meta", [True, False])
def test_phase1_full_synthetic_recovery(tmp_path: Path, with_meta: bool):
    lib = _load_lib()
    p, pup, opd0, act_gain, np_c, dead_coords = _make_ground_truth(if_model=0, bw_frac=0.08, seed=11)
    dm_cube, meta = _build_probe_cube(p.dmx, p.dmy)

    tlm_dir = tmp_path / f"tlm_{int(with_meta)}"
    cal_dir = tmp_path / f"cal_{int(with_meta)}"
    _simulate_tlm_dir(
        lib, tlm_dir, p, pup, opd0, act_gain, np_c, dm_cube,
        meta if with_meta else None, flux_photons=4.0e6, ron=1.5, seed=21,
    )

    ltlm = _short_link(tlm_dir, f"tlm{int(with_meta)}")
    lcal = _short_link(cal_dir, f"cal{int(with_meta)}")
    try:
        _run_dmpsfcal([
            f".tlmdir={ltlm}",
            f".outcaldir={lcal}",
            f".lambda_um={p.lambda_um}",
            f".bw_frac={p.bw_frac}",
            ".refl_factor=2.0",
            ".dm_sign=-1.0",
            ".os_per_act=6",
            ".n_wf=96",
            ".if_model=0",
            ".fit_per_act=ON",
            ".maxiter=65",
            ".verbose=1",
        ])
    finally:
        ltlm.unlink(missing_ok=True)
        lcal.unlink(missing_ok=True)

    cal_meta = json.loads((cal_dir / "cal_meta.json").read_text())
    M_true = np.array(list(p.M))
    M_est = np.array(cal_meta["M"])
    m_rel = float(np.linalg.norm(M_est - M_true) / np.linalg.norm(M_true))
    s0_err = math.hypot(cal_meta["s0_x"] - p.s0_x, cal_meta["s0_y"] - p.s0_y)
    rc_err = math.hypot(cal_meta["rc_x"] - p.rc_x, cal_meta["rc_y"] - p.rc_y)

    # Check IF coupling along X and Y axes
    ct, st = math.cos(p.theta), math.sin(p.theta)
    cx_true = math.exp(-0.5 * ((ct / p.sig_x) ** 2 + (st / p.sig_y) ** 2))
    cy_true = math.exp(-0.5 * ((st / p.sig_x) ** 2 + (ct / p.sig_y) ** 2))
    assert m_rel < 0.0025, f"M rel error {m_rel:.5f} (est={M_est}, true={M_true})"
    assert s0_err < 0.03, f"s0 error {s0_err:.4f} px"
    assert rc_err < 0.12, f"rc error {rc_err:.4f} act"
    assert abs(cal_meta["if_cx"] - cx_true) < 0.012, f"cx est={cal_meta['if_cx']} true={cx_true}"
    assert abs(cal_meta["if_cy"] - cy_true) < 0.012, f"cy est={cal_meta['if_cy']} true={cy_true}"
    assert cal_meta["nrmse"] < 0.02

    # Check per-actuator gain map & 100% dead-actuator detection
    g_est = fits.getdata(cal_dir / "act_gain.fits")[0]  # slice 0 = optical OPD gain
    g_true = act_gain.reshape(p.dmy, p.dmx)
    mask = fits.getdata(cal_dir / "act_mask.fits")
    illum = (mask & 0x01) != 0
    dead_det = (mask & 0x04) != 0

    for dy_i, dx_i in dead_coords:
        assert dead_det[dy_i, dx_i], f"Missed dead actuator ({dy_i}, {dx_i}), g_est={g_est[dy_i, dx_i]}"
    assert int(dead_det.sum()) == len(dead_coords), f"False dead detections: {int(dead_det.sum())}"

    live_illum = illum & (~dead_det)
    # Check well-illuminated interior actuators (radius <= 3.6 act from pupil center)
    ay, ax = np.mgrid[0:p.dmy, 0:p.dmx]
    r_dm = np.hypot((ax - 5.5) - p.rc_x, (ay - 5.5) - p.rc_y)
    interior_live = live_illum & (r_dm <= 3.6) & (r_dm >= 1.3)
    rel_gain_rms = float(
        np.sqrt(np.mean(((g_est[interior_live] - g_true[interior_live]) / g_true[interior_live]) ** 2))
    )
    assert rel_gain_rms < 0.025, f"Interior per-actuator gain RMS error {rel_gain_rms:.4f}"

    # Check NCPA phase correlation over illuminated pupil
    opd_est = fits.getdata(cal_dir / "ncpa_opd.fits")
    pm = pup > 0.5
    corr = float(np.corrcoef(opd0[pm], opd_est[pm])[0, 1])
    assert corr > 0.93, f"Recovered NCPA correlation {corr:.4f}"


def test_phase1_iterative_2pass_refinement(tmp_path: Path):
    """Verify Pass 1 -> Pass 2 iterative refinement (cumulative and Fisher-prior modes, atomic in-place)."""
    lib = _load_lib()
    p, pup, opd0, act_gain, np_c, dead_coords = _make_ground_truth(if_model=0, bw_frac=0.0, seed=31)

    # Pass 1: cautious low-SNR pass (lower flux, weaker high-freq speckles)
    dm1, meta1 = _build_probe_cube(p.dmx, p.dmy, amp_sine=0.04, amp_act=0.10)
    tlm1 = tmp_path / "tlm_p1"
    cal_dir = tmp_path / "cal_bundle"
    _simulate_tlm_dir(lib, tlm1, p, pup, opd0, act_gain, np_c, dm1, meta1,
                      flux_photons=2.5e5, ron=3.0, seed=41)

    lt1 = _short_link(tlm1, "rp1")
    lcal = _short_link(cal_dir, "rcal")
    try:
        _run_dmpsfcal([
            f".tlmdir={lt1}", f".outcaldir={lcal}",
            f".lambda_um={p.lambda_um}", ".os_per_act=6", ".n_wf=96",
            ".if_model=0", ".fit_per_act=ON", ".maxiter=55", ".verbose=1",
        ])
    finally:
        lt1.unlink(missing_ok=True)
        lcal.unlink(missing_ok=True)

    meta_p1 = json.loads((cal_dir / "cal_meta.json").read_text())
    g_p1 = fits.getdata(cal_dir / "act_gain.fits")[0]
    g_true = act_gain.reshape(p.dmy, p.dmx)
    ay, ax = np.mgrid[0:p.dmy, 0:p.dmx]
    r_dm = np.hypot((ax - 5.5) - p.rc_x, (ay - 5.5) - p.rc_y)
    interior = (r_dm <= 3.5) & (r_dm >= 1.3)
    for dy_i, dx_i in dead_coords:
        interior[dy_i, dx_i] = False

    err_g_p1 = float(np.sqrt(np.mean(((g_p1[interior] - g_true[interior]) / g_true[interior]) ** 2)))
    err_m_p1 = float(np.linalg.norm(np.array(meta_p1["M"]) - np.array(list(p.M))) / np.linalg.norm(list(p.M)))

    # Pass 2: adaptive MTF-equalized amplitudes + higher SNR + small bench centroid drift
    sig_est = 0.5 * (meta_p1["if_sig_x"] + meta_p1["if_sig_y"])
    dm2, meta2 = _build_probe_cube(
        p.dmx, p.dmy, amp_sine=0.075, amp_act=0.20, mtf_boost_sig=sig_est
    )
    tlm2 = tmp_path / "tlm_p2"
    _simulate_tlm_dir(lib, tlm2, p, pup, opd0, act_gain, np_c, dm2, meta2,
                      flux_photons=2.0e6, ron=2.0, seed=42, drift_xy=(0.35, -0.25))

    # In-place cumulative refinement (.incaldir == .outcaldir, .refine_mode=0)
    lt2 = _short_link(tlm2, "rp2")
    lcal = _short_link(cal_dir, "rcal2")
    try:
        _run_dmpsfcal([
            f".tlmdir={lt2}", f".incaldir={lcal}", f".outcaldir={lcal}",
            ".refine_mode=0", f".lambda_um={p.lambda_um}", ".os_per_act=6", ".n_wf=96",
            ".if_model=0", ".fit_per_act=ON", ".maxiter=55", ".verbose=1",
        ])
    finally:
        lt2.unlink(missing_ok=True)
        lcal.unlink(missing_ok=True)

    meta_p2 = json.loads((cal_dir / "cal_meta.json").read_text())
    g_p2 = fits.getdata(cal_dir / "act_gain.fits")[0]
    err_g_p2 = float(np.sqrt(np.mean(((g_p2[interior] - g_true[interior]) / g_true[interior]) ** 2)))
    err_m_p2 = float(np.linalg.norm(np.array(meta_p2["M"]) - np.array(list(p.M))) / np.linalg.norm(list(p.M)))

    assert meta_p2["pass_id"] == 2
    assert len(meta_p2["tlm_dirs"]) == 2
    assert (cal_dir / "history" / "pass_0001" / "cal_meta.json").exists()
    hist_lines = (cal_dir / "refine_history.jsonl").read_text().strip().splitlines()
    assert len(hist_lines) == 2

    # Strict improvement in gain accuracy and Cramér-Rao uncertainty
    assert err_g_p2 < err_g_p1, f"Pass 2 gain err {err_g_p2:.4f} did not improve over Pass 1 {err_g_p1:.4f}"
    assert err_g_p2 < 0.02
    assert err_m_p2 < 0.002
    assert meta_p2["med_gain_err"] < meta_p1["med_gain_err"]

    # Pass 3: Fisher-prior warm-start mode (.refine_mode=1) using only tlm2 into a fresh dir
    cal_fp = tmp_path / "cal_fisher"
    lt2 = _short_link(tlm2, "rp3")
    lcal = _short_link(cal_dir, "rcal3")
    lfp = _short_link(cal_fp, "rfp")
    try:
        _run_dmpsfcal([
            f".tlmdir={lt2}", f".incaldir={lcal}", f".outcaldir={lfp}",
            ".refine_mode=1", ".prior_weight=1.0", f".lambda_um={p.lambda_um}",
            ".os_per_act=6", ".n_wf=96", ".if_model=0", ".fit_per_act=ON", ".maxiter=45",
        ])
    finally:
        lt2.unlink(missing_ok=True)
        lcal.unlink(missing_ok=True)
        lfp.unlink(missing_ok=True)

    meta_p3 = json.loads((cal_fp / "cal_meta.json").read_text())
    assert meta_p3["pass_id"] == 3
    assert len(meta_p3["tlm_dirs"]) == 1
    assert meta_p3["nrmse"] < 0.02
