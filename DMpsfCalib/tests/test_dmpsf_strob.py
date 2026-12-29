# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Unit and integration tests for Phase-2 stroboscopic DM vibration mapping (dmpsfvibfit + ABI)."""

from __future__ import annotations

import ctypes
import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits

from test_dmpsf_core import _load_lib, DmpsfAbiParams


def _load_strob_lib() -> ctypes.CDLL:
    lib = _load_lib()
    lib.dmpsf_abi_snap_beat_freq.argtypes = [
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.dmpsf_abi_snap_beat_freq.restype = ctypes.c_double

    lib.dmpsf_abi_compute_settle_frames.argtypes = [
        ctypes.c_double,
        ctypes.c_uint32,
        ctypes.c_double,
    ]
    lib.dmpsf_abi_compute_settle_frames.restype = ctypes.c_uint32

    lib.dmpsf_abi_compute_nwin_frames.argtypes = [ctypes.c_double, ctypes.c_uint32]
    lib.dmpsf_abi_compute_nwin_frames.restype = ctypes.c_uint32

    lib.dmpsf_abi_estimate_ts_rate_jitter.argtypes = [
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.dmpsf_abi_estimate_ts_rate_jitter.restype = ctypes.c_int

    lib.dmpsf_abi_fit_osc_freq.argtypes = [
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_int),
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.dmpsf_abi_fit_osc_freq.restype = ctypes.c_int

    lib.dmpsf_abi_fit_osc_step.argtypes = [
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.dmpsf_abi_fit_osc_step.restype = ctypes.c_int

    lib.dmpsf_abi_fit_plate_disp.argtypes = [
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.dmpsf_abi_fit_plate_disp.restype = ctypes.c_int
    return lib


def test_beat_frequency_snapping():
    """Beat snapper moves frequencies away from DC (k*f_cam) and Nyquist ((k+0.5)*f_cam)."""
    lib = _load_strob_lib()
    cam_hz = 100.0
    nwin = 32
    fbeat = ctypes.c_double(0.0)
    for f_req in [100.0, 200.0, 1300.0, 1350.0, 1400.0, 1550.0, 50.0]:
        f_snap = lib.dmpsf_abi_snap_beat_freq(f_req, cam_hz, nwin, ctypes.byref(fbeat))
        assert f_snap > 0.0
        assert 0.11 * cam_hz <= fbeat.value <= 0.39 * cam_hz, (
            f"f_req={f_req} snapped to {f_snap:.3f} with bad f_beat={fbeat.value:.3f}"
        )
        # Integer cycles within nwin / cam_hz window
        cyc = fbeat.value * (nwin / cam_hz)
        assert abs(cyc - round(cyc)) < 1e-6


def test_framerate_settle_nwin_and_jitter_estimator():
    """Framerate-adaptive settle/nwin scaling and dropped-frame-tolerant OLS jitter estimation."""
    lib = _load_strob_lib()

    # Physical settle_ms=25 ms adapts frame count across 10 Hz .. 1000 Hz cameras
    assert lib.dmpsf_abi_compute_settle_frames(10.0, 1, 25.0) == 1
    assert lib.dmpsf_abi_compute_settle_frames(100.0, 1, 25.0) == 3
    assert lib.dmpsf_abi_compute_settle_frames(1000.0, 1, 25.0) == 25
    assert lib.dmpsf_abi_compute_settle_frames(100.0, 5, 25.0) == 5

    # Auto nwin_fr (0) adapts ~0.25s clamped to [12, 64]
    assert lib.dmpsf_abi_compute_nwin_frames(10.0, 0) == 12
    assert lib.dmpsf_abi_compute_nwin_frames(100.0, 0) == 25
    assert lib.dmpsf_abi_compute_nwin_frames(1000.0, 0) == 64
    assert lib.dmpsf_abi_compute_nwin_frames(100.0, 32) == 32

    # OLS framerate & RMS jitter estimator handles dropped frames cleanly
    rng = np.random.default_rng(77)
    cnt = np.arange(0, 64, dtype=np.uint64)
    # Simulate 3 dropped frames at indices 15, 33, 50
    cnt[15:] += 1
    cnt[33:] += 2
    cnt[50:] += 1
    true_hz = 125.0
    true_jit = 120.0e-6
    ts = (cnt.astype(np.float64) / true_hz) + rng.normal(0.0, true_jit, cnt.size)
    ts = np.ascontiguousarray(ts, dtype=np.float64)
    out_hz = ctypes.c_double(0.0)
    out_jit = ctypes.c_double(0.0)
    rc = lib.dmpsf_abi_estimate_ts_rate_jitter(
        cnt.ctypes.data_as(ctypes.POINTER(ctypes.c_uint64)),
        ts.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        cnt.size,
        ctypes.byref(out_hz),
        ctypes.byref(out_jit),
    )
    assert rc == 0
    assert abs(out_hz.value - true_hz) / true_hz < 1e-3
    assert abs(out_jit.value - true_jit) / true_jit < 0.20


def test_oscillator_fit_coherent_incoherent_hybrid_and_step():
    """Exposure-aware frequency & step fitters recover (f0, zeta, tau) across all 4 regimes."""
    lib = _load_strob_lib()
    rng = np.random.default_rng(123)

    f0_true = 1350.0
    zeta_true = 0.05
    g0_true = 1.02
    tau_true = 350.0e-6  # 350 us

    # 1. Coherent complex sweep with finite 250 us exposure (sinc attenuation included!)
    freqs = np.linspace(200.0, 2400.0, 40)
    texp = np.full_like(freqs, 250.0e-6)
    u = freqs / f0_true
    H_phys = g0_true * np.exp(-1j * 2.0 * np.pi * freqs * tau_true) / (1.0 - u**2 + 1j * 2.0 * zeta_true * u)
    H_obs = H_phys * np.sinc(freqs * texp) + (rng.normal(0, 0.015, freqs.size) + 1j * rng.normal(0, 0.015, freqs.size))
    h_re = np.ascontiguousarray(H_obs.real, dtype=np.float64)
    h_im = np.ascontiguousarray(H_obs.imag, dtype=np.float64)
    h_inc = np.zeros_like(freqs)
    use_coh = np.ones(freqs.size, dtype=np.int32)
    out = np.zeros(6, dtype=np.float64)

    rc = lib.dmpsf_abi_fit_osc_freq(
        freqs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        h_re.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        h_im.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        h_inc.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        texp.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        use_coh.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
        freqs.size,
        out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    assert abs(out[0] - f0_true) / f0_true < 0.005
    assert abs(out[1] - zeta_true) / zeta_true < 0.03
    assert abs(out[2] - g0_true) / g0_true < 0.02
    assert abs(out[3] - tau_true * 1e6) < 8.0
    assert out[4] > 0.99

    # 2. Pure long-exposure incoherent magnitude sweep (10 ms shutter, 13.5 cycles/exp!)
    texp_long = np.full_like(freqs, 10.0e-3)
    h_inc_long = np.ascontiguousarray(np.abs(H_phys) + rng.normal(0, 0.02, freqs.size), dtype=np.float64)
    use_inc = np.zeros(freqs.size, dtype=np.int32)
    rc = lib.dmpsf_abi_fit_osc_freq(
        freqs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np.zeros_like(freqs).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np.zeros_like(freqs).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        h_inc_long.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        texp_long.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        use_inc.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
        freqs.size,
        out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    assert abs(out[0] - f0_true) / f0_true < 0.005
    assert abs(out[1] - zeta_true) / zeta_true < 0.04
    assert out[4] > 0.99

    # 3. Hybrid sweep crossing sinc null (texp=500 us -> coherent < 900 Hz, incoherent >= 900 Hz)
    texp_hyb = np.full_like(freqs, 500.0e-6)
    coh_hyb = (freqs * texp_hyb < 0.45).astype(np.int32)
    H_hyb = H_phys * np.sinc(freqs * texp_hyb)
    rc = lib.dmpsf_abi_fit_osc_freq(
        freqs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np.ascontiguousarray(H_hyb.real, dtype=np.float64).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np.ascontiguousarray(H_hyb.imag, dtype=np.float64).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np.ascontiguousarray(np.abs(H_phys), dtype=np.float64).ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        texp_hyb.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        coh_hyb.ctypes.data_as(ctypes.POINTER(ctypes.c_int)),
        freqs.size,
        out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    assert abs(out[0] - f0_true) / f0_true < 0.005
    assert abs(out[1] - zeta_true) / zeta_true < 0.02
    assert abs(out[3] - tau_true * 1e6) < 5.0

    # 4. Exposure-convolved time-domain step response (Mode 2A)
    dt = 100.0e-6
    texp_s = 400.0e-6
    t_arr = np.arange(-4, 96, dtype=np.float64) * dt
    # Numerically integrate fine physical step over [t - texp_s, t] to cross-check C antiderivative
    w0 = 2.0 * np.pi * f0_true
    wd = w0 * math.sqrt(1.0 - zeta_true**2)
    s_obs = np.zeros_like(t_arr)
    for k, tk in enumerate(t_arr):
        sub = np.linspace(tk - texp_s, tk, 80) - tau_true
        val = np.where(
            sub > 0.0,
            g0_true * (1.0 - np.exp(-zeta_true * w0 * np.maximum(sub, 0.0)) *
                       (np.cos(wd * np.maximum(sub, 0.0)) +
                        (zeta_true / math.sqrt(1.0 - zeta_true**2)) * np.sin(wd * np.maximum(sub, 0.0)))),
            0.0,
        )
        s_obs[k] = float(np.mean(val)) + rng.normal(0.0, 0.004)
    out_step = np.zeros(5, dtype=np.float64)
    rc = lib.dmpsf_abi_fit_osc_step(
        t_arr.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        s_obs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        t_arr.size,
        texp_s,
        out_step.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    assert abs(out_step[0] - f0_true) / f0_true < 0.008
    assert abs(out_step[1] - zeta_true) / zeta_true < 0.05
    assert abs(out_step[2] - g0_true) / g0_true < 0.015
    assert abs(out_step[3] - tau_true * 1e6) < 10.0


def test_plate_dispersion_fit():
    """Thin-plate NNLS dispersion fitter recovers exact cacaosim PDE parameters."""
    lib = _load_strob_lib()
    p_mm = 1.5
    p_m = p_mm * 1.0e-3
    f0_t = 1000.0
    c_t = 14.0
    beta_t = 0.0085
    g0_t = 195.0
    g2_t = 1.5

    fx = np.array([0.08, 0.14, 0.20, 0.26, 0.32, 0.38], dtype=np.float64)
    fy = np.array([0.00, 0.06, 0.08, 0.12, 0.16, 0.22], dtype=np.float64)
    lam = 4.0 * (np.sin(np.pi * fx) ** 2 + np.sin(np.pi * fy) ** 2)
    w2 = (2.0 * np.pi * f0_t) ** 2 + (c_t / p_m) ** 2 * lam + (beta_t / (p_m**2)) ** 2 * (lam**2)
    f0_m = np.sqrt(w2) / (2.0 * np.pi)
    zeta_m = (g0_t + g2_t * lam) / np.sqrt(w2)

    out = np.zeros(7, dtype=np.float64)
    rc = lib.dmpsf_abi_fit_plate_disp(
        fx.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        fy.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        f0_m.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        zeta_m.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        fx.size,
        p_mm,
        out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    assert abs(out[0] - f0_t) / f0_t < 1e-4
    assert abs(out[1] - c_t) / c_t < 1e-4
    assert abs(out[2] - beta_t) / beta_t < 1e-4
    assert abs(out[3] - g0_t) / g0_t < 1e-4
    assert abs(out[4] - g2_t) / g2_t < 1e-4


def _make_phase1_bundle(cal_dir: Path) -> tuple[DmpsfAbiParams, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Create an exact synthetic Phase-1 bundle on disk for testing dmpsfvibfit end-to-end."""
    cal_dir.mkdir(parents=True, exist_ok=True)
    dmx, dmy = 12, 12
    nact = dmx * dmy
    np_wf = 72
    os_pa = 5
    camx, camy = 64, 64

    p = DmpsfAbiParams()
    p.dmx, p.dmy, p.np, p.os_per_act = dmx, dmy, np_wf, os_pa
    p.camx, p.camy, p.nlambda, p.if_model = camx, camy, 1, 0
    p.lambda_um, p.bw_frac, p.refl_factor, p.dm_sign = 1.65, 0.0, 2.0, -1.0
    p.s0_x, p.s0_y = 32.0, 32.0
    p.M = (ctypes.c_double * 4)(28.0, -8.0, 8.0, 28.0)
    p.rc_x, p.rc_y = 0.0, 0.0
    s_M = math.hypot(28.0, 8.0)
    p.eta0 = 1.0 / (s_M * os_pa)
    p.k_nl = 0.0
    p.sig_x = p.sig_y = 1.0 / math.sqrt(2.0 * math.log(1.0 / 0.18))
    p.theta, p.beta, p.k2, p.k4, p.sig_g = 0.0, 2.0, 0.04, 0.002, p.sig_x

    yy, xx = np.mgrid[0:np_wf, 0:np_wf] - 0.5 * (np_wf - 1)
    rr = np.hypot(xx, yy)
    pup = ((rr <= 24.0) & (rr >= 6.0)).astype(np.float64)
    opd0 = np.zeros((np_wf, np_wf), dtype=np.float64)
    gain = np.full(nact, 2.0, dtype=np.float64)
    mask = np.full((dmy, dmx), 0x03, dtype=np.uint8)

    meta = {
        "pass_id": 1, "dmx": dmx, "dmy": dmy, "camx": camx, "camy": camy,
        "np": np_wf, "os_per_act": os_pa, "lambda_um": 1.65, "bw_frac": 0.0,
        "nlambda": 1, "refl_factor": 2.0, "dm_sign": -1.0,
        "s0_x": p.s0_x, "s0_y": p.s0_y, "M": [28.0, -8.0, 8.0, 28.0],
        "rc_x": 0.0, "rc_y": 0.0, "eta0": p.eta0, "k_nl": 0.0,
        "if_model": 0, "if_sig_x": p.sig_x, "if_sig_y": p.sig_y, "if_theta": 0.0,
        "if_beta": 2.0, "if_k2": 0.04, "if_k4": 0.002, "if_sig_g": p.sig_g,
        "gamma_dc": 2.0, "plate_scale_px_per_cyc": s_M,
    }
    (cal_dir / "cal_meta.json").write_text(json.dumps(meta, indent=2))
    fits.writeto(cal_dir / "pup_amp.fits", pup.astype(np.float32), overwrite=True)
    fits.writeto(cal_dir / "ncpa_opd.fits", opd0.astype(np.float32), overwrite=True)
    g2 = np.stack([gain.reshape(dmy, dmx), (0.5 * gain).reshape(dmy, dmx)], axis=0).astype(np.float32)
    fits.writeto(cal_dir / "act_gain.fits", g2, overwrite=True)
    fits.writeto(cal_dir / "act_gain_err.fits", np.full((dmy, dmx), 0.01, dtype=np.float32), overwrite=True)
    fits.writeto(cal_dir / "act_mask.fits", mask, overwrite=True)
    return p, pup, opd0, gain, np.zeros(625, dtype=np.float64)


def _forward_psfs(lib, p, pup, opd0, gain, np_c, dm_cmds: np.ndarray, flux: float) -> np.ndarray:
    nfr = dm_cmds.shape[0]
    dm_f = np.ascontiguousarray(dm_cmds, dtype=np.float32)
    fluxes = np.full(nfr, flux, dtype=np.float64)
    out = np.zeros((nfr, p.camy, p.camx), dtype=np.float64)
    rc = lib.dmpsf_abi_forward_batch(
        ctypes.byref(p),
        pup.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        opd0.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        gain.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        np_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        dm_f.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        fluxes.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        nfr,
        out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    assert rc == 0
    return out


def test_dmpsfvibfit_synthetic_harm_incoherent_zoom_and_preshaper(tmp_path: Path):
    """End-to-end dmpsfvibfit test: coherent+incoherent sweeps, Pass 2 zoom merge, and compdmpreshaper."""
    lib = _load_strob_lib()
    cal_dir = tmp_path / "cal"
    p, pup, opd0, gain, np_c = _make_phase1_bundle(cal_dir)

    dmx, dmy = p.dmx, p.dmy
    ay, ax = np.mgrid[0:dmy, 0:dmx] - 0.5 * (dmx - 1)
    # 2 Fourier modes with distinct resonances (simulating dispersion)
    mode_specs = [
        (0.18, 0.00, 1250.0, 0.055, 220.0e-6),
        (0.30, 0.10, 1520.0, 0.065, 220.0e-6),
    ]
    nmodes = len(mode_specs)
    modes = np.zeros((nmodes, dmy, dmx), dtype=np.float32)
    biases = np.zeros((nmodes, dmy, dmx), dtype=np.float32)
    amp = 0.035
    flux = 8.0e4
    cam_bias = 100.0
    for m, (fx, fy, _, _, _) in enumerate(mode_specs):
        cv = np.cos(2.0 * np.pi * (fx * ax + fy * ay))
        modes[m] = cv.astype(np.float32)
        biases[m] = (2.0 * amp * cv).astype(np.float32)

    ref_psfs = _forward_psfs(lib, p, pup, opd0, gain, np_c, biases, flux) + cam_bias

    def _build_sweep(out_dir: Path, freq_lists: list[np.ndarray], texp_s: float, long_exp: bool):
        out_dir.mkdir(parents=True, exist_ok=True)
        z_re_l, z_im_l, dinc_l, meta_l = [], [], [], []
        cnodes = np.cos((2 * np.arange(8) + 1) * np.pi / 16.0)
        for m, (fx, fy, f0, zeta, tau) in enumerate(mode_specs):
            for f_hz in freq_lists[m]:
                u = f_hz / f0
                H_phys = np.exp(-1j * 2.0 * np.pi * f_hz * tau) / (1.0 - u**2 + 1j * 2.0 * zeta * u)
                H_obs = H_phys * np.sinc(f_hz * texp_s)
                # Generate exact nonlinear PSF at 8 phase points around oscillation cycle
                A_eff = amp * abs(H_phys)
                cmds = biases[m][None, :, :] + (A_eff * cnodes)[:, None, None] * modes[m][None, :, :]
                psfs = _forward_psfs(lib, p, pup, opd0, gain, np_c, cmds, flux) + cam_bias
                dI_inc = psfs.mean(axis=0) - ref_psfs[m]
                # Exact linear tangent projection for coherent (Z_re, Z_im)
                eps = 1e-3
                p_p = _forward_psfs(lib, p, pup, opd0, gain, np_c,
                                    (biases[m] + eps * modes[m])[None], flux)[0]
                p_m = _forward_psfs(lib, p, pup, opd0, gain, np_c,
                                    (biases[m] - eps * modes[m])[None], flux)[0]
                jac_m = (p_p - p_m) / (2.0 * eps)
                z_re = amp * H_obs.real * jac_m
                z_im = amp * H_obs.imag * jac_m

                z_re_l.append(z_re.astype(np.float32))
                z_im_l.append(z_im.astype(np.float32))
                dinc_l.append(dI_inc.astype(np.float32))
                coh_flag = 0.0 if long_exp else (1.0 if texp_s * f_hz < 0.45 else 0.0)
                meta_l.append([float(m), float(f_hz), 25.0, amp, fx, fy,
                               texp_s * 1e6, 100.0, 4000.0, coh_flag, 32.0, 100.0])

        fits.writeto(out_dir / "sweep_Z_re.fits", np.stack(z_re_l, axis=0), overwrite=True)
        fits.writeto(out_dir / "sweep_Z_im.fits", np.stack(z_im_l, axis=0), overwrite=True)
        fits.writeto(out_dir / "sweep_dI_inc.fits", np.stack(dinc_l, axis=0), overwrite=True)
        fits.writeto(out_dir / "sweep_ref_psf.fits", ref_psfs.astype(np.float32), overwrite=True)
        fits.writeto(out_dir / "sweep_inmodes.fits", modes, overwrite=True)
        fits.writeto(out_dir / "sweep_bias.fits", biases, overwrite=True)
        fits.writeto(out_dir / "sweep_meta.fits", np.array(meta_l, dtype=np.float64), overwrite=True)

    # Pass 1: coarse coherent sweep (texp = 200 us)
    sw1 = tmp_path / "sweep1"
    _build_sweep(sw1, [np.linspace(300, 2100, 14), np.linspace(300, 2100, 14)], 200e-6, False)
    vib_dir = tmp_path / "vib"

    script = f"""
set -euo pipefail
source /home/guyon/src/cacao-work/env.sh
source "$MILK_INSTALLDIR/share/milk/commands.d/dmpsf.bash"
dmpsf.vib_fit .caldir={cal_dir} .sweptdir={sw1} .outvibdir={vib_dir} .dm_hz=4000
"""
    res = subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stdout + res.stderr
    s1 = json.loads((vib_dir / "vib_summary.json").read_text())
    assert s1["pass_id"] == 1
    assert abs(s1["modes"][0]["f0_hz"] - 1250.0) / 1250.0 < 0.01
    assert abs(s1["modes"][1]["f0_hz"] - 1520.0) / 1520.0 < 0.01

    # Pass 2: zoomed refinement merged via .invibdir == .outvibdir
    sw2 = tmp_path / "sweep2"
    _build_sweep(sw2, [np.linspace(1100, 1400, 10), np.linspace(1350, 1700, 10)], 200e-6, False)
    script2 = f"""
set -euo pipefail
source /home/guyon/src/cacao-work/env.sh
source "$MILK_INSTALLDIR/share/milk/commands.d/dmpsf.bash"
dmpsf.vib_fit .caldir={cal_dir} .sweptdir={sw2} .invibdir={vib_dir} .outvibdir={vib_dir} .dm_hz=4000
"""
    res2 = subprocess.run(["bash", "-c", script2], capture_output=True, text=True, check=False)
    assert res2.returncode == 0, res2.stdout + res2.stderr
    s2 = json.loads((vib_dir / "vib_summary.json").read_text())
    assert s2["pass_id"] == 2
    assert (vib_dir / "history" / "pass_0001" / "vib_summary.json").exists()
    assert abs(s2["modes"][0]["f0_hz"] - 1250.0) / 1250.0 < 0.005
    assert abs(s2["modes"][0]["zeta"] - 0.055) / 0.055 < 0.03
    assert abs(s2["modes"][1]["f0_hz"] - 1520.0) / 1520.0 < 0.005

    # Verify exported resp3D.fits feeds directly into cacao-fpsexec-cacaocc-compdmpreshaper!
    kern_out = tmp_path / "preshaper.fits"
    ps_script = f"""
set -euo pipefail
source /home/guyon/src/cacao-work/env.sh
ln -snf "{vib_dir}" /tmp/dmpsf_ps_test_dir
trap 'rm -f /tmp/dmpsf_ps_test_dir /tmp/dmpsf_ps_test_k.fits' EXIT
cacao-fpsexec-cacaocc-compdmpreshaper --no-procinfo exec \\
    .resp3d=/tmp/dmpsf_ps_test_dir/resp3D.fits \\
    .inmodes=/tmp/dmpsf_ps_test_dir/inmodes.fits \\
    .outkernel=/tmp/dmpsf_ps_test_k.fits \\
    .mode=0 .n_taps=24 .tau_target_us=150 .texp_us=0 .deconv_exp=OFF
cp /tmp/dmpsf_ps_test_k.fits "{kern_out}"
"""
    res_ps = subprocess.run(["bash", "-c", ps_script], capture_output=True, text=True, check=False)
    assert res_ps.returncode == 0, res_ps.stdout + res_ps.stderr
    assert kern_out.exists()

    # Also test pure long-exposure incoherent speckle-excess mode (10 ms exposure!)
    sw_inc = tmp_path / "sweep_inc"
    _build_sweep(sw_inc, [np.linspace(400, 2000, 18), np.linspace(400, 2000, 18)], 10.0e-3, True)
    vib_inc = tmp_path / "vib_inc"
    script_inc = f"""
set -euo pipefail
source /home/guyon/src/cacao-work/env.sh
source "$MILK_INSTALLDIR/share/milk/commands.d/dmpsf.bash"
dmpsf.vib_fit .caldir={cal_dir} .sweptdir={sw_inc} .outvibdir={vib_inc} .dm_hz=4000
"""
    res_inc = subprocess.run(["bash", "-c", script_inc], capture_output=True, text=True, check=False)
    assert res_inc.returncode == 0, res_inc.stdout + res_inc.stderr
    s_inc = json.loads((vib_inc / "vib_summary.json").read_text())
    assert s_inc["modes"][0]["used_incoherent"] == 1
    assert abs(s_inc["modes"][0]["f0_hz"] - 1250.0) / 1250.0 < 0.01
    assert abs(s_inc["modes"][0]["zeta"] - 0.055) / 0.055 < 0.06


def test_dmpsfvibfit_mode2a_step_inversion(tmp_path: Path):
    """Mode 2A: dmpsfvibfit inverts a defocused raw PSF resp3D_psf.fits -> DM resp3D.fits + preshaper."""
    lib = _load_strob_lib()
    cal_dir = tmp_path / "cal"
    p, pup, opd0, gain, np_c = _make_phase1_bundle(cal_dir)

    dmx, dmy = p.dmx, p.dmy
    ay, ax = np.mgrid[0:dmy, 0:dmx] - 0.5 * (dmx - 1)
    r2 = ax**2 + ay**2
    bias_defoc = 0.025
    u_bias = (bias_defoc * (r2 - r2.mean())).astype(np.float32)

    # 2 low-order orthogonal DM modes
    modes = np.stack([
        (ax / np.max(np.abs(ax))).astype(np.float32),
        (ay / np.max(np.abs(ay))).astype(np.float32),
    ], axis=0)
    n_in = modes.shape[0]
    flux = 8.0e4
    ref_psf = _forward_psfs(lib, p, pup, opd0, gain, np_c, u_bias[None], flux)[0] + 100.0

    # Simulate exposure-integrated step response (f0=1350 Hz, zeta=0.05, tau=250 us, texp=500 us)
    dt = 125.0e-6
    texp = 500.0e-6
    n_t = 64
    q0 = 4
    f0_t, zeta_t, tau_t = 1350.0, 0.05, 250.0e-6
    w0 = 2.0 * np.pi * f0_t
    wd = w0 * math.sqrt(1.0 - zeta_t**2)
    amp = 0.02

    r3_psf = np.zeros((n_t, n_in, p.camy * p.camx), dtype=np.float32)
    for t in range(n_t):
        tk = (t - q0) * dt
        sub = np.linspace(tk - texp, tk, 40) - tau_t
        st_val = float(np.mean(np.where(
            sub > 0.0,
            1.0 - np.exp(-zeta_t * w0 * np.maximum(sub, 0.0)) *
            (np.cos(wd * np.maximum(sub, 0.0)) +
             (zeta_t / math.sqrt(1.0 - zeta_t**2)) * np.sin(wd * np.maximum(sub, 0.0))),
            0.0,
        )))
        for m in range(n_in):
            p_p = _forward_psfs(lib, p, pup, opd0, gain, np_c, (u_bias + amp * st_val * modes[m])[None], flux)[0]
            p_m = _forward_psfs(lib, p, pup, opd0, gain, np_c, (u_bias - amp * st_val * modes[m])[None], flux)[0]
            r3_psf[t, m, :] = ((p_p - p_m) / (2.0 * amp)).ravel().astype(np.float32)

    raw_path = tmp_path / "resp3D_psf.fits"
    hdu = fits.PrimaryHDU(r3_psf)
    hdu.header["DT_SEC"] = dt
    hdu.header["WFSDT"] = texp
    hdu.header["WFSFREQ"] = 1.0 / texp
    hdu.header["NBSUBFR"] = int(round(texp / dt))
    hdu.header["Q0_BIN"] = q0
    hdu.header["AMPL"] = amp
    hdu.writeto(raw_path, overwrite=True)

    inm_path = tmp_path / "inmodes.fits"
    bias_path = tmp_path / "bias.fits"
    ref_path = tmp_path / "refpsf.fits"
    fits.writeto(inm_path, modes, overwrite=True)
    fits.writeto(bias_path, u_bias, overwrite=True)
    fits.writeto(ref_path, ref_psf.astype(np.float32), overwrite=True)

    vib_dir = tmp_path / "vib_2a"
    kern_out = tmp_path / "preshaper_2a.fits"
    script = f"""
set -euo pipefail
source /home/guyon/src/cacao-work/env.sh
source "$MILK_INSTALLDIR/share/milk/commands.d/dmpsf.bash"
dmpsf.vib_fit \\
    .caldir={cal_dir} \\
    .inresp3d_psf={raw_path} \\
    .inmodes={inm_path} \\
    .biasfits={bias_path} \\
    .refpsf={ref_path} \\
    .outvibdir={vib_dir}
ln -snf "{vib_dir}" /tmp/dmpsf_ps2a_dir
trap 'rm -f /tmp/dmpsf_ps2a_dir /tmp/dmpsf_ps2a_k.fits' EXIT
cacao-fpsexec-cacaocc-compdmpreshaper --no-procinfo exec \\
    .resp3d=/tmp/dmpsf_ps2a_dir/resp3D.fits \\
    .inmodes=/tmp/dmpsf_ps2a_dir/inmodes.fits \\
    .outkernel=/tmp/dmpsf_ps2a_k.fits \\
    .mode=0 .n_taps=24 .tau_target_us=150
cp /tmp/dmpsf_ps2a_k.fits "{kern_out}"
"""
    res = subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stdout + res.stderr
    s = json.loads((vib_dir / "vib_summary.json").read_text())
    assert s["source_mode"] == "step_2A"
    assert abs(s["modes"][0]["f0_hz"] - f0_t) / f0_t < 0.015
    assert abs(s["modes"][0]["zeta"] - zeta_t) / zeta_t < 0.08
    assert abs(s["modes"][0]["tau_us"] - tau_t * 1e6) < 20.0
    assert kern_out.exists()
