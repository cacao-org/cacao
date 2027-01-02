# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later

"""End-to-end verification tests for generic Cal-FFT-GN C compute units:
  - cacao-fpsexec-pywfsfftcal (generic C11/LAPACKE/FFTW3 calibration processor)
  - cacao-fpsexec-pywfsfft    (real-time AVX-512 / portable FFTW3F reconstructor)
  - pyrwfs.fftcal / pyrwfs.fft_start Bash commands & CLI wrappers
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits

INST = Path(os.environ.get("MILK_INSTALLDIR", "/home/guyon/src/milk/_install/milk-1.03.00"))
BIN = INST / "bin"


def make_env(tmp_path: Path) -> dict[str, str]:
    shm = tmp_path / "shm"
    cache = tmp_path / "calc_cache"
    work = tmp_path / "work"
    shm.mkdir(exist_ok=True)
    cache.mkdir(exist_ok=True)
    work.mkdir(exist_ok=True)
    env = os.environ.copy()
    env["MILK_INSTALLDIR"] = str(INST)
    env["MILK_SHM_DIR"] = str(shm)
    env["MILK_PROC_DIR"] = str(shm)
    env["MILK_CALC_CACHE"] = str(cache)
    env["TMPDIR"] = str(tmp_path)
    env["PATH"] = f"{BIN}:{env.get('PATH', '')}"
    env["MILK_QUIET"] = "1"
    return env


def run_cmd(cmd: list[str], env: dict[str, str], cwd: Path, timeout: int = 120) -> subprocess.CompletedProcess:
    proc = subprocess.run(
        cmd,
        env=env,
        cwd=str(cwd),
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    if proc.returncode != 0:
        raise AssertionError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return proc


def pyr_1d_edge(u: np.ndarray, alpha: float) -> np.ndarray:
    au = np.abs(u)
    re = np.empty_like(u, dtype=np.float64)
    im = np.empty_like(u, dtype=np.float64)
    m = au >= 0.5
    sh = math.sin(0.5 * alpha) / (0.5 * alpha)
    re[m] = sh * np.cos(alpha * au[m])
    im[m] = -sh * np.sin(alpha * au[m])
    cu = np.cos(alpha * au[~m])
    re[~m] = (2.0 * cu * math.sin(0.5 * alpha)) / alpha
    im[~m] = -(2.0 * (1.0 - cu * math.cos(0.5 * alpha))) / alpha
    return re + 1j * im


def build_pyr_mask(n_fft: int, pup_sep: float, fstop_frac: float = 0.50) -> np.ndarray:
    iu = np.fft.fftfreq(n_fft) * float(n_fft)
    half = n_fft // 2
    alpha = math.pi * pup_sep
    w1 = ((np.abs(iu) <= fstop_frac * n_fft) & (iu != -half)).astype(np.float64)
    t1 = pyr_1d_edge(iu, alpha) * w1
    return np.outer(t1, t1)


def sim_pywfs_exact(pup: np.ndarray, phi: np.ndarray, n_fft: int, pup_sep: float, flux: float = 1e6) -> np.ndarray:
    n_wf = pup.shape[0]
    pad = (n_fft - n_wf) // 2
    M = build_pyr_mask(n_fft, pup_sep)
    E = np.zeros((n_fft, n_fft), dtype=np.complex128)
    E[pad : pad + n_wf, pad : pad + n_wf] = pup * np.exp(1j * phi)
    Ew = np.fft.ifft2(np.fft.fft2(E) * M)
    I = Ew.real**2 + Ew.imag**2
    I /= max(float(np.sum(I)), 1e-18)
    return (I * flux).astype(np.float32)


def make_fourier_dm_modes(nact: int, n_mode: int) -> np.ndarray:
    """Build smooth orthonormal 2D cosine/sine DM control modes [n_mode, nact, nact]."""
    yy, xx = np.indices((nact, nact), dtype=np.float64)
    u = (xx - 0.5 * (nact - 1)) / (0.5 * nact)
    v = (yy - 0.5 * (nact - 1)) / (0.5 * nact)
    modes = []
    freqs = []
    for ky in range(-4, 5):
        for kx in range(-4, 5):
            if kx == 0 and ky == 0:
                continue
            if ky < 0 or (ky == 0 and kx < 0):
                continue
            freqs.append((kx * kx + ky * ky, kx, ky))
    freqs.sort()
    for _, kx, ky in freqs:
        ang = math.pi * (kx * u + ky * v)
        modes.append(np.cos(ang))
        if len(modes) >= n_mode:
            break
        modes.append(np.sin(ang))
        if len(modes) >= n_mode:
            break
    cube = np.asarray(modes[:n_mode], dtype=np.float64)
    # Gram-Schmidt orthonormalize in actuator space
    flat = cube.reshape(n_mode, -1)
    q, _ = np.linalg.qr(flat.T)
    return (q.T.reshape(n_mode, nact, nact) * 0.25).astype(np.float32)


def run_fft_recon_single_frame(
    env: dict[str, str],
    work: Path,
    caldir: Path,
    frames: list[np.ndarray],
    fps_name: str = "pywfsfft_t",
    extra_args: str = "",
) -> tuple[np.ndarray, np.ndarray]:
    """Feed one or more WFS frames into cacao-fpsexec-pywfsfft via MILK SHM and return outputs."""
    in_fits = work / f"{fps_name}_in.fits"
    out_coeff_fits = work / f"{fps_name}_coeff.fits"
    out_phi_fits = work / f"{fps_name}_phi.fits"
    fits.writeto(in_fits, frames[0].astype(np.float32), overwrite=True)

    # Use short relative paths (MILK FPS string limit is 63 chars; cwd=work)
    cal_rel = caldir.name if caldir.parent == work else str(caldir)
    init_cmd = (
        f"iofits.loadfits {in_fits.name} @S:test_wfs0 1; "
        f"cacao-fpsexec-pywfsfft -n {fps_name} fpsinit "
        f".inwfs=test_wfs0 .outcoeff=test_coeff .outphi=test_phi "
        f".caldir={cal_rel} .nthreads=2 .base_cpu=-2 .hotstart_mode=0 "
        f".pub_phi=ON .use_alpha=OFF {extra_args}; "
        f"milk-fps-set -q {fps_name}.procinfo.loopcntMax={len(frames)} "
        f"{fps_name}.procinfo.triggermode=0"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
    run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", fps_name, "run"], env, work)
    save_cmd = (
        f"iofits.saveFITS test_coeff {out_coeff_fits.name}; "
        f"iofits.saveFITS test_phi {out_phi_fits.name}; "
        f"milk-fps-rm -f -q --ignore-missing {fps_name}; "
        f"milk-stream-rm -q --ignore-missing test_wfs0 test_coeff test_phi"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)
    return (
        np.asarray(fits.getdata(out_coeff_fits), dtype=np.float64).ravel(),
        np.asarray(fits.getdata(out_phi_fits), dtype=np.float64),
    )


def test_generic_unsegmented_circular_no_pupil_camera(tmp_path: Path):
    """Generic circular PyWFS (N=96, AVX-512 path) with NO inpup & NO explicit pup_sep."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 32
    pup_sep_true = 0.52
    lam_um = 0.85

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    rr = np.hypot(xx - 0.5 * (n_wf - 1), yy - 0.5 * (n_wf - 1))
    pup_true = ((rr <= 0.44 * n_wf) & (rr >= 0.12 * n_wf)).astype(np.float64)

    wfsref = sim_pywfs_exact(pup_true, np.zeros((n_wf, n_wf)), n_fft, pup_sep_true, flux=1e6)
    cm_dm = make_fourier_dm_modes(nact, n_mode)

    wfsref_p = work / "wfsref.fits"
    cmdm_p = work / "CMmodesDM.fits"
    caldir = work / "cal_circ96"
    fits.writeto(wfsref_p, wfsref, overwrite=True)
    fits.writeto(cmdm_p, cm_dm, overwrite=True)

    # Calibrate WITHOUT inpup and WITHOUT pup_sep (fully auto-detected from wfsref!)
    run_cmd(
        [
            str(BIN / "cacao-fpsexec-pywfsfftcal"),
            "-n",
            "fftcal_circ",
            "exec",
            ".inwfsref=wfsref.fits",
            ".indmmodes=CMmodesDM.fits",
            ".outcaldir=cal_circ96",
            f".lambda_um={lam_um}",
            ".pup_sep=0.0",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=OFF",
        ],
        env,
        work,
    )

    meta = json.loads((caldir / "cal_meta.json").read_text())
    assert meta["n_fft_f"] == n_fft
    assert meta["n_fft_c"] == n_fft // 2
    assert meta["n_islands"] == 1
    assert abs(meta["pup_sep_x"] - pup_sep_true) < 0.02
    assert abs(meta["pup_sep_y"] - pup_sep_true) < 0.02
    assert meta["corr_flat_f"] > 0.99

    # Synthesize an aberrated wavefront from the calibrated DM modal basis m2p
    m2p = np.asarray(fits.getdata(caldir / "m2p.fits"), dtype=np.float64)
    mask_f = np.asarray(fits.getdata(caldir / "pup_mask_f.fits"), dtype=np.uint8)
    rng = np.random.default_rng(42)
    c_true = rng.normal(0.0, 0.06, size=n_mode)
    phi_vec = c_true @ m2p
    phi_vec -= np.mean(phi_vec)
    # Rescale to ~0.75 rad RMS (solidly nonlinear regime for unmodulated PyWFS!)
    scale = 0.75 / float(np.std(phi_vec))
    c_true *= scale
    phi_vec *= scale

    phi_2d = np.zeros((n_wf, n_wf), dtype=np.float64)
    phi_2d.ravel()[np.flatnonzero((mask_f & 1) > 0)] = phi_vec
    wfs_ab = sim_pywfs_exact(pup_true, phi_2d, n_fft, pup_sep_true, flux=1e6)

    c_rec, phi_rec = run_fft_recon_single_frame(env, work, caldir, [wfs_ab], fps_name="fft_circ")
    assert c_rec.shape == (n_mode,)
    corr_c = float(np.corrcoef(c_true, c_rec)[0, 1])
    act = (pup_true > 0.5) & ((mask_f & 1) > 0)
    err_rms = float(np.std(phi_rec[act] - phi_2d[act]))
    assert corr_c > 0.97, f"Expected modal corr > 0.97, got {corr_c:.4f}"
    assert err_rms < 0.14, f"Expected phase err < 0.14 rad, got {err_rms:.4f}"

    # Verify FP16 (default .gemv_prec=1) and BF16 (.gemv_prec=2) vs FP32 (.gemv_prec=0) parity
    # (Under default reg_mode=1, R_null uses FP16 B_f16 when gemv_prec=1, giving ~2e-4 phase tol.)
    c_fp32, phi_fp32 = run_fft_recon_single_frame(
        env, work, caldir, [wfs_ab], fps_name="fft_circ_f32", extra_args=".gemv_prec=0"
    )
    assert np.allclose(phi_rec, phi_fp32, atol=1e-3), (
        "Phase must closely match for FP16 vs FP32"
    )
    corr_f16 = float(np.corrcoef(c_rec, c_fp32)[0, 1])
    rel_f16 = float(np.linalg.norm(c_rec - c_fp32) / max(np.linalg.norm(c_fp32), 1e-12))
    assert corr_f16 > 0.99999, f"FP16 vs FP32 modal corr too low: {corr_f16:.7f}"
    assert rel_f16 < 1e-3, f"FP16 vs FP32 rel RMS diff too high: {rel_f16:.4e}"

    c_bf16, _ = run_fft_recon_single_frame(
        env, work, caldir, [wfs_ab], fps_name="fft_circ_bf16", extra_args=".gemv_prec=2"
    )
    corr_bf16 = float(np.corrcoef(c_bf16, c_fp32)[0, 1])
    assert corr_bf16 > 0.9995, f"BF16 vs FP32 modal corr too low: {corr_bf16:.6f}"


def test_generic_n192_3island_avx512_4stage(tmp_path: Path):
    """4-stage AVX-512 grid size N=192 + generic 3-arm spider pupil via cacao-pyrwfs-fftcal."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 192, 96, 20, 36
    pup_sep = 0.50
    lam_um = 1.00

    # Generic 3-arm (120-deg) spider pupil (proves zero Subaru 4-quadrant hardcoding!)
    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    dy = yy - 0.5 * (n_wf - 1)
    dx = xx - 0.5 * (n_wf - 1)
    rr = np.hypot(dx, dy)
    ang = np.arctan2(dy, dx)
    pup = ((rr <= 0.45 * n_wf) & (rr >= 0.14 * n_wf)).astype(np.float64)
    for th in (0.0, 2.0 * math.pi / 3.0, -2.0 * math.pi / 3.0):
        # Half-ray spider of width 2.2 px from center outward
        proj = dx * math.cos(th) + dy * math.sin(th)
        perp = np.abs(-dx * math.sin(th) + dy * math.cos(th))
        pup[(proj >= 0.0) & (perp <= 2.2)] = 0.0

    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=2e6)
    cm_dm = make_fourier_dm_modes(nact, n_mode)

    wfsref_p = work / "wfsref192.fits"
    cmdm_p = work / "CMmodesDM192.fits"
    pup_p = work / "pup96.fits"
    caldir = work / "cal_192_3isl"
    fits.writeto(wfsref_p, wfsref, overwrite=True)
    fits.writeto(cmdm_p, cm_dm, overwrite=True)
    fits.writeto(pup_p, pup.astype(np.float32), overwrite=True)

    # Run via the generic CLI wrapper cacao-pyrwfs-fftcal
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={wfsref_p}",
            f".dmmodes={cmdm_p}",
            f".outcaldir={caldir}",
            f".pup={pup_p}",
            f".lambda_um={lam_um}",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.92",
            ".if_coupling=0.15",
            ".gain_cal=0",
        ],
        env,
        work,
    )

    meta = json.loads((caldir / "cal_meta.json").read_text())
    assert meta["n_fft_f"] == 192
    assert meta["n_fft_c"] == 96
    assert meta["n_islands"] == 3, f"Expected 3 BFS islands, got {meta['n_islands']}"
    assert meta["corr_flat_f"] > 0.999

    # Verify coarse mask inherited exact 3 island IDs {1, 2, 3}
    mask_f = np.asarray(fits.getdata(caldir / "pup_mask_f.fits"), dtype=np.uint8)
    mask_c = np.asarray(fits.getdata(caldir / "pup_mask_c.fits"), dtype=np.uint8)
    assert set(np.unique((mask_f[(mask_f & 1) > 0] >> 2) & 7)) == {1, 2, 3}
    assert set(np.unique((mask_c[(mask_c & 1) > 0] >> 2) & 7)) == {1, 2, 3}

    # Test nonlinear phase + 1.2 rad petal jump on island 1 through portable FFTW3F backend (N=192)
    m2p = np.asarray(fits.getdata(caldir / "m2p.fits"), dtype=np.float64)
    rng = np.random.default_rng(123)
    c_true = rng.normal(0.0, 0.04, size=n_mode)
    phi_vec = c_true @ m2p
    phi_vec = phi_vec * (0.6 / float(np.std(phi_vec)))
    act_idx = np.flatnonzero((mask_f & 1) > 0)
    phi_2d = np.zeros((n_wf, n_wf), dtype=np.float64)
    phi_2d.ravel()[act_idx] = phi_vec
    isl1 = ((mask_f >> 2) & 7) == 1
    phi_2d[isl1] += 1.2
    phi_2d[pup > 0.5] -= np.mean(phi_2d[pup > 0.5])

    wfs_ab = sim_pywfs_exact(pup, phi_2d, n_fft, pup_sep, flux=2e6)
    _, phi_rec = run_fft_recon_single_frame(env, work, caldir, [wfs_ab], fps_name="fft_192")

    act = pup > 0.5
    phi_rec_z = phi_rec[act] - np.mean(phi_rec[act])
    phi_tru_z = phi_2d[act] - np.mean(phi_2d[act])
    corr_phi = float(np.corrcoef(phi_tru_z, phi_rec_z)[0, 1])
    err_rms = float(np.std(phi_rec_z - phi_tru_z))
    assert corr_phi > 0.985, f"Expected N=192 AVX-512 phase corr > 0.985, got {corr_phi:.4f}"
    assert err_rms < 0.12, f"Expected N=192 AVX-512 phase err < 0.12 rad, got {err_rms:.4f}"


def test_generic_arbitrary_n100_fftw3f_fallback(tmp_path: Path):
    """Non-AVX-512 arbitrary even grid N=100 exercising portable FFTW3F backend end-to-end."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 100, 50, 14, 24
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    rr = np.hypot(xx - 0.5 * (n_wf - 1), yy - 0.5 * (n_wf - 1))
    pup = ((rr <= 0.44 * n_wf) & (rr >= 0.12 * n_wf)).astype(np.float64)

    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=1e6)
    cm_dm = make_fourier_dm_modes(nact, n_mode)

    wfsref_p = work / "wfsref100.fits"
    cmdm_p = work / "CMmodesDM100.fits"
    pup_p = work / "pup50.fits"
    caldir = work / "cal_100_fftw"
    fits.writeto(wfsref_p, wfsref, overwrite=True)
    fits.writeto(cmdm_p, cm_dm, overwrite=True)
    fits.writeto(pup_p, pup.astype(np.float32), overwrite=True)

    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={wfsref_p}",
            f".dmmodes={cmdm_p}",
            f".outcaldir={caldir}",
            f".pup={pup_p}",
            ".lambda_um=0.85",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=0",
        ],
        env,
        work,
    )

    meta = json.loads((caldir / "cal_meta.json").read_text())
    assert meta["n_fft_f"] == 100
    assert meta["n_fft_c"] == 50
    assert meta["corr_flat_f"] > 0.999

    m2p = np.asarray(fits.getdata(caldir / "m2p.fits"), dtype=np.float64)
    mask_f = np.asarray(fits.getdata(caldir / "pup_mask_f.fits"), dtype=np.uint8)
    rng = np.random.default_rng(77)
    c_true = rng.normal(0.0, 0.05, size=n_mode)
    phi_vec = c_true @ m2p
    phi_vec -= np.mean(phi_vec)
    scale = 0.70 / float(np.std(phi_vec))
    c_true *= scale
    phi_vec *= scale
    phi_2d = np.zeros((n_wf, n_wf), dtype=np.float64)
    phi_2d.ravel()[np.flatnonzero((mask_f & 1) > 0)] = phi_vec

    wfs_ab = sim_pywfs_exact(pup, phi_2d, n_fft, pup_sep, flux=1e6)
    c_rec, phi_rec = run_fft_recon_single_frame(env, work, caldir, [wfs_ab], fps_name="fft_100")
    corr_c = float(np.corrcoef(c_true, c_rec)[0, 1])
    act = (pup > 0.5) & ((mask_f & 1) > 0)
    err_rms = float(np.std(phi_rec[act] - phi_2d[act]))
    assert corr_c > 0.97, f"Expected N=100 FFTW3F modal corr > 0.97, got {corr_c:.4f}"
    assert err_rms < 0.14, f"Expected N=100 FFTW3F phase err < 0.14 rad, got {err_rms:.4f}"


def test_parity_vs_ao3k_scexao_python_calibrator(tmp_path: Path):
    """Compare cacao-fpsexec-pywfsfftcal against calib_pywfs_fft.py on real AO3k/SCExAO data."""
    cw = Path("/home/guyon/src/cacao-work")
    rm_s1 = cw / "_work/ao3k_scexao_rm/stage1"
    rm_s2 = cw / "_work/ao3k_scexao_rm/stage2"
    bench = cw / "benches/ao3k_scexao/ao3k_scexao.bench"
    pup_p = cw / "_work/ao3k_scexao_2stage_fourier/csim_pup.fits"
    py_src = cw / "benches/ao3k_scexao/calib_pywfs_fft.py"
    if not (rm_s1.is_dir() and rm_s2.is_dir() and bench.is_file() and pup_p.is_file() and py_src.is_file()):
        pytest.skip("Real AO3k/SCExAO calibration artifacts or legacy Python calibrator not present")

    sys.path.insert(0, str(cw / "benches/ao3k_scexao"))
    import calib_pywfs_fft as pycal

    env = make_env(tmp_path)
    work = tmp_path / "work"

    # Stage 1: AO3k (160x160, continuous-facesheet biharmonic plate DM, 4-island Subaru pupil)
    py_dir1 = work / "py_stg1"
    c_dir1 = work / "c_stg1"
    m_py1 = pycal.calibrate_stage(1, bench, pup_p, rm_s1, py_dir1)
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={rm_s1 / 'wfsref_full.fits'}",
            f".dmmodes={rm_s1 / 'CMmodesDM.fits'}",
            f".outcaldir={c_dir1}",
            f".pup={pup_p}",
            f".wfsmask={rm_s1 / 'wfsmask.fits'}",
            f".cmwfs={rm_s1 / 'CMmodesWFS.fits'}",
            f".lambda_um={m_py1['lambda_um']}",
            f".pup_sep={m_py1['pup_sep']}",
            f".fstop_frac={m_py1['fstop_frac']}",
            f".dm_diam={m_py1['dm_diam']}",
            f".if_coupling={m_py1['if_coupling']}",
            f".plate_k2={m_py1['plate_k2']}",
            f".plate_k4={m_py1['plate_k4']}",
        ],
        env,
        work,
    )
    m_c1 = json.loads((c_dir1 / "cal_meta.json").read_text())
    assert m_c1["n_islands"] == 4
    assert m_c1["n_pup_f"] == m_py1["n_pup_f"]
    assert abs(m_c1["corr_flat_f"] - m_py1["corr_flat_f"]) < 1e-4
    assert abs(m_c1["gain_cal_med"] - m_py1["gain_cal_med"]) < 0.005

    p2m_py = np.asarray(fits.getdata(py_dir1 / "p2m.fits"), dtype=np.float64)
    p2m_c = np.asarray(fits.getdata(c_dir1 / "p2m.fits"), dtype=np.float64)
    m2p_py = np.asarray(fits.getdata(py_dir1 / "m2p.fits"), dtype=np.float64)
    m2p_c = np.asarray(fits.getdata(c_dir1 / "m2p.fits"), dtype=np.float64)
    assert p2m_c.shape == p2m_py.shape
    assert float(np.corrcoef(p2m_c.ravel(), p2m_py.ravel())[0, 1]) > 0.9999
    assert float(np.corrcoef(m2p_c.ravel(), m2p_py.ravel())[0, 1]) > 0.9999

    # Stage 2: SCExAO (120x120, MEMS Gaussian DM, 4-island Subaru pupil)
    py_dir2 = work / "py_stg2"
    c_dir2 = work / "c_stg2"
    m_py2 = pycal.calibrate_stage(2, bench, pup_p, rm_s2, py_dir2)
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={rm_s2 / 'wfsref_full.fits'}",
            f".dmmodes={rm_s2 / 'CMmodesDM.fits'}",
            f".outcaldir={c_dir2}",
            f".pup={pup_p}",
            f".wfsmask={rm_s2 / 'wfsmask.fits'}",
            f".cmwfs={rm_s2 / 'CMmodesWFS.fits'}",
            f".lambda_um={m_py2['lambda_um']}",
            f".pup_sep={m_py2['pup_sep']}",
            f".fstop_frac={m_py2['fstop_frac']}",
            f".dm_diam={m_py2['dm_diam']}",
            f".if_coupling={m_py2['if_coupling']}",
            ".plate_k2=0.0",
            ".plate_k4=0.0",
        ],
        env,
        work,
    )
    m_c2 = json.loads((c_dir2 / "cal_meta.json").read_text())
    assert m_c2["n_islands"] == 4
    assert m_c2["n_pup_f"] == m_py2["n_pup_f"]
    assert abs(m_c2["corr_flat_f"] - m_py2["corr_flat_f"]) < 1e-4
    p2m_py2 = np.asarray(fits.getdata(py_dir2 / "p2m.fits"), dtype=np.float64)
    p2m_c2 = np.asarray(fits.getdata(c_dir2 / "p2m.fits"), dtype=np.float64)
    assert float(np.corrcoef(p2m_c2.ravel(), p2m_py2.ravel())[0, 1]) > 0.9999


def test_joint_amplitude_scintillation_output_and_phase_gain(tmp_path: Path):
    """Joint (phase, beam amplitude) solver writes .outamp=A0*exp(chi) and improves phase & PSF."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 32
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    u = (xx - 0.5 * (n_wf - 1)) / (0.5 * n_wf)
    v = (yy - 0.5 * (n_wf - 1)) / (0.5 * n_wf)
    rr = np.hypot(u, v)
    pup0 = ((rr <= 0.88) & (rr >= 0.24)).astype(np.float64)

    wfsref = sim_pywfs_exact(pup0, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=5e5)
    cm_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "wfsref_sc.fits", wfsref, overwrite=True)
    fits.writeto(work / "CMmodesDM_sc.fits", cm_dm, overwrite=True)
    fits.writeto(work / "pup_sc.fits", pup0.astype(np.float32), overwrite=True)

    caldir = work / "cal_scint96"
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={work / 'wfsref_sc.fits'}",
            f".dmmodes={work / 'CMmodesDM_sc.fits'}",
            f".outcaldir={caldir}",
            f".pup={work / 'pup_sc.fits'}",
            ".lambda_um=0.80",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=0",
        ],
        env,
        work,
    )

    # Smooth Fresnel-like scintillation (40% intensity RMS -> chi_rms=0.20) + 0.35 rad phase
    act = pup0 > 0.5
    phi_true = 0.28 * np.cos(2.3 * u + 1.4 * v) + 0.22 * np.sin(3.1 * u - 2.0 * v) + 0.18 * (u**2 - v**2)
    phi_true = np.where(act, phi_true - np.mean(phi_true[act]), 0.0)
    phi_true *= 0.35 / float(np.std(phi_true[act]))

    chi_true = 0.25 * np.cos(4.2 * u + 2.5 * v) + 0.20 * np.sin(3.5 * u - 4.1 * v) - 0.15 * np.cos(5.0 * v)
    chi_true = np.where(act, chi_true - np.mean(chi_true[act]), 0.0)
    chi_true *= 0.22 / float(np.std(chi_true[act]))
    e_ratio = float(np.sum((pup0[act] ** 2) * np.exp(2.0 * chi_true[act])) / np.sum(pup0[act] ** 2))
    chi_true = np.where(act, chi_true - 0.5 * math.log(e_ratio), 0.0)
    amp_true = pup0 * np.exp(chi_true)

    wfs_sc = sim_pywfs_exact(amp_true, phi_true, n_fft, pup_sep, flux=5e5)
    fits.writeto(work / "wfs_sc_in.fits", wfs_sc, overwrite=True)

    # (A) Phase-only solve (3 frames RTI warmup via hotstart_mode=1)
    def run_mode(tag: str, solve_amp: str, n_frames: int = 3) -> tuple[np.ndarray, np.ndarray]:
        init_cmd = (
            f"iofits.loadfits wfs_sc_in.fits @S:sc_wfs 1; "
            f"cacao-fpsexec-pywfsfft -n {tag} fpsinit "
            f".inwfs=sc_wfs .outcoeff=sc_c .outphi=sc_phi .outamp=sc_amp "
            f".caldir={caldir.name} .nthreads=2 .base_cpu=-2 .hotstart_mode=1 "
            f".n_gn_f_cold=3 .n_cg_f_cold=4 .n_gn_rti=1 .n_cg_rti=3 "
            f".solve_amp={solve_amp} .pub_phi=ON .pub_amp=ON .use_alpha=OFF "
            f".lam_lap_amp=25.0 .lam_l2_amp=6.0; "
            f"milk-fps-set -q {tag}.procinfo.loopcntMax={n_frames} {tag}.procinfo.triggermode=0"
        )
        run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
        run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", tag, "run"], env, work)
        save_cmd = (
            f"iofits.saveFITS sc_phi {tag}_phi.fits; "
            f"iofits.saveFITS sc_amp {tag}_amp.fits; "
            f"milk-fps-rm -f -q --ignore-missing {tag}; "
            f"milk-stream-rm -q --ignore-missing sc_wfs sc_c sc_phi sc_amp"
        )
        run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)
        return (
            np.asarray(fits.getdata(work / f"{tag}_phi.fits"), dtype=np.float64),
            np.asarray(fits.getdata(work / f"{tag}_amp.fits"), dtype=np.float64),
        )

    phi_po, amp_po = run_mode("sc_po", "OFF")
    phi_jt, amp_jt = run_mode("sc_jt", "ON")

    # When solve_amp=OFF, outamp matches nominal pup_amp_f; when ON, outamp recovers scintillation
    pup_nom = np.asarray(fits.getdata(caldir / "pup_amp_f.fits"), dtype=np.float64)
    assert np.allclose(amp_po, pup_nom, atol=1e-6)
    assert amp_jt.shape == (n_wf, n_wf)
    assert np.allclose(amp_jt[~act], 0.0, atol=1e-6)
    # Exact total beam power conservation sum(A^2) == sum(A0^2)
    pow_rel = abs(float(np.sum(amp_jt**2) - np.sum(pup_nom**2))) / float(np.sum(pup_nom**2))
    assert pow_rel < 1e-3, f"Beam power conservation violated: {pow_rel:.3e}"

    # Amplitude scintillation correlation
    corr_amp = float(np.corrcoef((amp_jt - pup_nom)[act], (amp_true - pup0)[act])[0, 1])
    assert corr_amp > 0.90, f"Expected beam amplitude corr > 0.90, got {corr_amp:.4f}"

    # Joint amplitude improves phase reconstruction under scintillation
    err_po = float(np.std((phi_po - phi_true)[act]))
    err_jt = float(np.std((phi_jt - phi_true)[act]))
    assert err_jt < 0.75 * err_po, f"Expected joint phase err < 0.75*phase-only ({err_jt:.4f} vs {err_po:.4f})"

    # Joint complex field E = A*exp(i*phi) dramatically improves reconstructed PSF accuracy
    def psf_of(a: np.ndarray, ph: np.ndarray) -> np.ndarray:
        pad = (n_fft - n_wf) // 2
        E = np.zeros((n_fft, n_fft), dtype=np.complex128)
        E[pad : pad + n_wf, pad : pad + n_wf] = a * np.exp(1j * ph)
        F = np.fft.fft2(E)
        return F.real**2 + F.imag**2

    psf_t = psf_of(amp_true, phi_true)
    psf_po_err = float(np.linalg.norm(psf_of(pup_nom, phi_po) - psf_t) / np.linalg.norm(psf_t))
    psf_jt_err = float(np.linalg.norm(psf_of(amp_jt, phi_jt) - psf_t) / np.linalg.norm(psf_t))
    assert psf_jt_err < 0.5 * psf_po_err, (
        f"Expected joint PSF err < 0.5*phase-only ({psf_jt_err:.4f} vs {psf_po_err:.4f})"
    )


def test_fisher_calibration_and_live_streams(tmp_path: Path):
    """Verify flat-WF Fisher calibration + static/live-coarse/live-fine Fisher streams vs FD."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode, n_blk = 96, 48, 16, 48, 32
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    rr = np.hypot(xx - c, yy - c)
    pup = (
        (rr <= 0.44 * n_wf)
        & (rr >= 0.12 * n_wf)
        & (np.abs(xx - c) >= 1.1)
        & (np.abs(yy - c) >= 1.1)
    ).astype(np.float64)

    flux = 1e6
    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=flux)
    cm_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "wfsref_f.fits", wfsref, overwrite=True)
    fits.writeto(work / "cmdm_f.fits", cm_dm, overwrite=True)
    fits.writeto(work / "pup_f.fits", pup.astype(np.float32), overwrite=True)

    caldir = work / "cal_fish96"
    run_cmd(
        [
            str(BIN / "cacao-fpsexec-pywfsfftcal"),
            "-n",
            "fftcal_fish",
            "exec",
            ".inwfsref=wfsref_f.fits",
            ".indmmodes=cmdm_f.fits",
            ".inpup=pup_f.fits",
            ".outcaldir=cal_fish96",
            ".lambda_um=0.80",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=OFF",
            f".sens_blk_nmode={n_blk}",
        ],
        env,
        work,
    )

    meta = json.loads((caldir / "cal_meta.json").read_text())
    fm = np.asarray(fits.getdata(caldir / "mode_fish_m.fits"), dtype=np.float64).ravel()
    fblk_cal = np.asarray(fits.getdata(caldir / "mode_fish_blk.fits"), dtype=np.float64)
    assert meta["n_fish_blk"] == n_blk
    assert fm.shape == (n_mode,)
    assert fblk_cal.shape == (n_blk, n_blk)
    assert np.allclose(fblk_cal, fblk_cal.T, atol=1e-7)
    assert float(np.linalg.eigvalsh(fblk_cal)[0]) > 0.0
    assert np.allclose(np.diag(fblk_cal), fm[:n_blk], rtol=1e-5)

    def fd_fisher(cdir: Path, phi_2d: np.ndarray, flx: float, ron_e: float, nb: int) -> np.ndarray:
        p0 = np.asarray(fits.getdata(cdir / "pup_amp_f.fits"), dtype=np.float64)
        msk = np.asarray(fits.getdata(cdir / "pup_mask_f.fits"), dtype=np.uint8)
        mr = np.asarray(fits.getdata(cdir / "mfoc_re_f.fits"), dtype=np.float64)
        mi = np.asarray(fits.getdata(cdir / "mfoc_im_f.fits"), dtype=np.float64)
        pg = np.asarray(fits.getdata(cdir / "pg_f.fits"), dtype=np.float64)
        m2p = np.asarray(fits.getdata(cdir / "m2p.fits"), dtype=np.float64)
        mfoc = mr + 1j * mi
        nf = mfoc.shape[0]
        nw = p0.shape[0]
        pad = (nf - nw) // 2
        ayx = np.flatnonzero((msk.ravel() & 1) != 0)

        def fwd(ph_p: np.ndarray) -> np.ndarray:
            e = np.zeros((nf, nf), dtype=np.complex128)
            es = np.zeros(nw * nw, dtype=np.complex128)
            es[ayx] = p0.ravel()[ayx] * np.exp(1j * ph_p)
            e[pad : pad + nw, pad : pad + nw] = es.reshape(nw, nw)
            ew = np.fft.ifft2(np.fft.fft2(e) * mfoc)
            return flx * pg * (ew.real**2 + ew.imag**2)

        ph0 = phi_2d.ravel()[ayx]
        i0 = fwd(ph0)
        ws = np.sqrt(1.0 / (np.maximum(i0, 0.25) + ron_e * ron_e)).ravel()
        eps = 1e-4
        jmat = np.zeros((nb, nf * nf), dtype=np.float64)
        for m in range(nb):
            di = (fwd(ph0 + eps * m2p[m]) - fwd(ph0 - eps * m2p[m])) / (2.0 * eps)
            jmat[m] = di.ravel() * ws
        return jmat @ jmat.T

    def run_fish(tag: str, cdir: Path, frame: np.ndarray, nfr: int, extra: str):
        in_f = work / f"{tag}_in.fits"
        fits.writeto(in_f, frame.astype(np.float32), overwrite=True)
        init_cmd = (
            f"iofits.loadfits {in_f.name} @S:tf_wfs 1; "
            f"cacao-fpsexec-pywfsfft -n {tag} fpsinit "
            f".inwfs=tf_wfs .outcoeff=tf_c .outphi=tf_phi .outrecgain=tf_rg "
            f".outsensdiag=tf_fd .outsensblk=tf_fb .caldir={cdir.name} "
            f".nthreads=2 .base_cpu=-2 .sens_base_cpu=-2 .hotstart_mode=0 "
            f".pub_phi=ON .use_alpha=OFF {extra}; "
            f"milk-fps-set -q {tag}.procinfo.loopcntMax={nfr} {tag}.procinfo.triggermode=0"
        )
        run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
        run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", tag, "run"], env, work)
        save_cmd = (
            f"iofits.saveFITS tf_phi {tag}_phi.fits; "
            f"iofits.saveFITS tf_rg {tag}_rg.fits; "
            f"iofits.saveFITS tf_fd {tag}_fd.fits; "
            f"iofits.saveFITS tf_fb {tag}_fb.fits; "
            f"milk-fps-rm -f -q --ignore-missing {tag}; "
            f"milk-stream-rm -q --ignore-missing tf_wfs tf_c tf_phi tf_rg tf_fd tf_fb"
        )
        run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)
        return (
            np.asarray(fits.getdata(work / f"{tag}_phi.fits"), dtype=np.float64),
            np.asarray(fits.getdata(work / f"{tag}_rg.fits"), dtype=np.float64).ravel(),
            np.asarray(fits.getdata(work / f"{tag}_fd.fits"), dtype=np.float64).ravel(),
            np.asarray(fits.getdata(work / f"{tag}_fb.fits"), dtype=np.float64),
        )

    # 1. Flat WF (conditional mode): static (mode=0), live coarse (mode=1), live fine (mode=2) vs FD
    f_fd_flat = fd_fisher(caldir, np.zeros((n_wf, n_wf)), flux, 0.5, n_blk)
    _, _, _, fb_m0 = run_fish(
        "fm0", caldir, wfsref, 1, f".ron_e=0.5 .sens_mode=0 .sens_marginal=OFF .sens_nmode={n_blk}"
    )
    _, _, _, fb_m1 = run_fish(
        "fm1",
        caldir,
        wfsref,
        2,
        f".ron_e=0.5 .sens_mode=1 .sens_marginal=OFF .sens_nmode={n_blk} .sens_nthreads=2 .sens_nprobe=8",
    )
    _, _, _, fb_m2 = run_fish(
        "fm2",
        caldir,
        wfsref,
        2,
        f".ron_e=0.5 .sens_mode=2 .sens_marginal=OFF .sens_nmode={n_blk} .sens_nthreads=2 .sens_nprobe=8",
    )
    assert np.linalg.norm(fb_m2 - f_fd_flat) / np.linalg.norm(f_fd_flat) < 1e-3
    assert np.linalg.norm(fb_m0 - f_fd_flat) / np.linalg.norm(f_fd_flat) < 1.5e-2
    assert float(np.corrcoef(fb_m1.ravel(), fb_m2.ravel())[0, 1]) > 0.96

    # 1b. Exact Schur-complement marginal Fisher (fish_marginal=ON, default):
    #     diag(F_marg_blk^-1) and 1/wfsFishDiag must match mode_nvar_m / fscale across modes 0,1,2!
    cmarg_cal = np.asarray(fits.getdata(caldir / "mode_cov_marg_blk.fits"), dtype=np.float64)
    nvar_m = np.asarray(fits.getdata(caldir / "mode_nvar.fits"), dtype=np.float64).ravel()
    assert cmarg_cal.shape == (n_blk, n_blk)
    assert np.allclose(cmarg_cal, cmarg_cal.T, atol=1e-7)
    assert np.allclose(np.diag(cmarg_cal), nvar_m[:n_blk], rtol=1e-5)

    for mtag, fmode in (("mm0", 0), ("mm1", 1), ("mm2", 2)):
        _, _, fd_mm, fb_mm = run_fish(
            mtag,
            caldir,
            wfsref,
            2 if fmode > 0 else 1,
            f".ron_e=0.0 .sens_mode={fmode} .sens_marginal=ON .sens_nmode={n_blk} "
            f".sens_nthreads=2 .sens_nprobe=8",
        )
        cov_est = np.linalg.inv(fb_mm) * flux
        rel_cov = float(np.linalg.norm(cov_est - cmarg_cal) / np.linalg.norm(cmarg_cal))
        assert rel_cov < 2e-2, f"Marginal cov mismatch in fish_mode={fmode}: rel={rel_cov:.4e}"
        # 1/wfsFishDiag[:n_blk] matches marginal variance mode_nvar_m[:n_blk]/flux
        rel_diag = float(np.median(np.abs((1.0 / fd_mm[:n_blk]) * flux / nvar_m[:n_blk] - 1.0)))
        assert rel_diag < 2e-2, f"Marginal diag mismatch in fish_mode={fmode}: rel={rel_diag:.4e}"

    # 2. Faint RON-dominated star (safety floor active): coarse RON 4x + unreg diag
    wfs_faint = (wfsref * (2000.0 / flux)).astype(np.float32)
    f_fd_faint = fd_fisher(caldir, np.zeros((n_wf, n_wf)), 2000.0, 2.0, n_blk)
    faint_base = (
        f".ron_e=2.0 .faint_noise_max_rad=0.15 .sens_marginal=OFF .sens_nmode={n_blk} "
        f".sens_nthreads=2 .sens_nprobe=8"
    )
    _, rg_f, fd_f2, fb_f2 = run_fish(
        "ff2", caldir, wfs_faint, 8, f"{faint_base} .sens_mode=2"
    )
    _, _, _, fb_f1 = run_fish(
        "ff1", caldir, wfs_faint, 8, f"{faint_base} .sens_mode=1"
    )
    assert float(np.median(rg_f)) < 0.90
    assert np.linalg.norm(fb_f2 - f_fd_faint) / np.linalg.norm(f_fd_faint) < 1e-2
    c2f = float(np.median(np.diag(fb_f1) / np.diag(fb_f2)))
    assert 0.75 < c2f < 1.25, f"Coarse RON scaling off: {c2f:.3f}"
    # Unregularized wfsFishDiag stays near 1.0 * FD_diag (not scaled down by recgain^2)
    assert 0.85 < float(np.median(fd_f2[:n_blk] / np.diag(f_fd_faint))) < 1.15

    # 3. Strongly nonlinear WF (1.15 rad RMS): live fine tracks exact operating Hessian
    act = pup > 0.5
    u = (xx - c) / (0.44 * n_wf)
    v = (yy - c) / (0.44 * n_wf)
    phi_ab = 0.7 * np.cos(2.5 * u + 1.2 * v) + 0.6 * np.sin(3.2 * u - 2.3 * v) + 0.5 * (u**2 - v**2)
    phi_ab = np.where(act, phi_ab - np.mean(phi_ab[act]), 0.0)
    phi_ab *= 1.15 / float(np.std(phi_ab[act]))
    wfs_ab = sim_pywfs_exact(pup, phi_ab, n_fft, pup_sep, flux=flux)
    phi_rec, _, _, fb_ab = run_fish(
        "fab",
        caldir,
        wfs_ab,
        3,
        f".ron_e=0.5 .sens_mode=2 .sens_marginal=OFF .sens_nmode={n_blk} .sens_nthreads=2 .sens_nprobe=8",
    )
    f_fd_ab = fd_fisher(caldir, phi_rec, flux, 0.5, n_blk)
    rel_live = float(np.linalg.norm(fb_ab - f_fd_ab) / np.linalg.norm(f_fd_ab))
    rel_flat = float(np.linalg.norm(flux * fblk_cal - f_fd_ab) / np.linalg.norm(f_fd_ab))
    assert rel_flat > 0.20
    assert rel_live < 1e-2 and rel_live < 0.05 * rel_flat


def test_rnull_4island_no_branch_cut_blister(tmp_path: Path):
    """Under R_null (reg_mode=1) + Cold TURBO, strong nonlinear 4-island frames must not suffer 2*pi BFS blisters."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 48
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    rr = np.hypot(xx - c, yy - c)
    pup = (
        (rr <= 0.44 * n_wf)
        & (rr >= 0.12 * n_wf)
        & (np.abs(xx - c) >= 1.1)
        & (np.abs(yy - c) >= 1.1)
    ).astype(np.float64)

    flux = 3e4  # realistic photon-limited J-band regime where noisy interior pixels occur
    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=flux)
    cm_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "wfsref_rn.fits", wfsref, overwrite=True)
    fits.writeto(work / "cmdm_rn.fits", cm_dm, overwrite=True)
    fits.writeto(work / "pup_rn.fits", pup.astype(np.float32), overwrite=True)

    caldir = work / "cal_rnull96"
    run_cmd(
        [
            str(BIN / "cacao-fpsexec-pywfsfftcal"),
            "-n",
            "fftcal_rn",
            "exec",
            ".inwfsref=wfsref_rn.fits",
            ".indmmodes=cmdm_rn.fits",
            ".inpup=pup_rn.fits",
            ".outcaldir=cal_rnull96",
            ".lambda_um=1.205",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=OFF",
        ],
        env,
        work,
    )

    # Strong nonlinear turbulence (~1.1 rad RMS) + photon/readout noise under reg_mode=1 (R_null)
    rng = np.random.default_rng(12345)
    act = pup > 0.5
    u = (xx - c) / (0.44 * n_wf)
    v = (yy - c) / (0.44 * n_wf)
    phi_true = (
        0.9 * np.cos(2.2 * u + 1.1 * v)
        - 0.7 * np.sin(3.1 * u - 1.9 * v)
        + 0.6 * (u**2 - v**2)
        + 0.5 * np.cos(4.0 * u - 3.0 * v)
    )
    phi_true = np.where(act, phi_true - np.mean(phi_true[act]), 0.0)
    phi_true *= 1.15 / float(np.std(phi_true[act]))

    wfs_clean = sim_pywfs_exact(pup, phi_true, n_fft, pup_sep, flux=flux)
    wfs_noisy = np.maximum(
        rng.poisson(np.maximum(wfs_clean, 0.0)).astype(np.float64)
        + rng.normal(0.0, 1.5, size=wfs_clean.shape),
        0.0,
    ).astype(np.float32)

    _, phi_rec = run_fft_recon_single_frame(
        env,
        work,
        caldir,
        [wfs_noisy],
        fps_name="fft_rnull",
        extra_args=".reg_mode=1 .faint_noise_max_rad=0.0",
    )
    # Check against branch-cut blister: difference vs phi_true must not have a 2*pi-shifted island patch
    diff = phi_rec[act] - phi_true[act]
    diff -= np.median(diff)
    n_blister = int(np.sum(np.abs(diff) > 3.5))
    assert n_blister < 10, f"Detected 2*pi branch-cut blister under R_null: {n_blister} pixels with |err|>3.5 rad"
    assert float(np.std(diff)) < 0.60, f"Unexpectedly large phase residual under R_null: {float(np.std(diff)):.3f} rad"


def test_richardson_iv_alpha_faint_unbiased(tmp_path: Path):
    """Verify two-point Richardson IV alpha estimator stays unbiased at faint photon flux.

    At low photon flux (~1 ph/pix), single-frame phase reconstruction noise smears I_coh(phi_hat),
    causing naive WLS alpha estimation to go negative and clamp to 0 (coh_sr=1.0). The
    instrumental-variable Richardson extrapolation (Delta0 = i_inc - I_coh(0), D_true = Da^2/D1)
    must recover both alpha_true=0.00 and alpha_true=0.15 accurately under Poisson+RON noise.
    """
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 32
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    rr = np.hypot(xx - c, yy - c)
    pup = ((rr <= 0.44 * n_wf) & (rr >= 0.14 * n_wf)).astype(np.float64)
    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=1e6)
    cm_dm = make_fourier_dm_modes(nact, n_mode)

    fits.writeto(work / "wfsref_a.fits", wfsref, overwrite=True)
    fits.writeto(work / "cmdm_a.fits", cm_dm, overwrite=True)
    fits.writeto(work / "pup_a.fits", pup.astype(np.float32), overwrite=True)

    caldir = work / "cal_alpha96"
    run_cmd(
        [
            str(BIN / "cacao-fpsexec-pywfsfftcal"),
            "-n",
            "fftcal_a",
            "exec",
            ".inwfsref=wfsref_a.fits",
            ".indmmodes=cmdm_a.fits",
            ".inpup=pup_a.fits",
            ".outcaldir=cal_alpha96",
            ".lambda_um=1.22",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=OFF",
        ],
        env,
        work,
    )

    # Synthesize 48 noisy faint-flux frames for alpha_true=0.00 and alpha_true=0.15
    act = pup > 0.5
    u = (xx - c) / (0.44 * n_wf)
    v = (yy - c) / (0.44 * n_wf)
    phi_true = 0.4 * np.cos(2.0 * u + 1.3 * v) + 0.3 * np.sin(2.7 * u - 1.8 * v)
    phi_true = np.where(act, phi_true - np.mean(phi_true[act]), 0.0)
    phi_true *= 0.25 / float(np.std(phi_true[act]))

    i_coh_unit = sim_pywfs_exact(pup, phi_true, n_fft, pup_sep, flux=1.0).astype(np.float64)
    i_inc_unit = np.asarray(fits.getdata(caldir / "i_inc_f.fits"), dtype=np.float64)
    i_inc_unit /= max(float(np.sum(i_inc_unit)), 1e-18)

    flux = 8000.0
    ron_e = 0.8
    n_frames = 48
    rng = np.random.default_rng(2026)

    for tag, alpha_true in (("a00", 0.00), ("a15", 0.15)):
        mean_img = flux * ((1.0 - alpha_true) * i_coh_unit + alpha_true * i_inc_unit)
        cube = (
            rng.poisson(np.maximum(mean_img[None, :, :], 0.0), size=(n_frames, n_fft, n_fft))
            + rng.normal(0.0, ron_e, size=(n_frames, n_fft, n_fft))
        ).astype(np.float32)
        fits.writeto(work / f"cube_{tag}.fits", cube, overwrite=True)

    # Compile a tiny C harness linking libcacaopyramidWFStools to drive pywfs_fft_solve_frame_ex
    src_c = work / "test_alpha_drv.c"
    exe_c = work / "test_alpha_drv"
    src_c.write_text(
        """
#define _GNU_SOURCE
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pywfs_fft_core.h"

static float *ld_f32(const char *p, long *n1, long *n2, long *n3) {
    fitsfile *fp = NULL; int st = 0, na = 0; long ax[4] = {1,1,1,1};
    if (fits_open_file(&fp, p, READONLY, &st)) return NULL;
    fits_get_img_dim(fp, &na, &st); fits_get_img_size(fp, 4, ax, &st);
    size_t ne = (size_t)ax[0]*(na>=2?ax[1]:1)*(na>=3?ax[2]:1);
    float *b = calloc(ne, sizeof(float)); int an = 0;
    fits_read_img(fp, TFLOAT, 1, (LONGLONG)ne, NULL, b, &an, &st);
    fits_close_file(fp, &st);
    if (n1) *n1 = ax[0]; if (n2) *n2 = na>=2?ax[1]:1; if (n3) *n3 = na>=3?ax[2]:1;
    return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *fp = NULL; int st = 0, na = 0; long ax[4] = {1,1,1,1};
    if (fits_open_file(&fp, p, READONLY, &st)) return NULL;
    fits_get_img_dim(fp, &na, &st); fits_get_img_size(fp, 4, ax, &st);
    size_t ne = (size_t)ax[0]*(na>=2?ax[1]:1);
    uint8_t *b = calloc(ne, sizeof(uint8_t)); int an = 0;
    fits_read_img(fp, TBYTE, 1, (LONGLONG)ne, NULL, b, &an, &st);
    fits_close_file(fp, &st);
    return b;
}
int main(int argc, char **argv) {
    const char *cal = argv[1];
    pywfs_fft_ctx_t ctx; memset(&ctx, 0, sizeof(ctx));
    char path[512]; long nf=0, nc=0, pp=0, pm=0, bx=0, by=0, fy=0;
    snprintf(path, sizeof(path), "%s/pup_amp_f.fits", cal); float *pf = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pup_mask_f.fits", cal); uint8_t *mf = ld_u8(path);
    snprintf(path, sizeof(path), "%s/mfoc_re_f.fits", cal); float *mrf = ld_f32(path, &nf, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mfoc_im_f.fits", cal); float *mif = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pg_f.fits", cal); float *pgf = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/i_inc_f.fits", cal); float *iif = ld_f32(path, NULL, NULL, NULL);
    pywfs_level_init(&ctx.fine, (int)nf, pf, mf, mrf, mif, pgf, iif);
    snprintf(path, sizeof(path), "%s/pup_amp_c.fits", cal); float *pc = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pup_mask_c.fits", cal); uint8_t *mc = ld_u8(path);
    snprintf(path, sizeof(path), "%s/mfoc_re_c.fits", cal); float *mrc = ld_f32(path, &nc, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mfoc_im_c.fits", cal); float *mic = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/pg_c.fits", cal); float *pgc = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/i_inc_c.fits", cal); float *iic = ld_f32(path, NULL, NULL, NULL);
    pywfs_level_init(&ctx.coarse, (int)nc, pc, mc, mrc, mic, pgc, iic);
    ctx.has_coarse = 1;
    snprintf(path, sizeof(path), "%s/p2m.fits", cal); float *p2mr = ld_f32(path, &pp, &pm, NULL);
    snprintf(path, sizeof(path), "%s/m2p.fits", cal); float *m2pr = ld_f32(path, NULL, NULL, NULL);
    int nm = (int)pm, np = ctx.fine.n_pup, npp = ctx.fine.n_pup_pad;
    ctx.n_mode = nm; ctx.n_mode_hot = nm;
    ctx.p2m = pywfs_aligned_calloc((size_t)nm * npp, sizeof(float));
    ctx.m2p = pywfs_aligned_calloc((size_t)nm * npp, sizeof(float));
    for (int m = 0; m < nm; m++) {
        memcpy(ctx.p2m + (size_t)m*npp, p2mr + (size_t)m*np, (size_t)np*sizeof(float));
        memcpy(ctx.m2p + (size_t)m*npp, m2pr + (size_t)m*np, (size_t)np*sizeof(float));
    }
    snprintf(path, sizeof(path), "%s/b_null.fits", cal); float *br = ld_f32(path, &bx, &by, NULL);
    snprintf(path, sizeof(path), "%s/rnull_diag.fits", cal); float *rd = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/q_dm.fits", cal); float *qr = ld_f32(path, NULL, NULL, NULL);
    snprintf(path, sizeof(path), "%s/mode_fish.fits", cal); float *mfsh = ld_f32(path, NULL, &fy, NULL);
    snprintf(path, sizeof(path), "%s/mode_nvar.fits", cal); float *mnv = ld_f32(path, NULL, NULL, NULL);
    pywfs_ctx_init_rnull(&ctx, br, (int)by, qr, rd, mfsh, (fy>=2)?(mfsh+nm):NULL, mnv, 2);
    pywfs_ctx_init_prolong_table(&ctx);
    pywfs_ctx_init_lowprec(&ctx);
    pywfs_pool_init(&ctx.pool, 2, -2);
    ctx.phi_prev = pywfs_aligned_calloc(npp, sizeof(float));
    ctx.chi_prev = pywfs_aligned_calloc(npp, sizeof(float));
    ctx.dm_ring  = pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN * nm, sizeof(float));
    ctx.pf_ring  = pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN * nm, sizeof(float));
    ctx.dm_del_cur = pywfs_aligned_calloc(nm, sizeof(float));
    ctx.dm_del_prev = pywfs_aligned_calloc(nm, sizeof(float));
    ctx.pf_del_cur = pywfs_aligned_calloc(nm, sizeof(float));
    ctx.pf_del_prev = pywfs_aligned_calloc(nm, sizeof(float));
    ctx.delta_c = pywfs_aligned_calloc(nm, sizeof(float));
    float *out_m = pywfs_aligned_calloc(nm, sizeof(float));

    printf("has_i_coh0=%d\\n", ctx.fine.has_i_coh0);
    for (int ci = 2; ci < argc; ci++) {
        long wx=0, wy=0, wz=0;
        float *cube = ld_f32(argv[ci], &wx, &wy, &wz);
        ctx.has_prev = 0; ctx.alpha_ema = 0.0f; ctx.flux_trans_ema = 1.0f;
        pywfs_solve_cfg_t cfg; memset(&cfg, 0, sizeof(cfg));
        cfg.hotstart_mode = 0; cfg.reg_mode = 1; cfg.use_alpha = 1; cfg.flux_conserve = 1;
        cfg.gemv_prec = 1; cfg.alpha_ema_rate = 0.06f;
        cfg.n_gn_c = 2; cfg.n_cg_c = 3; cfg.n_gn_f_cold = 2; cfg.n_cg_f_cold = 3;
        cfg.lam_lap = 2.2f; cfg.lam_null = 0.55f; cfg.lam_l2 = 0.002f;
        cfg.ws_jacobi = 2; cfg.ron_e = 0.8f; cfg.gamma = 0.96f; cfg.chi2_cold_thr = 2.0f;
        pywfs_solve_stats_t st;
        for (long f = 0; f < wz; f++) {
            pywfs_fft_solve_frame_ex(&ctx, cube + (size_t)f*wx*wy, NULL, NULL, NULL, &cfg, out_m, NULL, NULL, &st);
        }
        printf("alpha=%.5f coh=%.5f\\n", ctx.alpha_ema, st.coh_sr);
        free(cube);
    }
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc",
            "-O2",
            "-march=native",
            f"-I{inc_cacao}",
            f"-I{inc_env}",
            str(src_c),
            f"-L{lib_inst}",
            f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools",
            "-lcfitsio",
            "-lfftw3f",
            "-lm",
            "-lpthread",
            "-o",
            str(exe_c),
        ],
        env,
        work,
    )
    out = run_cmd(
        [str(exe_c), str(caldir), str(work / "cube_a00.fits"), str(work / "cube_a15.fits")],
        env,
        work,
    ).stdout
    lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
    assert lines[0] == "has_i_coh0=1", f"Expected precomputed flat I_coh(0): {out}"
    a00 = float(lines[1].split()[0].split("=")[1])
    a15 = float(lines[2].split()[0].split("=")[1])
    assert a00 < 0.06, f"False positive halo at alpha_true=0.00: got {a00:.4f}"
    assert 0.10 <= a15 <= 0.22, f"Expected Richardson IV alpha near 0.15 at faint flux, got {a15:.4f}"
    assert (a15 - a00) > 0.10, f"Expected clear alpha separation (a15={a15:.4f}, a00={a00:.4f})"


def test_gric_dict_warmstart_4island(tmp_path: Path):
    """End-to-end Option C test: cacao-pyrwfs-dictbuild + in-process libgric inside cacao-fpsexec-pywfsfft.

    Verifies that a calibrated 4-island GRIC dictionary dramatically improves 4-island petal-jump
    recovery over Cold TURBO and populates FPS dictionary telemetry (n_dict_hit, dict_dt_us) over
    real MILK SHM without any external k-NN daemon.
    """
    if not (BIN / "cacao-pyrwfs-dictbuild").exists():
        pytest.skip("cacao-pyrwfs-dictbuild not installed")
    if not (INST / "lib" / "libgric.so").exists():
        pytest.skip("libgric.so not installed")

    env = make_env(tmp_path)
    work = tmp_path / "work"
    caldir = work / "cal_4isl"
    dictdir = work / "dict_4isl"

    # Synthetic 4-island V-spider pupil on N_fft=96 (n_wf=48, coarse N=48)
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 24
    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    cy, cx = 0.5 * (n_wf - 1), 0.5 * (n_wf - 1)
    r = np.hypot(xx - cx, yy - cy) / (0.44 * n_wf)
    pup = ((r <= 1.0) & (r >= 0.26)).astype(np.float64)
    # 4-quadrant spiders (2 px wide)
    pup[np.abs(yy - cy) < 1.6] = 0.0
    pup[np.abs(xx - cx) < 1.6] = 0.0

    pup_sep = 0.5
    wfs_ref = sim_pywfs_exact(pup, np.zeros_like(pup), n_fft, pup_sep, flux=1e6)
    modes_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "pup4.fits", pup.astype(np.float32), overwrite=True)
    fits.writeto(work / "wfsref4.fits", wfs_ref.astype(np.float32), overwrite=True)
    fits.writeto(work / "cmdm4.fits", modes_dm.astype(np.float32), overwrite=True)

    # 1. Calibrate with cacao-fpsexec-pywfsfftcal (short relative paths via cwd=work)
    run_cmd(
        [
            str(BIN / "cacao-fpsexec-pywfsfftcal"),
            "-n",
            "fftcal_4isl",
            "exec",
            ".inwfsref=wfsref4.fits",
            ".indmmodes=cmdm4.fits",
            ".inpup=pup4.fits",
            ".outcaldir=cal_4isl",
            ".lambda_um=0.85",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.90",
            ".if_coupling=0.15",
            ".gain_cal=OFF",
        ],
        env,
        work,
    )
    assert (caldir / "pup_mask_c.fits").exists()

    # 2. Build compact GRIC warm-start dictionary via cacao-pyrwfs-dictbuild
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-dictbuild"),
            "--caldir", str(caldir),
            "--outdir", str(dictdir),
            "--n-petals", "1200",
            "--n-gusts", "400",
            "--bin", "4",
            "--pca-dim", "32",
            "--maxcl", "128",
            "--ncpu", "2",
            "--seed", "7",
        ],
        env,
        work,
    )
    assert (dictdir / "dict_phi_c.fits").exists()
    assert (dictdir / "features.bin").exists()
    assert (dictdir / "clusterdat").is_dir()
    dmeta4 = json.loads((dictdir / "dict_meta.json").read_text(encoding="utf-8"))
    assert dmeta4["noiseless"] is True
    assert dmeta4["flux"] == 0.0
    assert dmeta4["ron"] == 0.0

    # 3. Synthesize 20 hard 4-island petal jumps + mild turbulence and test live pyWFSfft FPS
    mask_f = np.asarray(fits.getdata(caldir / "pup_mask_f.fits"), dtype=np.uint8)
    act_f = (mask_f & 1) != 0
    quad_f = (mask_f >> 2) & 7
    islands = [int(q) for q in np.unique(quad_f[act_f]) if q > 0]
    assert len(islands) == 4, f"Expected 4 islands, got {islands}"

    pup_amp_f = np.asarray(fits.getdata(caldir / "pup_amp_f.fits"), dtype=np.float32)
    mfoc_c = (
        np.asarray(fits.getdata(caldir / "mfoc_re_f.fits"), dtype=np.float32)
        + 1j * np.asarray(fits.getdata(caldir / "mfoc_im_f.fits"), dtype=np.float32)
    ).astype(np.complex64)
    pg_f = np.asarray(fits.getdata(caldir / "pg_f.fits"), dtype=np.float32)

    rng = np.random.default_rng(123)
    n_test = 20
    pad = (n_fft - n_wf) // 2
    phi_true = np.zeros((n_test, n_wf, n_wf), dtype=np.float32)
    frames = np.zeros((n_test, n_fft, n_fft), dtype=np.float32)
    for i in range(n_test):
        for q in islands[1:]:
            phi_true[i, act_f & (quad_f == q)] += float(rng.uniform(-2.8, 2.8))
        phi_true[i, act_f] -= float(np.mean(phi_true[i, act_f]))
        E = np.zeros((n_fft, n_fft), dtype=np.complex64)
        E[pad : pad + n_wf, pad : pad + n_wf] = pup_amp_f * np.exp(1j * phi_true[i])
        Ew = np.fft.ifft2(np.fft.fft2(E) * mfoc_c)
        I = (Ew.real**2 + Ew.imag**2) * pg_f
        I *= 5e4 / max(float(np.sum(I)), 1e-12)
        frames[i] = (rng.poisson(np.maximum(I, 0.0)) + rng.normal(0.0, 0.8, size=I.shape)).astype(np.float32)

    # Compile small live C runner against installed libcacaopyramidWFStools + libgric
    src_c = work / "run_dict_test.c"
    exe_c = work / "run_dict_test"
    src_c.write_text(
        r"""
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pywfs_fft_core.h"
#include "pywfs_fft_dict.h"

static float *ld_f32(const char *p, long *nx, long *ny, long *nz) {
    fitsfile *f=NULL; int st=0; fits_open_file(&f,p,READONLY,&st);
    int nd=0; long ax[4]={1,1,1,1}; fits_get_img_dim(f,&nd,&st); fits_get_img_size(f,4,ax,&st);
    size_t n=(size_t)ax[0]*(nd>=2?ax[1]:1)*(nd>=3?ax[2]:1);
    float *b=(float*)pywfs_aligned_calloc(n,sizeof(float));
    long fp[4]={1,1,1,1}; int an=0; fits_read_pix(f,TFLOAT,fp,n,NULL,b,&an,&st); fits_close_file(f,&st);
    if(nx)*nx=ax[0]; if(ny)*ny=(nd>=2?ax[1]:1); if(nz)*nz=(nd>=3?ax[2]:1); return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *f=NULL; int st=0; fits_open_file(&f,p,READONLY,&st);
    int nd=0; long ax[4]={1,1,1,1}; fits_get_img_dim(f,&nd,&st); fits_get_img_size(f,4,ax,&st);
    size_t n=(size_t)ax[0]*(nd>=2?ax[1]:1); uint8_t *b=(uint8_t*)calloc(n,1);
    long fp[4]={1,1,1,1}; int an=0; fits_read_pix(f,TBYTE,fp,n,NULL,b,&an,&st); fits_close_file(f,&st); return b;
}
int main(int argc, char **argv) {
    const char *cal = argv[1], *dd = argv[2], *cube_p = argv[3], *out_p = argv[4];
    int use_dict = atoi(argv[5]);
    pywfs_fft_ctx_t *ctx = (pywfs_fft_ctx_t*)pywfs_aligned_calloc(1, sizeof(*ctx));
    char path[512]; long nf=0, nc=0, pgx=0, pp=0, pm=0, bx=0, by=0, fy=0;
    snprintf(path,sizeof(path),"%s/pup_amp_f.fits",cal); float *pf=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pup_mask_f.fits",cal); uint8_t *mf=ld_u8(path);
    snprintf(path,sizeof(path),"%s/mfoc_re_f.fits",cal); float *mrf=ld_f32(path,&nf,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mfoc_im_f.fits",cal); float *mif=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pg_f.fits",cal); float *pgf=ld_f32(path,&pgx,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_inc_f.fits",cal); float *iif=ld_f32(path,NULL,NULL,NULL);
    pywfs_level_init_ex(&ctx->fine,(int)nf,(int)pgx,pf,mf,mrf,mif,pgf,iif);
    snprintf(path,sizeof(path),"%s/pup_amp_c.fits",cal); float *pc=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pup_mask_c.fits",cal); uint8_t *mc=ld_u8(path);
    snprintf(path,sizeof(path),"%s/mfoc_re_c.fits",cal); float *mrc=ld_f32(path,&nc,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mfoc_im_c.fits",cal); float *mic=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pg_c.fits",cal); float *pgc=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_inc_c.fits",cal); float *iic=ld_f32(path,NULL,NULL,NULL);
    pywfs_level_init(&ctx->coarse,(int)nc,pc,mc,mrc,mic,pgc,iic); ctx->has_coarse=1;
    snprintf(path,sizeof(path),"%s/p2m.fits",cal); float *p2mr=ld_f32(path,&pp,&pm,NULL);
    snprintf(path,sizeof(path),"%s/m2p.fits",cal); float *m2pr=ld_f32(path,NULL,NULL,NULL);
    int nm=(int)pm, np=ctx->fine.n_pup, npp=ctx->fine.n_pup_pad;
    ctx->n_mode=nm; ctx->n_mode_hot=nm;
    ctx->p2m=pywfs_aligned_calloc((size_t)nm*npp,4); ctx->m2p=pywfs_aligned_calloc((size_t)nm*npp,4);
    for(int m=0;m<nm;m++){ memcpy(ctx->p2m+(size_t)m*npp,p2mr+(size_t)m*np,np*4); memcpy(ctx->m2p+(size_t)m*npp,m2pr+(size_t)m*np,np*4); }
    snprintf(path,sizeof(path),"%s/b_null.fits",cal); float *br=ld_f32(path,&bx,&by,NULL);
    snprintf(path,sizeof(path),"%s/rnull_diag.fits",cal); float *rd=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/q_dm.fits",cal); float *qr=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mode_fish.fits",cal); float *mfsh=ld_f32(path,NULL,&fy,NULL);
    snprintf(path,sizeof(path),"%s/mode_nvar.fits",cal); float *mnv=ld_f32(path,NULL,NULL,NULL);
    pywfs_ctx_init_rnull(ctx,br,(int)by,qr,rd,mfsh,(fy>=2)?(mfsh+nm):NULL,mnv,2);
    pywfs_ctx_init_prolong_table(ctx); pywfs_ctx_init_lowprec(ctx); pywfs_pool_init(&ctx->pool,2,-2);
    ctx->phi_prev=pywfs_aligned_calloc(npp,4); ctx->chi_prev=pywfs_aligned_calloc(npp,4);
    ctx->dm_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4); ctx->pf_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->dm_del_cur=pywfs_aligned_calloc(nm,4); ctx->dm_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_cur=pywfs_aligned_calloc(nm,4); ctx->pf_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->delta_c=pywfs_aligned_calloc(nm,4);
    pywfs_dict_t dict; memset(&dict,0,sizeof(dict));
    if (use_dict) { if (pywfs_dict_load(&dict, ctx, dd) != 0) return 2; ctx->dict = &dict; }
    long wx=0,wy=0,wz=0; float *cube=ld_f32(cube_p,&wx,&wy,&wz);
    float *out_m=pywfs_aligned_calloc(nm,4), *out_phi=pywfs_aligned_calloc((size_t)wz*np,4);
    pywfs_solve_cfg_t cfg; memset(&cfg,0,sizeof(cfg));
    cfg.hotstart_mode=0; cfg.reg_mode=1; cfg.flux_conserve=1; cfg.gemv_prec=1;
    cfg.n_gn_c=3; cfg.n_cg_c=3; cfg.n_gn_f_cold=2; cfg.n_cg_f_cold=3;
    cfg.lam_lap=0.5f; cfg.lam_null=0.35f; cfg.lam_l2=0.01f; cfg.ws_jacobi=2; cfg.ron_e=0.5f;
    cfg.use_dict=use_dict; cfg.dict_k=5; cfg.n_gn_c_warm=1; cfg.n_gn_f_warm=1;
    int hits=0; float dt_sum=0.0f;
    for (long f=0; f<wz; f++) {
        pywfs_solve_stats_t st;
        pywfs_fft_solve_frame_ex(ctx, cube+(size_t)f*wx*wy, NULL,NULL,NULL, &cfg, out_m, NULL,NULL, &st);
        if (st.used_dict) hits++;
        dt_sum += st.dict_dt_us;
        memcpy(out_phi+(size_t)f*np, ctx->fine.phi, (size_t)np*4);
    }
    fitsfile *fo=NULL; int fs=0; char spec[560]; snprintf(spec,sizeof(spec),"!%s",out_p);
    long ax[2]={np, wz}; long fp[2]={1,1};
    fits_create_file(&fo,spec,&fs); fits_create_img(fo,FLOAT_IMG,2,ax,&fs);
    fits_write_pix(fo,TFLOAT,fp,(LONGLONG)np*wz,out_phi,&fs); fits_close_file(fo,&fs);
    printf("hits=%d/%ld mean_dict_us=%.2f\n", hits, wz, dt_sum / (float)wz);
    pywfs_dict_free(&dict); pywfs_pool_free(&ctx->pool);
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc", "-O2", "-march=native",
            f"-I{inc_cacao}", f"-I{inc_env}", f"-I{INST / 'include'}",
            str(src_c),
            f"-L{lib_inst}", f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools", "-lgric", "-lcfitsio", "-lfftw3f", "-lm", "-lpthread",
            "-o", str(exe_c),
        ],
        env,
        work,
    )

    cube_path = work / "petals_in.fits"
    fits.writeto(cube_path, frames, overwrite=True)
    phi_true_flat = phi_true[:, act_f]

    def run_mode(use_dict: int):
        outp = work / f"phi_out_{use_dict}.fits"
        out = run_cmd([str(exe_c), str(caldir), str(dictdir), str(cube_path), str(outp), str(use_dict)], env, work).stdout
        rec = np.asarray(fits.getdata(outp), dtype=np.float32)
        mod_errs = []
        for i in range(n_test):
            d = rec[i] - phi_true_flat[i]
            z = np.exp(1j * d)
            ang = np.angle(z * np.conj(np.mean(z)))
            mod_errs.append(float(np.sqrt(np.mean(ang * ang))))
        return out.strip(), float(np.median(mod_errs)), float(np.mean(np.array(mod_errs) < 0.35))

    _, med_cold, ok_cold = run_mode(0)
    out_dict, med_dict, ok_dict = run_mode(1)
    hits = int(out_dict.split("hits=")[1].split("/")[0])
    assert hits >= int(0.85 * n_test), f"Expected high libgric dict hit rate, got {out_dict}"
    assert ok_dict >= 0.90, f"Expected >=90% 4-island petal recovery with libgric dict, got {ok_dict*100:.1f}% (cold={ok_cold*100:.1f}%)"
    assert med_dict < 0.25 and med_dict <= med_cold + 0.02, (
        f"Expected dict WarmMG ({med_dict:.3f} rad) to match/beat Cold TURBO ({med_cold:.3f} rad)"
    )

    # 4. Also verify live cacao-fpsexec-pywfsfft FPS over MILK SHM with .dictdir=dict_4isl
    in_fits = work / "fft_dict4_in.fits"
    out_phi_fits = work / "fft_dict4_phi.fits"
    fits.writeto(in_fits, frames[0].astype(np.float32), overwrite=True)
    init_cmd = (
        f"iofits.loadfits {in_fits.name} @S:test_wfs0 1; "
        "cacao-fpsexec-pywfsfft -n fft_dict4 fpsinit "
        ".inwfs=test_wfs0 .outcoeff=test_coeff .outphi=test_phi "
        ".caldir=cal_4isl .dictdir=dict_4isl .nthreads=2 .base_cpu=-2 .hotstart_mode=0 "
        ".n_gn_c_warm=1 .n_gn_f_warm=1 .pub_phi=ON .use_alpha=OFF; "
        "milk-fps-set -q fft_dict4.procinfo.loopcntMax=1 fft_dict4.procinfo.triggermode=0"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
    run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", "fft_dict4", "run"], env, work)
    fps_info = run_cmd([str(BIN / "milk-fps-info"), "fft_dict4"], env, work).stdout
    save_cmd = (
        f"iofits.saveFITS test_phi {out_phi_fits.name}; "
        "milk-fps-rm -f -q --ignore-missing fft_dict4; "
        "milk-stream-rm -q --ignore-missing test_wfs0 test_coeff test_phi"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)

    phi_fps = np.asarray(fits.getdata(out_phi_fits), dtype=np.float64)
    d0 = phi_fps[act_f] - phi_true[0, act_f]
    z0 = np.exp(1j * d0)
    ang0 = np.angle(z0 * np.conj(np.mean(z0)))
    err_fps = float(np.sqrt(np.mean(ang0 * ang0)))
    assert err_fps < 0.30, f"Live FPS dict warmstart residual too high: {err_fps:.3f} rad"
    assert "out.n_dict_hit" in fps_info and "out.dict_dt_us" in fps_info
    hit_lines = [ln for ln in fps_info.splitlines() if "out.n_dict_hit" in ln]
    assert hit_lines and "1" in hit_lines[0], f"Expected n_dict_hit=1 in FPS telemetry:\n{fps_info}"


def test_osamp2_and_junc_regularizer_properties(tmp_path: Path):
    """Verify osamp=2 exact gradient/Hessian parity, L_junc symmetry, 1-island no-op,
    faint-star taper, flat-WF zero-bias, and 4-island spider-CO closed-loop stability."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    cal_1isl = work / "cal_1isl"
    cal_4isl = work / "cal_4isl"

    # Build 80x80 camera (osamp=2 -> N_f=160, n_wf=80) 1-island & 4-island pupils
    n_cam, n_fft, n_wf, nact, n_mode = 80, 160, 80, 20, 48
    pup_sep = 0.5
    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    r = np.hypot(xx - c, yy - c) / (0.44 * n_wf)
    pup_1 = (r <= 1.0).astype(np.float64)
    pup_4 = ((r <= 1.0) & (r >= 0.30)).astype(np.float64)
    # 4 diagonal spider vanes (3 px wide on 80x80)
    d_diag1 = np.abs((xx - c) - (yy - c)) / math.sqrt(2.0)
    d_diag2 = np.abs((xx - c) + (yy - c)) / math.sqrt(2.0)
    pup_4[(d_diag1 < 1.5) | (d_diag2 < 1.5)] = 0.0

    def sim_os2(pup_2d: np.ndarray, phi_2d: np.ndarray, flux: float = 1e6) -> np.ndarray:
        hi = sim_pywfs_exact(pup_2d, phi_2d, n_fft, pup_sep, flux=flux)
        return hi.reshape(n_cam, 2, n_cam, 2).sum(axis=(1, 3)).astype(np.float32)

    modes_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "cmdm.fits", modes_dm.astype(np.float32), overwrite=True)

    for tag, pup_2d, cdir in (("1isl", pup_1, cal_1isl), ("4isl", pup_4, cal_4isl)):
        wref = sim_os2(pup_2d, np.zeros_like(pup_2d), flux=1e6)
        fits.writeto(work / f"pup_{tag}.fits", pup_2d.astype(np.float32), overwrite=True)
        fits.writeto(work / f"wref_{tag}.fits", wref, overwrite=True)
        run_cmd(
            [
                str(BIN / "cacao-fpsexec-pywfsfftcal"),
                "-n",
                f"fftcal_{tag}",
                "exec",
                f".inwfsref=wref_{tag}.fits",
                ".indmmodes=cmdm.fits",
                f".inpup=pup_{tag}.fits",
                f".outcaldir={cdir.name}",
                ".lambda_um=0.75",
                f".pup_sep={pup_sep}",
                ".dm_diam=0.92",
                ".if_coupling=0.15",
                ".osamp=2",
                ".gain_cal=OFF",
            ],
            env,
            work,
        )
        meta = json.loads((cdir / "cal_meta.json").read_text(encoding="utf-8"))
        assert meta["osamp"] == 2
        assert meta["n_fft_f"] == n_fft
        assert meta["n_cam"] == n_cam

    src_c = work / "test_os2_junc.c"
    exe_c = work / "test_os2_junc"
    src_c.write_text(
        r"""
#define _GNU_SOURCE
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pywfs_fft_core.h"

static float *ld_f32(const char *p, long *nx, long *ny, long *nz) {
    fitsfile *f=NULL; int st=0; if (fits_open_file(&f,p,READONLY,&st)) return NULL;
    int nd=0; long ax[4]={1,1,1,1};
    fits_get_img_dim(f,&nd,&st); fits_get_img_size(f,4,ax,&st);
    size_t n=(size_t)ax[0]*(nd>=2?ax[1]:1)*(nd>=3?ax[2]:1);
    float *b=(float*)pywfs_aligned_calloc(n,sizeof(float));
    long fp[4]={1,1,1,1}; int an=0;
    fits_read_pix(f,TFLOAT,fp,(LONGLONG)n,NULL,b,&an,&st);
    fits_close_file(f,&st);
    if(nx)*nx=ax[0]; if(ny)*ny=(nd>=2?ax[1]:1); if(nz)*nz=(nd>=3?ax[2]:1);
    return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *f=NULL; int st=0; if (fits_open_file(&f,p,READONLY,&st)) return NULL;
    int nd=0; long ax[4]={1,1,1,1};
    fits_get_img_dim(f,&nd,&st); fits_get_img_size(f,4,ax,&st);
    size_t n=(size_t)ax[0]*(nd>=2?ax[1]:1);
    uint8_t *b=(uint8_t*)calloc(n,1);
    long fp[4]={1,1,1,1}; int an=0;
    fits_read_pix(f,TBYTE,fp,(LONGLONG)n,NULL,b,&an,&st);
    fits_close_file(f,&st);
    return b;
}
static void load_ctx(const char *cal, pywfs_fft_ctx_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    char path[512]; long nf=0, nc=0, pgx=0, pp=0, pm=0, bx=0, by=0, fy=0;
    snprintf(path,sizeof(path),"%s/pup_amp_f.fits",cal); float *pf=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pup_mask_f.fits",cal); uint8_t *mf=ld_u8(path);
    snprintf(path,sizeof(path),"%s/mfoc_re_f.fits",cal); float *mrf=ld_f32(path,&nf,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mfoc_im_f.fits",cal); float *mif=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pg_f.fits",cal); float *pgf=ld_f32(path,&pgx,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_inc_f.fits",cal); float *iif=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_bg_f.fits",cal); float *ibf=ld_f32(path,NULL,NULL,NULL);
    pywfs_level_init_ex(&ctx->fine,(int)nf,(int)pgx,pf,mf,mrf,mif,pgf,iif);
    if (ibf) pywfs_level_set_ibg(&ctx->fine, ibf);
    snprintf(path,sizeof(path),"%s/pup_amp_c.fits",cal); float *pc=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pup_mask_c.fits",cal); uint8_t *mc=ld_u8(path);
    snprintf(path,sizeof(path),"%s/mfoc_re_c.fits",cal); float *mrc=ld_f32(path,&nc,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mfoc_im_c.fits",cal); float *mic=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/pg_c.fits",cal); float *pgc=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_inc_c.fits",cal); float *iic=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/i_bg_c.fits",cal); float *ibc=ld_f32(path,NULL,NULL,NULL);
    pywfs_level_init(&ctx->coarse,(int)nc,pc,mc,mrc,mic,pgc,iic);
    if (ibc) pywfs_level_set_ibg(&ctx->coarse, ibc);
    ctx->has_coarse = 1;
    snprintf(path,sizeof(path),"%s/p2m.fits",cal); float *p2mr=ld_f32(path,&pp,&pm,NULL);
    snprintf(path,sizeof(path),"%s/m2p.fits",cal); float *m2pr=ld_f32(path,NULL,NULL,NULL);
    int nm=(int)pm, np=ctx->fine.n_pup, npp=ctx->fine.n_pup_pad;
    ctx->n_mode=nm; ctx->n_mode_hot=nm;
    ctx->p2m=pywfs_aligned_calloc((size_t)nm*npp,4);
    ctx->m2p=pywfs_aligned_calloc((size_t)nm*npp,4);
    for(int m=0;m<nm;m++){
        memcpy(ctx->p2m+(size_t)m*npp,p2mr+(size_t)m*np,(size_t)np*4);
        memcpy(ctx->m2p+(size_t)m*npp,m2pr+(size_t)m*np,(size_t)np*4);
    }
    snprintf(path,sizeof(path),"%s/b_null.fits",cal); float *br=ld_f32(path,&bx,&by,NULL);
    snprintf(path,sizeof(path),"%s/rnull_diag.fits",cal); float *rd=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/q_dm.fits",cal); float *qr=ld_f32(path,NULL,NULL,NULL);
    snprintf(path,sizeof(path),"%s/mode_fish.fits",cal); float *mfsh=ld_f32(path,NULL,&fy,NULL);
    snprintf(path,sizeof(path),"%s/mode_nvar.fits",cal); float *mnv=ld_f32(path,NULL,NULL,NULL);
    pywfs_ctx_init_rnull(ctx,br,(int)by,qr,rd,mfsh,(fy>=2)?(mfsh+nm):NULL,mnv,2);
    pywfs_ctx_init_prolong_table(ctx);
    pywfs_ctx_init_lowprec(ctx);
    pywfs_pool_init(&ctx->pool,2,-2);
    ctx->phi_prev=pywfs_aligned_calloc(npp,4);
    ctx->chi_prev=pywfs_aligned_calloc(npp,4);
    ctx->dm_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->pf_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->dm_del_cur=pywfs_aligned_calloc(nm,4);
    ctx->dm_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_cur=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->delta_c=pywfs_aligned_calloc(nm,4);
    ctx->flux_trans_ema=1.0f;
}
static void fwd_os2(pywfs_fft_ctx_t *ctx, const float *phi, float flux, float *out) {
    int np=ctx->fine.n_pup, ncam=ctx->fine.N_cam, nf=ctx->fine.N;
    ctx->fine.var_floor=0.25f; ctx->fine.var_wscale=1.0f;
    memcpy(ctx->fine.phi, phi, (size_t)np*sizeof(float));
    pywfs_level_build_ep(&ctx->fine);
    pywfs_level_run_prop(&ctx->pool, 2, &ctx->fine, 0, flux, 0.0f, 0.25f, 0.25f, NULL, NULL);
    for (int y=0; y<ncam; y++)
        for (int x=0; x<ncam; x++) {
            int sx=(x*2)>>4, lx=(x*2)&15;
            out[y*ncam+x] = ctx->fine.I_hat[(sx*nf + y*2)*16 + lx];
        }
}
static double loss_val(pywfs_fft_ctx_t *ctx, const float *y_img, const float *inv_var,
                       float flux, float ron2) {
    float fl=0.0f;
    pywfs_level_pack_y_mt(&ctx->pool, 2, &ctx->fine, y_img, &fl);
    ctx->fine.var_floor=0.25f; ctx->fine.var_wscale=1.0f;
    pywfs_level_build_ep(&ctx->fine);
    pywfs_level_run_prop(&ctx->pool, 2, &ctx->fine, 0, flux, 0.0f, ron2, 0.25f, NULL, NULL);
    int ncam=ctx->fine.N_cam, nf=ctx->fine.N;
    double L=0.0;
    for (int y=0; y<ncam; y++)
        for (int x=0; x<ncam; x++) {
            int sx=(x*2)>>4, lx=(x*2)&15;
            int off=(sx*nf + y*2)*16 + lx;
            double r = (double)ctx->fine.I_hat[off] - (double)ctx->fine.Y_col[off];
            L += 0.5 * (r * r) * (double)inv_var[y*ncam + x];
        }
    return L;
}
int main(int argc, char **argv) {
    const char *c1 = argv[1], *c4 = argv[2];
    pywfs_fft_ctx_t *ctx1 = (pywfs_fft_ctx_t*)pywfs_aligned_calloc(1, sizeof(*ctx1));
    pywfs_fft_ctx_t *ctx4 = (pywfs_fft_ctx_t*)pywfs_aligned_calloc(1, sizeof(*ctx4));
    load_ctx(c1, ctx1);
    load_ctx(c4, ctx4);

    /* 1. 1-island exact no-op */
    printf("isl1_has_junc=%d\n", ctx1->fine.has_junc_reg);

    /* 2. 4-island L_junc support, symmetry, and 2D vs compact parity */
    int np = ctx4->fine.n_pup, npp = ctx4->fine.n_pup_pad, ws = ctx4->fine.wf_stride;
    int nz = 0;
    for (int p=0; p<np; p++) if (ctx4->fine.junc_w[p] > 0.0f) nz++;
    float *vx = pywfs_aligned_calloc(npp, 4), *vy = pywfs_aligned_calloc(npp, 4);
    float *lx = pywfs_aligned_calloc(npp, 4), *ly = pywfs_aligned_calloc(npp, 4);
    float *x2d_raw = pywfs_aligned_calloc((size_t)(ctx4->fine.n_wf+2)*ws, 4);
    float *x2d = x2d_raw + ws;
    for (int p=0; p<np; p++) {
        vx[p] = sinf(0.17f*p) + 0.4f*cosf(0.05f*p);
        vy[p] = cosf(0.23f*p) - 0.3f*sinf(0.09f*p);
        x2d[ctx4->fine.pup_2d_i[p]] = vx[p];
    }
    double max_2d_diff = 0.0, xLy = 0.0, yLx = 0.0;
    for (int p=0; p<np; p++) {
        const int32_t *nb = ctx4->fine.nbr_idx + (size_t)p*PYWFS_FFT_MAX_NBR;
        float ax=0.0f, ay=0.0f;
        for (int j=0; j<ctx4->fine.nbr_cnt[p]; j++) {
            int q = nb[j];
            float wij = 0.5f * (ctx4->fine.junc_w[p] + ctx4->fine.junc_w[q]);
            ax += wij * (vx[p] - vx[q]);
            ay += wij * (vy[p] - vy[q]);
        }
        lx[p] = ax; ly[p] = ay;
        xLy += (double)vx[p] * ay;
        yLx += (double)vy[p] * ax;
        int i2d = ctx4->fine.pup_2d_i[p];
        float v2d = ctx4->fine.junc_diag_2d[i2d]*x2d[i2d]
                  - ctx4->fine.junc_wL_2d[i2d]*x2d[i2d-1]
                  - ctx4->fine.junc_wR_2d[i2d]*x2d[i2d+1]
                  - ctx4->fine.junc_wU_2d[i2d]*x2d[i2d-ws]
                  - ctx4->fine.junc_wD_2d[i2d]*x2d[i2d+ws];
        double d = fabs(v2d - ax);
        if (d > max_2d_diff) max_2d_diff = d;
    }
    double junc_sym = fabs(xLy - yLx) / (fabs(xLy) + 1e-12);
    printf("isl4_has_junc=%d nz_frac=%.4f sym=%.3e par2d=%.3e\n",
           ctx4->fine.has_junc_reg, (double)nz / (double)np, junc_sym, max_2d_diff);

    /* 3. osamp=2 exact gradient (FD check) & Hessian symmetry on 4-island */
    int ncam = ctx4->fine.N_cam;
    float *y_img = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    float *phi0 = pywfs_aligned_calloc(npp, 4);
    float *phi_t = pywfs_aligned_calloc(npp, 4);
    for (int p=0; p<np; p++) {
        phi_t[p] = 0.25f * ctx4->m2p[p] - 0.15f * ctx4->m2p[npp + p];
        phi0[p]  = 0.10f * ctx4->m2p[p] + 0.08f * ctx4->m2p[2*npp + p];
    }
    float flux = 80000.0f, ron2 = 0.25f;
    fwd_os2(ctx4, phi_t, flux, y_img);
    float fl_tmp = 0.0f;
    pywfs_level_pack_y_mt(&ctx4->pool, 2, &ctx4->fine, y_img, &fl_tmp);
    ctx4->fine.var_floor = 0.25f; ctx4->fine.var_wscale = 1.0f;
    memcpy(ctx4->fine.phi, phi0, (size_t)np*4);
    pywfs_level_build_ep(&ctx4->fine);
    pywfs_level_run_prop(&ctx4->pool, 2, &ctx4->fine, 0, flux, 0.0f, ron2, 0.25f, NULL, NULL);
    float *inv_var = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    for (int y=0; y<ncam; y++)
        for (int x=0; x<ncam; x++) {
            int sx=(x*2)>>4, lx=(x*2)&15;
            int off=(sx*ctx4->fine.N + y*2)*16 + lx;
            float ih = ctx4->fine.I_hat[off];
            inv_var[y*ncam + x] = 1.0f / ((ih > 0.25f ? ih : 0.25f) + ron2);
        }
    pywfs_level_run_prop(&ctx4->pool, 2, &ctx4->fine, 2, flux, 0.0f, ron2, 0.25f, NULL, ctx4->fine.g_vec);
    double g_dot = 0.0, dn = 0.0;
    for (int p=0; p<np; p++) { g_dot += (double)ctx4->fine.g_vec[p]*vx[p]; dn += (double)vx[p]*vx[p]; }
    double eps = 1e-3 / sqrt(dn / np);
    for (int p=0; p<np; p++) ctx4->fine.phi[p] = phi0[p] + (float)(eps * vx[p]);
    double Lp = loss_val(ctx4, y_img, inv_var, flux, ron2);
    for (int p=0; p<np; p++) ctx4->fine.phi[p] = phi0[p] - (float)(eps * vx[p]);
    double Lm = loss_val(ctx4, y_img, inv_var, flux, ron2);
    double fd = (Lp - Lm) / (2.0 * eps);
    double grad_err = fabs(fd - g_dot) / (fabs(fd) + 1e-9);

    memcpy(ctx4->fine.phi, phi0, (size_t)np*4);
    pywfs_level_build_ep(&ctx4->fine);
    pywfs_level_run_prop(&ctx4->pool, 2, &ctx4->fine, 0, flux, 0.0f, ron2, 0.25f, NULL, NULL);
    float *Hx = pywfs_aligned_calloc(npp, 4), *Hy = pywfs_aligned_calloc(npp, 4);
    pywfs_level_run_prop(&ctx4->pool, 2, &ctx4->fine, 1, flux, 0.0f, ron2, 0.25f, vx, Hx);
    pywfs_level_run_prop(&ctx4->pool, 2, &ctx4->fine, 1, flux, 0.0f, ron2, 0.25f, vy, Hy);
    double xHy = 0.0, yHx = 0.0;
    for (int p=0; p<np; p++) { xHy += (double)vx[p]*Hy[p]; yHx += (double)vy[p]*Hx[p]; }
    double hess_sym = fabs(xHy - yHx) / (fabs(xHy) + 1e-12);
    printf("os2_grad_err=%.3e hess_sym=%.3e\n", grad_err, hess_sym);

    /* 4. Flat-WF zero-bias & faint-star SNR taper */
    pywfs_solve_cfg_t cfg; memset(&cfg, 0, sizeof(cfg));
    cfg.hotstart_mode=0; cfg.reg_mode=1; cfg.use_alpha=0; cfg.flux_conserve=1;
    cfg.gemv_prec=1; cfg.n_gn_c=2; cfg.n_cg_c=4; cfg.n_gn_f_cold=3; cfg.n_cg_f_cold=5;
    cfg.lam_lap=2.2f; cfg.lam_null=0.55f; cfg.lam_l2=0.002f; cfg.ws_jacobi=2; cfg.ron_e=1.5f;
    float *m_out = pywfs_aligned_calloc(ctx4->n_mode, 4);
    float *phi_zero = pywfs_aligned_calloc(npp, 4);
    pywfs_solve_stats_t st;
    fwd_os2(ctx4, phi_zero, 120000.0f, y_img);
    pywfs_fft_solve_frame_ex(ctx4, y_img, NULL, NULL, NULL, &cfg, m_out, NULL, NULL, &st);
    float flat_rms = st.rms_rad;
    float lj_bright = ctx4->fine.junc_lam_scale;

    fwd_os2(ctx4, phi_zero, 300.0f, y_img);
    pywfs_fft_solve_frame_ex(ctx4, y_img, NULL, NULL, NULL, &cfg, m_out, NULL, NULL, &st);
    float lj_faint = ctx4->fine.junc_lam_scale;
    printf("flat_rms=%.3e lj_bright=%.4f lj_faint=%.6f\n", flat_rms, lj_bright, lj_faint);

    /* 5. 4-island bright-star closed-loop stability under >Nyquist fitting error */
    float *phi_fit = pywfs_aligned_calloc(npp, 4);
    int nwf = ctx4->fine.n_wf;
    for (int p=0; p<np; p++) {
        int y = ctx4->fine.pup_yx[p] / nwf, x = ctx4->fine.pup_yx[p] % nwf;
        phi_fit[p] = 0.55f * sinf(0.85f*x + 0.65f*y) + 0.45f * cosf(0.75f*x - 0.90f*y);
    }
    for (int m=0; m<ctx4->n_mode; m++) {
        double s = 0.0;
        const float *rp = ctx4->p2m + (size_t)m*npp;
        const float *rm = ctx4->m2p + (size_t)m*npp;
        for (int p=0; p<np; p++) s += (double)rp[p]*phi_fit[p];
        for (int p=0; p<np; p++) phi_fit[p] -= (float)s * rm[p];
    }
    double fit_s2 = 0.0;
    for (int p=0; p<np; p++) fit_s2 += (double)phi_fit[p]*phi_fit[p];
    double fit_rms = sqrt(fit_s2 / np);
    float *c_dm = pywfs_aligned_calloc(ctx4->n_mode, 4);
    float *phi_res = pywfs_aligned_calloc(npp, 4);
    cfg.ron_e = 0.3f;
    for (int it=0; it<40; it++) {
        memcpy(phi_res, phi_fit, (size_t)np*4);
        for (int m=0; m<ctx4->n_mode; m++) {
            float c = c_dm[m]; if (fabsf(c) < 1e-12f) continue;
            const float *rm = ctx4->m2p + (size_t)m*npp;
            for (int p=0; p<np; p++) phi_res[p] += c * rm[p];
        }
        fwd_os2(ctx4, phi_res, 120000.0f, y_img);
        pywfs_fft_solve_frame_ex(ctx4, y_img, NULL, NULL, NULL, &cfg, m_out, NULL, NULL, &st);
        for (int m=0; m<ctx4->n_mode; m++) c_dm[m] = 0.995f*c_dm[m] - 0.30f*m_out[m];
    }
    double fin_s2 = 0.0; float fin_pk = 0.0f;
    for (int p=0; p<np; p++) {
        fin_s2 += (double)phi_res[p]*phi_res[p];
        if (fabsf(phi_res[p]) > fin_pk) fin_pk = fabsf(phi_res[p]);
    }
    printf("cl_fit_rms=%.4f cl_fin_rms=%.4f cl_fin_pk=%.3f\n", fit_rms, sqrt(fin_s2/np), fin_pk);

    /* 6. Open-loop junction MAP prior: 1-island no-op, petal zero-bias & -2pi corner recovery */
    float *c_wrap = pywfs_aligned_calloc(ctx4->n_mode, 4);
    float *phi_pit = pywfs_aligned_calloc(npp, 4);
    int p_best = 0; float w_best = -1.0f;
    for (int p=0; p<np; p++) {
        if (ctx4->fine.junc_w[p] > w_best) { w_best = ctx4->fine.junc_w[p]; p_best = p; }
    }
    int yb = ctx4->fine.pup_yx[p_best] / nwf, xb = ctx4->fine.pup_yx[p_best] % nwf;
    uint8_t qb = ctx4->fine.wf_quad[ctx4->fine.pup_yx[p_best]];
    for (int p=0; p<np; p++) {
        if (ctx4->fine.wf_quad[ctx4->fine.pup_yx[p]] != qb) continue;
        int y = ctx4->fine.pup_yx[p] / nwf, x = ctx4->fine.pup_yx[p] % nwf;
        float d2 = (float)((y - yb)*(y - yb) + (x - xb)*(x - xb));
        phi_pit[p] = -6.2831853f * expf(-d2 / 25.0f);
    }
    for (int m=0; m<ctx4->n_mode; m++) {
        double s = 0.0;
        const float *rp = ctx4->p2m + (size_t)m*npp;
        for (int p=0; p<np; p++) s += (double)rp[p]*phi_pit[p];
        c_wrap[m] = (float)s;
    }
    /* Normalize so initial corner DM pit reaches exact -2*pi rad */
    float pit_min = 0.0f;
    memset(phi_res, 0, (size_t)np*4);
    for (int m=0; m<ctx4->n_mode; m++) {
        const float *rm = ctx4->m2p + (size_t)m*npp;
        for (int p=0; p<np; p++) phi_res[p] += c_wrap[m] * rm[p];
    }
    for (int p=0; p<np; p++) if (phi_res[p] < pit_min) pit_min = phi_res[p];
    float sc_w = (pit_min < -0.5f) ? (-6.2831853f / pit_min) : 1.0f;
    for (int m=0; m<ctx4->n_mode; m++) c_wrap[m] *= sc_w;

    /* Verify flat per-island petal piston produces exact 0 in L_junc */
    double pet_junc_max = 0.0;
    for (int p=0; p<np; p++) {
        const int32_t *nb = ctx4->fine.nbr_idx + (size_t)p*PYWFS_FFT_MAX_NBR;
        float wp = ctx4->fine.junc_w[p];
        float vp = 2.0f * (float)ctx4->fine.wf_quad[ctx4->fine.pup_yx[p]];
        float acc = 0.0f;
        for (int j=0; j<ctx4->fine.nbr_cnt[p]; j++) {
            int q = nb[j];
            float vq = 2.0f * (float)ctx4->fine.wf_quad[ctx4->fine.pup_yx[q]];
            acc += 0.5f * (wp + ctx4->fine.junc_w[q]) * (vp - vq);
        }
        if (fabs(acc) > pet_junc_max) pet_junc_max = fabs(acc);
    }

    /* Run 25 closed-loop frames (flat atm, low leak a=0.996, lat_fr=1.0) with dm_ptr=c_dm */
    memcpy(c_dm, c_wrap, (size_t)ctx4->n_mode*4);
    ctx4->ring_cnt = 0u;
    cfg.lat_fr = 1.0f;
    for (int it=0; it<25; it++) {
        memset(phi_res, 0, (size_t)np*4);
        for (int m=0; m<ctx4->n_mode; m++) {
            float c = c_dm[m]; if (fabsf(c) < 1e-12f) continue;
            const float *rm = ctx4->m2p + (size_t)m*npp;
            for (int p=0; p<np; p++) phi_res[p] += c * rm[p];
        }
        fwd_os2(ctx4, phi_res, 120000.0f, y_img);
        pywfs_fft_solve_frame_ex(ctx4, y_img, c_dm, NULL, NULL, &cfg, m_out, NULL, NULL, &st);
        for (int m=0; m<ctx4->n_mode; m++) c_dm[m] = 0.996f*c_dm[m] - 0.35f*m_out[m];
    }
    float wrap_pk = 0.0f;
    for (int p=0; p<np; p++) if (fabsf(phi_res[p]) > wrap_pk) wrap_pk = fabsf(phi_res[p]);
    printf("isl1_m2pT=%d pet_junc=%.3e wrap_fin_pk=%.3f\n",
           ctx1->has_m2p_T, pet_junc_max, wrap_pk);

    pywfs_pool_free(&ctx1->pool);
    pywfs_pool_free(&ctx4->pool);
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc", "-O2", "-march=native",
            f"-I{inc_cacao}", f"-I{inc_env}", f"-I{INST / 'include'}",
            str(src_c),
            f"-L{lib_inst}", f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools", "-lcfitsio", "-lfftw3f", "-lm", "-lpthread",
            "-o", str(exe_c),
        ],
        env,
        work,
    )
    out = run_cmd([str(exe_c), str(cal_1isl), str(cal_4isl)], env, work).stdout
    kv = {}
    for tok in out.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            kv[k] = float(v)
    assert int(kv["isl1_has_junc"]) == 0, f"1-island pupil must disable L_junc: {out}"
    assert int(kv["isl1_m2pT"]) == 0, f"1-island pupil must skip m2p_T allocation: {out}"
    assert int(kv["isl4_has_junc"]) == 1, f"4-island pupil must enable L_junc: {out}"
    assert 0.05 <= kv["nz_frac"] <= 0.35, f"Unexpected L_junc support fraction: {out}"
    assert kv["sym"] < 1e-6, f"L_junc symmetry violated: {out}"
    assert kv["par2d"] < 1e-5, f"L_junc 2D vs compact mismatch: {out}"
    assert kv["os2_grad_err"] < 5e-4, f"osamp=2 FD gradient mismatch: {out}"
    assert kv["hess_sym"] < 1e-5, f"osamp=2 Hessian symmetry violated: {out}"
    assert kv["flat_rms"] < 1e-4, f"Flat-WF zero-bias violated: {out}"
    assert kv["lj_faint"] < 0.005 * kv["lj_bright"], f"Faint-star L_junc taper too weak: {out}"
    assert kv["cl_fin_rms"] < 1.25 * kv["cl_fit_rms"], f"4-island CL diverged: {out}"
    assert kv["cl_fin_pk"] < 3.5, f"4-island CL corner peak runaway: {out}"
    assert kv["pet_junc"] < 1e-6, f"Flat island petals must be in exact null space of L_junc: {out}"
    assert kv["wrap_fin_pk"] < 1.5, f"Open-loop L_junc must pull -2pi corner wrap back: {out}"


def test_outres_monochromatic_residual(tmp_path: Path):
    """Verify optional .outres signed normalized monochromatic residual export (osamp=1 & osamp=2).

    Checks:
      1. Zero outside .inresmask and exact zero-sum over the mask.
      2. Signed negative dark-subtracted RON pixels are NOT clamped to zero.
      3. >10x turbulence-clutter reduction vs standard imWFS2 (Y_norm - wfsref_norm)
         in both zero-FFT (.res_fresh_fwd=OFF) and exact (.res_fresh_fwd=ON) modes.
      4. Both osamp=1 and osamp=2 unpacking paths produce consistent residuals.
    """
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_cam, nact, n_mode = 64, 16, 32
    pup_sep = 0.50

    modes_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "cmdm_res.fits", modes_dm.astype(np.float32), overwrite=True)

    for osamp in (1, 2):
        n_fft = n_cam * osamp
        n_wf = n_fft // 2
        yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
        c = 0.5 * (n_wf - 1)
        r = np.hypot(xx - c, yy - c) / (0.44 * n_wf)
        pup = ((r <= 1.0) & (r >= 0.22)).astype(np.float64)
        pup[np.abs(yy - c) < 1.2 * osamp] = 0.0
        pup[np.abs(xx - c) < 1.2 * osamp] = 0.0

        def sim_cam(phi_2d: np.ndarray, flux: float = 1e6) -> np.ndarray:
            hi = sim_pywfs_exact(pup, phi_2d, n_fft, pup_sep, flux=flux)
            if osamp == 1:
                return hi.astype(np.float32)
            return hi.reshape(n_cam, osamp, n_cam, osamp).sum(axis=(1, 3)).astype(np.float32)

        wfs_ref = sim_cam(np.zeros((n_wf, n_wf)), flux=1e6)
        calname = f"cal_res_os{osamp}"
        fits.writeto(work / f"pup_os{osamp}.fits", pup.astype(np.float32), overwrite=True)
        fits.writeto(work / f"wref_os{osamp}.fits", wfs_ref, overwrite=True)
        run_cmd(
            [
                str(BIN / "cacao-fpsexec-pywfsfftcal"),
                "-n",
                f"fftcal_res_os{osamp}",
                "exec",
                f".inwfsref=wref_os{osamp}.fits",
                ".indmmodes=cmdm_res.fits",
                f".inpup=pup_os{osamp}.fits",
                f".outcaldir={calname}",
                ".lambda_um=1.205",
                f".pup_sep={pup_sep}",
                ".dm_diam=0.90",
                ".if_coupling=0.15",
                f".osamp={osamp}",
                ".gain_cal=OFF",
            ],
            env,
            work,
        )

        # Nontrivial wfsmask (exclude outer 4-px border, keep dark interior spider troughs)
        ym, xm = np.indices((n_cam, n_cam))
        rmask = ((ym >= 4) & (ym < n_cam - 4) & (xm >= 4) & (xm < n_cam - 4)).astype(np.float32)
        fits.writeto(work / f"rmask_os{osamp}.fits", rmask, overwrite=True)

        # Smooth aberrated wavefront (~0.55 rad RMS) that generates strong imWFS2 turbulence clutter
        act = pup > 0.5
        u = (xx - c) / (0.44 * n_wf)
        v = (yy - c) / (0.44 * n_wf)
        phi_ab = 0.55 * np.cos(1.8 * u + 1.1 * v) - 0.45 * np.sin(2.4 * u - 1.5 * v) + 0.35 * (u**2 - v**2)
        phi_ab = np.where(act, phi_ab - np.mean(phi_ab[act]), 0.0)
        phi_ab *= 0.55 / float(np.std(phi_ab[act]))
        y_clean = sim_cam(phi_ab, flux=1e5)

        # Inject explicit negative signed dark-subtracted RON value into a dark masked center pixel
        cy, cx = n_cam // 2, n_cam // 2
        y_signed = y_clean.copy()
        y_signed[cy, cx] = -25.0  # dark trough pixel with negative dark-sub value
        assert rmask[cy, cx] > 0.5

        imwfs2_ref = (rmask * wfs_ref) / float(np.sum(rmask * wfs_ref))
        imwfs2_y = (rmask * y_signed) / float(np.sum(rmask * y_signed))
        imwfs2_norm = float(np.linalg.norm(imwfs2_y - imwfs2_ref))

        for fresh_mode in ("OFF", "ON"):
            tag = f"os{osamp}_{fresh_mode.lower()}"
            in_fits = work / f"in_{tag}.fits"
            out_res_fits = work / f"res_{tag}.fits"
            fits.writeto(in_fits, y_signed.astype(np.float32), overwrite=True)
            # Run 2 identical frames in temporal warm-start so fresh_fwd=OFF sees converged I_hat too
            init_cmd = (
                f"iofits.loadfits {in_fits.name} @S:wfs_{tag} 1; "
                f"iofits.loadfits rmask_os{osamp}.fits @S:msk_{tag} 1; "
                f"cacao-fpsexec-pywfsfft -n fft_{tag} fpsinit "
                f".inwfs=wfs_{tag} .outcoeff=cf_{tag} .outres=res_{tag} .inresmask=msk_{tag} "
                f".caldir={calname} .nthreads=2 .base_cpu=-2 .hotstart_mode=3 "
                f".n_gn_c=3 .n_cg_c=4 .n_gn_f_cold=3 .n_cg_f_cold=4 .n_gn_rti=2 .n_cg_rti=4 "
                f".pub_res=ON .res_fresh_fwd={fresh_mode} .use_alpha=OFF; "
                f"milk-fps-set -q fft_{tag}.procinfo.loopcntMax=2 fft_{tag}.procinfo.triggermode=0"
            )
            run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
            run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", f"fft_{tag}", "run"], env, work)
            save_cmd = (
                f"iofits.saveFITS res_{tag} {out_res_fits.name}; "
                f"milk-fps-rm -f -q --ignore-missing fft_{tag}; "
                f"milk-stream-rm -q --ignore-missing wfs_{tag} msk_{tag} cf_{tag} res_{tag}"
            )
            run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)

            res = np.asarray(fits.getdata(out_res_fits), dtype=np.float64)
            assert res.shape == (n_cam, n_cam)
            # 1. Exact zero outside mask and zero-sum inside mask
            assert float(np.max(np.abs(res[rmask == 0]))) == 0.0
            assert abs(float(np.sum(res))) < 1e-6, f"{tag}: residual sum={float(np.sum(res)):.3e}"
            # 2. Signed Y preserved (negative pixel not clamped to zero)
            expected_neg_contrib = -25.0 / float(np.sum(rmask * y_signed))
            assert res[cy, cx] < expected_neg_contrib * 0.5, (
                f"{tag}: negative signed pixel was clamped or lost: res[cy,cx]={res[cy,cx]:.3e}, "
                f"expected <= {expected_neg_contrib:.3e}"
            )
            # 3. Massive turbulence-clutter suppression vs imWFS2 (excluding the injected test spike)
            res_nospike = res.copy()
            res_nospike[cy, cx] = 0.0
            res_norm = float(np.linalg.norm(res_nospike))
            ratio = imwfs2_norm / max(res_norm, 1e-12)
            assert ratio > 10.0, (
                f"{tag}: expected >10x turbulence clutter reduction vs imWFS2, "
                f"got {ratio:.2f}x (imwfs2={imwfs2_norm:.4e}, outres={res_norm:.4e})"
            )


def test_generic_k_island_petalcal_and_unwrapper(tmp_path: Path):
    """Verify pupil-agnostic C pywfsdictcal, pywfspetalcal & pywfspetal across 3-, 4-, and 6-island pupils.

    Tests automatic Voronoi spider-edge graph discovery (K=3/4/6, M=3/4/6), zero-sum K-island DM
    modes, polychromatic Even+Odd matched-filter discrimination, live MILK SHM unwrapping on
    arbitrary islands (3-island and 6-island ELT-like), and pure-C GRIC dict build on 6 islands.
    """
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 96, 48, 16, 24
    pup_sep = 0.50
    lam0 = 1.22
    bw_frac = 0.20
    chrom_sep = -0.035

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    dx, dy = xx - c, yy - c
    rr = np.hypot(dx, dy) / (0.44 * n_wf)
    ang = np.arctan2(dy, dx)
    modes_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "cmdm_k.fits", modes_dm.astype(np.float32), overwrite=True)

    def make_k_spider_pupil(k_arms: int) -> np.ndarray:
        p = ((rr <= 1.0) & (rr >= 0.24)).astype(np.float64)
        for j in range(k_arms):
            th = (j + 0.5) * (2.0 * math.pi / k_arms)
            # Distance from half-ray at angle th
            ux, uy = math.cos(th), math.sin(th)
            proj = dx * ux + dy * uy
            perp = np.abs(-dx * uy + dy * ux)
            p[(proj > 0.0) & (perp < 1.45)] = 0.0
        return p

    def sim_poly_pywfs(pup_2d: np.ndarray, opd_um: np.ndarray) -> np.ndarray:
        l_lo = lam0 * (1.0 - 0.5 * bw_frac)
        l_hi = lam0 * (1.0 + 0.5 * bw_frac)
        dl = (l_hi - l_lo) / 5.0
        lams = np.array([l_lo + (i + 0.5) * dl for i in range(5)], dtype=np.float64)
        pad = (n_fft - n_wf) // 2
        out = np.zeros((n_fft, n_fft), dtype=np.float64)
        for l in lams:
            sc = 1.0 + chrom_sep * ((l - lam0) / lam0)
            mfoc = build_pyr_mask(n_fft, pup_sep * sc, fstop_frac=0.45)
            E = np.zeros((n_fft, n_fft), dtype=np.complex128)
            E[pad : pad + n_wf, pad : pad + n_wf] = pup_2d * np.exp(1j * (2.0 * math.pi / l) * opd_um)
            Ew = np.fft.ifft2(np.fft.fft2(E) * mfoc)
            out += (Ew.real**2 + Ew.imag**2) / len(lams)
        return (out * (1e6 / max(float(np.sum(out)), 1e-18))).astype(np.float32)

    wfsmask = np.ones((n_fft, n_fft), dtype=np.float32)
    fits.writeto(work / "wfsmask_k.fits", wfsmask, overwrite=True)

    for k_isl in (3, 4, 6):
        pup = make_k_spider_pupil(k_isl)
        wref = sim_poly_pywfs(pup, np.zeros_like(pup))
        fits.writeto(work / f"pup_{k_isl}.fits", pup.astype(np.float32), overwrite=True)
        fits.writeto(work / f"wref_{k_isl}.fits", wref, overwrite=True)

        caldir = work / f"cal_{k_isl}isl"
        run_cmd(
            [
                str(BIN / "cacao-fpsexec-pywfsfftcal"),
                "-n", f"fftcal_k{k_isl}", "exec",
                f".inwfsref=wref_{k_isl}.fits",
                ".indmmodes=cmdm_k.fits",
                f".inpup=pup_{k_isl}.fits",
                f".outcaldir={caldir.name}",
                f".lambda_um={lam0}",
                f".pup_sep={pup_sep}",
                ".fstop_frac=0.45",
                ".dm_diam=0.90",
                ".if_coupling=0.15",
                ".gain_cal=OFF",
            ],
            env,
            work,
        )
        assert (caldir / "island_id_f.fits").exists()
        assert (caldir / "island_id_c.fits").exists()

        # Verify pure-C pywfsdictcal on 6-island ELT-style pupil
        if k_isl == 6:
            dictdir6 = work / "dict_6isl"
            run_cmd(
                [
                    str(BIN / "cacao-pyrwfs-dictbuild"),
                    "--caldir", str(caldir),
                    "--outdir", str(dictdir6),
                    "--n-petals", "400",
                    "--n-gusts", "200",
                    "--bin", "4",
                    "--pca-dim", "32",
                    "--maxcl", "64",
                    "--ncpu", "2",
                    "--seed", "11",
                ],
                env,
                work,
            )
            dmeta = json.loads((dictdir6 / "dict_meta.json").read_text(encoding="utf-8"))
            assert dmeta["n_islands"] == 6
            assert dmeta["n_dict"] == 600
            assert dmeta["noiseless"] is True
            assert (dictdir6 / "features.bin").exists()
            assert (dictdir6 / "clusterdat").is_dir()

        # Calibrate generic K-island petal filters via pure-C cacao-pyrwfs-petalcal
        pcaldir = work / f"pcal_{k_isl}isl"
        run_cmd(
            [
                str(BIN / "cacao-pyrwfs-petalcal"),
                "--caldir", str(caldir),
                "--wfsref", str(work / f"wref_{k_isl}.fits"),
                "--wfsmask", str(work / "wfsmask_k.fits"),
                "--cm-dm", str(work / "cmdm_k.fits"),
                "--dm2", str(work / "cmdm_k.fits"),
                "--dm2-diam", "0.90",
                "--dm2-if", "0.15",
                "--lam-v2-um", "0.75",
                "--outdir", str(pcaldir),
                "--lambda-um", f"{lam0}",
                "--bw-frac", f"{bw_frac}",
                "--n-lam", "5",
                "--chrom-sep", f"{chrom_sep}",
                "--gopt", "1.0",
            ],
            env,
            work,
        )
        pmeta = json.loads((pcaldir / "petal_meta.json").read_text(encoding="utf-8"))
        assert pmeta["n_islands"] == k_isl, f"Expected K={k_isl} islands, got {pmeta}"
        assert pmeta["n_edges"] == k_isl, f"Expected M={k_isl} spider edges, got {pmeta}"
        assert pmeta["wfsref_corr"] > 0.995, f"Low poly wfsref corr for K={k_isl}: {pmeta}"
        assert 0.85 * lam0 <= pmeta["p_eq_um"] <= 1.15 * lam0
        assert pmeta["use_sign_recommended"] == 1
        assert pmeta["has_v2"] == 1

        # Verify K-island DM modes are zero-sum across all K islands
        dm_m = np.asarray(fits.getdata(pcaldir / "petal_dm_modes.fits"), dtype=np.float64)
        assert dm_m.shape == (k_isl, nact, nact)
        assert float(np.max(np.abs(dm_m.sum(axis=0)))) < 1e-5

        # Verify LWE offload projector (zm mode) & DM2 Vernier projector (negative step_mode)
        off_M = np.asarray(fits.getdata(pcaldir / "petal_off_M.fits"), dtype=np.float64)
        v2_M = np.asarray(fits.getdata(pcaldir / "petal_v2_M.fits"), dtype=np.float64)
        assert off_M.shape == (k_isl, nact * nact)
        assert v2_M.shape == (k_isl, nact * nact)
        p_eq = float(pmeta["p_eq_um"])
        v2_step_opd = p_eq - round(p_eq / 0.75) * 0.75  # negative (~ -0.29 um for 1.22 on 0.75)
        assert v2_step_opd < -0.15
        y_a, x_a = np.mgrid[:nact, :nact] - 0.5 * (nact - 1)
        rn_a = np.hypot(x_a, y_a) / (0.5 * (nact - 1))
        defocus_dm = (2.0 * rn_a**2 - 1.0).ravel()
        assert float(np.max(np.abs(off_M @ defocus_dm))) < 0.05
        assert float(np.max(np.abs(v2_M @ defocus_dm))) < 0.05
        for q in range(k_isl):
            resp_off = off_M @ dm_m[q].ravel()
            exp_off = np.full(k_isl, -1.0 / k_isl)
            exp_off[q] = 1.0 - 1.0 / k_isl
            assert np.allclose(resp_off, exp_off, atol=0.12), f"K={k_isl} off_M[{q}]: {resp_off} vs {exp_off}"
            dm2_step = dm_m[q].ravel() * (v2_step_opd / p_eq)
            resp_v2 = v2_M @ dm2_step
            exp_v2 = np.full(k_isl, -1.0 / (k_isl - 1))
            exp_v2[q] = 1.0
            assert np.allclose(resp_v2, exp_v2, atol=0.15), f"K={k_isl} v2_M[{q}]: {resp_v2} vs {exp_v2}"

        # Verify direct caldir-free --pup mode (MVM loops) on K=4 with 2x-oversized pupil FITS
        if k_isl == 4:
            pup_hi = np.kron(pup, np.ones((2, 2), dtype=np.float64)).astype(np.float32)
            fits.writeto(work / "pup_4_hi.fits", pup_hi, overwrite=True)
            pcal_mvm = work / "pcal_4isl_mvm"
            run_cmd(
                [
                    str(BIN / "cacao-pyrwfs-petalcal"),
                    "--pup", str(work / "pup_4_hi.fits"),
                    "--pup-sep", f"{pup_sep}",
                    "--fstop-frac", "0.45",
                    "--wfsref", str(work / f"wref_{k_isl}.fits"),
                    "--wfsmask", str(work / "wfsmask_k.fits"),
                    "--cm-dm", str(work / "cmdm_k.fits"),
                    "--dm-diam", "0.90",
                    "--if-coupling", "0.15",
                    "--dm2", str(work / "cmdm_k.fits"),
                    "--dm2-diam", "0.90",
                    "--dm2-if", "0.15",
                    "--lam-v2-um", "0.75",
                    "--outdir", str(pcal_mvm),
                    "--lambda-um", f"{lam0}",
                    "--bw-frac", f"{bw_frac}",
                    "--n-lam", "5",
                    "--chrom-sep", f"{chrom_sep}",
                    "--gopt", "1.0",
                ],
                env,
                work,
            )
            pm_mvm = json.loads((pcal_mvm / "petal_meta.json").read_text(encoding="utf-8"))
            assert pm_mvm["n_islands"] == 4
            assert pm_mvm["wfsref_corr"] > 0.995
            assert pm_mvm["has_v2"] == 1
            assert abs(pm_mvm["p_eq_um"] - pmeta["p_eq_um"]) < 0.005

        # Verify matched filter response & live SHM pyWFSpetal unwrapper on K=3 and K=6
        W_all = np.asarray(fits.getdata(pcaldir / "petal_wfs_M.fits"), dtype=np.float64)
        R_ev = np.asarray(fits.getdata(pcaldir / "petal_resp_ev.fits"), dtype=np.float64)
        k_ev = int(pmeta["k_ev"])
        assert W_all.shape == (k_ev + k_isl, n_fft * n_fft)
        assert R_ev.shape == (k_ev, k_isl)

        vor = np.asarray(fits.getdata(pcaldir / "petal_voronoi.fits"), dtype=np.uint8)
        ref_n = wref.astype(np.float64) / float(np.sum(wref))
        p_eq = float(pmeta["p_eq_um"])

        # Probe target island p_tgt with +1 p_eq and -1 p_eq wraps
        p_tgt = k_isl - 1
        for sign_w in (+1, -1):
            opd_w = np.where(vor == (p_tgt + 1), sign_w * p_eq, 0.0)
            i_w = sim_poly_pywfs(pup, opd_w).astype(np.float64)
            imwfs2 = (i_w / float(np.sum(i_w)) - ref_n).astype(np.float32)

            proj = W_all @ imwfs2.ravel()
            ev_v = proj[:k_ev]
            sg_v = proj[k_ev:]
            a_ev = [(float(R_ev[:, q] @ ev_v) / max(float(R_ev[:, q] @ R_ev[:, q]), 1e-12)) for q in range(k_isl)]
            assert a_ev[p_tgt] > 0.70, f"K={k_isl} sign={sign_w}: weak a_ev[{p_tgt}]={a_ev}"
            assert int(np.argmax(a_ev)) == p_tgt, f"K={k_isl} sign={sign_w}: wrong peak island {a_ev}"
            assert sign_w * sg_v[p_tgt] > 0.70, f"K={k_isl} sign={sign_w}: wrong chromatic sign {sg_v}"

            if k_isl in (3, 6):
                # Run live cacao-fpsexec-pywfspetal over real MILK SHM for 60 frames
                tag = f"pet_k{k_isl}_{'p' if sign_w > 0 else 'm'}"
                fits.writeto(work / f"{tag}_in.fits", imwfs2, overwrite=True)
                init_cmd = (
                    f"iofits.loadfits {tag}_in.fits @S:{tag}_wfs 1; "
                    f"cacao-fpsexec-pywfspetal -n {tag} fpsinit "
                    f".caldir={pcaldir.name} .inwfs={tag}_wfs .outdm={tag}_dm .outcmd={tag}_cmd "
                    f".enable=ON .use_sign=1 .alpha=0.10 .min_warmup=25 .settle_fr=5 "
                    f".th_even=0.60 .th_sign=0.50 .base_alpha=0.0; "
                    f"milk-fps-set -q {tag}.procinfo.loopcntMax=45 {tag}.procinfo.triggermode=0"
                )
                run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
                run_cmd([str(BIN / "cacao-fpsexec-pywfspetal"), "-n", tag, "run"], env, work)
                save_cmd = (
                    f"iofits.saveFITS {tag}_cmd {tag}_cmd.fits; "
                    f"iofits.saveFITS {tag}_dm {tag}_dm.fits; "
                    f"milk-fps-rm -f -q --ignore-missing {tag}; "
                    f"milk-stream-rm -q --ignore-missing {tag}_wfs {tag}_dm {tag}_cmd"
                )
                run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", save_cmd], env, work)
                cmd_v = np.asarray(fits.getdata(work / f"{tag}_cmd.fits"), dtype=np.float64).ravel()
                assert int(round(cmd_v[p_tgt])) == sign_w, (
                    f"K={k_isl} live pyWFSpetal failed jump: expected w[{p_tgt}]={sign_w}, got cmd={cmd_v}"
                )
                assert int(round(cmd_v[k_isl])) >= 1  # n_jumps >= 1
                dm_out = np.asarray(fits.getdata(work / f"{tag}_dm.fits"), dtype=np.float64)
                assert np.allclose(dm_out, sign_w * dm_m[p_tgt], atol=1e-4)


def test_pure_c_maskslave_and_biascal(tmp_path: Path):
    """Verify pure-C cacao-calib-maskslave and cacao-pyrwfs-biascal across all subcommands."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    ms = str(BIN / "cacao-calib-maskslave")
    bc = str(BIN / "cacao-pyrwfs-biascal")

    # 1. dilate-wfsmask (CO-cavity mode on 4-quadrant annular WFS mask + --compare)
    n_cam = 64
    wmask = np.zeros((n_cam, n_cam), dtype=np.float32)
    yy, xx = np.mgrid[:n_cam, :n_cam]
    for cy, cx in ((16, 16), (16, 48), (48, 16), (48, 48)):
        rr = np.hypot(xx - cx, yy - cy)
        wmask[(rr >= 5.0) & (rr <= 12.0)] = 1.0
    fits.writeto(work / "wm_in.fits", wmask, overwrite=True)
    out = run_cmd(
        [ms, "dilate-wfsmask", "--in", "wm_in.fits", "--out", "wm_dil.fits",
         "--radius", "2", "--mode", "cobs", "--compare", "wm_in.fits"],
        env, work,
    ).stdout
    assert "changed=1" in out
    wm_dil = fits.getdata(work / "wm_dil.fits")
    assert wm_dil.sum() > wmask.sum()
    # Re-comparing against itself must report changed=0
    out2 = run_cmd(
        [ms, "dilate-wfsmask", "--in", "wm_in.fits", "--out", "wm_dil2.fits",
         "--radius", "2", "--mode", "cobs", "--compare", "wm_dil.fits"],
        env, work,
    ).stdout
    assert "changed=0" in out2

    # 2. trim-spider-mask + harmonic-slave-dm (Laplacian = 0 on slaved CO & outer rim)
    dmx = 24
    yd, xd = np.mgrid[:dmx, :dmx] - 0.5 * (dmx - 1)
    rd = np.hypot(xd, yd)
    ctrl_m = ((rd >= 4.0) & (rd <= 9.0)).astype(np.float32)
    act_m = (rd <= 10.5).astype(np.float32)
    dmmap = np.where(ctrl_m > 0.5, 1.0, 0.0).astype(np.float32)
    # Build a 4-island annular pupil with X-spiders along x=y and x=-y
    yp, xp = np.mgrid[:64, :64] - 31.5
    rp = np.hypot(xp, yp) / 30.0
    pup = ((rp >= 0.30) & (rp <= 0.92) & (np.abs(xp - yp) > 1.8) & (np.abs(xp + yp) > 1.8)).astype(np.float32)
    fits.writeto(work / "pup4.fits", pup, overwrite=True)
    dmmap[np.abs(xd - yd) <= 0.6] = 0.05
    fits.writeto(work / "ctrl.fits", ctrl_m, overwrite=True)
    fits.writeto(work / "act.fits", act_m, overwrite=True)
    fits.writeto(work / "dmmap.fits", dmmap, overwrite=True)
    run_cmd(
        [ms, "trim-spider-mask", "--ctrl-mask", "ctrl.fits", "--dmmap", "dmmap.fits",
         "--spider-thr", "0.35", "--pup", "pup4.fits", "--dm-diam", "0.95", "--out", "ctrl_trim.fits"],
        env, work,
    )
    ctrim = fits.getdata(work / "ctrl_trim.fits")
    assert ctrim.sum() < ctrl_m.sum()

    # Create 12 smooth modes and verify discrete Laplacian == 0 on slaved actuators
    modes = np.zeros((12, dmx, dmx), dtype=np.float32)
    for m in range(12):
        modes[m] = np.sin(0.35 * (m + 1) * xd / 10.0 + 0.25 * yd / 10.0) * ctrl_m
    hdu = fits.PrimaryHDU(modes)
    hdu.header["PIN_TT"] = 1
    hdu.header["NPETPIN"] = 3
    hdu.writeto(work / "modes_in.fits", overwrite=True)
    run_cmd(
        [ms, "harmonic-slave-dm", "--modes", "modes_in.fits", "--ctrl-mask", "ctrl.fits",
         "--act-mask", "act.fits", "--null-petals", "--pup", "pup4.fits", "--dm-diam", "0.95",
         "--out", "modes_slv.fits"],
        env, work,
    )
    mslv = np.asarray(fits.getdata(work / "modes_slv.fits"), dtype=np.float64)
    # Discrete maximum principle: slaved values stay strictly within [min(active), max(active)]
    a_b = ctrl_m > 0.5
    s_b = (act_m > 0.5) & (~a_b)
    for m in range(12):
        assert mslv[m, s_b].min() >= mslv[m, a_b].min() - 1e-5
        assert mslv[m, s_b].max() <= mslv[m, a_b].max() + 1e-5
    # Verify FITS header preservation + fits-key subcommand
    assert run_cmd([ms, "fits-key", "--in", "modes_slv.fits", "--key", "PIN_TT"], env, work).stdout.strip() == "1"
    assert run_cmd([ms, "fits-key", "--in", "modes_slv.fits", "--key", "NPETPIN"], env, work).stdout.strip() == "3"
    assert run_cmd([ms, "fits-key", "--in", "modes_slv.fits", "--key", "NULLPET"], env, work).stdout.strip() == "1"

    # 3. align-kernel (fractional lag shift preserves centroid & zero tap 0)
    kern = np.zeros((6, 4, 4), dtype=np.float32)
    kern[2] = np.eye(4, dtype=np.float32)
    fits.writeto(work / "kern.fits", kern, overwrite=True)
    run_cmd([ms, "align-kernel", "--in", "kern.fits", "--target-lat", "2.6", "--out", "kern_al.fits"], env, work)
    kal = fits.getdata(work / "kern_al.fits")
    assert np.allclose(kal[0], 0.0)
    diags = np.array([np.mean(np.diag(kal[l])) for l in range(kal.shape[0])])
    centroid = float(np.sum(np.arange(kal.shape[0]) * diags) / np.sum(diags))
    assert abs(centroid - 2.6) < 1e-4

    # 4. biascal make-pokes + compute-templates + orth-template
    pk_out = run_cmd(
        [bc, "make-pokes", "--dmx", "24", "--dmy", "24", "--pup-diam-act", "20.0",
         "--lam-um", "1.22", "--sig-opd-nm", "150.0", "--n-seeds", "6", "--k-min", "4.0",
         "--k-max", "9.0", "--out", "pokes.fits"],
        env, work,
    ).stdout.strip().split()
    assert int(pk_out[0]) == 48
    pokes = fits.getdata(work / "pokes.fits")
    assert pokes.shape == (48, 24, 24)
    assert float(np.max(np.abs(pokes.mean(axis=0)))) < 1e-6  # exact antithetic zero-mean

    i0 = (wmask * 10.0 + (1.0 - wmask) * 2.0).astype(np.float32)
    ical = (wmask * (10.0 + 0.5 * np.linspace(-1, 1, n_cam)[None, :]) + (1.0 - wmask) * 1.2).astype(np.float32)
    fits.writeto(work / "i0.fits", i0, overwrite=True)
    fits.writeto(work / "ical.fits", ical, overwrite=True)
    bt_out = run_cmd(
        [bc, "compute-templates", "--i0", "i0.fits", "--ical", "ical.fits",
         "--wfsmask", "wm_in.fits", "--a-cal", "0.50", "--outdir", str(work / "bdir")],
        env, work,
    ).stdout
    assert "active=1" in bt_out
    bi = fits.getdata(work / "bdir/wfsbias_in.fits")
    assert abs(float(bi[wmask > 0.5].sum())) < 1e-5

    # Orthogonalize bias_in against a 4-row random filter bank
    rng = np.random.default_rng(7)
    bank = rng.standard_normal((4, n_cam * n_cam)).astype(np.float32)
    fits.writeto(work / "bank.fits", bank, overwrite=True)
    run_cmd(
        [bc, "orth-template", "--bias-in", str(work / "bdir/wfsbias_in.fits"),
         "--wfsmask", "wm_in.fits", "--basis", "bank.fits", "--out", "bi_orth.fits"],
        env, work,
    )
    bo = fits.getdata(work / "bi_orth.fits")
    assert abs(float(bo[wmask > 0.5].sum())) < 1e-5
    assert float(np.max(np.abs(bank @ bo.ravel()))) < 1e-5

    # 5. fit-dm-tt & build-tt-proj (coma- & island-piston-orthogonalized DM + modal projectors)
    ux_d = xd / 10.0
    uy_d = yd / 10.0
    rr_d = np.hypot(ux_d, uy_d)
    dm_tt = (0.35 * ux_d - 0.22 * uy_d + 0.40 * (3.0 * rr_d**2 - 2.0) * ux_d + 0.15).astype(np.float32)
    fits.writeto(work / "dm_tt.fits", dm_tt, overwrite=True)
    ft_vals = [
        float(v)
        for v in run_cmd(
            [ms, "fit-dm-tt", "--in", "dm_tt.fits", "--pup-diam-act", "20.0", "--rmin", "0.30", "--rmax", "0.98"],
            env, work,
        ).stdout.strip().split()
    ]
    assert abs(ft_vals[0] - 0.35) < 1e-4 and abs(ft_vals[1] - (-0.22)) < 1e-4

    run_cmd(
        [ms, "build-tt-proj", "--dmx", str(dmx), "--dmy", str(dmx), "--pup-diam-act", "20.0",
         "--rmin", "0.30", "--rmax", "0.98", "--pup", "pup4.fits", "--dm-diam", "0.95",
         "--out", "tt_proj.fits"],
        env, work,
    )
    proj_m = np.asarray(fits.getdata(work / "tt_proj.fits"), dtype=np.float64)
    assert proj_m.shape == (dmx * dmx, 2)
    tt_est = proj_m.T @ dm_tt.ravel()
    assert abs(tt_est[0] - 0.35) < 1e-3 and abs(tt_est[1] - (-0.22)) < 1e-3
    # Pure island step (zero tilt) must produce ~0 TT cross-talk
    isl_step = ((xd > 0) & (np.abs(yd) < np.abs(xd))).astype(np.float64)
    assert float(np.max(np.abs(proj_m.T @ isl_step.ravel()))) < 0.08

    # 6. fits-concat (3D row0-only + stats-json + csv-vistt) & mwhite-profile
    cat_dir = work / "cat"
    cat_dir.mkdir()
    fits.writeto(cat_dir / "st_001.fits", np.arange(3 * 2 * 8, dtype=np.float32).reshape(3, 2, 8), overwrite=True)
    fits.writeto(cat_dir / "st_002.fits", (100 + np.arange(2 * 2 * 8, dtype=np.float32)).reshape(2, 2, 8), overwrite=True)
    nc = int(run_cmd(
        [ms, "fits-concat", "--dir", str(cat_dir), "--prefix", "st_", "--digits-only", "--row0-only",
         "--tail", "4", "--max-cols", "6", "--out", str(work / "cat_out.fits"),
         "--stats-json", str(work / "cat_stats.json")],
        env, work,
    ).stdout.strip())
    assert nc == 4
    co = fits.getdata(work / "cat_out.fits")
    assert co.shape == (4, 6)
    cs = json.loads((work / "cat_stats.json").read_text(encoding="utf-8"))
    assert cs["n_frames"] == 4 and cs["n_modes"] == 6

    v_dir = work / "vcsv"
    v_dir.mkdir()
    v_arr = np.array([[2, 1.0, -1.0, 2.0, -2.0, 0.5, -0.5], [1, 0.5, 0.5, 1.0, 1.0, 0.2, 0.2]], dtype=np.float32)
    fits.writeto(v_dir / "aol2_vistt_step_001.fits", v_arr, overwrite=True)
    run_cmd(
        [ms, "fits-concat", "--dir", str(v_dir), "--prefix", "aol2_vistt_step_",
         "--csv-vistt", str(work / "vistt.csv"), "--sci-start", "1", "--period", "1.0"],
        env, work,
    )
    csv_lines = (work / "vistt.csv").read_text(encoding="utf-8").strip().splitlines()
    assert len(csv_lines) == 3 and csv_lines[1].startswith("1,settle,") and csv_lines[2].startswith("2,science,")

    acf = np.zeros((16, 64), dtype=np.float32)
    acf[:, 1] = 0.2
    acf[:, 3] = 0.1
    fits.writeto(work / "mw_acf.fits", acf, overwrite=True)
    fits.writeto(work / "mw_q.fits", np.ones(16, dtype=np.float32) * 5.0, overwrite=True)
    fits.writeto(work / "mw_p.fits", np.ones(16, dtype=np.float32) * 0.01, overwrite=True)
    run_cmd(
        [ms, "mwhite-profile", "--acf", "mw_acf.fits", "--tcorr", "mw_q.fits", "--pred", "mw_p.fits",
         "--n-samp", "512", "--causal-lag", "3", "--blocksize", "8", "--out", "mw_prof.json"],
        env, work,
    )
    mwp = json.loads((work / "mw_prof.json").read_text(encoding="utf-8"))
    assert mwp["n_modes"] == 16 and abs(mwp["rho_b0_signed"][0] - 0.2) < 1e-5 and abs(mwp["pred_mode_nm"][0] - 10.0) < 1e-4


def test_cli_wrappers_and_help(tmp_path: Path):
    """Verify CLI wrappers and milk-cli Bash commands expose clean help output."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    for tool in ("cacao-fpsexec-pywfsfftcal", "cacao-fpsexec-pywfsfft",
                 "cacao-fpsexec-pywfsdictcal", "cacao-fpsexec-pywfspetalcal",
                 "cacao-fpsexec-pywfspetal",
                 "cacao-calib-maskslave", "cacao-pyrwfs-biascal",
                 "cacao-pyrwfs-fftcal", "cacao-pyrwfs-fft", "cacao-pyrwfs-dictbuild",
                 "cacao-pyrwfs-petalcal", "cacao-pyrwfs-petal"):
        out = run_cmd([str(BIN / tool), "-h"], env, work).stdout
        assert len(out.strip()) > 20


def test_generic_rnull_bf16_sparse_junc_and_pool_spin(tmp_path: Path):
    """Verify FP16/BF16 R_null (dense B & Q-factorized), sparse m2p_T, drop_unused & adaptive spin
    on a generic 3-island pupil (zero 4-island hardcoding)."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_fft, n_wf, nact, n_mode = 128, 64, 18, 40
    pup_sep = 0.50

    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    dy = yy - 0.5 * (n_wf - 1)
    dx = xx - 0.5 * (n_wf - 1)
    rr = np.hypot(dx, dy)
    pup = ((rr <= 0.44 * n_wf) & (rr >= 0.14 * n_wf)).astype(np.float64)
    for th in (0.15, 0.15 + 2.0 * math.pi / 3.0, 0.15 - 2.0 * math.pi / 3.0):
        proj = dx * math.cos(th) + dy * math.sin(th)
        perp = np.abs(-dx * math.sin(th) + dy * math.cos(th))
        pup[(proj >= 0.0) & (perp <= 1.8)] = 0.0

    wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=5e5)
    cm_dm = make_fourier_dm_modes(nact, n_mode)
    fits.writeto(work / "wfsref3.fits", wfsref, overwrite=True)
    fits.writeto(work / "cmdm3.fits", cm_dm, overwrite=True)
    fits.writeto(work / "pup3.fits", pup.astype(np.float32), overwrite=True)

    caldir = work / "cal_3isl_opt"
    run_cmd(
        [
            str(BIN / "cacao-pyrwfs-fftcal"),
            f".wfsref={work / 'wfsref3.fits'}",
            f".dmmodes={work / 'cmdm3.fits'}",
            f".outcaldir={caldir}",
            f".pup={work / 'pup3.fits'}",
            ".lambda_um=0.85",
            f".pup_sep={pup_sep}",
            ".dm_diam=0.92",
            ".if_coupling=0.15",
            ".gain_cal=0",
        ],
        env,
        work,
    )
    meta = json.loads((caldir / "cal_meta.json").read_text())
    assert meta["n_islands"] == 3

    src_c = work / "test_opt_harness.c"
    exe_c = work / "test_opt_harness"
    src_c.write_text(
        r"""
#define _GNU_SOURCE
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "pywfs_fft_core.h"

static float *ld_f32(const char *p, long *nx, long *ny) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    long x=sz[0], y=(na>=2)?sz[1]:1; float *b=malloc((size_t)x*y*4);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TFLOAT,fp,(LONGLONG)x*y,NULL,b,&any,&s); fits_close_file(f,&s);
    if(nx)*nx=x; if(ny)*ny=y; return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    size_t n=(size_t)sz[0]*((na>=2)?sz[1]:1); uint8_t *b=malloc(n);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TBYTE,fp,(LONGLONG)n,NULL,b,&any,&s); fits_close_file(f,&s); return b;
}
static void load_ctx(const char *cal, int force_q_rnull, pywfs_fft_ctx_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    char path[512]; long nf=0, nc=0, pg=0, pp=0, pm=0, bx=0, by=0;
    snprintf(path,512,"%s/pup_amp_f.fits",cal); float *pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_f.fits",cal); uint8_t *mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_f.fits",cal); float *mr=ld_f32(path,&nf,0);
    snprintf(path,512,"%s/mfoc_im_f.fits",cal); float *mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_f.fits",cal); float *pgf=ld_f32(path,&pg,0);
    snprintf(path,512,"%s/i_inc_f.fits",cal); float *iif=ld_f32(path,0,0);
    pywfs_level_init_ex(&ctx->fine,(int)nf,(int)pg,pf,mf,mr,mi,pgf,iif);
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/pup_amp_c.fits",cal); pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_c.fits",cal); mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_c.fits",cal); mr=ld_f32(path,&nc,0);
    snprintf(path,512,"%s/mfoc_im_c.fits",cal); mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_c.fits",cal); pgf=ld_f32(path,0,0);
    snprintf(path,512,"%s/i_inc_c.fits",cal); iif=ld_f32(path,0,0);
    pywfs_level_init(&ctx->coarse,(int)nc,pf,mf,mr,mi,pgf,iif); ctx->has_coarse=1;
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/p2m.fits",cal); float *p2mr=ld_f32(path,&pp,&pm);
    snprintf(path,512,"%s/m2p.fits",cal); float *m2pr=ld_f32(path,0,0);
    int nm=(int)pm, np=ctx->fine.n_pup, npp=ctx->fine.n_pup_pad;
    ctx->n_mode=nm; ctx->n_mode_hot=nm;
    ctx->p2m=pywfs_aligned_calloc((size_t)nm*npp,4);
    ctx->m2p=pywfs_aligned_calloc((size_t)nm*npp,4);
    for(int m=0;m<nm;m++){
        memcpy(ctx->p2m+(size_t)m*npp,p2mr+(size_t)m*np,(size_t)np*4);
        memcpy(ctx->m2p+(size_t)m*npp,m2pr+(size_t)m*np,(size_t)np*4);
    }
    pywfs_ctx_init_junc_dm(ctx, m2pr);
    free(p2mr); free(m2pr);
    pywfs_ctx_init_prolong_table(ctx);
    pywfs_ctx_init_lowprec(ctx);
    snprintf(path,512,"%s/b_null.fits",cal); float *br=force_q_rnull?NULL:ld_f32(path,&bx,&by);
    snprintf(path,512,"%s/q_dm.fits",cal); float *qr=ld_f32(path,0,0);
    snprintf(path,512,"%s/rnull_diag.fits",cal); float *rd=ld_f32(path,0,0);
    pywfs_ctx_init_rnull(ctx, br, force_q_rnull?0:(int)by, qr, rd, NULL, NULL, NULL, 4);
    free(br); free(qr); free(rd);
    pywfs_pool_init(&ctx->pool, 4, -2);
    pywfs_pool_set_inter_spin_us(&ctx->pool, 30u);
    ctx->flux_trans_ema=1.0f;
    ctx->phi_prev=pywfs_aligned_calloc(npp,4); ctx->chi_prev=pywfs_aligned_calloc(npp,4);
    ctx->dm_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->pf_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->dm_del_cur=pywfs_aligned_calloc(nm,4); ctx->dm_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_cur=pywfs_aligned_calloc(nm,4); ctx->pf_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->delta_c=pywfs_aligned_calloc(nm,4);
}
static double rel_diff(const float *a, const float *b, int n) {
    double e=0, d=0;
    for(int i=0;i<n;i++){ double x=a[i]-b[i]; e+=x*x; d+=(double)b[i]*b[i]; }
    return sqrt(e/(d+1e-18));
}
int main(int argc, char **argv) {
    const char *cal = argv[1];
    pywfs_fft_ctx_t cB, cQ;
    load_ctx(cal, 0, &cB);
    load_ctx(cal, 1, &cQ);
    int np=cB.fine.n_pup, nm=cB.n_mode, ncam=cB.fine.N_cam;

    /* Synthesize nonlinear multi-island aberrated WFS frame */
    float *dm = pywfs_aligned_calloc(nm, 4);
    float *Y  = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    for(int m=0;m<nm;m++) dm[m] = ((m%2)?1.0f:-1.0f) * 0.12f / (1.0f + 0.08f*m);
    for(int p=0;p<np;p++){
        float v=0.0f;
        for(int m=0;m<nm;m++) v += dm[m]*cB.m2p[(size_t)m*cB.fine.n_pup_pad + p];
        cB.fine.phi[p] = v + 0.35f * (float)(cB.fine.wf_quad[cB.fine.pup_yx[p]] == 2);
    }
    pywfs_level_build_ep(&cB.fine);
    pywfs_level_run_prop(&cB.pool, 4, &cB.fine, 0, 200000.0f, 0.0f, 0.25f, 0.25f, NULL, NULL);
    pywfs_level_unpack_ihat_2d(&cB.fine, Y);

    pywfs_solve_cfg_t cfg; memset(&cfg,0,sizeof(cfg));
    cfg.hotstart_mode=0; cfg.reg_mode=1; cfg.use_alpha=0; cfg.flux_conserve=1;
    cfg.n_gn_c=2; cfg.n_cg_c=3; cfg.n_gn_f_cold=3; cfg.n_cg_f_cold=4;
    cfg.lam_lap=1.5f; cfg.lam_null=0.55f; cfg.lam_l2=0.002f; cfg.ron_e=0.5f; cfg.lat_fr=1.0f;

    float *b32=calloc(nm,4), *b16=calloc(nm,4), *bbf=calloc(nm,4), *bdrop=calloc(nm,4);
    float *q32=calloc(nm,4), *q16=calloc(nm,4), *qbf=calloc(nm,4), *qdrop=calloc(nm,4);
    pywfs_solve_stats_t st;

    for(int pass=0; pass<3; pass++){
        cfg.gemv_prec = pass;
        cB.has_prev=0; cB.ring_cnt=0; cB.flux_trans_ema=1.0f;
        pywfs_fft_solve_frame_ex(&cB, Y, dm, NULL, NULL, &cfg, pass==0?b32:(pass==1?b16:bbf), NULL, NULL, &st);
        cQ.has_prev=0; cQ.ring_cnt=0; cQ.flux_trans_ema=1.0f;
        pywfs_fft_solve_frame_ex(&cQ, Y, dm, NULL, NULL, &cfg, pass==0?q32:(pass==1?q16:qbf), NULL, NULL, &st);
    }

    /* Drop unused FP32/BF16 shadows and verify exact parity + NULL safety */
    pywfs_ctx_rnull_drop_unused(&cB, 1);
    pywfs_ctx_rnull_drop_unused(&cQ, 1);
    cfg.gemv_prec = 1;
    cB.has_prev=0; cB.ring_cnt=0; cB.flux_trans_ema=1.0f;
    pywfs_fft_solve_frame_ex(&cB, Y, dm, NULL, NULL, &cfg, bdrop, NULL, NULL, &st);
    cQ.has_prev=0; cQ.ring_cnt=0; cQ.flux_trans_ema=1.0f;
    pywfs_fft_solve_frame_ex(&cQ, Y, dm, NULL, NULL, &cfg, qdrop, NULL, NULL, &st);

    printf("junc_sparse=%d/%d b_f16=%.3e b_bf16=%.3e q_f16=%.3e q_bf16=%.3e b_vs_q=%.3e drop_b=%.3e drop_q=%.3e dropped_f32=%d\n",
           cB.n_junc_eval, np,
           rel_diff(b16,b32,nm), rel_diff(bbf,b32,nm),
           rel_diff(q16,q32,nm), rel_diff(qbf,q32,nm),
           rel_diff(b32,q32,nm),
           rel_diff(bdrop,b16,nm), rel_diff(qdrop,q16,nm),
           (cB.rnull.B_f32 == NULL && cQ.rnull.Q_f32 == NULL) ? 1 : 0);

    pywfs_pool_free(&cB.pool); pywfs_pool_free(&cQ.pool);
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc", "-O2", "-march=native",
            f"-I{inc_cacao}", f"-I{inc_env}", f"-I{INST / 'include'}",
            str(src_c),
            f"-L{lib_inst}", f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools", "-lcfitsio", "-lfftw3f", "-lm", "-lpthread",
            "-o", str(exe_c),
        ],
        env,
        work,
    )
    out = run_cmd([str(exe_c), str(caldir)], env, work).stdout.strip()
    kv = {}
    for tok in out.split():
        if "=" in tok and "/" not in tok:
            k, v = tok.split("=", 1)
            kv[k] = float(v)
        elif tok.startswith("junc_sparse="):
            a, b = tok.split("=", 1)[1].split("/")
            kv["junc_eval"] = int(a)
            kv["n_pup"] = int(b)
    assert kv["junc_eval"] < kv["n_pup"], f"Expected sparse junc_eval < n_pup: {out}"
    assert kv["b_f16"] < 1e-3, f"Dense-B FP16 vs FP32 parity failed: {out}"
    assert kv["q_f16"] < 1e-3, f"Q-factorized FP16 vs FP32 parity failed: {out}"
    assert kv["b_bf16"] < 1.5e-2, f"Dense-B BF16 vs FP32 parity failed: {out}"
    assert kv["q_bf16"] < 1.5e-2, f"Q-factorized BF16 vs FP32 parity failed: {out}"
    assert kv["b_vs_q"] < 1e-3, f"Dense-B vs Q-factorized R_null parity failed: {out}"
    assert kv["drop_b"] < 1e-6 and kv["drop_q"] < 1e-6, f"drop_unused changed output: {out}"
    assert int(kv["dropped_f32"]) == 1, f"Expected FP32 R_null tables freed on AVX-512: {out}"


def test_dynamic_early_stop_and_interframe_refinement(tmp_path: Path):
    """Verify convergence-based dynamic early stopping and continuous Phase-B refinement.

    Covers BOTH AVX-512 2D (3-island N=96) and portable FFTW3F fallback (N=100):
      1. Dynamic coarse/fine/CG early stopping exits early on mild aberrations while running full
         outer GN iterations on large nonlinear aberrations (zero regressions when tolerances=0).
      2. Continuous inter-frame Phase-B refinement (coarse-delta V-cycle + fine GN polish) strictly
         reduces residual phase error & chi2 from an under-converged Phase-A hot-start, updates
         phi_prev & phi_ema monotonically, and honors stop_fn preemption cleanly.
      3. End-to-end cacao-fpsexec-pywfsfft FPS exposes dynamic & refinement parameters/telemetry.
    """
    env = make_env(tmp_path)
    work = tmp_path / "work"
    work.mkdir(parents=True, exist_ok=True)

    # 1. Calibrate 3-island AVX-512 N=96 and portable FFTW3F N=100
    cals = {}
    for tag, n_fft, seg3 in (("avx96", 96, True), ("fftw100", 100, False)):
        n_wf, nact, n_mode = n_fft // 2, 16, 24
        pup_sep = 0.50
        yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
        c = 0.5 * (n_wf - 1)
        rr = np.hypot(xx - c, yy - c)
        pup = ((rr <= 0.44 * n_wf) & (rr >= 0.16 * n_wf)).astype(np.float64)
        if seg3:
            th = np.arctan2(yy - c, xx - c)
            for a0 in (0.0, 2.0 * np.pi / 3.0, -2.0 * np.pi / 3.0):
                d = np.abs(np.arctan2(np.sin(th - a0), np.cos(th - a0)))
                pup[rr * np.sin(np.minimum(d, np.pi / 2.0)) < 1.3] = 0.0
        wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=2e5)
        cm_dm = make_fourier_dm_modes(nact, n_mode)
        fits.writeto(work / f"pup_{tag}.fits", pup.astype(np.float32), overwrite=True)
        fits.writeto(work / f"ref_{tag}.fits", wfsref.astype(np.float32), overwrite=True)
        fits.writeto(work / f"dm_{tag}.fits", cm_dm.astype(np.float32), overwrite=True)
        caldir = work / f"cal_{tag}"
        run_cmd(
            [
                str(BIN / "cacao-fpsexec-pywfsfftcal"),
                "-n", f"fcal_{tag}", "exec",
                f".inwfsref=ref_{tag}.fits",
                f".indmmodes=dm_{tag}.fits",
                f".inpup=pup_{tag}.fits",
                f".outcaldir=cal_{tag}",
                ".lambda_um=0.85",
                f".pup_sep={pup_sep}",
                ".dm_diam=0.92",
                ".if_coupling=0.15",
                ".gain_cal=0",
            ],
            env,
            work,
        )
        cals[tag] = (caldir, pup, n_fft, n_wf, pup_sep)

    # 2. C test harness exercising dynamic stopping + Phase-B refinement + preemption on both paths
    src_c = work / "test_dyn_refine.c"
    exe_c = work / "test_dyn_refine"
    src_c.write_text(
        r"""
#define _GNU_SOURCE
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pywfs_fft_core.h"

static float *ld_f32(const char *p, long *nx, long *ny) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    long x=sz[0], y=(na>=2)?sz[1]:1; float *b=malloc((size_t)x*y*4);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TFLOAT,fp,(LONGLONG)x*y,NULL,b,&any,&s); fits_close_file(f,&s);
    if(nx)*nx=x; if(ny)*ny=y; return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    size_t n=(size_t)sz[0]*((na>=2)?sz[1]:1); uint8_t *b=malloc(n);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TBYTE,fp,(LONGLONG)n,NULL,b,&any,&s); fits_close_file(f,&s); return b;
}
static void load_ctx(const char *cal, pywfs_fft_ctx_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    char path[512]; long nf=0, nc=0, pg=0, pp=0, pm=0, bx=0, by=0;
    snprintf(path,512,"%s/pup_amp_f.fits",cal); float *pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_f.fits",cal); uint8_t *mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_f.fits",cal); float *mr=ld_f32(path,&nf,0);
    snprintf(path,512,"%s/mfoc_im_f.fits",cal); float *mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_f.fits",cal); float *pgf=ld_f32(path,&pg,0);
    snprintf(path,512,"%s/i_inc_f.fits",cal); float *iif=ld_f32(path,0,0);
    pywfs_level_init_ex(&ctx->fine,(int)nf,(int)pg,pf,mf,mr,mi,pgf,iif);
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/pup_amp_c.fits",cal); pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_c.fits",cal); mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_c.fits",cal); mr=ld_f32(path,&nc,0);
    snprintf(path,512,"%s/mfoc_im_c.fits",cal); mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_c.fits",cal); pgf=ld_f32(path,0,0);
    snprintf(path,512,"%s/i_inc_c.fits",cal); iif=ld_f32(path,0,0);
    pywfs_level_init(&ctx->coarse,(int)nc,pf,mf,mr,mi,pgf,iif); ctx->has_coarse=1;
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/p2m.fits",cal); float *p2mr=ld_f32(path,&pp,&pm);
    snprintf(path,512,"%s/m2p.fits",cal); float *m2pr=ld_f32(path,0,0);
    int nm=(int)pm, np=ctx->fine.n_pup, npp=ctx->fine.n_pup_pad;
    ctx->n_mode=nm; ctx->n_mode_hot=nm;
    ctx->p2m=pywfs_aligned_calloc((size_t)nm*npp,4);
    ctx->m2p=pywfs_aligned_calloc((size_t)nm*npp,4);
    for(int m=0;m<nm;m++){
        memcpy(ctx->p2m+(size_t)m*npp,p2mr+(size_t)m*np,(size_t)np*4);
        memcpy(ctx->m2p+(size_t)m*npp,m2pr+(size_t)m*np,(size_t)np*4);
    }
    pywfs_ctx_init_junc_dm(ctx, m2pr);
    free(p2mr); free(m2pr);
    pywfs_ctx_init_prolong_table(ctx);
    pywfs_ctx_init_lowprec(ctx);
    snprintf(path,512,"%s/b_null.fits",cal); float *br=ld_f32(path,&bx,&by);
    snprintf(path,512,"%s/q_dm.fits",cal); float *qr=ld_f32(path,0,0);
    snprintf(path,512,"%s/rnull_diag.fits",cal); float *rd=ld_f32(path,0,0);
    pywfs_ctx_init_rnull(ctx, br, (int)by, qr, rd, NULL, NULL, NULL, 2);
    free(br); free(qr); free(rd);
    pywfs_pool_init(&ctx->pool, 2, -2);
    ctx->flux_trans_ema=1.0f;
    ctx->phi_prev=pywfs_aligned_calloc(npp,4); ctx->chi_prev=pywfs_aligned_calloc(npp,4);
    ctx->dm_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->pf_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->dm_del_cur=pywfs_aligned_calloc(nm,4); ctx->dm_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_cur=pywfs_aligned_calloc(nm,4); ctx->pf_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->delta_c=pywfs_aligned_calloc(nm,4);
}
static double phi_rms_err(const float *a, const float *b, int n) {
    double m = 0.0;
    for (int i=0;i<n;i++) m += (double)(a[i] - b[i]);
    m /= (double)(n > 0 ? n : 1);
    double s2 = 0.0;
    for (int i=0;i<n;i++) { double d = (double)(a[i] - b[i]) - m; s2 += d*d; }
    return sqrt(s2 / (double)(n > 0 ? n : 1));
}
static void synth_frame(pywfs_fft_ctx_t *ctx, float rms_target, float island_step, float *phi_true, float *Y) {
    int np = ctx->fine.n_pup, nw = ctx->fine.n_wf;
    double mean = 0.0;
    for (int p=0;p<np;p++) {
        int y = ctx->fine.pup_yx[p] / nw, x = ctx->fine.pup_yx[p] % nw;
        double u = (x - 0.5*(nw-1)) / (0.44*nw);
        double v = (y - 0.5*(nw-1)) / (0.44*nw);
        double ph = 0.7*u - 0.5*v + 0.45*cos(2.3*u + 1.4*v) + 0.35*sin(3.1*u - 2.1*v);
        phi_true[p] = (float)ph;
        mean += ph;
    }
    mean /= (double)np;
    double s2 = 0.0;
    for (int p=0;p<np;p++) { phi_true[p] -= (float)mean; s2 += (double)phi_true[p]*phi_true[p]; }
    float sc = rms_target / (float)sqrt(s2 / (double)np + 1e-12);
    mean = 0.0;
    for (int p=0;p<np;p++) {
        phi_true[p] = phi_true[p]*sc + island_step*(float)(ctx->fine.wf_quad[ctx->fine.pup_yx[p]] == 2);
        mean += phi_true[p];
    }
    mean /= (double)np;
    for (int p=0;p<np;p++) { phi_true[p] -= (float)mean; ctx->fine.phi[p] = phi_true[p]; }
    pywfs_level_build_ep(&ctx->fine);
    pywfs_level_run_prop(&ctx->pool, 2, &ctx->fine, 0, 200000.0f, 0.0f, 0.25f, 0.25f, NULL, NULL);
    pywfs_level_unpack_ihat_2d(&ctx->fine, Y);
}
typedef struct { int calls; int limit; } stop_cnt_t;
static int stop_after_n(void *u) {
    stop_cnt_t *sc = (stop_cnt_t *)u;
    sc->calls++;
    return (sc->calls > sc->limit) ? 1 : 0;
}

static void run_suite(const char *tag, const char *cal) {
    pywfs_fft_ctx_t ctx;
    load_ctx(cal, &ctx);
    int np = ctx.fine.n_pup, nm = ctx.n_mode, ncam = ctx.fine.N_cam;
    float *phi_small = calloc(np, 4), *phi_big = calloc(np, 4);
    float *Y_small = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    float *Y_big   = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    float *mout    = calloc(nm, 4);
    synth_frame(&ctx, 0.16f, 0.0f, phi_small, Y_small);
    synth_frame(&ctx, 1.20f, 0.45f, phi_big, Y_big);

    /* A. Fixed baseline (tolerances = 0) must run exact full counts */
    pywfs_solve_cfg_t cfg; memset(&cfg, 0, sizeof(cfg));
    cfg.hotstart_mode = 0; cfg.reg_mode = 1; cfg.use_alpha = 0; cfg.flux_conserve = 1;
    cfg.gemv_prec = 1; cfg.n_gn_c = 3; cfg.n_cg_c = 3; cfg.n_gn_f_cold = 2; cfg.n_cg_f_cold = 3;
    cfg.lam_lap = 1.5f; cfg.lam_null = 0.55f; cfg.lam_l2 = 0.002f; cfg.ron_e = 0.5f; cfg.gamma = 0.98f;
    pywfs_solve_stats_t st_fix, st_sm, st_bg;
    ctx.has_prev = 0;
    pywfs_fft_solve_frame_ex(&ctx, Y_small, NULL, NULL, NULL, &cfg, mout, NULL, NULL, &st_fix);
    double err_fix = phi_rms_err(ctx.fine.phi, phi_small, np);

    /* B. Dynamic early-stop on small vs large aberration (noiseless -> tight chi2/step tolerances) */
    cfg.coarse_step_tol = 0.08f;
    cfg.early_chi2_thr  = 0.05f;
    cfg.early_step_tol  = 0.12f;
    cfg.cg_rel_tol      = 0.15f;
    ctx.has_prev = 0;
    pywfs_fft_solve_frame_ex(&ctx, Y_small, NULL, NULL, NULL, &cfg, mout, NULL, NULL, &st_sm);
    double err_sm = phi_rms_err(ctx.fine.phi, phi_small, np);

    ctx.has_prev = 0;
    pywfs_fft_solve_frame_ex(&ctx, Y_big, NULL, NULL, NULL, &cfg, mout, NULL, NULL, &st_bg);
    double err_bg = phi_rms_err(ctx.fine.phi, phi_big, np);

    /* C. Continuous Phase-B refinement from under-converged hot-start Phase A (1f x 2) */
    pywfs_solve_cfg_t hcfg = cfg;
    hcfg.hotstart_mode = 3; hcfg.n_gn_rti = 1; hcfg.n_cg_rti = 2; hcfg.chi2_cold_thr = 0.0f;
    hcfg.early_chi2_thr = 0.0f; hcfg.early_step_tol = 0.0f; hcfg.coarse_step_tol = 0.0f; hcfg.cg_rel_tol = 0.0f;
    /* Seed phi_prev = 0.25 * phi_big so Phase A (1f x 2) leaves clear residual low-order + island error */
    for (int p=0;p<np;p++) {
        ctx.phi_prev[p] = 0.25f * phi_big[p];
        if (ctx.rnull.phi_ema) ctx.rnull.phi_ema[p] = ctx.phi_prev[p];
    }
    ctx.has_prev = 1;
    pywfs_solve_stats_t st_ha;
    pywfs_fft_solve_frame_ex(&ctx, Y_big, NULL, NULL, NULL, &hcfg, mout, NULL, NULL, &st_ha);
    double err_ha = phi_rms_err(ctx.fine.phi, phi_big, np);

    pywfs_refine_cfg_t rcfg; memset(&rcfg, 0, sizeof(rcfg));
    rcfg.max_gn = 4; rcfg.n_cg = 2; rcfg.do_coarse = 1; rcfg.n_cg_c = 2;
    rcfg.step_tol = 0.02f; rcfg.chi2_tol = 0.05f;
    pywfs_refine_stats_t rst;
    pywfs_fft_refine_frame(&ctx, Y_big, &hcfg, &rcfg, &rst);
    double err_hb = phi_rms_err(ctx.phi_prev, phi_big, np);

    /* D. Verify immediate preemption (stop immediately -> 0 GN steps, preempted=1) */
    stop_cnt_t sc0 = { 0, 0 };
    rcfg.stop_fn = stop_after_n; rcfg.stop_user = &sc0;
    pywfs_refine_stats_t rst_pre0;
    pywfs_fft_refine_frame(&ctx, Y_big, &hcfg, &rcfg, &rst_pre0);

    /* E. Verify mid-refinement preemption (stop after 2 checks -> preempted=1, finite phi_prev) */
    for (int p=0;p<np;p++) ctx.phi_prev[p] = 0.25f * phi_big[p];
    ctx.has_prev = 1;
    pywfs_fft_solve_frame_ex(&ctx, Y_big, NULL, NULL, NULL, &hcfg, mout, NULL, NULL, &st_ha);
    stop_cnt_t sc2 = { 0, 2 };
    rcfg.stop_fn = stop_after_n; rcfg.stop_user = &sc2;
    pywfs_refine_stats_t rst_pre2;
    pywfs_fft_refine_frame(&ctx, Y_big, &hcfg, &rcfg, &rst_pre2);
    int all_fin = 1;
    for (int p=0;p<np;p++) if (!isfinite(ctx.phi_prev[p])) all_fin = 0;

    printf("%s use_fftw=%d fix=%d/%d/%d err_fix=%.4f sm=%d/%d/%d err_sm=%.4f bg=%d/%d/%d err_bg=%.4f "
           "ha_err=%.4f hb_err=%.4f ref_c=%d ref_gn=%d pre0=%d/%d pre2=%d fin=%d\n",
           tag, ctx.fine.use_fftw,
           st_fix.gn_c_done, st_fix.gn_f_done, st_fix.cg_f_done, err_fix,
           st_sm.gn_c_done, st_sm.gn_f_done, st_sm.cg_f_done, err_sm,
           st_bg.gn_c_done, st_bg.gn_f_done, st_bg.cg_f_done, err_bg,
           err_ha, err_hb, rst.coarse_done, rst.gn_done,
           rst_pre0.preempted, rst_pre0.gn_done, rst_pre2.preempted, all_fin);

    pywfs_pool_free(&ctx.pool);
    free(phi_small); free(phi_big); free(Y_small); free(Y_big); free(mout);
}

int main(int argc, char **argv) {
    run_suite("avx96", argv[1]);
    run_suite("fftw100", argv[2]);
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc", "-O2", "-march=native",
            f"-I{inc_cacao}", f"-I{inc_env}", f"-I{INST / 'include'}",
            str(src_c),
            f"-L{lib_inst}", f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools", "-lcfitsio", "-lfftw3f", "-lm", "-lpthread",
            "-o", str(exe_c),
        ],
        env,
        work,
    )
    out = run_cmd([str(exe_c), str(cals["avx96"][0]), str(cals["fftw100"][0])], env, work).stdout
    lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
    assert len(lines) == 2, f"Unexpected harness output: {out}"
    for line in lines:
        toks = line.split()
        tag = toks[0]
        kv = dict(t.split("=", 1) for t in toks[1:])
        assert kv["fix"] == "3/2/6", f"{tag}: fixed baseline counts wrong: {line}"
        sm_c, sm_f, sm_cg = [int(x) for x in kv["sm"].split("/")]
        bg_c, bg_f, bg_cg = [int(x) for x in kv["bg"].split("/")]
        assert sm_f == 1, f"{tag}: expected small aberration fine early-stop gn_f=1: {line}"
        assert sm_cg < 6, f"{tag}: expected fewer fine CG iters on small aberration: {line}"
        assert float(kv["err_sm"]) < 0.04, f"{tag}: small aberration early-stop accuracy degraded: {line}"
        assert bg_f == 2, f"{tag}: expected large aberration to keep full fine GN=2: {line}"
        assert float(kv["err_bg"]) < 0.25, f"{tag}: large aberration accuracy degraded: {line}"
        assert int(kv["ref_c"]) == 1 and int(kv["ref_gn"]) >= 1, f"{tag}: Phase-B refine did not run: {line}"
        assert float(kv["hb_err"]) < 0.65 * float(kv["ha_err"]), (
            f"{tag}: Phase-B refine failed to substantially improve Phase-A residual: {line}"
        )
        assert kv["pre0"] == "1/0", f"{tag}: immediate preemption failed: {line}"
        assert int(kv["pre2"]) == 1 and int(kv["fin"]) == 1, f"{tag}: mid-solve preemption failed: {line}"

    # 3. End-to-end FPS telemetry check over real MILK SHM
    caldir, pup, n_fft, n_wf, pup_sep = cals["avx96"]
    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    u = (xx - c) / (0.44 * n_wf)
    v = (yy - c) / (0.44 * n_wf)
    phi_f = np.where(pup > 0.5, 0.22 * u - 0.16 * v, 0.0)
    wfs_f = sim_pywfs_exact(pup, phi_f, n_fft, pup_sep, flux=2e5)
    fits.writeto(work / "fft_dynref_in.fits", wfs_f.astype(np.float32), overwrite=True)
    init_cmd = (
        f"iofits.loadfits fft_dynref_in.fits @S:dyn_wfs0 1; "
        f"cacao-fpsexec-pywfsfft -n fft_dynref fpsinit "
        f".inwfs=dyn_wfs0 .outcoeff=dyn_coeff .caldir={caldir.name} "
        f".nthreads=2 .base_cpu=-2 .hotstart_mode=3 .use_alpha=OFF "
        f".n_gn_rti=1 .n_cg_rti=2 .chi2_cold_thr=0.0 "
        f".early_chi2=1.25 .early_step=0.20 .coarse_step_tol=0.08 .cg_rel_tol=0.15 "
        f".refine_max_gn=3 .refine_ncg=2 .refine_coarse=ON .refine_step_tol=0.02; "
        f"milk-fps-set -q fft_dynref.procinfo.loopcntMax=2 fft_dynref.procinfo.triggermode=0"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
    run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", "fft_dynref", "run"], env, work)
    fps_txt = run_cmd([str(BIN / "milk-fps-info"), "fft_dynref"], env, work).stdout
    run_cmd(
        [
            str(BIN / "milk-cli"), "-q", "-e", "-o", "-c",
            "milk-fps-rm -f -q --ignore-missing fft_dynref; "
            "milk-stream-rm -q --ignore-missing dyn_wfs0 dyn_coeff",
        ],
        env,
        work,
    )
    import re
    clean_txt = re.sub(r"\x1b\[[0-9;]*m", "", fps_txt)
    vals = {}
    for key in ("out.gn_c_avg", "out.gn_f_avg", "out.cg_f_avg", "out.refine_gn_avg", "out.refine_dt_us"):
        for ln in clean_txt.splitlines():
            toks = ln.split()
            if key in toks:
                idx = toks.index(key)
                if idx + 2 < len(toks):
                    vals[key] = float(toks[idx + 2])
    assert vals.get("out.gn_f_avg", 0.0) >= 1.0, f"Expected gn_f_avg >= 1.0, got {vals}\n{fps_txt}"
    assert vals.get("out.cg_f_avg", 0.0) >= 1.0, f"Expected cg_f_avg >= 1.0, got {vals}\n{fps_txt}"
    assert vals.get("out.refine_gn_avg", 0.0) > 0.0, f"Expected Phase-B refine_gn_avg > 0, got {vals}\n{fps_txt}"
    assert vals.get("out.refine_dt_us", 0.0) > 0.0, f"Expected Phase-B refine_dt_us > 0, got {vals}\n{fps_txt}"


def test_tier1_prestage_and_tier2_local_derivative(tmp_path):
    """Verify Tier-1 Phase-B operating-point pre-staging and Tier-2 zero-CG exact local-derivative
    Phase A on BOTH AVX-512 (3-island N=96) and portable FFTW3F (3-island N=100) paths:
      1. Tier 1 (fast_mode=1) with rti_coarse=1 AND rti_coarse=0 achieves exact modal parity
         (rel_diff < 1e-4) vs fast_mode=0 while reporting used_fast_tier == 1, and falls back
         cleanly (used_fast_tier == 0, exact parity) when lat_fr < 2.0 with moving DM.
      2. Tier 2 (fast_mode=2) achieves used_fast_tier == 2 with 0 Phase-A CG/GN iterations,
         tracks multi-frame perturbations accurately, self-calibrates radial optical-gain s_b in
         Phase B, triggers Cold TURBO shock fallback on large phase jumps, and degrades safely on
         Phase-B preemption.
      3. End-to-end MILK FPS run with .fast_mode=2 populates .out.fast_hits and .out.t2_og_med.
    """
    env = make_env(tmp_path)
    work = tmp_path / "work"
    work.mkdir(parents=True, exist_ok=True)
    cals = {}
    for tag, n_fft, seg3 in (("avx96", 96, True), ("fftw100", 100, True)):
        n_wf, nact, n_mode = n_fft // 2, 16, 24
        pup_sep = 0.50
        yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
        c = 0.5 * (n_wf - 1)
        rr = np.hypot(xx - c, yy - c)
        pup = ((rr <= 0.44 * n_wf) & (rr >= 0.16 * n_wf)).astype(np.float64)
        if seg3:
            th = np.arctan2(yy - c, xx - c)
            for a0 in (0.0, 2.0 * np.pi / 3.0, -2.0 * np.pi / 3.0):
                d = np.abs(np.arctan2(np.sin(th - a0), np.cos(th - a0)))
                pup[rr * np.sin(np.minimum(d, np.pi / 2.0)) < 1.3] = 0.0
        wfsref = sim_pywfs_exact(pup, np.zeros((n_wf, n_wf)), n_fft, pup_sep, flux=2e5)
        cm_dm = make_fourier_dm_modes(nact, n_mode)
        fits.writeto(work / f"pup_{tag}.fits", pup.astype(np.float32), overwrite=True)
        fits.writeto(work / f"ref_{tag}.fits", wfsref.astype(np.float32), overwrite=True)
        fits.writeto(work / f"dm_{tag}.fits", cm_dm.astype(np.float32), overwrite=True)
        caldir = work / f"cal_{tag}"
        run_cmd(
            [
                str(BIN / "cacao-fpsexec-pywfsfftcal"),
                "-n", f"fcal_t12_{tag}", "exec",
                f".inwfsref=ref_{tag}.fits",
                f".indmmodes=dm_{tag}.fits",
                f".inpup=pup_{tag}.fits",
                f".outcaldir=cal_{tag}",
                ".lambda_um=0.85",
                f".pup_sep={pup_sep}",
                ".dm_diam=0.92",
                ".if_coupling=0.15",
                ".gain_cal=0",
            ],
            env,
            work,
        )
        cals[tag] = (caldir, pup, n_fft, n_wf, pup_sep)

    src_c = work / "test_tier12.c"
    exe_c = work / "test_tier12"
    src_c.write_text(
        r"""
#define _GNU_SOURCE
#include <fitsio.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "pywfs_fft_core.h"

static float *ld_f32(const char *p, long *nx, long *ny) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    long x=sz[0], y=(na>=2)?sz[1]:1; float *b=malloc((size_t)x*y*4);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TFLOAT,fp,(LONGLONG)x*y,NULL,b,&any,&s); fits_close_file(f,&s);
    if(nx)*nx=x; if(ny)*ny=y; return b;
}
static uint8_t *ld_u8(const char *p) {
    fitsfile *f=NULL; int s=0; if (fits_open_file(&f,p,READONLY,&s)) return NULL;
    int na=0; long sz[4]={1,1,1,1}; fits_get_img_dim(f,&na,&s); fits_get_img_size(f,4,sz,&s);
    size_t n=(size_t)sz[0]*((na>=2)?sz[1]:1); uint8_t *b=malloc(n);
    long fp[4]={1,1,1,1}; int any=0; fits_read_pix(f,TBYTE,fp,(LONGLONG)n,NULL,b,&any,&s); fits_close_file(f,&s); return b;
}
static void load_ctx(const char *cal, pywfs_fft_ctx_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
    char path[512]; long nf=0, nc=0, pg=0, pp=0, pm=0, bx=0, by=0, cmx=0, cmy=0;
    snprintf(path,512,"%s/pup_amp_f.fits",cal); float *pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_f.fits",cal); uint8_t *mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_f.fits",cal); float *mr=ld_f32(path,&nf,0);
    snprintf(path,512,"%s/mfoc_im_f.fits",cal); float *mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_f.fits",cal); float *pgf=ld_f32(path,&pg,0);
    snprintf(path,512,"%s/i_inc_f.fits",cal); float *iif=ld_f32(path,0,0);
    pywfs_level_init_ex(&ctx->fine,(int)nf,(int)pg,pf,mf,mr,mi,pgf,iif);
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/pup_amp_c.fits",cal); pf=ld_f32(path,0,0);
    snprintf(path,512,"%s/pup_mask_c.fits",cal); mf=ld_u8(path);
    snprintf(path,512,"%s/mfoc_re_c.fits",cal); mr=ld_f32(path,&nc,0);
    snprintf(path,512,"%s/mfoc_im_c.fits",cal); mi=ld_f32(path,0,0);
    snprintf(path,512,"%s/pg_c.fits",cal); pgf=ld_f32(path,0,0);
    snprintf(path,512,"%s/i_inc_c.fits",cal); iif=ld_f32(path,0,0);
    pywfs_level_init(&ctx->coarse,(int)nc,pf,mf,mr,mi,pgf,iif); ctx->has_coarse=1;
    free(pf);free(mf);free(mr);free(mi);free(pgf);free(iif);
    snprintf(path,512,"%s/p2m.fits",cal); float *p2mr=ld_f32(path,&pp,&pm);
    snprintf(path,512,"%s/m2p.fits",cal); float *m2pr=ld_f32(path,0,0);
    int nm=(int)pm, np=ctx->fine.n_pup, npp=ctx->fine.n_pup_pad;
    ctx->n_mode=nm; ctx->n_mode_hot=nm;
    ctx->p2m=pywfs_aligned_calloc((size_t)nm*npp,4);
    ctx->m2p=pywfs_aligned_calloc((size_t)nm*npp,4);
    for(int m=0;m<nm;m++){
        memcpy(ctx->p2m+(size_t)m*npp,p2mr+(size_t)m*np,(size_t)np*4);
        memcpy(ctx->m2p+(size_t)m*npp,m2pr+(size_t)m*np,(size_t)np*4);
    }
    pywfs_ctx_init_junc_dm(ctx, m2pr);
    pywfs_ctx_init_prolong_table(ctx);
    pywfs_ctx_init_lowprec(ctx);
    snprintf(path,512,"%s/b_null.fits",cal); float *br=ld_f32(path,&bx,&by);
    snprintf(path,512,"%s/q_dm.fits",cal); float *qr=ld_f32(path,0,0);
    snprintf(path,512,"%s/rnull_diag.fits",cal); float *rd=ld_f32(path,0,0);
    snprintf(path,512,"%s/mode_nvar.fits",cal); float *mnv=(access(path,R_OK)==0)?ld_f32(path,0,0):NULL;
    snprintf(path,512,"%s/mode_fish_m.fits",cal); float *mfm=(access(path,R_OK)==0)?ld_f32(path,0,0):NULL;
    snprintf(path,512,"%s/mode_cov_marg_blk.fits",cal); float *cm=(access(path,R_OK)==0)?ld_f32(path,&cmx,&cmy):NULL;
    pywfs_ctx_init_rnull(ctx, br, (int)by, qr, rd, NULL, NULL, mnv, 2);
    int rc_t2 = pywfs_ctx_init_tier2(ctx, m2pr, cm, (int)cmx, mnv, mfm, 1);
    if (rc_t2 != 0) { fprintf(stderr, "pywfs_ctx_init_tier2 failed\n"); exit(2); }
    free(p2mr); free(m2pr); free(br); free(qr); free(rd); free(mnv); free(mfm); free(cm);
    pywfs_pool_init(&ctx->pool, 2, -2);
    ctx->flux_trans_ema=1.0f;
    ctx->phi_prev=pywfs_aligned_calloc(npp,4); ctx->chi_prev=pywfs_aligned_calloc(npp,4);
    ctx->dm_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->pf_ring=pywfs_aligned_calloc((size_t)PYWFS_FFT_RING_LEN*nm,4);
    ctx->dm_del_cur=pywfs_aligned_calloc(nm,4); ctx->dm_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->pf_del_cur=pywfs_aligned_calloc(nm,4); ctx->pf_del_prev=pywfs_aligned_calloc(nm,4);
    ctx->delta_c=pywfs_aligned_calloc(nm,4);
}
static double vec_rel_diff(const float *a, const float *b, int n) {
    double num = 0.0, den = 0.0;
    for (int i=0;i<n;i++) { double d=(double)a[i]-(double)b[i]; num+=d*d; den+=(double)b[i]*(double)b[i]; }
    return sqrt(num / (den + 1e-12));
}
static void synth_from_modes(pywfs_fft_ctx_t *ctx, const float *c, float *Y) {
    int np = ctx->fine.n_pup, npp = ctx->fine.n_pup_pad, nm = ctx->n_mode;
    memset(ctx->fine.phi, 0, (size_t)npp * 4);
    double mean = 0.0;
    for (int p=0;p<np;p++) {
        double v = 0.0;
        for (int m=0;m<nm;m++) v += (double)c[m] * (double)ctx->m2p[(size_t)m*npp + p];
        ctx->fine.phi[p] = (float)v; mean += v;
    }
    mean /= (double)np;
    for (int p=0;p<np;p++) ctx->fine.phi[p] -= (float)mean;
    pywfs_level_build_ep(&ctx->fine);
    pywfs_level_run_prop(&ctx->pool, 2, &ctx->fine, 0, 120000.0f, 0.0f, 0.25f, 0.25f, NULL, NULL);
    pywfs_level_unpack_ihat_2d(&ctx->fine, Y);
}
static int stop_always(void *u) { (void)u; return 1; }

static void run_suite(const char *tag, const char *cal) {
    pywfs_fft_ctx_t c0, c1, c2;
    load_ctx(cal, &c0); load_ctx(cal, &c1); load_ctx(cal, &c2);
    int nm = c0.n_mode, ncam = c0.fine.N_cam;
    const int NF = 8;
    float *c_seq = calloc((size_t)NF * nm, 4);
    float *dm_seq = calloc((size_t)NF * nm, 4);
    float *Y_seq = pywfs_aligned_calloc((size_t)NF * ncam * ncam, 4);
    for (int f=0; f<NF; f++) {
        for (int m=0; m<nm; m++) {
            double ang = 0.22 * (f + 1) + 0.55 * (m + 1);
            float base = (float)(0.20 * sin(ang) / sqrt((double)m + 1.5));
            c_seq[(size_t)f*nm + m] = base;
            dm_seq[(size_t)f*nm + m] = 0.5f * base;
        }
        synth_from_modes(&c0, c_seq + (size_t)f*nm, Y_seq + (size_t)f*ncam*ncam);
    }
    /* Shock frame (big 2.5 rad RMS pupil-phase shock so chi2_pred >> c2_cold_eff) */
    float *c_shock = calloc(nm, 4), *Y_shock = pywfs_aligned_calloc((size_t)ncam*ncam, 4);
    for (int m=0; m<nm; m++) c_shock[m] = (float)(12.0 * cos(0.7*(m+1)) / sqrt((double)m + 1.0));
    synth_from_modes(&c0, c_shock, Y_shock);

    pywfs_solve_cfg_t cfg; memset(&cfg, 0, sizeof(cfg));
    cfg.hotstart_mode = 1; cfg.reg_mode = 1; cfg.use_alpha = 0; cfg.flux_conserve = 1;
    cfg.gemv_prec = 1; cfg.n_gn_c = 2; cfg.n_cg_c = 3; cfg.n_gn_f_cold = 2; cfg.n_cg_f_cold = 2;
    cfg.n_gn_rti = 1; cfg.n_cg_rti = 2; cfg.rti_coarse = 1;
    cfg.lam_lap = 1.0f; cfg.lam_null = 0.55f; cfg.lam_l2 = 0.002f; cfg.ron_e = 0.5f;
    cfg.gamma = 0.96f; cfg.lat_fr = 2.50f; cfg.chi2_cold_thr = 2.5f; cfg.ws_jacobi = 2;

    pywfs_refine_cfg_t rcfg; memset(&rcfg, 0, sizeof(rcfg));
    rcfg.max_gn = 3; rcfg.n_cg = 2; rcfg.do_coarse = 1; rcfg.n_cg_c = 2;
    rcfg.step_tol = 0.015f; rcfg.chi2_tol = 0.05f;

    float *m0 = calloc(nm, 4), *m1 = calloc(nm, 4), *m2 = calloc(nm, 4);

    /* 1. Tier 1 exact parity vs fast_mode=0 with rti_coarse=1 */
    double t1_rc1_max_diff = 0.0;
    int t1_rc1_hits = 0;
    pywfs_solve_cfg_t cfg0 = cfg; cfg0.fast_mode = 0;
    pywfs_solve_cfg_t cfg1 = cfg; cfg1.fast_mode = 1;
    for (int f=0; f<NF; f++) {
        const float *Yf = Y_seq + (size_t)f*ncam*ncam;
        const float *dm = dm_seq + (size_t)f*nm;
        pywfs_solve_stats_t s0, s1;
        pywfs_fft_solve_frame_ex(&c0, Yf, dm, NULL, NULL, &cfg0, m0, NULL, NULL, &s0);
        pywfs_fft_refine_frame(&c0, Yf, &cfg0, &rcfg, NULL);
        pywfs_fft_solve_frame_ex(&c1, Yf, dm, NULL, NULL, &cfg1, m1, NULL, NULL, &s1);
        pywfs_refine_cfg_t r1 = rcfg; r1.prestage = 1;
        pywfs_fft_refine_frame(&c1, Yf, &cfg1, &r1, NULL);
        if (f >= 1) {
            double rd = vec_rel_diff(m1, m0, nm);
            if (rd > t1_rc1_max_diff) t1_rc1_max_diff = rd;
            if (s1.used_fast_tier == 1) t1_rc1_hits++;
        }
    }

    /* 2. Tier 1 exact parity vs fast_mode=0 with rti_coarse=0 (fine forward FFT pre-staged!) */
    c0.has_prev = 0; c0.ring_cnt = 0; pywfs_ctx_reset_fast(&c0);
    c1.has_prev = 0; c1.ring_cnt = 0; pywfs_ctx_reset_fast(&c1);
    cfg0.rti_coarse = 0; cfg1.rti_coarse = 0;
    double t1_rc0_max_diff = 0.0;
    int t1_rc0_hits = 0;
    for (int f=0; f<NF; f++) {
        const float *Yf = Y_seq + (size_t)f*ncam*ncam;
        const float *dm = dm_seq + (size_t)f*nm;
        pywfs_solve_stats_t s0, s1;
        pywfs_fft_solve_frame_ex(&c0, Yf, dm, NULL, NULL, &cfg0, m0, NULL, NULL, &s0);
        pywfs_fft_refine_frame(&c0, Yf, &cfg0, &rcfg, NULL);
        pywfs_fft_solve_frame_ex(&c1, Yf, dm, NULL, NULL, &cfg1, m1, NULL, NULL, &s1);
        pywfs_refine_cfg_t r1 = rcfg; r1.prestage = 1;
        pywfs_fft_refine_frame(&c1, Yf, &cfg1, &r1, NULL);
        if (f >= 1) {
            double rd = vec_rel_diff(m1, m0, nm);
            if (rd > t1_rc0_max_diff) t1_rc0_max_diff = rd;
            if (s1.used_fast_tier == 1) t1_rc0_hits++;
        }
    }

    /* 3. Graceful fallback when lat_fr < 2.0 with moving DM */
    c0.has_prev = 0; c0.ring_cnt = 0; pywfs_ctx_reset_fast(&c0);
    c1.has_prev = 0; c1.ring_cnt = 0; pywfs_ctx_reset_fast(&c1);
    cfg0.rti_coarse = 1; cfg1.rti_coarse = 1;
    cfg0.lat_fr = 1.2f;  cfg1.lat_fr = 1.2f;
    int t1_lowlat_hits = 0; double t1_lowlat_diff = 0.0;
    for (int f=0; f<4; f++) {
        const float *Yf = Y_seq + (size_t)f*ncam*ncam;
        const float *dm = dm_seq + (size_t)f*nm;
        pywfs_solve_stats_t s0, s1;
        pywfs_fft_solve_frame_ex(&c0, Yf, dm, NULL, NULL, &cfg0, m0, NULL, NULL, &s0);
        pywfs_fft_refine_frame(&c0, Yf, &cfg0, &rcfg, NULL);
        pywfs_fft_solve_frame_ex(&c1, Yf, dm, NULL, NULL, &cfg1, m1, NULL, NULL, &s1);
        pywfs_refine_cfg_t r1 = rcfg; r1.prestage = 1;
        pywfs_fft_refine_frame(&c1, Yf, &cfg1, &r1, NULL);
        if (s1.used_fast_tier != 0) t1_lowlat_hits++;
        double rd = vec_rel_diff(m1, m0, nm);
        if (rd > t1_lowlat_diff) t1_lowlat_diff = rd;
    }

    /* 4. Tier 2 zero-CG Phase A + Phase-B convergence + radial s_b + shock fallback + preemption */
    pywfs_solve_cfg_t cfg2 = cfg; cfg2.fast_mode = 2; cfg2.lat_fr = 2.50f;
    int t2_hits = 0, t2_zero_cg_ok = 1;
    double t2_err_sum = 0.0;
    float t2_og_final = 1.0f;
    for (int f=0; f<NF; f++) {
        const float *Yf = Y_seq + (size_t)f*ncam*ncam;
        const float *dm = dm_seq + (size_t)f*nm;
        pywfs_solve_stats_t s2;
        pywfs_fft_solve_frame_ex(&c2, Yf, dm, NULL, NULL, &cfg2, m2, NULL, NULL, &s2);
        pywfs_refine_cfg_t r2 = rcfg; r2.prestage = 1;
        pywfs_fft_refine_frame(&c2, Yf, &cfg2, &r2, NULL);
        if (f >= 1) {
            if (s2.used_fast_tier == 2) t2_hits++;
            if (s2.gn_c_done != 0 || s2.gn_f_done != 0 || s2.cg_f_done != 0) t2_zero_cg_ok = 0;
            t2_err_sum += vec_rel_diff(m2, c_seq + (size_t)f*nm, nm);
            t2_og_final = s2.t2_og_med;
        }
    }
    double t2_err_avg = t2_err_sum / (double)(NF - 1);

    /* Shock frame must trigger Cold TURBO fallback (used_cold=1, used_fast_tier=0) */
    pywfs_solve_stats_t s_shk;
    pywfs_fft_solve_frame_ex(&c2, Y_shock, dm_seq, NULL, NULL, &cfg2, m2, NULL, NULL, &s_shk);
    /* Preempted Phase B must leave stage_valid=0 and next frame falls back cleanly */
    pywfs_refine_cfg_t rpre = rcfg; rpre.prestage = 1; rpre.stop_fn = stop_always;
    pywfs_refine_stats_t rst_pre;
    pywfs_fft_refine_frame(&c2, Y_shock, &cfg2, &rpre, &rst_pre);
    pywfs_solve_stats_t s_after_pre;
    pywfs_fft_solve_frame_ex(&c2, Y_seq, dm_seq, NULL, NULL, &cfg2, m2, NULL, NULL, &s_after_pre);

    printf("%s use_fftw=%d t1_rc1=%d/%.6f t1_rc0=%d/%.6f lowlat=%d/%.6f "
           "t2_hits=%d t2_0cg=%d t2_err=%.4f t2_og=%.3f t2_ogcnt=%lu "
           "shk=%d/%d pre=%d/%d\n",
           tag, c0.fine.use_fftw,
           t1_rc1_hits, t1_rc1_max_diff,
           t1_rc0_hits, t1_rc0_max_diff,
           t1_lowlat_hits, t1_lowlat_diff,
           t2_hits, t2_zero_cg_ok, t2_err_avg, t2_og_final, (unsigned long)c2.t2_og_cnt,
           s_shk.used_cold, s_shk.used_fast_tier,
           rst_pre.preempted, s_after_pre.used_fast_tier);

    pywfs_ctx_free_fast(&c0); pywfs_ctx_free_fast(&c1); pywfs_ctx_free_fast(&c2);
    pywfs_pool_free(&c0.pool); pywfs_pool_free(&c1.pool); pywfs_pool_free(&c2.pool);
    free(c_seq); free(dm_seq); free(Y_seq); free(c_shock); free(Y_shock);
    free(m0); free(m1); free(m2);
}

int main(int argc, char **argv) {
    run_suite("avx96", argv[1]);
    run_suite("fftw100", argv[2]);
    return 0;
}
""",
        encoding="utf-8",
    )
    inc_cacao = Path(__file__).resolve().parent.parent
    inc_env = Path(sys.executable).resolve().parent.parent / "include"
    lib_env = Path(sys.executable).resolve().parent.parent / "lib"
    lib_inst = INST / "lib"
    run_cmd(
        [
            "gcc", "-O2", "-march=native",
            f"-I{inc_cacao}", f"-I{inc_env}", f"-I{INST / 'include'}",
            str(src_c),
            f"-L{lib_inst}", f"-L{lib_env}",
            f"-Wl,-rpath,{lib_inst}:{lib_env}",
            "-lcacaopyramidWFStools", "-lcfitsio", "-lfftw3f", "-lm", "-lpthread",
            "-o", str(exe_c),
        ],
        env,
        work,
    )
    out = run_cmd([str(exe_c), str(cals["avx96"][0]), str(cals["fftw100"][0])], env, work).stdout
    lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
    assert len(lines) == 2, f"Unexpected Tier 1/2 harness output: {out}"
    for line in lines:
        toks = line.split()
        tag = toks[0]
        kv = dict(t.split("=", 1) for t in toks[1:])
        h1, d1 = kv["t1_rc1"].split("/")
        h0, d0 = kv["t1_rc0"].split("/")
        hl, dl = kv["lowlat"].split("/")
        assert int(h1) == 7 and float(d1) < 1e-4, f"{tag}: Tier 1 (rti_coarse=1) parity failed: {line}"
        assert int(h0) == 7 and float(d0) < 1e-4, f"{tag}: Tier 1 (rti_coarse=0) parity failed: {line}"
        assert int(hl) == 0 and float(dl) < 1e-4, f"{tag}: low-latency fallback failed: {line}"
        assert int(kv["t2_hits"]) == 7, f"{tag}: Tier 2 hit count mismatch: {line}"
        assert int(kv["t2_0cg"]) == 1, f"{tag}: Tier 2 Phase A ran CG/GN iterations: {line}"
        assert float(kv["t2_err"]) < 0.25, f"{tag}: Tier 2 modal accuracy degraded: {line}"
        assert 0.35 <= float(kv["t2_og"]) <= 3.0 and int(kv["t2_ogcnt"]) == 7, (
            f"{tag}: Tier 2 radial OG calibration failed: {line}"
        )
        assert kv["shk"] == "1/0", f"{tag}: Tier 2 shock fallback failed: {line}"
        assert kv["pre"] == "1/0", f"{tag}: Tier 2 preemption safety failed: {line}"

    # End-to-end MILK FPS check for fast_mode=2 telemetry (.out.fast_hits, .out.t2_og_med)
    caldir, pup, n_fft, n_wf, pup_sep = cals["avx96"]
    yy, xx = np.indices((n_wf, n_wf), dtype=np.float64)
    c = 0.5 * (n_wf - 1)
    u = (xx - c) / (0.44 * n_wf)
    v = (yy - c) / (0.44 * n_wf)
    phi_f = np.where(pup > 0.5, 0.20 * u - 0.15 * v, 0.0)
    wfs_f = sim_pywfs_exact(pup, phi_f, n_fft, pup_sep, flux=2e5)
    fits.writeto(work / "fft_t2_in.fits", wfs_f.astype(np.float32), overwrite=True)
    init_cmd = (
        f"iofits.loadfits fft_t2_in.fits @S:t2_wfs0 1; "
        f"cacao-fpsexec-pywfsfft -n fft_t2 fpsinit "
        f".inwfs=t2_wfs0 .outcoeff=t2_coeff .caldir={caldir.name} "
        f".nthreads=2 .base_cpu=-2 .hotstart_mode=3 .use_alpha=OFF "
        f".n_gn_rti=1 .n_cg_rti=2 .chi2_cold_thr=2.5 .fast_mode=2 "
        f".refine_max_gn=3 .refine_ncg=2 .refine_coarse=ON .refine_step_tol=0.02; "
        f"milk-fps-set -q fft_t2.procinfo.loopcntMax=4 fft_t2.procinfo.triggermode=0"
    )
    run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", init_cmd], env, work)
    run_cmd([str(BIN / "cacao-fpsexec-pywfsfft"), "-n", "fft_t2", "run"], env, work)
    fps_txt = run_cmd([str(BIN / "milk-fps-info"), "fft_t2"], env, work).stdout
    run_cmd(
        [
            str(BIN / "milk-cli"), "-q", "-e", "-o", "-c",
            "milk-fps-rm -f -q --ignore-missing fft_t2; "
            "milk-stream-rm -q --ignore-missing t2_wfs0 t2_coeff",
        ],
        env,
        work,
    )
    import re
    clean_txt = re.sub(r"\x1b\[[0-9;]*m", "", fps_txt)
    vals = {}
    for key in ("out.fast_hits", "out.t2_og_med", "out.gn_f_avg", "out.cg_f_avg"):
        for ln in clean_txt.splitlines():
            toks = ln.split()
            if key in toks:
                idx = toks.index(key)
                if idx + 2 < len(toks):
                    vals[key] = float(toks[idx + 2])
    assert vals.get("out.fast_hits", 0.0) >= 3.0, f"Expected fast_hits >= 3, got {vals}\n{fps_txt}"
    assert 0.35 <= vals.get("out.t2_og_med", 0.0) <= 3.0, f"Bad t2_og_med: {vals}\n{fps_txt}"
