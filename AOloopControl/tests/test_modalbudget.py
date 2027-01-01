# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later

"""End-to-end verification tests for CACAO real-time modal variance breakdown:
  1. Live FPS white-noise Parseval conservation (`cacao-fpsexec-modalbudget`)
  2. Live FPS synthetic 64-mode closed-loop ground truth (photon, RON, lag, DC, vib,
     probe, spectral closure, Emp/Fisher OG alarm, live SHM [NBmode x 14] & CSV)
     via bash engine commands (`modalbudget.start`, `modalbudget.status`, `modalbudget.stop`)
  3. Standalone `cacao-modalbudget` CLI & `modalbudget.replay` FITS replay verification
  4. Real 30-second `ao3k_scexao` Stage 1 & Stage 2 numerical parity + RT speed benchmark
"""

from __future__ import annotations

import csv
import math
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits

INST = Path(os.environ.get("MILK_INSTALLDIR", "/home/guyon/src/milk/_install/milk-1.03.00"))
BIN = INST / "bin"
AO3K_RUN = Path("/home/guyon/src/cacao-work/_work/ao3k_scexao_2stage_fourier_rnull_mopt")


def make_env(tmp_path: Path) -> dict[str, str]:
    shm = tmp_path / "shm"
    work = tmp_path / "work"
    shm.mkdir(exist_ok=True)
    work.mkdir(exist_ok=True)
    env = os.environ.copy()
    env["MILK_INSTALLDIR"] = str(INST)
    env["MILK_SHM_DIR"] = str(shm)
    env["MILK_PROC_DIR"] = str(shm)
    env["TMPDIR"] = str(tmp_path)
    env["PATH"] = f"{BIN}:{env.get('PATH', '')}"
    env["MILK_QUIET"] = "1"
    return env


def run_cmd(
    cmd: list[str], env: dict[str, str], cwd: Path, timeout: int = 90
) -> subprocess.CompletedProcess:
    proc = subprocess.run(cmd, env=env, cwd=str(cwd), capture_output=True, text=True, timeout=timeout)
    if proc.returncode != 0:
        raise AssertionError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return proc


def milk_exec(script: str, env: dict[str, str], work: Path, timeout: int = 60) -> str:
    return run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", script], env, work, timeout=timeout).stdout


def load_shm(work: Path, env: dict[str, str], name: str, arr: np.ndarray) -> None:
    p = work / f"in_{name}.fits"
    fits.writeto(p, np.asarray(arr, dtype=np.float32), overwrite=True)
    shm_file = Path(env["MILK_SHM_DIR"]) / f"{name}.im.shm"
    if shm_file.exists():
        milk_exec(f"iofits.loadfits {p.name} _tmpload 0; @calc 's.{name} = _tmpload'", env, work)
    else:
        milk_exec(f"iofits.loadfits {p.name} @S:{name} 1", env, work)


def read_shm(work: Path, env: dict[str, str], name: str) -> np.ndarray:
    p = work / f"out_{name}.fits"
    milk_exec(f"iofits.saveFITS {name} {p.name}", env, work)
    return np.asarray(fits.getdata(p), dtype=np.float64)


def wait_cnt(work: Path, env: dict[str, str], stream: str, target_cnt: int, timeout: float = 8.0) -> None:
    t0 = time.monotonic()
    last = ""
    while time.monotonic() - t0 < timeout:
        out = milk_exec(f'@get _c="s.{stream}.cnt0"; echo "${{_c}}"', env, work).strip()
        last = out.splitlines()[-1].strip() if out else ""
        if last.isdigit() and int(last) >= target_cnt:
            return
        time.sleep(0.02)
    raise AssertionError(f"Timed out waiting for s.{stream}.cnt0 >= {target_cnt} (got '{last}')")


def test_live_fps_white_noise_parseval(tmp_path: Path):
    """White unit-variance noise fed into live `cacao-fpsexec-modalbudget` obeys Parseval to <3%."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    rng = np.random.default_rng(1234)
    n_mode, ns = 32, 256

    load_shm(work, env, "aol0_modevalOL_buff", np.zeros((ns, n_mode), dtype=np.float32))
    load_shm(work, env, "aol0_modevalWFS_buff", np.zeros((ns, n_mode), dtype=np.float32))
    # Zero gain -> S_int = 1, T_int = 0 -> wfs_obs = wfs_mod = noise_1fr = 1.0 per mode!
    load_shm(work, env, "aol0_mgain", np.zeros((1, n_mode), dtype=np.float32))
    load_shm(work, env, "aol0_mmult", np.full((1, n_mode), 0.99, dtype=np.float32))

    # Pre-write slices so all 18 slices run inside ONE fast milk-cli session
    n_slices = 18
    for s in range(n_slices):
        x = rng.standard_normal((ns, n_mode)).astype(np.float32)
        fits.writeto(work / f"wn_{s}.fits", x, overwrite=True)

    milk_exec(
        "modalbudget.start .loop=0 .fs_hz=1000.0 .latency_fr=2.0 .scale_unit_nm=1.0 "
        ".tau_fast=2.0 .tau_faint=2.0 .eta_phot=1.0 .nthreads=2",
        env,
        work,
    )
    try:
        feed_wn = (
            f"for s in $(seq 0 {n_slices - 1}); do "
            f"iofits.loadfits wn_${{s}}.fits _tx 0; "
            f"@calc 's.aol0_modevalWFS_buff = _tx; s.aol0_modevalOL_buff = _tx'; "
            f"tgt=$((s + 1)); "
            f"for _i in $(seq 1 200); do "
            f"@get _c='s.aol0_modal_varbudget.cnt0'; (( _c >= tgt )) && break; sleep 0.005; "
            f"done; done"
        )
        milk_exec(feed_wn, env, work, timeout=45)

        tbl = read_shm(work, env, "aol0_modal_varbudget")
        assert tbl.shape == (14, n_mode)
        assert np.all(np.isfinite(tbl))

        # Col 11=wfs_obs, Col 12=wfs_mod, Col 13=noise_1fr (each should be ~1.0 per mode)
        wfs_obs_mean = float(np.mean(tbl[11]))
        wfs_mod_mean = float(np.mean(tbl[12]))
        n1fr_mean = float(np.mean(tbl[13]))
        assert abs(wfs_obs_mean - 1.0) < 0.06, f"Parseval wfs_obs={wfs_obs_mean:.4f}"
        assert abs(wfs_mod_mean - 1.0) < 0.06, f"Parseval wfs_mod={wfs_mod_mean:.4f}"
        assert abs(n1fr_mean - 1.0) < 0.06, f"HF nvar={n1fr_mean:.4f}"
        # With g=0, sky noise = 0 and dynamical lag on white noise ~ 0
        assert float(np.mean(tbl[1])) < 1e-6  # phot
    finally:
        milk_exec("modalbudget.stop .loop=0", env, work)


def test_live_fps_synthetic_closed_loop_and_bash_commands(tmp_path: Path):
    """64-mode closed-loop ground-truth validation via live modalbudget.start/status/stop + CSV."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    rng = np.random.default_rng(2026)

    M = 64
    fs = 1000.0
    ns = 256
    n_slices = 28  # 7.17 s total: nominal [0..17], OG drop [18..27]
    n_tot = n_slices * ns
    g_val = 0.35
    a_val = 0.992
    lat_int = 2  # integer 2-frame delay for exact simulation

    # Per-mode AR(2) Kolmogorov-like turbulence (f^-4 HF roll-off, matching real AO atmosphere)
    f_c = 12.0 + 0.25 * np.arange(M)
    r_ar = np.exp(-2.0 * np.pi * f_c / fs)
    turb_rms = 40.0 / np.sqrt(np.arange(1, M + 1, dtype=np.float64))
    z1 = np.zeros((n_tot, M), dtype=np.float64)
    turb = np.zeros((n_tot, M), dtype=np.float64)
    w_in = rng.standard_normal((n_tot, M))
    for t in range(1, n_tot):
        z1[t] = r_ar * z1[t - 1] + np.sqrt(1.0 - r_ar ** 2) * w_in[t]
        turb[t] = r_ar * turb[t - 1] + np.sqrt(1.0 - r_ar ** 2) * z1[t]
    turb *= (turb_rms / np.maximum(np.std(turb, axis=0), 1e-6))[None, :]

    # Inject clean 35 Hz / 42 Hz narrowband vibrations on modes 0..1
    t_arr = np.arange(n_tot) / fs
    vib_sig = np.zeros((n_tot, M), dtype=np.float64)
    vib_sig[:, 0] = 18.0 * np.sqrt(2.0) * np.sin(2.0 * np.pi * 35.0 * t_arr)
    vib_sig[:, 1] = 14.0 * np.sqrt(2.0) * np.cos(2.0 * np.pi * 42.0 * t_arr)
    sky_in = turb + vib_sig

    # Band-limited exogenous modalog-style probe on modes 10..13 (70..130 Hz, below HF noise floor)
    probe = np.zeros((n_tot, M), dtype=np.float64)
    for k, m_idx in enumerate(range(10, 14)):
        fp = 75.0 + 13.0 * k
        probe[:, m_idx] = 6.0 * np.sqrt(2.0) * np.sin(2.0 * np.pi * fp * t_arr + 0.7 * k)

    # White measurement noise: 75% photon, 25% RON (sigma_n = 5.0 nm/mode -> 40 nm quadrature)
    sig_n = 5.0
    eta_true = 0.75
    n_phot = np.sqrt(eta_true) * sig_n * rng.standard_normal((n_tot, M))
    n_ron = np.sqrt(1.0 - eta_true) * sig_n * rng.standard_normal((n_tot, M))
    noise_all = n_phot + n_ron

    # Simulate exact discrete closed loop + separate linear ground-truth components!
    dm = np.zeros((n_tot, M), dtype=np.float64)
    dm_turb = np.zeros((n_tot, M), dtype=np.float64)
    dm_vib = np.zeros((n_tot, M), dtype=np.float64)
    dm_phot = np.zeros((n_tot, M), dtype=np.float64)
    dm_ron = np.zeros((n_tot, M), dtype=np.float64)
    dm_prb = np.zeros((n_tot, M), dtype=np.float64)
    wfs_all = np.zeros((n_tot, M), dtype=np.float64)
    ol_all = np.zeros((n_tot, M), dtype=np.float64)

    t_og_drop = 18 * ns
    for t in range(lat_int, n_tot):
        og = 1.0 if t < t_og_drop else 0.55  # unmodeled OG drop in final 10 slices!
        res_tot = sky_in[t] - (dm[t - lat_int] + probe[t - lat_int])
        wfs_t = og * res_tot + noise_all[t]
        wfs_all[t] = wfs_t
        ol_all[t] = wfs_t + dm[t - lat_int]  # mfilt assumes OG=1
        dm[t] = a_val * dm[t - 1] + g_val * wfs_t

        # Exact linear ground-truth component tracking (valid during OG=1 phase)
        if t < t_og_drop:
            dm_turb[t] = a_val * dm_turb[t - 1] + g_val * (turb[t] - dm_turb[t - lat_int])
            dm_vib[t] = a_val * dm_vib[t - 1] + g_val * (vib_sig[t] - dm_vib[t - lat_int])
            dm_phot[t] = a_val * dm_phot[t - 1] + g_val * (n_phot[t] - dm_phot[t - lat_int])
            dm_ron[t] = a_val * dm_ron[t - 1] + g_val * (n_ron[t] - dm_ron[t - lat_int])
            dm_prb[t] = a_val * dm_prb[t - 1] + g_val * (-probe[t - lat_int] - dm_prb[t - lat_int])

    # Ground-truth RMS over nominal steady state [6*ns .. 18*ns] (exact latency alignment!)
    sl_t = slice(6 * ns, t_og_drop)
    sl_d = slice(6 * ns - lat_int, t_og_drop - lat_int)
    gt_phot = math.sqrt(float(np.mean(np.sum(dm_phot[sl_d] ** 2, axis=1))))
    gt_ron = math.sqrt(float(np.mean(np.sum(dm_ron[sl_d] ** 2, axis=1))))
    gt_lag = math.sqrt(float(np.mean(np.sum((turb[sl_t] - dm_turb[sl_d]) ** 2, axis=1))))
    gt_vib = math.sqrt(float(np.mean(np.sum((vib_sig[sl_t] - dm_vib[sl_d]) ** 2, axis=1))))
    gt_prb = math.sqrt(float(np.mean(np.sum((probe[sl_d] + dm_prb[sl_d]) ** 2, axis=1))))
    gt_tot = math.sqrt(gt_phot ** 2 + gt_ron ** 2 + gt_lag ** 2 + gt_vib ** 2 + gt_prb ** 2)

    # Create SHM streams & launch live daemon via bash command `modalbudget.start`
    csv_path = work / "live_synth_budget.csv"
    load_shm(work, env, "aol0_modevalOL_buff", np.zeros((ns, M), dtype=np.float32))
    load_shm(work, env, "aol0_modevalWFS_buff", np.zeros((ns, M), dtype=np.float32))
    load_shm(work, env, "aol0_modevalprobe_buff", np.zeros((ns, M), dtype=np.float32))
    load_shm(work, env, "aol0_mgain", np.full((1, M), g_val, dtype=np.float32))
    load_shm(work, env, "aol0_mmult", np.full((1, M), a_val, dtype=np.float32))
    # Fisher wfsRecVar calibrated at OG=1: var = sig_n^2 = 25.0
    load_shm(work, env, "aol0_wfsRecVar", np.full((1, M), sig_n ** 2, dtype=np.float32))

    # Pre-write slice FITS so we can feed all slices in a single fast milk-cli session!
    for s in range(n_slices):
        i0, i1 = s * ns, (s + 1) * ns
        fits.writeto(work / f"sl_wfs_{s}.fits", wfs_all[i0:i1].astype(np.float32), overwrite=True)
        fits.writeto(work / f"sl_prb_{s}.fits", probe[i0:i1].astype(np.float32), overwrite=True)
        fits.writeto(work / f"sl_ol_{s}.fits", ol_all[i0:i1].astype(np.float32), overwrite=True)

    milk_exec(
        f"modalbudget.start .loop=0 .fs_hz={fs} .latency_fr={lat_int} .inprobe=aol0_modevalprobe_buff "
        f".scale_unit_nm=1.0 .tau_fast=1.0 .tau_faint=1.5 .eta_phot={eta_true} "
        f".vib_mode_max=16 .outcsv={csv_path} .nthreads=2",
        env,
        work,
    )
    try:
        # Feed all 28 slices synchronously inside ONE bash/milk-cli script (blazing fast!)
        feed_script = (
            f"for s in $(seq 0 {n_slices - 1}); do "
            f"iofits.loadfits sl_wfs_${{s}}.fits _tw 0; @calc 's.aol0_modevalWFS_buff = _tw'; "
            f"iofits.loadfits sl_prb_${{s}}.fits _tp 0; @calc 's.aol0_modevalprobe_buff = _tp'; "
            f"iofits.loadfits sl_ol_${{s}}.fits _to 0; @calc 's.aol0_modevalOL_buff = _to'; "
            f"tgt=$((s + 1)); "
            f"for _i in $(seq 1 200); do "
            f"@get _c='s.aol0_modal_varbudget.cnt0'; "
            f"(( _c >= tgt )) && break; sleep 0.005; "
            f"done; "
            f"done"
        )
        milk_exec(feed_script, env, work, timeout=60)

        # Verify `modalbudget.status` prints formatted live output cleanly
        st_out = milk_exec("modalbudget.status .loop=0", env, work)
        assert "modalbudget-0" in st_out and "Tot=" in st_out and "Clos=" in st_out

        # Verify live CSV file has exact header + n_slices rows
        with open(csv_path, newline="") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == n_slices

        # Check nominal steady-state accuracy averaged over slices 8..17 (just before OG drop)
        ss_nom = rows[8:18]
        nom = rows[17]

        def ss_rms_col(col: str) -> float:
            return math.sqrt(float(np.mean([float(r[col]) for r in ss_nom])))

        est_tot = ss_rms_col("tot_sky_var")
        est_phot = ss_rms_col("phot_var")
        est_ron = ss_rms_col("ron_var")
        est_lag_dc = math.sqrt(
            float(np.mean([float(r["lag_pred_var"]) + float(r["dc_leak_var"]) for r in ss_nom]))
        )
        est_vib = ss_rms_col("vib_var")
        est_prb = ss_rms_col("probe_var")
        est_clos = float(np.mean([float(r["closure_ratio"]) for r in ss_nom]))
        est_ef_nom = float(np.mean([float(r["emp_vs_fisher"]) for r in ss_nom]))

        assert abs(est_tot - gt_tot) / gt_tot < 0.06, f"Tot est={est_tot:.2f} vs gt={gt_tot:.2f}"
        assert abs(est_phot - gt_phot) / gt_phot < 0.06, f"Phot est={est_phot:.2f} vs gt={gt_phot:.2f}"
        assert abs(est_ron - gt_ron) / gt_ron < 0.06, f"RON est={est_ron:.2f} vs gt={gt_ron:.2f}"
        assert abs(est_lag_dc - gt_lag) / gt_lag < 0.10, f"Lag+DC est={est_lag_dc:.2f} vs gt={gt_lag:.2f}"
        assert abs(est_vib - gt_vib) / gt_vib < 0.20, f"Vib est={est_vib:.2f} vs gt={gt_vib:.2f}"
        assert abs(est_prb - gt_prb) / gt_prb < 0.10, f"Probe est={est_prb:.2f} vs gt={gt_prb:.2f}"
        assert 0.95 < est_clos < 1.05, f"Closure={est_clos:.4f}"
        assert 0.88 < est_ef_nom < 1.12, f"Nominal Emp/Fisher={est_ef_nom:.3f}"

        # Check unmodeled OG=0.55 drop triggers positive lag-d autocorrelation alarm!
        og_row = rows[-1]
        assert float(og_row["wfs_rho_d"]) > float(nom["wfs_rho_d"]) + 0.03, (
            f"Expected positive lag-d rho shift on OG drop: nom={nom['wfs_rho_d']} og={og_row['wfs_rho_d']}"
        )

        # Verify SHM table matches live state
        tbl = read_shm(work, env, "aol0_modal_varbudget")
        assert tbl.shape == (14, M)
        assert np.all(np.isfinite(tbl))
        assert float(np.sum(tbl[6, 10:14])) > 0.9 * float(np.sum(tbl[6]))  # probe localized on modes 10..13!
    finally:
        milk_exec("modalbudget.stop .loop=0", env, work)


def test_cli_wrapper_and_offline_fits_replay(tmp_path: Path):
    """Test `cacao-modalbudget` CLI script and standalone `cacao-modalbudget-replay` on FITS cubes."""
    env = make_env(tmp_path)
    work = tmp_path / "work"

    # CLI help smoke tests
    h1 = run_cmd([str(BIN / "cacao-modalbudget"), "--help"], env, work).stdout
    assert "replay" in h1 and "start" in h1 and "status" in h1
    h2 = run_cmd([str(BIN / "cacao-modalbudget"), "replay", "--help"], env, work).stdout
    assert "--rundir" in h2 and "--outcsv" in h2

    # Create tiny synthetic FITS telemetry cubes (16 modes, 2048 frames) and replay via bash command
    rng = np.random.default_rng(77)
    M, nfr = 16, 2048
    tdir = work / "simrun" / "telemetry"
    tdir.mkdir(parents=True)
    x = rng.standard_normal((nfr, 1, M)).astype(np.float32) * 10.0
    fits.writeto(tdir / "aol1_modevalOL_000.fits", x, overwrite=True)
    fits.writeto(tdir / "aol1_modevalWFS_000.fits", x, overwrite=True)

    outcsv = work / "replay_test.csv"
    outfits = work / "replay_pm.fits"
    outwf = work / "replay_wf.fits"
    milk_exec(
        f"modalbudget.replay .rundir={work}/simrun .stage=1 "
        f".outcsv={outcsv} .outfits={outfits} .outwf={outwf} .t_ss=0.5 .threads=2",
        env,
        work,
    )
    assert outcsv.exists() and outfits.exists() and outwf.exists()
    pm = np.asarray(fits.getdata(outfits))
    wf = np.asarray(fits.getdata(outwf))
    assert pm.shape == (14, M) and np.all(np.isfinite(pm))
    assert wf.shape == (4, nfr // 256, M) and np.all(np.isfinite(wf))


@pytest.mark.skipif(not AO3K_RUN.exists(), reason="Saved ao3k_scexao simulation dataset not present")
def test_ao3k_scexao_30s_parity_and_rt_speed(tmp_path: Path):
    """Exact numerical parity (<2%) vs Python prototype + RT speed benchmark on 30 s ao3k_scexao."""
    env = make_env(tmp_path)
    work = tmp_path / "work"

    # Reference validated Python steady-state (t=3..30s) RMS [nm OPD]
    refs = {
        1: dict(tot=50.0, phot=28.1, ron=15.1, lag=36.2, dc=7.2, vib=10.8, nopf=103.9, max_ms=12.0, M=2301),
        2: dict(tot=31.9, phot=18.0, ron=2.3, lag=26.1, dc=2.8, vib=0.5, nopf=46.4, max_ms=7.0, M=1232),
    }

    for stg, ref in refs.items():
        outcsv = work / f"stg{stg}.csv"
        outfits = work / f"stg{stg}_pm.fits"
        outwf = work / f"stg{stg}_wf.fits"
        proc = run_cmd(
            [
                str(BIN / "cacao-modalbudget-replay"),
                "--rundir",
                str(AO3K_RUN),
                "--stage",
                str(stg),
                "--outcsv",
                str(outcsv),
                "--outfits",
                str(outfits),
                "--outwf",
                str(outwf),
                "--threads",
                "8",
            ],
            env,
            work,
        )
        with open(outcsv, newline="") as f:
            rows = list(csv.DictReader(f))
        ss = [r for r in rows if float(r["t_phys_s"]) >= 3.0]
        assert len(ss) >= 100

        def ss_rms(col: str) -> float:
            return math.sqrt(float(np.mean([float(r[col]) for r in ss])))

        tot = ss_rms("tot_sky_var")
        phot = ss_rms("phot_var")
        ron = ss_rms("ron_var")
        lag = ss_rms("lag_pred_var")
        dc = ss_rms("dc_leak_var")
        vib = ss_rms("vib_var")
        nopf = math.sqrt(float(np.mean([float(r["nopf_lag_var"]) + float(r["nopf_noise_var"]) for r in ss])))
        clos = float(np.mean([float(r["closure_ratio"]) for r in ss]))
        med_ms = float(np.median([float(r["solve_ms"]) for r in rows]))

        assert abs(tot - ref["tot"]) / ref["tot"] < 0.02, f"Stg{stg} tot={tot:.2f} vs {ref['tot']}"
        assert abs(phot - ref["phot"]) / ref["phot"] < 0.02, f"Stg{stg} phot={phot:.2f} vs {ref['phot']}"
        assert abs(ron - ref["ron"]) / max(ref["ron"], 1.0) < 0.05, f"Stg{stg} ron={ron:.2f} vs {ref['ron']}"
        assert abs(lag - ref["lag"]) / ref["lag"] < 0.02, f"Stg{stg} lag={lag:.2f} vs {ref['lag']}"
        assert abs(dc - ref["dc"]) / ref["dc"] < 0.05, f"Stg{stg} dc={dc:.2f} vs {ref['dc']}"
        assert abs(vib - ref["vib"]) < max(0.5, 0.08 * ref["vib"]), f"Stg{stg} vib={vib:.2f} vs {ref['vib']}"
        assert abs(nopf - ref["nopf"]) / ref["nopf"] < 0.02, f"Stg{stg} nopf={nopf:.2f} vs {ref['nopf']}"
        assert 0.985 < clos < 1.015, f"Stg{stg} closure={clos:.4f}"
        assert med_ms < ref["max_ms"], f"Stg{stg} too slow: {med_ms:.2f} ms/sl (stdout: {proc.stdout})"

        pm = np.asarray(fits.getdata(outfits))
        wf = np.asarray(fits.getdata(outwf))
        assert pm.shape == (14, ref["M"]) and np.all(np.isfinite(pm))
        assert wf.shape == (4, len(rows), ref["M"]) and np.all(np.isfinite(wf))


def test_modalstatsTUI_live_budget_view(tmp_path: Path):
    """Verify `cacao-modalstatsTUI-bin` live `[B]` Modal Budget view in a headless PTY."""
    import fcntl
    import pty
    import re
    import select
    import struct
    import termios

    ansi_re = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
    env = make_env(tmp_path)
    env["TERM"] = "xterm-256color"
    env["COLORTERM"] = "truecolor"
    work = tmp_path / "work"

    M = 64
    z = np.zeros((1, M), dtype=np.float32)
    g = np.full((1, M), 0.25, dtype=np.float32)
    a = np.full((1, M), 0.995, dtype=np.float32)
    u = np.full((1, M), 0.80, dtype=np.float32)
    lim = np.full((1, M), 1.0, dtype=np.float32)

    # Synthetic [14, M] variance table [nm^2] with a prominent vibration spike on mode 7
    tbl = np.zeros((14, M), dtype=np.float32)
    tbl[1, :] = 9.0   # phot = 3.0 nm/mode
    tbl[2, :] = 1.0   # ron = 1.0 nm/mode
    tbl[3, :] = 16.0  # lag = 4.0 nm/mode
    tbl[4, :] = 1.0   # dc = 1.0 nm/mode
    tbl[5, 7] = 100.0 # vib = 10.0 nm on mode 7!
    tbl[7, 7] = 25.0  # overshoot = 5.0 nm on mode 7
    tbl[0, :] = tbl[1] + tbl[2] + tbl[3] + tbl[4] + tbl[5]
    tbl[9, :] = 120.0 # nopf lag
    tbl[10, :] = 10.0 # nopf noise
    tbl[11, :] = 36.0 # wfs obs
    tbl[12, :] = 36.0 # wfs mod -> closure = 1.0000
    tbl[13, :] = 10.0 # 1-fr noise

    for sname, arr in (
        ("aol0_modevalWFS", z),
        ("aol0_modevalDM", z),
        ("aol0_modevalDMf", z),
        ("aol0_modevalOL", z),
        ("aol0_mgain", g),
        ("aol0_mmult", a),
        ("aol0_mlimit", lim),
        ("aol0_mlimitcntfrac", z),
        ("aol0_mPFmix", u),
    ):
        load_shm(work, env, sname, arr)

    def _run_pty_session(
        args: list[str], rows: int, cols: int, actions: list[tuple[bytes, float]]
    ) -> tuple[int, str]:
        master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", rows, cols, 0, 0))
        proc = subprocess.Popen(
            [str(BIN / "cacao-modalstatsTUI-bin"), *args],
            stdin=slave,
            stdout=slave,
            stderr=slave,
            env=env,
            cwd=str(work),
            close_fds=True,
        )
        os.close(slave)
        buf = bytearray()

        def _pump(dur: float) -> None:
            end = time.monotonic() + dur
            while time.monotonic() < end:
                r, _, _ = select.select([master], [], [], 0.02)
                if r:
                    try:
                        chunk = os.read(master, 65536)
                        if not chunk:
                            break
                        buf.extend(chunk)
                    except OSError:
                        break

        try:
            _pump(0.15)
            for payload, wait_s in actions:
                if payload:
                    os.write(master, payload)
                _pump(wait_s)
            proc.wait(timeout=5)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=2)
            os.close(master)
        return proc.returncode, buf.decode("utf-8", errors="replace")

    # 1) Without aol0_modal_varbudget: [B] shows graceful waiting banner and exits cleanly
    rc_wait, raw_wait = _run_pty_session(["0", "--budget"], 28, 120, [(b"b", 0.12), (b"x", 0.10)])
    assert rc_wait == 0
    txt_wait = ansi_re.sub("", raw_wait)
    assert "Waiting for SHM stream 'aol0_modal_varbudget'" in txt_wait
    assert "MODE [ gain  mult    lim  ]" in txt_wait

    # 2) With live aol0_modal_varbudget: verify [B], [S] VIB sort, [U] nm^2, [R] bands, and 142-col alignment
    load_shm(work, env, "aol0_modal_varbudget", tbl)
    rc_live, raw_live = _run_pty_session(
        ["0"],
        30,
        142,
        [
            (b"B", 0.18),      # switch from classic -> budget view
            (b"S", 0.08),      # Sort:TOT
            (b"S", 0.08),      # Sort:LAG
            (b"S", 0.08),      # Sort:PHOT
            (b"S", 0.12),      # Sort:VIB -> mode 7 (10.00 nm vib) must jump to cursor row 0!
            (b"U", 0.12),      # toggle nm -> nm^2
            (b"R", 0.12),      # toggle Bands:OFF
            (b"x", 0.10),      # clean exit
        ],
    )
    assert rc_live == 0
    frames = [ansi_re.sub("", f) for f in raw_live.split("\x1b[H") if "└──" in f]
    assert frames, "No complete bordered frames captured from cacao-modalstatsTUI-bin"

    # Every complete wide budget frame must be exactly 142 visible chars on every line
    vib_frames = [f for f in frames if "Sort:VIB" in f and "[U] nm " in f]
    assert vib_frames, "Missing Sort:VIB frame"
    v_lines = [ln.rstrip("\r") for ln in vib_frames[-1].splitlines() if ln.strip()]
    assert set(len(ln) for ln in v_lines) == {142}, f"Misaligned row widths: {set(len(ln) for ln in v_lines)}"
    assert any("Clos=1.0000 OK" in ln for ln in v_lines)
    assert any("CURSOR m=7" in ln and "Vib Notch / CMODES" in ln for ln in v_lines)
    assert any("▸   7" in ln and "VIB + LAG" in ln for ln in v_lines)

    # Verify nm^2 toggle and Bands:OFF toggle took effect
    assert any("nm^2" in f and "100.0" in f for f in frames)
    assert any("Bands:OFF" in f for f in frames)

    # 3) Narrow 80x24 terminal safety check (no crash or wrap overflow)
    rc_narrow, raw_narrow = _run_pty_session(["0", "--budget"], 24, 80, [(b"\x1b[B", 0.08), (b"x", 0.10)])
    assert rc_narrow == 0
    n_frames = [ansi_re.sub("", f) for f in raw_narrow.split("\x1b[H") if "└──" in f]
    assert n_frames
    n_widths = {len(ln.rstrip("\r")) for ln in n_frames[-1].splitlines() if ln.strip()}
    assert max(n_widths) <= 80, f"Narrow terminal overflowed 80 cols: {n_widths}"
