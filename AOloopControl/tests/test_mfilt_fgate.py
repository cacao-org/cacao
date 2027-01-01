# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later

"""Verification tests for live Fisher-information dynamical gate matrix W_k in mfilt:
  1. Absolute matrix gate: exact nulling of rotated blind subspace vs diagonal-only failure
  2. Incremental deviation gate: exact I at F_k==F_ref, blind-subspace rejection, eig clamp <= 1
  3. Slow blind-subspace anti-windup leak: decays blind component while preserving sensed subspace
  4. Gated PSOL innovation shielding: protects modevalOL / applyEOFPF from blind-subspace noise spikes
  5. Stage-1 scale (NBmode=2157, M_lo=64) RT latency check
"""

from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits

INST = Path(os.environ.get("MILK_INSTALLDIR", "/home/guyon/src/milk/_install/milk-1.03.00"))
BIN = INST / "bin"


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


def run_cmd(cmd: list[str], env: dict[str, str], cwd: Path, timeout: int = 60) -> subprocess.CompletedProcess:
    proc = subprocess.run(cmd, env=env, cwd=str(cwd), capture_output=True, text=True, timeout=timeout)
    if proc.returncode != 0:
        raise AssertionError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"
        )
    return proc


def milk_exec(script: str, env: dict[str, str], work: Path) -> str:
    return run_cmd([str(BIN / "milk-cli"), "-q", "-e", "-o", "-c", script], env, work).stdout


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


def wait_cnt(work: Path, env: dict[str, str], stream: str, target_cnt: int, timeout: float = 5.0) -> None:
    t0 = time.monotonic()
    last = ""
    while time.monotonic() - t0 < timeout:
        out = milk_exec(f'@get _c="s.{stream}.cnt0"; echo "${{_c}}"', env, work).strip()
        last = out.splitlines()[-1].strip() if out else ""
        if last.isdigit() and int(last) >= target_cnt:
            return
        time.sleep(0.01)
    raise AssertionError(f"Timed out waiting for s.{stream}.cnt0 >= {target_cnt} (got '{last}')")


def test_absolute_matrix_gate_rotated_blind_subspace(tmp_path: Path):
    """Exact nulling of rotated 2-mode blind direction (m0+m1) while passing (m0-m1) at 100/101."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_mode, nb = 8, 4

    # Construct rank-deficient 4x4 Fisher block where:
    #   modes (0,1): u_good = [1,-1]/sqrt(2) has F=100; u_blind = [1,1]/sqrt(2) has F=0!
    #   modes (2,3): orthogonal, F=100 and F=0.01 (individually sensed vs blind)
    u_good = np.array([1.0, -1.0]) / np.sqrt(2.0)
    F_blk = np.zeros((nb, nb), dtype=np.float32)
    F_blk[:2, :2] = 100.0 * np.outer(u_good, u_good)
    F_blk[2, 2] = 100.0
    F_blk[3, 3] = 0.01
    F_diag = np.array([50.0, 50.0, 100.0, 0.01, 100.0, 1.0, 0.01, 0.0], dtype=np.float32)

    def run_case(tag: str, blk_en: str, wfs_vec: np.ndarray) -> np.ndarray:
        load_shm(work, env, "aol0_modevalWFS", wfs_vec.reshape(1, n_mode))
        load_shm(work, env, "aol0_wfsSensDiag", F_diag.reshape(1, n_mode))
        load_shm(work, env, "aol0_wfsSensBlk", F_blk)
        init_cmd = (
            f"cacao-fpsexec-mfilt -n {tag} fpsinit "
            f".AOloopindex=0 .inmval=aol0_modevalWFS .outmval=aol0_modevalDM "
            f".loopON=ON .loopgain=1.0 .loopmult=1.0 .looplimit=10.0 .comp.OLmodes=OFF "
            f".comp.fgate.enable=ON .comp.fgate.mode=1 .comp.fgate.blk_enable={blk_en} "
            f".comp.fgate.sig_source=2 .comp.fgate.gamma=1.0 .comp.fgate.leak_blind=0.0; "
            f"milk-fps-set -q {tag}.procinfo.loopcntMax=1 {tag}.procinfo.triggermode=0"
        )
        milk_exec(init_cmd, env, work)
        run_cmd([str(BIN / "cacao-fpsexec-mfilt"), "-n", tag, "run"], env, work)
        dm = read_shm(work, env, "aol0_modevalDM").ravel()
        milk_exec(f"milk-fps-rm -f -q --ignore-missing {tag}", env, work)
        return dm

    # 1. Inject pure rotated blind error wfs = -[1, 1, 0, 1, 0, 0, 1, 1] -> e_raw = +[1, 1, 0, 1, 0, 0, 1, 1]
    wfs_blind = np.array([-1.0, -1.0, 0.0, -1.0, 0.0, 0.0, -1.0, -1.0], dtype=np.float32)
    dm_mat_blind = run_case("fg_mb", "ON", wfs_blind)
    dm_dia_blind = run_case("fg_db", "OFF", wfs_blind)

    # Full matrix gate must null [m0, m1] = [1, 1] completely (< 1e-4), while diag erroneously passes 50/51 = 0.98!
    assert np.linalg.norm(dm_mat_blind[:2]) < 1e-4, f"Matrix gate failed to null blind subspace: {dm_mat_blind[:2]}"
    assert dm_dia_blind[0] > 0.95 and dm_dia_blind[1] > 0.95
    # High-order / individually blind modes
    assert abs(dm_mat_blind[3] - (0.01 / 1.01)) < 1e-4
    assert abs(dm_mat_blind[6] - (0.01 / 1.01)) < 1e-4
    assert abs(dm_mat_blind[7]) < 1e-6

    # 2. Inject pure rotated good error wfs = -[1, -1, 1, 0, 1, 1, 0, 0]
    wfs_good = np.array([-1.0, 1.0, -1.0, 0.0, -1.0, -1.0, 0.0, 0.0], dtype=np.float32)
    dm_mat_good = run_case("fg_mg", "ON", wfs_good)
    exp_g = 100.0 / 101.0
    assert abs(dm_mat_good[0] - exp_g) < 1e-4
    assert abs(dm_mat_good[1] - (-exp_g)) < 1e-4
    assert abs(dm_mat_good[2] - exp_g) < 1e-4
    assert abs(dm_mat_good[4] - exp_g) < 1e-4
    assert abs(dm_mat_good[5] - 0.5) < 1e-4


def test_incremental_gate_zero_shrinkage_blind_reject_and_clamp(tmp_path: Path):
    """Incremental W_k^inc: == I at steady state, == 0 on sudden blind subspace, <= 1 on brightening."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_mode, nb = 8, 4

    # Well-conditioned reference F_ref (even with modest SNR=1 on mode 3 & mode 5!)
    F_ref = np.diag([20.0, 20.0, 10.0, 1.0]).astype(np.float32)
    F_ref[0, 1] = F_ref[1, 0] = 6.0  # coupled pair
    D_ref = np.array([20.0, 20.0, 10.0, 1.0, 10.0, 1.0, 0.2, 5.0], dtype=np.float32)

    load_shm(work, env, "aol0_modevalWFS", np.zeros((1, n_mode), dtype=np.float32))
    load_shm(work, env, "aol0_wfsSensDiag", D_ref.reshape(1, n_mode))
    load_shm(work, env, "aol0_wfsSensBlk", F_ref)

    tag = "fg_inc"
    init_cmd = (
        f"cacao-fpsexec-mfilt -n {tag} fpsinit "
        f".AOloopindex=0 .inmval=aol0_modevalWFS .outmval=aol0_modevalDM "
        f".loopON=ON .loopgain=1.0 .loopmult=0.0 .looplimit=10.0 .comp.OLmodes=OFF "
        f".comp.fgate.enable=ON .comp.fgate.mode=0 .comp.fgate.blk_enable=ON "
        f".comp.fgate.sig_source=2 .comp.fgate.gamma=1.0 .comp.fgate.ref_alpha=0.0 "
        f".comp.fgate.leak_blind=0.0 .comp.fgate.min_period=1; "
        f"milk-fps-set -q {tag}.procinfo.loopcntMax=-1 {tag}.procinfo.triggermode=3 "
        f"{tag}.procinfo.triggersname=aol0_modevalWFS"
    )
    milk_exec(init_cmd, env, work)
    proc = subprocess.Popen(
        [str(BIN / "cacao-fpsexec-mfilt"), "-n", tag, "run"],
        env=env,
        cwd=str(work),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        time.sleep(0.25)

        def step_and_read(wfs_vec: np.ndarray, cur_cnt: int) -> tuple[np.ndarray, int]:
            load_shm(work, env, "aol0_modevalWFS", wfs_vec.reshape(1, n_mode))
            wait_cnt(work, env, "aol0_modevalDM", cur_cnt + 1)
            return read_shm(work, env, "aol0_modevalDM").ravel(), cur_cnt + 1

        # Note: loopmult=0.0 & loopgain=1.0 => dm_out == W_k * (-wfs_in) directly!
        cnt = 0
        # Step A: F_k == F_ref -> W_k^inc must equal I to < 1e-3 (even on low-SNR modes 3, 5, 6!)
        e_test = np.array([1.0, 0.5, -1.0, 1.0, 1.0, 1.0, 1.0, -0.5], dtype=np.float32)
        dm_a, cnt = step_and_read(-e_test, cnt)
        assert np.allclose(dm_a, e_test, atol=2e-3), f"Steady-state W_inc != I: {dm_a} vs {e_test}"

        # Step B: Sudden rotated blind collapse on (0,1) along u_blind=[1,1]/sqrt(2),
        #         keeping u_good=[1,-1]/sqrt(2) at F=14 (exact same as F_ref along u_good!)
        u_good = np.array([1.0, -1.0]) / np.sqrt(2.0)
        F_drop = F_ref.copy()
        F_drop[:2, :2] = 14.0 * np.outer(u_good, u_good)
        D_drop = D_ref.copy()
        D_drop[6] = 0.0  # sudden complete blackout on high-order mode 6
        load_shm(work, env, "aol0_wfsSensDiag", D_drop.reshape(1, n_mode))
        load_shm(work, env, "aol0_wfsSensBlk", F_drop)

        dm_b1, cnt = step_and_read(-np.array([1.0, 1.0, 0, 0, 0, 0, 1.0, 0], dtype=np.float32), cnt)
        assert np.linalg.norm(dm_b1[:2]) < 1e-3, f"W_inc failed to null rotated blind dir: {dm_b1[:2]}"
        assert abs(dm_b1[6]) < 1e-5, f"W_inc failed to null high-order blackout: {dm_b1[6]}"

        dm_b2, cnt = step_and_read(-np.array([1.0, -1.0, 1.0, 1.0, 0, 0, 0, 0], dtype=np.float32), cnt)
        assert abs(dm_b2[0] - 1.0) < 2e-2 and abs(dm_b2[1] - (-1.0)) < 2e-2, f"W_inc hurt good dir: {dm_b2[:2]}"
        assert abs(dm_b2[2] - 1.0) < 2e-3 and abs(dm_b2[3] - 1.0) < 2e-3

        # Step C: Sudden 10x flux brightening -> eigenvalues must be strictly clamped <= 1.0 (zero amplification!)
        F_bright = 10.0 * F_ref
        D_bright = 10.0 * D_ref
        load_shm(work, env, "aol0_wfsSensDiag", D_bright.reshape(1, n_mode))
        load_shm(work, env, "aol0_wfsSensBlk", F_bright)
        dm_c, cnt = step_and_read(-e_test, cnt)
        assert np.allclose(dm_c, e_test, atol=2e-3), f"W_inc amplified on brightening: {dm_c} vs {e_test}"
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        milk_exec(f"milk-fps-rm -f -q --ignore-missing {tag}", env, work)


def test_blind_subspace_leak_and_gated_psol_shielding(tmp_path: Path):
    """Verify slow blind-subspace anti-windup leak & PSOL innovation shielding using mvalPF."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_mode, nb = 8, 4

    # Part 1: Slow blind-subspace leak decays wound-up blind component while preserving sensed component
    u_good = np.array([1.0, -1.0]) / np.sqrt(2.0)
    F_blk = np.zeros((nb, nb), dtype=np.float32)
    F_blk[:2, :2] = 500.0 * np.outer(u_good, u_good)
    F_blk[2, 2] = 500.0
    F_blk[3, 3] = 0.0
    F_diag = np.array([250.0, 250.0, 500.0, 0.0, 500.0, 0.0, 500.0, 500.0], dtype=np.float32)

    load_shm(work, env, "aol0_modevalWFS", np.zeros((1, n_mode), dtype=np.float32))
    load_shm(work, env, "aol0_wfsSensDiag", F_diag.reshape(1, n_mode))
    load_shm(work, env, "aol0_wfsSensBlk", F_blk)
    # Preload integrator via external modevalDMf: 1.0 along u_blind=[1,1]/sqrt(2) + 1.0 along u_good=[1,-1]/sqrt(2)
    # i.e. [sqrt(2), 0, 1.0, 1.0, 1.0, 1.0, 0, 0]
    u_init = np.array([np.sqrt(2.0), 0.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0], dtype=np.float32)
    load_shm(work, env, "aol0_modevalDMf", u_init.reshape(1, n_mode))

    tag = "fg_leak"
    init_cmd = (
        f"cacao-fpsexec-mfilt -n {tag} fpsinit "
        f".AOloopindex=0 .inmval=aol0_modevalWFS .outmval=aol0_modevalDM "
        f".loopON=ON .loopgain=0.0 .loopmult=1.0 .looplimit=10.0 .comp.OLmodes=OFF "
        f".comp.fgate.enable=ON .comp.fgate.mode=1 .comp.fgate.blk_enable=ON "
        f".comp.fgate.sig_source=2 .comp.fgate.gamma=1.0 .comp.fgate.ema_alpha=0.5 "
        f".comp.fgate.leak_blind=0.10; "
        f"milk-fps-set -q {tag}.procinfo.loopcntMax=-1 {tag}.procinfo.triggermode=3 "
        f"{tag}.procinfo.triggersname=aol0_modevalWFS"
    )
    milk_exec(init_cmd, env, work)
    proc = subprocess.Popen(
        [str(BIN / "cacao-fpsexec-mfilt"), "-n", tag, "run"],
        env=env,
        cwd=str(work),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        time.sleep(0.25)
        # Push modevalDMf once after mfilt is running so its cnt0 increments and loads u_init into mvalDMc
        load_shm(work, env, "aol0_modevalDMf", u_init.reshape(1, n_mode))
        for k in range(1, 41):
            load_shm(work, env, "aol0_modevalWFS", np.zeros((1, n_mode), dtype=np.float32))
            wait_cnt(work, env, "aol0_modevalDM", k)
        dm = read_shm(work, env, "aol0_modevalDM").ravel()
        # Project (dm[0], dm[1]) onto u_blind=[1,1]/sqrt(2) and u_good=[1,-1]/sqrt(2)
        u_blind = np.array([1.0, 1.0]) / np.sqrt(2.0)
        c_blind = float(np.dot(dm[:2], u_blind))
        c_good = float(np.dot(dm[:2], u_good))
        assert abs(c_blind) < 0.05, f"Blind component did not decay: {c_blind:.4f}"
        assert abs(c_good - 1.0) < 0.03, f"Good component should stay ~1.0, got {c_good:.4f}"
        assert abs(dm[2] - 1.0) < 0.03 and abs(dm[3]) < 0.05
        assert abs(dm[4] - 1.0) < 0.03 and abs(dm[5]) < 0.05
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        milk_exec(f"milk-fps-rm -f -q --ignore-missing {tag}", env, work)

    # Part 2: Gated PSOL innovation shielding (PF active, lag=2.0)
    # Warm up cbuff with known prediction pred=[2, -2, 1, 0, 1, 1, 0, 0] under full-rank F_ref,
    # then drop F along u_blind=[1,1]/sqrt(2) and inject massive +10 noise spike along u_blind!
    F_ref = np.diag([100.0, 100.0, 100.0, 100.0]).astype(np.float32)
    D_ref = np.full(n_mode, 100.0, dtype=np.float32)
    load_shm(work, env, "aol1_modevalWFS", np.zeros((1, n_mode), dtype=np.float32))
    load_shm(work, env, "aol1_wfsSensDiag", D_ref.reshape(1, n_mode))
    load_shm(work, env, "aol1_wfsSensBlk", F_ref)

    tag2 = "fg_psol"
    init_cmd2 = (
        f"cacao-fpsexec-mfilt -n {tag2} fpsinit "
        f".AOloopindex=1 .inmval=aol1_modevalWFS .outmval=aol1_modevalDM "
        f".loopON=ON .loopgain=0.0 .loopmult=0.0 .looplimit=20.0 "
        f".comp.OLmodes=ON .comp.WFSfact=1.0 .comp.latencyhardwfr=1.0 .comp.latencysoftwfr=1.0 "
        f".PF.enable=ON .PF.mode=1 .PF.NBblock=0 .PF.mixcoeff=0.0 "
        f".comp.fgate.enable=ON .comp.fgate.mode=0 .comp.fgate.blk_enable=ON "
        f".comp.fgate.psol=ON .comp.fgate.sig_source=2 .comp.fgate.gamma=1.0 "
        f".comp.fgate.ref_alpha=0.0 .comp.fgate.leak_blind=0.0 .comp.fgate.min_period=1; "
        f"milk-fps-set -q {tag2}.procinfo.loopcntMax=-1 {tag2}.procinfo.triggermode=3 "
        f"{tag2}.procinfo.triggersname=aol1_modevalWFS"
    )
    milk_exec(init_cmd2, env, work)
    proc2 = subprocess.Popen(
        [str(BIN / "cacao-fpsexec-mfilt"), "-n", tag2, "run"],
        env=env,
        cwd=str(work),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        time.sleep(0.25)
        pred = np.array([2.0, -2.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0], dtype=np.float32)
        load_shm(work, env, "aol1_modevalPF", pred.reshape(1, n_mode))
        load_shm(work, env, "aol1_outPFstat", np.ones((1, n_mode), dtype=np.float32))
        # Run 6 frames to fill PFcbuff (lag=2, streak > 4)
        for k in range(1, 7):
            load_shm(work, env, "aol1_modevalWFS", pred.reshape(1, n_mode))
            wait_cnt(work, env, "aol1_modevalOL", k)

        # Now collapse F along u_blind=[1,1]/sqrt(2) and mode 5, and inject +10 blind spike + +0.5 good innovation
        F_drop = F_ref.copy()
        F_drop[:2, :2] = 100.0 * np.outer(u_good, u_good)
        D_drop = D_ref.copy()
        D_drop[5] = 0.0
        load_shm(work, env, "aol1_wfsSensDiag", D_drop.reshape(1, n_mode))
        load_shm(work, env, "aol1_wfsSensBlk", F_drop)

        # Since DM=0 (loopgain=0, PF.mixcoeff=0), ol_raw == wfs_in!
        # Innovation = +10 * [1,1] (blind) + 0.5 * [1,-1] (good), +10 on mode 5 (blind), +0.5 on mode 4 (good)
        wfs_spike = pred + np.array([10.5, 9.5, 0.5, 0.0, 0.5, 10.0, 0.0, 0.0], dtype=np.float32)
        load_shm(work, env, "aol1_modevalWFS", wfs_spike.reshape(1, n_mode))
        wait_cnt(work, env, "aol1_modevalOL", 7)
        ol_gated = read_shm(work, env, "aol1_modevalOL").ravel()

        # Expected: blind innovation (+10 along [1,1] and mode 5) completely shielded -> glued to pred!
        # Good innovation (+0.5 along [1,-1], mode 2, mode 4) passed through!
        exp_ol = pred + np.array([0.5, -0.5, 0.5, 0.0, 0.5, 0.0, 0.0, 0.0])
        assert np.allclose(ol_gated, exp_ol, atol=2e-2), f"Gated PSOL mismatch: {ol_gated} vs {exp_ol}"
    finally:
        proc2.terminate()
        try:
            proc2.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc2.kill()
        milk_exec(f"milk-fps-rm -f -q --ignore-missing {tag2}", env, work)


def test_stage1_scale_rt_latency(tmp_path: Path):
    """Benchmark mfilt per-frame latency at AO3K Stage-1 scale (NBmode=2157, M_lo=64)."""
    env = make_env(tmp_path)
    work = tmp_path / "work"
    n_mode, nb, n_frames = 2157, 64, 2000

    rng = np.random.default_rng(42)
    A = rng.normal(0.0, 1.0, size=(nb, nb))
    F_blk = (A @ A.T + 10.0 * np.eye(nb)).astype(np.float32)
    F_diag = np.linspace(1000.0, 5.0, n_mode).astype(np.float32)
    wfs = rng.normal(0.0, 0.01, size=(1, n_mode)).astype(np.float32)

    load_shm(work, env, "aol0_modevalWFS", wfs)
    load_shm(work, env, "aol0_wfsSensDiag", F_diag.reshape(1, n_mode))
    load_shm(work, env, "aol0_wfsSensBlk", F_blk)

    def bench(tag: str, fgate_on: str) -> float:
        init_cmd = (
            f"cacao-fpsexec-mfilt -n {tag} fpsinit "
            f".AOloopindex=0 .inmval=aol0_modevalWFS .outmval=aol0_modevalDM "
            f".loopON=ON .loopgain=0.3 .loopmult=0.99 .looplimit=1.0 .comp.OLmodes=ON "
            f".comp.tbuff=ON .comp.fgate.enable={fgate_on} .comp.fgate.mode=0 "
            f".comp.fgate.blk_enable=ON .comp.fgate.leak_blind=0.02; "
            f"milk-fps-set -q {tag}.procinfo.loopcntMax={n_frames} {tag}.procinfo.triggermode=0"
        )
        milk_exec(init_cmd, env, work)
        t0 = time.perf_counter()
        run_cmd([str(BIN / "cacao-fpsexec-mfilt"), "-n", tag, "run"], env, work)
        dt_us = (time.perf_counter() - t0) * 1e6 / n_frames
        fg_dt = milk_exec(f'@get _d="f.{tag}.comp.fgate.dt_us"; echo "${{_d}}"', env, work).strip().splitlines()[-1]
        milk_exec(f"milk-fps-rm -f -q --ignore-missing {tag}", env, work)
        return dt_us, float(fg_dt)

    dt_off, _ = bench("bm_off", "OFF")
    dt_on, fg_dt_us = bench("bm_on", "ON")
    overhead = dt_on - dt_off
    print(
        f"[mfilt RT bench NBmode={n_mode} M_lo={nb}] OFF={dt_off:.1f} us/fr, "
        f"ON={dt_on:.1f} us/fr, overhead={overhead:+.1f} us/fr, fgate.dt_us={fg_dt_us:.2f} us"
    )
    assert fg_dt_us < 40.0, f"mfilt fgate.dt_us too high: {fg_dt_us:.2f} us"
