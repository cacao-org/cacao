# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
"""End-to-end live SHM integration test of DMpsfCalib on an isolated cacaosim optical bench."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest
from astropy.io import fits


BENCH_TEMPLATE = """\
[bench]
name       = "dmpsf_phase1_bench"
nwf        = 128
pup_diam   = 0.75
cobs       = 0.25
nspider    = 4
spider_w   = 0.015
spider_deg = 45.0
tel_diam_m = 8.0
star_mag   = 7.0
star_teff  = 5778.0
tput_tel   = 0.85
master_hz  = 1000.0
oversample = 1
in_wf      = "outarraypha"
in_pup     = "csim_pup"
out_beam   = "b_tel"
wf_unit    = 1
ref_lambda = 0.50
turb_gain  = 0.0

[dm.dm0]
in           = "b_tel"
out          = "b_corr"
in_cmd       = "dm00disp"
out_opd      = "csim_dm00_opd"
nact_x       = 12
nact_y       = 12
dm_diam      = 0.859375
if_coupling  = 0.18
refl_scale   = 2.0
rot_deg      = 25.0
shift_x      = 4.0
shift_y      = -3.0
tput         = 0.98
max_stroke   = 10.0
dac_bits     = 0
dyn_mode     = "rc"
tau_us       = 1500.0

[fpcam.sci]
in            = "b_corr"
out_cam       = "csim_fpcam"
out_long      = "csim_fplong"
ncam          = 80
prop_mode     = "mft"
lambda_um     = 1.65
bw_frac       = 0.10
nlambda       = 1
qe            = 0.85
pixscale_ld   = 3.5
use_beam_flux = 1
navg          = 2
ron_e         = 1.0
photon_noise  = 1
out_dtype     = "float32"
"""


def test_phase1_live_cacaosim_bench_and_refine(tmp_path: Path):
    """Deploy isolated cacaosim bench (rotated/shifted RC DM + fpcam), run Pass 1 + Pass 2 refine."""
    cacao_work = Path("/home/guyon/src/cacao-work")
    if not (cacao_work / "env.sh").exists():
        pytest.skip("cacao-work/env.sh not present")

    shm_dir = Path(f"/dev/shm/cacao_dmpsf_test_{os.getpid()}")
    csim_dir = tmp_path / "csim"
    bench_cfg = tmp_path / "dmpsf.bench"
    cal_dir = tmp_path / "cal_live"
    bench_cfg.write_text(BENCH_TEMPLATE, encoding="utf-8")

    shm_dir.mkdir(parents=True, exist_ok=True)
    (shm_dir / "proc").mkdir(parents=True, exist_ok=True)

    script = f"""
set -euo pipefail
source "{cacao_work}/env.sh"
export MILK_SHM_DIR="{shm_dir}"
export MILK_PROC_DIR="{shm_dir}/proc"
export CACAOSIM_WORKDIR="{csim_dir}"

cleanup() {{
    cacaosim-bench teardown --workdir "{csim_dir}" --no-view >/dev/null 2>&1 || true
}}
trap cleanup EXIT

cacaosim-bench deploy \\
    --workdir "{csim_dir}" \\
    --config "{bench_cfg}" \\
    --mode fused --no-view >/dev/null

milk-stream-wait -q -t 15 csim_fpcam:80x80 dm00disp:12x12

# Pass 1: cold start with slow settling wait (15 ms >> 1.5 ms RC tau)
cacao-dmpsf-calib \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --lambda 1.65 \\
    --out "{cal_dir}" \\
    --wait-ms 15.0 \\
    --n-discard 2 \\
    --n-avg 4 \\
    --refl-factor 2.0 \\
    --dm-sign -1.0 \\
    --os-per-act 6 \\
    --sat-thresh 60000

# Pass 2: iterative in-place refinement (adaptive MTF-equalized re-acquisition + cumulative fusion)
cacao-dmpsf-calib \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --lambda 1.65 \\
    --out "{cal_dir}" \\
    --wait-ms 15.0 \\
    --n-discard 2 \\
    --n-avg 4 \\
    --refl-factor 2.0 \\
    --dm-sign -1.0 \\
    --os-per-act 6 \\
    --sat-thresh 60000 \\
    --refine
"""
    try:
        res = subprocess.run(
            ["bash", "-c", script],
            capture_output=True,
            text=True,
            check=False,
            timeout=240,
        )
        if res.returncode != 0:
            raise AssertionError(
                f"Live cacaosim calibration failed ({res.returncode}):\n"
                f"STDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
            )
    finally:
        shutil.rmtree(shm_dir, ignore_errors=True)

    meta = json.loads((cal_dir / "cal_meta.json").read_text())
    hist = (cal_dir / "refine_history.jsonl").read_text().strip().splitlines()

    # Exact analytical cacaosim ground truth:
    #   D_px = 0.75 * 128 = 96.0, act_span = 0.859375 * 128 = 110.0 across 11 intervals -> pitch = 10.0 px
    #   N_act_D = 96.0 / 10.0 = 9.6 -> plate scale s_M = 9.6 * 3.5 = 33.60 cam px / (cyc/act)
    #   rot = +-25 deg, refl_scale = 2.0 um OPD / cmd, if_coupling = 0.18
    #   shift_x = 4.0, shift_y = -3.0 WF px -> DM-frame shift rc = R(-25) * (-4, 3) / 10 = (-0.2358, +0.4410)
    s_M_true = 33.60
    rc_x_true = (-4.0 * math.cos(math.radians(25.0)) + 3.0 * math.sin(math.radians(25.0))) / 10.0
    rc_y_true = (4.0 * math.sin(math.radians(25.0)) + 3.0 * math.cos(math.radians(25.0))) / 10.0
    s_M_est = float(meta["plate_scale_px_per_cyc"])
    rot_abs = abs(float(meta["rot_deg"]))
    g_dc = float(meta["gamma_dc"])
    cx_est = float(meta["if_cx"])
    cy_est = float(meta["if_cy"])
    meta1 = json.loads((cal_dir / "history" / "pass_0001" / "cal_meta.json").read_text())

    assert meta["pass_id"] == 2
    assert len(hist) == 2
    assert (cal_dir / "history" / "pass_0001" / "cal_meta.json").exists()
    assert abs(float(meta["s0_x"]) - 40.0) < 0.05
    assert abs(float(meta["s0_y"]) - 40.0) < 0.05
    assert abs(s_M_est - s_M_true) / s_M_true < 0.015, f"plate scale est={s_M_est:.3f} vs true={s_M_true}"
    assert abs(rot_abs - 25.0) < 0.5, f"|rot_deg| est={rot_abs:.3f} vs true=25.0"
    assert abs(float(meta["rc_x"]) - rc_x_true) < 0.05, f"rc_x est={meta['rc_x']:.4f} vs {rc_x_true:.4f}"
    assert abs(float(meta["rc_y"]) - rc_y_true) < 0.05, f"rc_y est={meta['rc_y']:.4f} vs {rc_y_true:.4f}"
    assert abs(g_dc - 2.0) / 2.0 < 0.02, f"gamma_dc est={g_dc:.4f} vs true=2.0"
    assert abs(cx_est - 0.18) < 0.015, f"if_cx est={cx_est:.4f} vs true=0.18"
    assert abs(cy_est - 0.18) < 0.015, f"if_cy est={cy_est:.4f} vs true=0.18"
    assert float(meta["med_gain_err"]) < float(meta1["med_gain_err"])
    assert meta["nrmse"] < 0.045, f"live cacaosim NRMSE={meta['nrmse']:.4f}"

    # Verify per-actuator gain map homogeneity over illuminated interior
    g_map = fits.getdata(cal_dir / "act_gain.fits")[0]
    mask = fits.getdata(cal_dir / "act_mask.fits")
    valid = (mask & 0x02) != 0
    assert int(valid.sum()) >= 50
    g_std_rel = float(np.std(g_map[valid]) / np.mean(g_map[valid]))
    assert g_std_rel < 0.04, f"unexpected gain spread on uniform cacaosim DM: {g_std_rel:.4f}"


OSC_BENCH_TEMPLATE = """\
[bench]
name       = "dmpsf_phase2_osc_bench"
nwf        = 128
pup_diam   = 0.75
cobs       = 0.25
nspider    = 4
spider_w   = 0.015
spider_deg = 45.0
tel_diam_m = 8.0
star_mag   = 7.0
star_teff  = 5778.0
tput_tel   = 0.85
master_hz  = 4000.0
oversample = 1
in_wf      = "outarraypha"
in_pup     = "csim_pup"
out_beam   = "b_tel"
wf_unit    = 1
ref_lambda = 0.50
turb_gain  = 0.0

[dm.dm0]
in           = "b_tel"
out          = "b_corr"
in_cmd       = "dm00disp"
out_opd      = "csim_dm00_opd"
nact_x       = 12
nact_y       = 12
dm_diam      = 0.859375
if_coupling  = 0.18
refl_scale   = 2.0
rot_deg      = 15.0
tput         = 0.98
max_stroke   = 10.0
dac_bits     = 0
dyn_mode     = "osc"
f0_hz        = 1350.0
zeta         = 0.05
delay_us     = 250.0

[fpcam.sci]
in            = "b_corr"
out_cam       = "csim_fpcam"
out_long      = "csim_fplong"
ncam          = 80
prop_mode     = "mft"
lambda_um     = 1.65
bw_frac       = 0.10
nlambda       = 1
qe            = 0.85
pixscale_ld   = 3.5
use_beam_flux = 1
navg          = {navg}
ron_e         = 0.5
photon_noise  = 1
out_dtype     = "float32"
"""


PLATE_BENCH_TEMPLATE = """\
[bench]
name       = "dmpsf_phase2_plate_bench"
nwf        = 128
pup_diam   = 0.75
cobs       = 0.25
nspider    = 4
spider_w   = 0.015
spider_deg = 45.0
tel_diam_m = 8.0
star_mag   = 6.5
star_teff  = 5778.0
tput_tel   = 0.85
master_hz  = 6000.0
oversample = 1
in_wf      = "outarraypha"
in_pup     = "csim_pup"
out_beam   = "b_tel"
wf_unit    = 1
ref_lambda = 0.50
turb_gain  = 0.0

[dm.dm0]
in           = "b_tel"
out          = "b_corr"
in_cmd       = "dm00disp"
out_opd      = "csim_dm00_opd"
nact_x       = 16
nact_y       = 16
dm_diam      = 0.875
if_coupling  = 0.18
refl_scale   = 2.0
rot_deg      = 10.0
tput         = 0.98
max_stroke   = 10.0
dac_bits     = 0
dyn_mode     = "plate"
tau_us       = 1.0
f0_hz        = 750.0
act_pitch_mm = 1.5
wave_c       = 10.0
bend_beta    = 0.004
damp_g0      = 240.0
damp_g2      = 1.5
plate_drive  = "disp"
rim_bc       = "clamped"
delay_us     = 0.0

[fpcam.sci]
in            = "b_corr"
out_cam       = "csim_fpcam"
out_long      = "csim_fplong"
ncam          = 80
prop_mode     = "mft"
lambda_um     = 1.65
bw_frac       = 0.10
nlambda       = 1
qe            = 0.85
pixscale_ld   = 3.5
use_beam_flux = 1
navg          = 1
ron_e         = 0.5
photon_noise  = 1
out_dtype     = "float32"
"""


def test_phase2_live_cacaosim_oscillator_100hz_strob_and_preshaper(tmp_path: Path):
    """Live cacaosim 1.35 kHz oscillator sampled at 100 Hz (13.5x below resonance!):
    verifies coherent lock-in + Pass-2 zoom, long-exposure incoherent fallback, and preshaper."""
    cacao_work = Path("/home/guyon/src/cacao-work")
    if not (cacao_work / "env.sh").exists():
        pytest.skip("cacao-work/env.sh not present")

    shm_dir = Path(f"/dev/shm/cacao_dmpsf_p2osc_{os.getpid()}")
    csim_dir = tmp_path / "csim_osc"
    bench_cfg = tmp_path / "osc.bench"
    cal_dir = tmp_path / "cal_osc"
    vib_coh = tmp_path / "vib_coh"
    kern_out = tmp_path / "preshaper_osc.fits"
    bench_cfg.write_text(OSC_BENCH_TEMPLATE.format(navg=1), encoding="utf-8")

    shm_dir.mkdir(parents=True, exist_ok=True)
    (shm_dir / "proc").mkdir(parents=True, exist_ok=True)

    script = f"""
set -euo pipefail
source "{cacao_work}/env.sh"
export MILK_SHM_DIR="{shm_dir}"
export MILK_PROC_DIR="{shm_dir}/proc"
export CACAOSIM_WORKDIR="{csim_dir}"

cleanup() {{
    cacaosim-bench teardown --workdir "{csim_dir}" --no-view >/dev/null 2>&1 || true
    rm -f /tmp/dmpsf_live_ps_dir /tmp/dmpsf_live_ps_k.fits
}}
trap cleanup EXIT

cacaosim-bench deploy \\
    --workdir "{csim_dir}" \\
    --config "{bench_cfg}" \\
    --mode fused --no-view >/dev/null

milk-stream-wait -q -t 15 csim_fpcam:80x80 dm00disp:12x12 csim_dm00_opd:128x128

# Phase 1: settled optical calibration
cacao-dmpsf-calib \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --lambda 1.65 \\
    --out "{cal_dir}" \\
    --wait-ms 50.0 \\
    --n-discard 2 \\
    --n-avg 4 \\
    --os-per-act 5

# Phase 2B Pass 1: 100 Hz stroboscopic coherent lock-in (cam_sub=40 -> 100 Hz, texp=250 us)
cacao-dmpsf-vib \\
    --caldir "{cal_dir}" \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --trig csim_dm00_opd \\
    --out "{vib_coh}" \\
    --dm-hz 4000 \\
    --cam-sub 40 \\
    --fmin 400 \\
    --fmax 1850 \\
    --nfreq 14 \\
    --nwin 20 \\
    --settle-fr 4 \\
    --n-automodes 1 \\
    --amp 0.008

# Phase 2B Pass 2: coarse-to-fine resonance zoom refinement
cacao-dmpsf-vib \\
    --caldir "{cal_dir}" \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --trig csim_dm00_opd \\
    --out "{vib_coh}" \\
    --dm-hz 4000 \\
    --cam-sub 40 \\
    --fmin 400 \\
    --fmax 1850 \\
    --nfreq 12 \\
    --nwin 24 \\
    --settle-fr 4 \\
    --n-automodes 1 \\
    --amp 0.008 \\
    --refine

# Handoff exported resp3D.fits directly into cacao-fpsexec-cacaocc-compdmpreshaper
ln -snf "{vib_coh}" /tmp/dmpsf_live_ps_dir
cacao-fpsexec-cacaocc-compdmpreshaper --no-procinfo exec \\
    .resp3d=/tmp/dmpsf_live_ps_dir/resp3D.fits \\
    .inmodes=/tmp/dmpsf_live_ps_dir/inmodes.fits \\
    .outkernel=/tmp/dmpsf_live_ps_k.fits \\
    .mode=0 .n_taps=24 .tau_target_us=150 .texp_us=0 .deconv_exp=OFF
cp /tmp/dmpsf_live_ps_k.fits "{kern_out}"
"""
    try:
        res = subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=False, timeout=240)
        if res.returncode != 0:
            raise AssertionError(f"Live Phase-2 coherent test failed ({res.returncode}):\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
    finally:
        shutil.rmtree(shm_dir, ignore_errors=True)

    s_coh = json.loads((vib_coh / "vib_summary.json").read_text())
    assert s_coh["pass_id"] == 2
    assert (vib_coh / "history" / "pass_0001" / "vib_summary.json").exists()
    m0 = s_coh["modes"][0]
    assert m0["valid"] == 1
    assert abs(m0["f0_hz"] - 1350.0) / 1350.0 < 0.015, f"coh f0={m0['f0_hz']:.2f} vs 1350"
    assert abs(m0["zeta"] - 0.05) / 0.05 < 0.12, f"coh zeta={m0['zeta']:.4f} vs 0.05"
    assert m0["r2"] > 0.90
    assert kern_out.exists()

    # Now test long-exposure INCOHERENT speckle-excess fallback (navg=40 -> 100 Hz, texp=10,000 us = 13.5 cycles!)
    shm_inc = Path(f"/dev/shm/cacao_dmpsf_p2inc_{os.getpid()}")
    csim_inc = tmp_path / "csim_inc"
    bench_inc = tmp_path / "osc_inc.bench"
    vib_inc = tmp_path / "vib_inc"
    bench_inc.write_text(OSC_BENCH_TEMPLATE.format(navg=40), encoding="utf-8")
    shm_inc.mkdir(parents=True, exist_ok=True)
    (shm_inc / "proc").mkdir(parents=True, exist_ok=True)

    script_inc = f"""
set -euo pipefail
source "{cacao_work}/env.sh"
export MILK_SHM_DIR="{shm_inc}"
export MILK_PROC_DIR="{shm_inc}/proc"
export CACAOSIM_WORKDIR="{csim_inc}"
cleanup() {{ cacaosim-bench teardown --workdir "{csim_inc}" --no-view >/dev/null 2>&1 || true; }}
trap cleanup EXIT

cacaosim-bench deploy \\
    --workdir "{csim_inc}" \\
    --config "{bench_inc}" \\
    --mode fused --no-view >/dev/null

milk-stream-wait -q -t 15 csim_fpcam:80x80 dm00disp:12x12 csim_dm00_opd:128x128

# Reuse Phase-1 cal_dir; acquire long-exposure (10 ms shutter) incoherent speckle-excess sweep
# WITHOUT --trig (exercises free-running wall-clock pacer, startup jitter/atime probe, & settle-ms!)
cacao-dmpsf-vib \\
    --caldir "{cal_dir}" \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --out "{vib_inc}" \\
    --dm-hz 4000 \\
    --cam-sub 1 \\
    --fmin 600 \\
    --fmax 1850 \\
    --nfreq 16 \\
    --nwin 8 \\
    --settle-fr 1 \\
    --settle-ms 25.0 \\
    --n-automodes 1 \\
    --bias-mode 0 \\
    --amp 0.015
"""
    try:
        res_inc = subprocess.run(["bash", "-c", script_inc], capture_output=True, text=True, check=False, timeout=180)
        if res_inc.returncode != 0:
            raise AssertionError(f"Live Phase-2 incoherent test failed ({res_inc.returncode}):\nSTDOUT:\n{res_inc.stdout}\nSTDERR:\n{res_inc.stderr}")
    finally:
        shutil.rmtree(shm_inc, ignore_errors=True)

    sw_info = json.loads((vib_inc / "sweep_pass_0001" / "sweep_info.json").read_text())
    assert sw_info["lockstep"] == 0
    assert sw_info["settle_fr"] >= 2
    assert "jitter_us" in sw_info and sw_info["jitter_us"] >= 0.0
    assert "atime_mode" in sw_info
    s_inc = json.loads((vib_inc / "vib_summary.json").read_text())
    mi = s_inc["modes"][0]
    assert mi["valid"] == 1
    assert mi["used_incoherent"] == 1
    assert abs(mi["f0_hz"] - 1350.0) / 1350.0 < 0.02, f"inc f0={mi['f0_hz']:.2f} vs 1350"
    assert abs(mi["zeta"] - 0.05) / 0.05 < 0.25, f"inc zeta={mi['zeta']:.4f} vs 0.05"


def test_phase2_live_cacaosim_thin_plate_dispersion(tmp_path: Path):
    """Live cacaosim dyn_mode='plate' thin-plate PDE sampled at 100 Hz: recovers modal dispersion."""
    cacao_work = Path("/home/guyon/src/cacao-work")
    if not (cacao_work / "env.sh").exists():
        pytest.skip("cacao-work/env.sh not present")

    shm_dir = Path(f"/dev/shm/cacao_dmpsf_p2plt_{os.getpid()}")
    csim_dir = tmp_path / "csim_plt"
    bench_cfg = tmp_path / "plate.bench"
    cal_dir = tmp_path / "cal_plt"
    vib_dir = tmp_path / "vib_plt"
    bench_cfg.write_text(PLATE_BENCH_TEMPLATE, encoding="utf-8")

    shm_dir.mkdir(parents=True, exist_ok=True)
    (shm_dir / "proc").mkdir(parents=True, exist_ok=True)

    script = f"""
set -euo pipefail
source "{cacao_work}/env.sh"
export MILK_SHM_DIR="{shm_dir}"
export MILK_PROC_DIR="{shm_dir}/proc"
export CACAOSIM_WORKDIR="{csim_dir}"
cleanup() {{ cacaosim-bench teardown --workdir "{csim_dir}" --no-view >/dev/null 2>&1 || true; }}
trap cleanup EXIT

cacaosim-bench deploy \\
    --workdir "{csim_dir}" \\
    --config "{bench_cfg}" \\
    --mode fused --no-view >/dev/null

milk-stream-wait -q -t 15 csim_fpcam:80x80 dm00disp:16x16 csim_dm00_opd:128x128

# Phase 1 calibration (using biharmonic thin-plate IF model 2!)
cacao-dmpsf-calib \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --lambda 1.65 \\
    --out "{cal_dir}" \\
    --wait-ms 35.0 \\
    --n-discard 2 \\
    --n-avg 4 \\
    --if-model 2 \\
    --os-per-act 4

# Phase 2B: 4 spatial-frequency Fourier modes swept at 100 Hz (cam_sub=60, master=6 kHz -> texp=167 us)
cacao-dmpsf-vib \\
    --caldir "{cal_dir}" \\
    --dm dm00disp \\
    --psf csim_fpcam \\
    --trig csim_dm00_opd \\
    --out "{vib_dir}" \\
    --dm-hz 6000 \\
    --cam-sub 60 \\
    --fmin 600 \\
    --fmax 2600 \\
    --nfreq 18 \\
    --nwin 20 \\
    --settle-fr 3 \\
    --n-automodes 4 \\
    --act-pitch-mm 1.5 \\
    --amp 0.015
"""
    try:
        res = subprocess.run(["bash", "-c", script], capture_output=True, text=True, check=False, timeout=240)
        if res.returncode != 0:
            raise AssertionError(f"Live Phase-2 plate test failed ({res.returncode}):\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
    finally:
        shutil.rmtree(shm_dir, ignore_errors=True)

    s = json.loads((vib_dir / "vib_summary.json").read_text())
    f0s = [m["f0_hz"] for m in s["modes"] if m["valid"] == 1]
    assert len(f0s) == 4
    # Dispersion must be strictly increasing with spatial frequency (k_lap)!
    assert f0s[0] < f0s[1] < f0s[2] < f0s[3], f"non-monotonic plate dispersion f0s={f0s}"
    disp = s["plate_dispersion"]
    assert disp["valid"] == 1
    assert 550.0 < disp["f0_hz"] < 950.0, f"plate f0={disp['f0_hz']:.1f} vs 750"
    assert disp["wave_c_ms"] > 5.0, f"plate wave_c={disp['wave_c_ms']:.2f} vs 10.0"
    assert disp["r2_w2"] > 0.90, f"plate r2_w2={disp['r2_w2']:.4f}"

