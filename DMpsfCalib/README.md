# DMpsfCalib — DM Calibration & Stroboscopic Vibration Mapping from Focal-Plane PSF Telemetry

`DMpsfCalib` is a standalone, self-contained C/FPS module inside `cacao` (`cacaodmpsf`) that jointly calibrates a deformable mirror (DM) from synchronized DM command and linear focal-plane PSF telemetry:

- **Phase 1 (Quasi-Static Joint Calibration):** Slowly steps through DM calibration patterns with a user-selectable settling wait time (`.wait_ms`), assuming a linear (non-saturated) camera response anchored to the user-specified effective wavelength (`.lambda_um`). Simultaneously calibrates DM-to-focal-plane 2D affine geometry, oversampled entrance pupil amplitude and static NCPA, DM influence function, global optical/mechanical stroke gain, optional quadratic nonlinearity, and 2D per-actuator gain maps with Cramér–Rao uncertainties and dead/weak actuator flags. Supports **multi-pass iterative refinement** (`--refine` / `.incaldir`).
- **Phase 2 (Stroboscopic DM Vibration Mapping):** Uses the Phase-1 calibrated optical model to map high-frequency DM resonances and thin-plate dispersion far above the camera Nyquist rate ($f_{\text{vib}} \gg f_{\text{cam}}/2$), supporting both **Mode 2A** (sub-frame step responses reusing `cacao-fpsexec-cacaoac-measdynresp`) and **Mode 2B** (beat-frequency harmonic lock-in with automatic long-exposure incoherent speckle-excess fallback and coarse-to-fine resonance zoom), exporting CACAO-compatible `resp3D.fits` directly consumable by `cacao-fpsexec-cacaocc-compdmpreshaper`.

---

## Executables & Shell Commands

| Tool / Command | Role |
| :--- | :--- |
| `cacao-fpsexec-dmpsfacq` / `dmpsf.acq` | Phase-1 slow settled synchronized DM + PSF probe acquirer (supports `.wait_ms`, `.incaldir` adaptive MTF-equalized refinement, `.flatten_ncpa`, `.target_err`) |
| `cacao-fpsexec-dmpsfcal` / `dmpsf.cal` | Phase-1 joint oversampled-MFT L-BFGS calibration solver + 16-color Gauss-Newton Fisher Cramér–Rao error bars + atomic bundle archival |
| `cacao-fpsexec-dmpsfstrobharm` / `dmpsf.vib_harm` | Phase-2B beat-frequency stroboscopic harmonic lock-in sweeper (lockstep `.trigstream` or wall-clock pacer, automatic long-exposure speckle excess, `.invibdir` resonance zoom) |
| `cacao-fpsexec-dmpsfvibfit` / `dmpsf.vib_fit` | Unified Phase-2 optical-adjoint vibration & thin-plate dispersion fitter (Mode 2A `resp3D_psf.fits` and/or Mode 2B sweeps) + CACAO `resp3D.fits` export |
| `dmpsf.vib_step` | Phase-2A wrapper that delegates sub-frame stroboscopic step acquisition to existing `cacao-fpsexec-cacaoac-measdynresp` and feeds `dmpsfvibfit` |
| `cacao-dmpsf-calib` | Turnkey Phase-1 CLI (cold start, `--refine` in-place iterative refinement, `--solve-only`) |
| `cacao-dmpsf-vib` | Turnkey Phase-2 CLI (`--mode harm\|step`, `--refine` coarse-to-fine resonance zoom) |
| `dmpsf.inspect` | Inspect a calibration bundle (`cal_meta.json` and `refine_history.jsonl`) |

---

## Architecture & Physics Summary

1. **Oversampled Internal Wavefront Grid (`os_per_act` px/actuator):**
   - Represents entrance pupil amplitude $A(\mathbf{r})$ and static NCPA $\text{OPD}_0(\mathbf{r})$ on an oversampled pupil grid (`os_per_act` auto $\ge 4$ with automatic Nyquist detector FOV guard, or fixed `.n_wf`).
   - Renders DM surface OPD through a 6×6 gather stencil supporting four unit-integral-normalized influence-function models (`.if_model`):
     - `0`: Anisotropic Gaussian $(\sigma_x, \sigma_y, \theta)$
     - `1`: Super-Gaussian $(\sigma_x, \sigma_y, \theta, \beta)$
     - `2`: Biharmonic thin-plate $(k_2, k_4, \sigma_g)$
     - `3`: 25×25 non-parametric cubic B-spline
   - Propagates via separable affine Matrix-DFT (`cblas_zgemm`) with polychromatic bandpass integration (`.bw_frac`) and exact reverse-mode adjoint.
2. **Staged Phase-1 Solver (`dmpsfcal`):**
   - **Stages 0–2 (Analytic Bootstrap):** Automatic constant camera-pedestal estimation (handles un-dark-subtracted cameras cleanly), auto-classification for untagged external cubes, centrosymmetric conjugate speckle pairing, Huber IRLS affine $\mathbf{M}$, tip-tilt sign break + $\hat{\gamma}_{\text{TT}}$, defocus-centroid analytic DM-to-pupil shift $\mathbf{r}_c$, and aperture-photometry $J_1$ Newton MTF fit.
   - **Stages 3–4 (Joint L-BFGS):** Curvature-balanced L-BFGS with exact 2×2 VarPro `(flux, background)` projection, empirical-Bayes Poisson/RON pixel weights, Huber TV + `[0, 1.25]` box + CoM gauge pinning on `pup_amp`, and analytical `opd0` tip-tilt $\to \mathbf{s}_0$ gauge projection.
   - **Stage 5 (Uncertainties & Refinement):** 16-color deterministic tangent-adjoint Gauss-Newton Fisher diagonal yields physical 1-$\sigma$ Cramér–Rao error bars (`act_gain_err.fits`, `M_err`, `s0_err`) and dead/weak/anomalous actuator bitmasks (`act_mask.fits`). Re-running with `--refine` (`.incaldir == .outcaldir`) archives prior passes to `history/pass_NNNN/`, appends to `refine_history.jsonl`, and supports both cumulative multi-session fusion (`.refine_mode=0`) and Fisher-prior Bayesian warm-start (`.refine_mode=1`).
3. **Phase-2 Stroboscopic Vibration Mapping (`dmpsfstrobharm` + `dmpsfvibfit`):**
   - **Framerate & timing adaptation:** Auto-measures $f_{\text{cam}}$ and arrival timestamp RMS jitter $\sigma_t$ at startup (preferring `ImageStreamIO` `md->atime` acquisition timestamps when active and lower-jitter, with automatic `CLOCK_REALTIME`/`CLOCK_MONOTONIC` alignment), scales transient settling frames physically via `.settle_ms` (`max(settle_fr, ceil(settle_ms * cam_hz))`), and supports auto window sizing (`.nwin_fr=0`).
   - Auto-snaps drive frequencies so the aliased beat frequency $f_{\text{beat}} = \operatorname{wrap}(f_{\text{drive}}, f_{\text{cam}})$ avoids DC and camera Nyquist with integer beat cycles per window.
   - Streaming 3×3 exact least-squares lock-in demodulation extracts complex $(Z_{\text{re}}, Z_{\text{im}})$ alongside static-subtracted mean excess $\Delta\bar{I}_{\text{inc}}$.
   - Automatically switches to nonlinear phase-averaged **incoherent speckle-excess inversion** whenever $T_{\text{exp}} f_{\text{drive}} \ge 0.45$ **or** measured phase jitter $2\pi f_{\text{drive}} \sigma_t > \text{.max\_jitter\_rad}$ (no shutter-speed or hardware-synchronization requirement).
   - Fits exposure-convolved damped harmonic oscillators $(f_0, \zeta, Q, \tau_0)$ without sinc-null division, identifies thin-plate PDE dispersion $(f_0, c_m, \beta, \gamma_0, \gamma_2)$ matching `cacaosim.dmsim`, and exports CACAO-compatible `resp3D.fits` + `inmodes.fits` for `cacao-fpsexec-cacaocc-compdmpreshaper`.

---

## Quick Usage Examples

### Phase 1: Quasi-Static Calibration & Iterative Refinement
```bash
# Pass 1: cold start with 50 ms DM settling wait at 1.65 um
cacao-dmpsf-calib \
    --dm dm00disp \
    --psf csim_fpcam \
    --lambda 1.65 \
    --wait-ms 50 \
    --out ./dmpsf_cal

# Pass 2: adaptive MTF-equalized in-place refinement (cumulative multi-session fusion)
cacao-dmpsf-calib \
    --dm dm00disp \
    --psf csim_fpcam \
    --lambda 1.65 \
    --wait-ms 50 \
    --out ./dmpsf_cal \
    --refine

# Offline solve from existing synchronized telemetry directory
cacao-dmpsf-calib --solve-only ./my_tlm --lambda 1.65 --out ./dmpsf_cal
```

### Phase 2: Stroboscopic Vibration Mapping & Pre-Shaper Handoff
```bash
# Mode 2B Pass 1: harmonic beat-frequency sweep (e.g. 100 Hz camera mapping 1.35 kHz resonance)
cacao-dmpsf-vib \
    --caldir ./dmpsf_cal \
    --dm dm00disp \
    --psf csim_fpcam \
    --dm-hz 4000 \
    --fmin 300 --fmax 2000 --nfreq 20 \
    --out ./dmpsf_vib

# Mode 2B Pass 2: coarse-to-fine resonance zoom refinement
cacao-dmpsf-vib \
    --caldir ./dmpsf_cal \
    --dm dm00disp \
    --psf csim_fpcam \
    --dm-hz 4000 \
    --fmin 300 --fmax 2000 --nfreq 16 \
    --out ./dmpsf_vib \
    --refine

# Mode 2A: sub-frame stroboscopic step response reusing cacaoac-measdynresp
cacao-dmpsf-vib \
    --mode step \
    --caldir ./dmpsf_cal \
    --dm dm00disp \
    --psf csim_fpcam \
    --inmodes ./modes.fits \
    --out ./dmpsf_vib_step

# Synthesize a DM pre-shaper kernel directly from the exported resp3D.fits
cacao-fpsexec-cacaocc-compdmpreshaper --no-procinfo exec \
    .resp3d=./dmpsf_vib/resp3D.fits \
    .inmodes=./dmpsf_vib/inmodes.fits \
    .outkernel=./dm_preshaper.fits \
    .mode=0 .n_taps=24 .tau_target_us=150
```

---

## Output Bundle Layout

### Phase 1 (`dmpsf_cal/`)
- `cal_meta.json` — Geometry ($\mathbf{s}_0, \mathbf{M}, \mathbf{r}_c$, plate scale, rotation, parity), IF parameters, $\gamma_{\text{DC}}$, $\gamma_{\text{peak}}$, Cramér–Rao errors, NRMSE, linked `tlm_dirs`
- `refine_history.jsonl` + `history/pass_NNNN/` — Pass-by-pass refinement log and archived snapshots
- `dm_geom.fits` (`[4, 4]` float64) — Affine matrix, center, shift, plate scale, rotation, parity
- `if_kernel.fits` (`[K_if, K_if]` float32) — Oversampled POU-normalized 2D influence kernel
- `act_gain.fits` (`[dmx, dmy, 2]` float32) — Slice 0: optical OPD gain `[um/cmd]`; Slice 1: mechanical stroke `[um/cmd]`
- `act_gain_err.fits` (`[dmx, dmy]` float32) — 1-$\sigma$ Cramér–Rao uncertainty `[um/cmd]`
- `act_mask.fits` (`[dmx, dmy]` uint8) — Bitmask (`0x01` illuminated, `0x02` valid, `0x04` dead/stuck, `0x08` weak/anomalous)
- `pup_amp.fits`, `ncpa_opd.fits` (`[N_p, N_p]` float32) — Oversampled pupil amplitude and static NCPA `[um OPD]`

### Phase 2 (`dmpsf_vib/`)
- `vib_summary.json` (+ `history/pass_NNNN/`) — Per-mode resonance catalog (`f0_hz`, `zeta`, `q_factor`, `peak_db`, `tau_us`, `r2`), thin-plate dispersion parameters (`f0_hz`, `wave_c_ms`, `bend_beta_m2s`, `damp_g0`, `damp_g2`), linked `sweep_dirs`
- `vib_H_re.fits`, `vib_H_im.fits` (`[dmx, dmy, N_pts]` float32) — 2D complex mechanical transfer function
- `vib_H_modal.fits` (`[6, N_pts]` float64) — Tabulated modal transfer function points
- `vib_modes.fits` (`[dmx, dmy, N_res]` float32) — Extracted 2D spatial eigenmodes
- `resp3D.fits` (`[dmx*dmy, N_in, N_t]` float32) + `inmodes.fits` (`[dmx, dmy, N_in]` float32) — CACAO-compatible 3D step response cube ready for `cacao-fpsexec-cacaocc-compdmpreshaper`

---

## Tests

```bash
source /home/guyon/src/cacao-work/env.sh
pytest -v cacao/DMpsfCalib/tests/
```

- `tests/test_dmpsf_core.py` — Finite-difference verification of exact reverse-mode MFT adjoint gradients across all 4 IF models + polychromatic bandpass + speckle/tip-tilt optical physics
- `tests/test_dmpsf_phase1.py` — Synthetic ground-truth recovery (tagged & untagged cubes) + 2-pass cumulative and Fisher-prior refinement
- `tests/test_dmpsf_strob.py` — Beat snapping, coherent/incoherent/hybrid/step oscillator fits, thin-plate NNLS dispersion, `dmpsfvibfit` Mode 2A & 2B + `compdmpreshaper` handoff
- `tests/test_dmpsf_cacaosim.py` — Isolated-SHM live `cacaosim` bench tests (Phase-1 RC DM + 2-pass refinement, Phase-2 1.35 kHz oscillator sampled at 100 Hz coherent + long-exposure incoherent + `compdmpreshaper`, Phase-2 thin-plate dispersion)
