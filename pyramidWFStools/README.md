# Module: pyramidWFStools

Pyramid wavefront sensor calibration, nonlinear Fourier-optics wavefront reconstruction
(Cal-FFT-GN), packed-zone flux budgeting, edge-based 4-pupil alignment tracking, and
live/offline telemetry tools for `cacao`.

## Architecture (C Compute Units + `@calc` / Bash Outer Shell)

| Layer | File(s) | Purpose |
| :--- | :--- | :--- |
| Pure-C telemetry core | `pyrwfs_tlm_core.h` | Zero-milk-dependency single-pass packed-zone flux budget, single-frame & temporal-variance 4-pupil geometry detector (`pyrwfs_detect_pupils_cube`), soft-Sobel 6-DOF pupil registration, bilinear 4-pupil gather (`Isum`, `Sx`, `Sy`), scintillation, curl/div, LWE |
| Pure-C FFT-GN solver core | `pywfs_fft_core.h`, `pywfs_fft_avx512.h`, `pywfs_fft_fisher.h` | Allocation-free multi-threaded C11 Cal-FFT-GN solver: 16-lane AVX-512 3-stage Stockham 2D FFTs (`N in {48, 60, 64, 80, 96, 120, 128, 160}`) with automatic portable `FFTW3F` fallback for any other even `N` or non-AVX-512 CPUs; spider-aware Laplacian; exact Poisson-RON Fisher weighting; joint incoherent halo tracking; Cold TURBO + PSOL/EOF Hot-Start RTI + `chi2` rescue; unregularized modal Fisher diagonal + async live nonlinear Fisher block engine (`wfsFishDiag`, `wfsFishBlk`) |
| C FPS unit (calibration) | `pyWFSfftcal.c` (`cacao-fpsexec-pywfsfftcal`) | Instrument-independent C11/LAPACKE/FFTW3 calibration compute unit that processes standard CACAO calibration artifacts (`wfsref`, `CMmodesDM`, optional `pup`/`nomgeom`/`wfsmask`/`CMmodesWFS`) into the external FITS calibration directory (`outcaldir`) |
| C FPS unit (real-time recon) | `pyWFSfft.c` (`cacao-fpsexec-pywfsfft`) | Drop-in real-time nonlinear Fourier-optics replacement for `wfs2cmodeval-<N>`: reads dark-sub `aol<N>_imWFS0` and external `caldir`, publishes `aol<N>_modevalWFS` (+ optional 2D `outphi`) |
| C FPS unit (telemetry) | `pyWFStlm.c` (`cacao-fpsexec-pyrwfstlm`) | Live 2D stream & offline 3D cube telemetry engine publishing `<p>_tlm`, `<p>_pupgeom`, `<p>_pupdof`, and registered 2D maps |
| C FPS unit (grid fit) | `pyWFSgridmatch.c` (`cacao-fpsexec-pywfsgridmatch`) | Exact weighted linear least-squares 4-pupil + DM affine grid fitter on `zrespM` |
| Tier 2 `@calc` ext | `calc/pyrwfs_calc_ext.c` (`lib/milk/calc.d/libcacaopyrwfs_calc.so`) | Auto-loaded `@calc` ops: `pyrwfs_detect`, `pyrwfs_pupreg`, `pyrwfs_extract4`, `pyrwfs_metrics` |
| Tier 0 `.calc` units | `units/pyrwfs_pupsteer.calc`, `units/pyrwfs_vibmon.calc` | Live-tunable JIT slow pupil-steering offload & `hist()`/`fft()` vibration/modulator-beat monitor |
| Bash / CLI | `commands.d/pyrwfs.bash`, `scripts/cacao-pyrwfs-*` | `@calc` mask generator (`pyrwfs.mkzones`), geometry calibration (`pyrwfs.calib`), Cal-FFT-GN calibration & runtime (`pyrwfs.fftcal`, `pyrwfs.fft_start`/`fft_stop`/`fft_status`), telemetry management, `mlt.windlayers` bridge (`pyrwfs.windattach`), offline cube inspector (`pyrwfs.inspect`) |

## Generic Cal-FFT-GN Acquisition, Calibration & Runtime Workflow

All instrument- and pupil-specific calibration data lives strictly outside the C source code
inside a self-contained FITS calibration directory (`caldir`). Any Pyramid WFS system follows
the same 4-stage CACAO pipeline:

1. **Acquire standard WFS/DM calibration data** (existing CACAO C FPS compute units):
   - Dark + flat-WF reference (`wfsref`) and linear response matrix (`zrespM` / `RMmodesWFS`) via
     `cacao-fpsexec-cacaoac-acqWFSlincal` or `cacao-fpsexec-cacaoac-measlinresp`
   - Optional 4-pupil & DM affine geometry (`nomgeom`) via `cacao-fpsexec-pywfsgridmatch`
   - Control masks & modal basis (`wfsmask`, `dmmask`, `CMmodesDM`, `CMmodesWFS`) via
     `cacao-fpsexec-cacaocc-compmaskwfsdm` and `cacao-fpsexec-cacaocc-compctrlmodes`
2. **Process into a Cal-FFT-GN calibration bundle** (`cacao-fpsexec-pywfsfftcal` / `pyrwfs.fftcal`):
   ```bash
   cacao-pyrwfs-fftcal .wfsref=../conf/wfsref.fits .dmmodes=../conf/CMmodesDM.fits \
       .outcaldir=../conf/pywfsfft .lambda_um=0.80 .dm_diam=0.95 .if_coupling=0.15 \
       .wfsmask=../conf/wfsmask.fits .cmwfs=../conf/CMmodesWFS.fits
   ```
   - Omit `.inpup` on hardware without a separate pupil camera: `pyWFSfftcal` auto-detects the
     4 sub-pupils (from `.innomgeom` or `pyrwfs_detect_pupils()`) and reconstructs the entrance
     pupil amplitude directly from the 4-pupil sum of `wfsref`.
   - Spider segmentation is completely generic via 4-neighbor BFS connected components (1 to 7
     arbitrary islands, with coarse-level 2x2 majority inheritance); set `.plate_k2` / `.plate_k4`
     for continuous-facesheet DMs or leave `0` for MEMS/Gaussian DMs.
3. **External Calibration Directory Contract (`caldir/`)**:
   - Fine level (`N x N` WFS, `N/2 x N/2` pupil): `pup_amp_f.fits`, `pup_mask_f.fits`
     (`uint8`: bit0=active, bit1=interior, bits2..4=island ID `0..7`), `mfoc_re_f.fits`,
     `mfoc_im_f.fits`, `pg_f.fits`, `i_inc_f.fits`.
   - Optional coarse 2x2 level (`N/2 x N/2`, generated whenever `N % 4 == 0`):
     `pup_amp_c.fits`, `pup_mask_c.fits`, `mfoc_re_c.fits`, `mfoc_im_c.fits`, `pg_c.fits`,
     `i_inc_c.fits`.
   - Modal operators: `p2m.fits` (`[n_mode, n_pup_f]` phase-to-DM-mode projector),
     `m2p.fits` (`[n_mode, n_pup_f]` DM-mode-to-phase synthesis basis), `mode_fish_m.fits`
     (`[n_mode]` unit-flux output-DM Fisher diagonal), `mode_fish_blk.fits`
     (`[n_fish_blk, n_fish_blk]` unit-flux leading output-DM Fisher block), plus `cal_meta.json`.
4. **Run real-time reconstruction** (`cacao-fpsexec-pywfsfft` / `pyrwfs.fft_start`):
   ```bash
   cacao-pyrwfs-fft .loop=1 .caldir=../conf/pywfsfft .nthreads=4 .hotstart_mode=2
   ```

## Packed Zone-Label Encoding (`uint8_t`, `pyWFStlm`)

- Low nibble (`val & 0x0F`, mutually exclusive): `1..4` = pupils (BL, TL, BR, TR), `5` = central apex diamond, `6` = horizontal inter-pupil bridges, `7` = vertical inter-pupil bridges, `8` = outer diffraction halo + obscuration shadows, `9` = far-corner background.
- High nibble (`val & 0xF0`, overlay flags on pupil pixels): `16` = eroded inner pupil, `32` = spider-flanking band (LWE/petaling), `64` = inner diffraction rim.

## Telemetry Vector Columns (`<prefix>_tlm`, 29 float32 values)

`[0] ts`, `[1] ftot`, `[2] bg_mean`, `[3] bg_std`, `[4] sat_hi_frac`, `[5] sat_dark_frac`,
`[6] f_pup`, `[7] f_diam`, `[8] f_bH`, `[9] f_bV`, `[10] f_out`, `[11] df_pup`, `[12] aniso`,
`[13] nl_ratio`, `[14] qx_mean`, `[15] qy_mean`, `[16] qx_rms`, `[17] qy_rms`, `[18] qdiag`,
`[19] scint_idx`, `[20] curl_ratio`, `[21] lwe_metric`, `[22] pup_dx`, `[23] pup_dy`,
`[24] pup_ds`, `[25] pup_dast`, `[26] pup_rot [mrad]`, `[27] pup_corr`, `[28] flux_ok`.
