# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# modalbudget.bash - Real-time per-mode AO residual variance breakdown & FITS replay
# Loaded automatically from $MILK_INSTALLDIR/share/milk/commands.d/modalbudget.bash

declare -gi __MBUDGET_SEQ=0

# Symlink paths > 54 chars into /tmp so FPS string fields (64-byte limit) never truncate.
__mbudget_short_path() {
    local -n __sp_out="$1"
    local __sp_raw="$2"
    if [[ -z "${__sp_raw}" || "${__sp_raw}" == "none" ]]; then
        __sp_out="${__sp_raw}"
        return 0
    fi
    if (( ${#__sp_raw} <= 54 )); then
        __sp_out="${__sp_raw}"
        return 0
    fi
    local __abs __lnk
    __abs="$(realpath -m "${__sp_raw}")" || return 1
    __lnk="/tmp/mbdg_${BASHPID}_$((++__MBUDGET_SEQ))"
    ln -snf "${__abs}" "${__lnk}" || return 1
    __sp_out="${__lnk}"
}

# Start live asynchronous per-mode residual variance breakdown monitor (cacao-fpsexec-modalbudget).
# Publishes 2D SHM table aol<loop>_modal_varbudget [NBmode x 14] in physical nm^2 OPD,
# FPS scalar totals (.out.*), and an optional live-appended CSV time trace (.outcsv).
modalbudget.start() {
    @args 'loop:int=0:AO loop index' \
          'fs_hz:float=1000.0:loop frame rate [Hz]' \
          'latency_fr:float=2.5:total loop latency [frames]' \
          'inol:str=:input PSOL double buffer (default aol<loop>_modevalOL_buff)' \
          'inwfs:str=:input WFS double buffer (default auto aol<loop>_modevalWFS_buff)' \
          'inpfres:str=:input PF residual double buffer (default auto aol<loop>_modevalPFres_buff)' \
          'inprobe:str=none:optional exogenous probe double buffer' \
          'wfsfact:float=1.0:mfilt WFS-to-OL scalar factor' \
          'dm_diam:float=0.9375:DM active diameter in pupil units' \
          'if_coupling:float=0.15:DM Gaussian IF coupling' \
          'scale_unit_nm:float=1.0:fallback nm OPD per mode unit when CMmodesDM absent' \
          'inpup:str=:optional pupil mask FITS for exact 4x4 Gaussian DM stencil scaling' \
          'inwfsref:str=:optional WFS ref FITS to auto-compute n_det_lit' \
          'inwfsmask:str=:optional WFS pixel mask FITS for n_det_lit' \
          'kernel:str=:optional dynpsol FIR plant kernel FITS' \
          'inwfsflux:str=none:optional live WFS flux [e-/fr] SHM stream' \
          'pf_mode:int=1:PF law (1=parallel residual-integrator, 0=legacy convex)' \
          'pf_order:int=24:EOF lookback order P' \
          'pf_trans:bool=1:translation [Self,Dx,Dy] EOF layout' \
          'tau_fast:float=1.5:high-SNR EWMA memory [s]' \
          'tau_faint:float=3.0:low-SNR EWMA memory [s]' \
          'eta_phot:float=-1.0:direct photon noise frac [0..1] (<=0: auto from flux/ron)' \
          'flux_ph:float=0.0:WFS total flux [e-/frame] for photon/RON split' \
          'ron_e:float=0.0:WFS readout noise [e- RMS]' \
          'n_det_lit:float=1.0:effective lit detector pixels' \
          'vib_thr:float=4.5:narrowband vibration peak ratio threshold' \
          'vib_mode_max:int=64:max mode index scanned for vibrations (0=all)' \
          'outcsv:str=:optional live-appended CSV time-trace output path' \
          'nthreads:int=0:OpenMP worker threads (0=auto, capped at 4)' \
          'fpsname:str=:FPS unit name (default modalbudget-<loop>)' -- "$@"

    local _fps="${fpsname:-modalbudget-${loop}}"
    local _ol="${inol:-aol${loop}_modevalOL_buff}"
    local _pft_s="OFF"
    (( pf_trans )) && _pft_s="ON"

    local _sp_pup="" _sp_ref="" _sp_msk="" _sp_krn="" _sp_csv=""
    if [[ -n "${inpup}" ]]; then
        __mbudget_short_path _sp_pup "${inpup}" || return 1
    fi
    if [[ -n "${inwfsref}" ]]; then
        __mbudget_short_path _sp_ref "${inwfsref}" || return 1
    fi
    if [[ -n "${inwfsmask}" ]]; then
        __mbudget_short_path _sp_msk "${inwfsmask}" || return 1
    fi
    if [[ -n "${kernel}" ]]; then
        __mbudget_short_path _sp_krn "${kernel}" || return 1
    fi
    if [[ -n "${outcsv}" ]]; then
        mkdir -p "$(dirname "${outcsv}")" || return 1
        __mbudget_short_path _sp_csv "${outcsv}" || return 1
    fi

    local -a _args=(
        ".AOloopindex=${loop}"
        ".inol=${_ol}"
        ".inprobe=${inprobe}"
        ".inwfsflux=${inwfsflux}"
        ".fs_hz=${fs_hz}"
        ".latency_fr=${latency_fr}"
        ".wfsfact=${wfsfact}"
        ".dm_diam=${dm_diam}"
        ".if_coupling=${if_coupling}"
        ".scale_unit_nm=${scale_unit_nm}"
        ".pf_mode=${pf_mode}"
        ".pf_order=${pf_order}"
        ".pf_trans=${_pft_s}"
        ".tau_fast=${tau_fast}"
        ".tau_faint=${tau_faint}"
        ".eta_phot=${eta_phot}"
        ".flux_ph=${flux_ph}"
        ".ron_e=${ron_e}"
        ".n_det_lit=${n_det_lit}"
        ".vib_ratio_thr=${vib_thr}"
        ".vib_mode_max=${vib_mode_max}"
        ".n_threads=${nthreads}"
    )
    [[ -n "${inwfs}" ]]   && _args+=(".inwfs=${inwfs}")
    [[ -n "${inpfres}" ]] && _args+=(".inpfres=${inpfres}")
    [[ -n "${_sp_pup}" ]] && _args+=(".inpup=${_sp_pup}")
    [[ -n "${_sp_ref}" ]] && _args+=(".inwfsref=${_sp_ref}")
    [[ -n "${_sp_msk}" ]] && _args+=(".inwfsmask=${_sp_msk}")
    [[ -n "${_sp_krn}" ]] && _args+=(".kernel=${_sp_krn}")
    [[ -n "${_sp_csv}" ]] && _args+=(".outcsv=${_sp_csv}")

    cacao-fpsexec-modalbudget -n "${_fps}" -loops fpsinit "${_args[@]}" || return 1
    milk-fps-set -q "${_fps}.procinfo.triggermode=3" "${_fps}.procinfo.triggersname=${_ol}" || return 1
    cacao-fpsexec-modalbudget -n "${_fps}" runstart || return 1
    declare -F __fpspipe_track_unit >/dev/null 2>&1 && __fpspipe_track_unit "${_fps}"
    declare -F __fpspipe_track_stream >/dev/null 2>&1 && __fpspipe_track_stream "aol${loop}_modal_varbudget"
    printf 'modalbudget.start: running %s on %s -> aol%d_modal_varbudget (fs=%.0f Hz, lat=%.2f fr)\n' \
        "${_fps}" "${_ol}" "${loop}" "${fs_hz}" "${latency_fr}"
}

# Stop a running modalbudget FPS monitor.
modalbudget.stop() {
    @args 'loop:int=0:AO loop index' \
          'fpsname:str=:FPS unit name (default modalbudget-<loop>)' -- "$@"

    local _fps="${fpsname:-modalbudget-${loop}}"
    cacao-fpsexec-modalbudget -n "${_fps}" runstop || return 1
}

# Print formatted live modal residual variance breakdown from a running modalbudget FPS unit.
modalbudget.status() {
    @args 'loop:int=0:AO loop index' \
          'fpsname:str=:FPS unit name (default modalbudget-<loop>)' -- "$@"

    local _fps="${fpsname:-modalbudget-${loop}}"
    local _n _m _tot _ph _rn _lg _dc _vb _pr _ov _xe _nf _cl _ef _rh _et _ms
    @calc -v _n,_m,_tot,_ph,_rn,_lg,_dc,_vb,_pr,_ov,_xe,_nf,_cl,_ef,_rh,_et,_ms "
        f.${_fps}.out.n_updates; f.${_fps}.out.n_modes;
        f.${_fps}.out.tot_sky_nm; f.${_fps}.out.phot_nm; f.${_fps}.out.ron_nm;
        f.${_fps}.out.lag_pred_nm; f.${_fps}.out.dc_leak_nm; f.${_fps}.out.vib_nm;
        f.${_fps}.out.probe_nm; f.${_fps}.out.overshoot_nm; f.${_fps}.out.noise_xeof_nm;
        f.${_fps}.out.nopf_tot_nm; f.${_fps}.out.closure_ratio; f.${_fps}.out.emp_vs_fisher;
        f.${_fps}.out.wfs_rho_d; f.${_fps}.out.eta_phot; f.${_fps}.out.solve_ms
    " || return 1
    printf '[%s] upd=%s M=%s | Tot=%.2f nm [Phot=%.2f RON=%.2f Lag=%.2f DC=%.2f Vib=%.2f Prb=%.2f]\n' \
        "${_fps}" "${_n}" "${_m}" "${_tot}" "${_ph}" "${_rn}" "${_lg}" "${_dc}" "${_vb}" "${_pr}"
    printf '  Diag: Ovsh=%.2f xEOF=%.2f NoPF=%.2f | Clos=%.4f Emp/Fish=%.3f rho(d)=%+.4f eta=%.3f | %.2f ms/sl\n' \
        "${_ov}" "${_xe}" "${_nf}" "${_cl}" "${_ef}" "${_rh}" "${_et}" "${_ms}"
}

# Run fast standalone C batch replay on a saved CACAO / cacaosim telemetry directory.
modalbudget.replay() {
    @args 'rundir:str:saved simulation/telemetry directory' \
          'stage:int=1:stage / loop index inside rundir' \
          'outcsv:str=:optional output CSV time-trace path' \
          'outfits:str=:optional output steady-state per-mode [NBmode x 14] FITS path' \
          'outwf:str=:optional output [NBmode x Nslices x 4] waterfall FITS path' \
          'tau_fast:float=1.5:high-SNR EWMA memory [s]' \
          'tau_faint:float=3.0:low-SNR EWMA memory [s]' \
          't_ss:float=3.0:steady-state summary start time [s]' \
          'threads:int=0:OpenMP worker threads (0=auto)' -- "$@"

    local -a _cmd=(
        cacao-modalbudget-replay
        --rundir "${rundir}"
        --stage "${stage}"
        --tau-fast "${tau_fast}"
        --tau-faint "${tau_faint}"
        --t-ss "${t_ss}"
    )
    [[ -n "${outcsv}" ]]    && _cmd+=(--outcsv "${outcsv}")
    [[ -n "${outfits}" ]]   && _cmd+=(--outfits "${outfits}")
    [[ -n "${outwf}" ]]     && _cmd+=(--outwf "${outwf}")
    (( threads > 0 ))       && _cmd+=(--threads "${threads}")
    "${_cmd[@]}"
}
