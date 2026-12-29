# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# dmpsf.bash - DM calibration from focal-plane PSF telemetry commands
# Loaded automatically from $MILK_INSTALLDIR/share/milk/commands.d/dmpsf.bash

declare -gi __DMPSF_SEQ=0

__dmpsf_short_path() {
    local -n __sp_out="$1"
    local __sp_raw="$2"
    local -n __sp_links="$3"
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
    __lnk="/tmp/dmpsf_${BASHPID}_$((++__DMPSF_SEQ))"
    ln -snf "${__abs}" "${__lnk}" || return 1
    __sp_links+=("${__lnk}")
    __sp_out="${__lnk}"
}

__dmpsf_cleanup_links() {
    local -n __cl_links="$1"
    local __l
    for __l in "${__cl_links[@]}"; do
        rm -f "${__l}"
    done
}

# Append .key= resets for any optional string parameter not already provided in __args
__dmpsf_clear_missing() {
    local -n __cm_args="$1"
    shift
    local key arg found
    for key in "$@"; do
        found=0
        for arg in "${__cm_args[@]}"; do
            if [[ "${arg}" == "${key}="* ]]; then
                found=1
                break
            fi
        done
        if (( found == 0 )); then
            __cm_args+=("${key}=")
        fi
    done
}

# Acquire Phase-1 slow settled synchronized DM + PSF telemetry
dmpsf.acq() {
    local -a __links=()
    local -a __args=()
    local arg key val shortv
    for arg in "$@"; do
        if [[ "${arg}" == .outdir=* || "${arg}" == .incaldir=* || "${arg}" == .darkfits=* ]]; then
            key="${arg%%=*}"
            val="${arg#*=}"
            if [[ "${key}" == ".outdir" && -n "${val}" ]]; then
                mkdir -p "${val}"
            fi
            __dmpsf_short_path shortv "${val}" __links
            __args+=("${key}=${shortv}")
        else
            __args+=("${arg}")
        fi
    done
    __dmpsf_clear_missing __args ".streamdm_tot" ".darkfits" ".incaldir"
    local rc=0
    cacao-fpsexec-dmpsfacq --no-procinfo exec "${__args[@]}" || rc=$?
    __dmpsf_cleanup_links __links
    return "${rc}"
}

# Solve Phase-1 joint DM calibration (supports warm-start / multi-pass refinement via .incaldir)
dmpsf.cal() {
    local -a __links=()
    local -a __args=()
    local arg key val shortv
    for arg in "$@"; do
        if [[ "${arg}" == .tlmdir=* || "${arg}" == .incaldir=* || "${arg}" == .outcaldir=* ]]; then
            key="${arg%%=*}"
            val="${arg#*=}"
            if [[ "${key}" == ".outcaldir" && -n "${val}" ]]; then
                mkdir -p "${val}"
            fi
            if [[ "${key}" == ".tlmdir" && "${val}" == *,* ]]; then
                local IFS=',' parts=() p sp joined=""
                read -ra parts <<< "${val}"
                for p in "${parts[@]}"; do
                    __dmpsf_short_path sp "${p}" __links
                    joined="${joined:+${joined},}${sp}"
                done
                __args+=("${key}=${joined}")
            else
                __dmpsf_short_path shortv "${val}" __links
                __args+=("${key}=${shortv}")
            fi
        else
            __args+=("${arg}")
        fi
    done
    __dmpsf_clear_missing __args ".incaldir"
    local rc=0
    cacao-fpsexec-dmpsfcal --no-procinfo exec "${__args[@]}" || rc=$?
    __dmpsf_cleanup_links __links
    return "${rc}"
}

# Inspect a DMpsfCalib bundle and its iterative refinement history
dmpsf.inspect() {
    local caldir="${1:-./dmpsf_cal}"
    if [[ ! -f "${caldir}/cal_meta.json" ]]; then
        echo "[dmpsf.inspect] ERROR: no cal_meta.json in '${caldir}'" >&2
        return 1
    fi
    echo "=== DMpsfCalib Bundle: ${caldir} ==="
    cat "${caldir}/cal_meta.json"
    if [[ -f "${caldir}/refine_history.jsonl" ]]; then
        echo "=== Refinement History (${caldir}/refine_history.jsonl) ==="
        cat "${caldir}/refine_history.jsonl"
    fi
}

# Phase-2B stroboscopic harmonic lock-in sweeper
dmpsf.vib_harm() {
    local -a __links=()
    local -a __args=()
    local arg key val shortv
    for arg in "$@"; do
        if [[ "${arg}" == .caldir=* || "${arg}" == .invibdir=* || "${arg}" == .outdir=* || \
              "${arg}" == .modecube=* || "${arg}" == .darkfits=* ]]; then
            key="${arg%%=*}"
            val="${arg#*=}"
            if [[ "${key}" == ".outdir" && -n "${val}" ]]; then
                mkdir -p "${val}"
            fi
            __dmpsf_short_path shortv "${val}" __links
            __args+=("${key}=${shortv}")
        else
            __args+=("${arg}")
        fi
    done
    __dmpsf_clear_missing __args ".caldir" ".invibdir" ".trigstream" ".modecube" ".darkfits"
    local rc=0
    cacao-fpsexec-dmpsfstrobharm --no-procinfo exec "${__args[@]}" || rc=$?
    __dmpsf_cleanup_links __links
    return "${rc}"
}

# Phase-2 unified vibration & dispersion fitter (Mode 2A step cube and/or Mode 2B harmonic sweeps)
dmpsf.vib_fit() {
    local -a __links=()
    local -a __args=()
    local arg key val shortv
    for arg in "$@"; do
        if [[ "${arg}" == .caldir=* || "${arg}" == .sweptdir=* || "${arg}" == .inresp3d_psf=* || \
              "${arg}" == .inmodes=* || "${arg}" == .biasfits=* || "${arg}" == .refpsf=* || \
              "${arg}" == .invibdir=* || "${arg}" == .outvibdir=* ]]; then
            key="${arg%%=*}"
            val="${arg#*=}"
            if [[ "${key}" == ".outvibdir" && -n "${val}" ]]; then
                mkdir -p "${val}"
            fi
            if [[ "${key}" == ".sweptdir" && "${val}" == *,* ]]; then
                local IFS=',' parts=() p sp joined=""
                read -ra parts <<< "${val}"
                for p in "${parts[@]}"; do
                    __dmpsf_short_path sp "${p}" __links
                    joined="${joined:+${joined},}${sp}"
                done
                __args+=("${key}=${joined}")
            else
                __dmpsf_short_path shortv "${val}" __links
                __args+=("${key}=${shortv}")
            fi
        else
            __args+=("${arg}")
        fi
    done
    __dmpsf_clear_missing __args ".sweptdir" ".inresp3d_psf" ".inmodes" ".biasfits" ".refpsf" ".invibdir"
    local rc=0
    cacao-fpsexec-dmpsfvibfit --no-procinfo exec "${__args[@]}" || rc=$?
    __dmpsf_cleanup_links __links
    return "${rc}"
}

# Phase-2A sub-frame stroboscopic step acquisition reusing existing cacaoac-measdynresp
# Usage: dmpsf.vib_step <caldir> <streamdm> <streampsf> <inmodes.fits> <outvibdir> [extra measdynresp args...]
dmpsf.vib_step() {
    if (( $# < 5 )); then
        echo "Usage: dmpsf.vib_step <caldir> <streamdm> <streampsf> <inmodes.fits> <outvibdir> [measdynresp args...]" >&2
        return 1
    fi
    local caldir="$1"
    local streamdm="$2"
    local streampsf="$3"
    local inmodes="$4"
    local outvibdir="$5"
    shift 5

    mkdir -p "${outvibdir}"
    local raw_resp="${outvibdir}/resp3D_psf.fits"

    local -a __links=()
    local s_inm s_raw s_out
    __dmpsf_short_path s_inm "${inmodes}" __links
    __dmpsf_short_path s_raw "${raw_resp}" __links
    __dmpsf_short_path s_out "${outvibdir}" __links

    local rc=0
    cacao-fpsexec-cacaoac-measdynresp --no-procinfo exec \
        ".streamin=${streamdm}" \
        ".streamout=${streampsf}" \
        ".inmodes=${s_inm}" \
        ".outcube=${s_raw}" \
        ".outdir=${s_out}" \
        "$@" || rc=$?
    __dmpsf_cleanup_links __links
    if (( rc != 0 )); then
        return "${rc}"
    fi

    dmpsf.vib_fit \
        ".caldir=${caldir}" \
        ".inresp3d_psf=${raw_resp}" \
        ".inmodes=${inmodes}" \
        ".outvibdir=${outvibdir}"
}
