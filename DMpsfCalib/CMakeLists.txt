# SPDX-FileCopyrightText: 2026 Olivier Guyon et al
#
# SPDX-License-Identifier: LGPL-3.0-or-later

set(LIBNAME "cacaoDMpsfCalib")
set(SRCNAME "DMpsfCalib")

message(" SRCNAME = ${SRCNAME} -> LIBNAME = ${LIBNAME}")

set(SOURCEFILES
    DMpsfCalib.c
    dmpsf_core_api.c
    dmpsf_solver.c
    dmpsf_solver_lbfgs.c
    dmpsf_solver_obj.c
    dmpsf_strob_fit.c
    dmpsf_strob_io.c
    dmpsf_strob_jac.c
    dmpsfacq.c
    dmpsfcal.c
    dmpsfstrobharm.c
    dmpsfvibfit.c)
set(INCLUDEFILES
    DMpsfCalib.h)

file(GLOB_RECURSE SCRIPTS LIST_DIRECTORIES false "scripts/*")
list(FILTER SCRIPTS EXCLUDE REGEX "/\\..+")

file(GLOB CMDFILES LIST_DIRECTORIES false "commands.d/*.bash")

# DEFAULT SETTINGS
# Do not change unless needed
# =====================================================================

project(lib_${LIBNAME}_project)

include_directories("${CMAKE_SOURCE_DIR}/src")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/..")

milk_add_runnable_module(${LIBNAME} SOURCES ${SOURCEFILES} LINK_LIBS milkinfo_static)
set_source_files_properties(
    dmpsf_core_api.c
    dmpsf_solver.c
    dmpsf_solver_lbfgs.c
    dmpsf_solver_obj.c
    dmpsf_strob_fit.c
    dmpsf_strob_io.c
    dmpsf_strob_jac.c
    dmpsfacq.c
    dmpsfcal.c
    dmpsfstrobharm.c
    dmpsfvibfit.c
    PROPERTIES COMPILE_OPTIONS "-O3;-fno-finite-math-only;-Wall;-Wextra;-Wno-unused-parameter")
milk_add_fpsexec_stubs(${LIBNAME})

# CUSTOM ===========
target_link_libraries(${LIBNAME} PUBLIC milkinfo cfitsio fftw3 fftw3f pthread m)
# ==================

install(TARGETS ${LIBNAME} DESTINATION lib)
install(FILES ${INCLUDEFILES} DESTINATION include/${SRCNAME})
if(SCRIPTS)
    install(PROGRAMS ${SCRIPTS} DESTINATION bin)
endif()
if(CMDFILES)
    install(FILES ${CMDFILES} DESTINATION share/milk/commands.d)
endif()
