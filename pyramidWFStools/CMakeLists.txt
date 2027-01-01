set(LIBNAME "cacaopyramidWFStools")
set(SRCNAME "pyramidWFStools")

message(" SRCNAME = ${SRCNAME} -> LIBNAME = ${LIBNAME}")

set(PYRWFS_CORE_SOURCES
    pyrwfs_math.c
    pyrwfs_detect_single.c
    pyrwfs_detect_align.c
    pyrwfs_detect_xcov.c
    pyrwfs_detect_cube.c
    pyrwfs_detect_cube_coarse.c
    pyrwfs_detect_cube_refine.c
    pyrwfs_pupreg.c
    pyrwfs_tlm_engine.c)

set(PYWFS_FFT_SOURCES
    pywfs_fft_pool_level.c
    pywfs_fft_prop.c
    pywfs_fft_solve_lap.c
    pywfs_fft_rnull.c
    pywfs_fft_ctx.c
    pywfs_fft_dict.c
    pywfs_fft_fisher_prop.c
    pywfs_fft_fisher.c)

set(PYWFS_FFTCAL_SOURCES
    pywfs_fftcal_io.c
    pywfs_fftcal_optics.c
    pywfs_fftcal_dm.c
    pywfs_fftcal_rnull.c
    pywfs_petal_graph.c)

set(SOURCEFILES
    pyramidWFStools.c
    pyWFSgridmatch.c
    pyWFStlm.c
    pyWFSfft.c
    pyWFSfftcal.c
    pyWFSdictcal.c
    pyWFSpetalcal.c
    pyWFSpetal.c
    ${PYRWFS_CORE_SOURCES}
    ${PYWFS_FFT_SOURCES}
    ${PYWFS_FFTCAL_SOURCES})
set(INCLUDEFILES
    pyramidWFStools.h
    pyrwfs_tlm_core.h
    pywfs_fft_avx512.h
    pywfs_fft_core.h
    pywfs_fft_dict.h
    pywfs_fft_fisher.h)

file(GLOB_RECURSE SCRIPTS LIST_DIRECTORIES false "scripts/*")
list(FILTER SCRIPTS EXCLUDE REGEX "/\\..+")

file(GLOB UNITFILES LIST_DIRECTORIES false "units/*.calc")

# DEFAULT SETTINGS
# Do not change unless needed
# =====================================================================

project(lib_${LIBNAME}_project)

include_directories("${CMAKE_SOURCE_DIR}/src")
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/..")

milk_add_runnable_module(${LIBNAME} SOURCES ${SOURCEFILES} LINK_LIBS milkinfo_static cacaoAOloopControl_static)
target_include_directories(${LIBNAME}_objs PRIVATE ${CMAKE_SOURCE_DIR}/plugins/milk-extra-src)
set_source_files_properties(pyWFSfft.c pyWFSdictcal.c pyWFSpetal.c ${PYWFS_FFT_SOURCES} PROPERTIES COMPILE_OPTIONS "-O3;-march=native;-fno-finite-math-only")
set_source_files_properties(pyWFSfftcal.c pyWFSpetalcal.c ${PYWFS_FFTCAL_SOURCES} PROPERTIES COMPILE_OPTIONS "-O3;-fno-finite-math-only")
milk_add_fpsexec_stubs(${LIBNAME})

# Optional libgric integration for in-process k-NN shock / petal-ambiguity warm-start
find_path(GRIC_INCLUDE_DIR gric/gric_knn.h
    HINTS "${CMAKE_INSTALL_PREFIX}/include" "$ENV{MILK_INSTALLDIR}/include"
)
find_library(GRIC_LIBRARY NAMES gric
    HINTS "${CMAKE_INSTALL_PREFIX}/lib" "$ENV{MILK_INSTALLDIR}/lib"
)
if(GRIC_INCLUDE_DIR AND GRIC_LIBRARY)
    message(STATUS "${LIBNAME}: libgric found (${GRIC_LIBRARY}) — enabling PYWFS_HAVE_GRIC")
    target_compile_definitions(${LIBNAME}_objs PRIVATE PYWFS_HAVE_GRIC=1)
    target_include_directories(${LIBNAME}_objs PRIVATE "${GRIC_INCLUDE_DIR}")
    target_link_libraries(${LIBNAME} PUBLIC "${GRIC_LIBRARY}")
else()
    message(STATUS "${LIBNAME}: libgric not found — building without GRIC warm-start dictionary")
endif()

# CUSTOM ===========
target_link_libraries(${LIBNAME} PUBLIC milkinfo cacaoAOloopControl cfitsio fftw3 fftw3f pthread)
# ==================

install(TARGETS ${LIBNAME} DESTINATION lib)
install(FILES ${INCLUDEFILES} DESTINATION include/${SRCNAME})
install(PROGRAMS ${SCRIPTS} DESTINATION bin)
install(FILES commands.d/pyrwfs.bash DESTINATION share/milk/commands.d)
install(FILES ${UNITFILES} DESTINATION share/cacao/pyrwfs)

# Tier 2 @calc extension (auto-loaded from lib/milk/calc.d/)
if(USE_CALC)
    find_package(OpenMP REQUIRED)
    add_library(cacaopyrwfs_calc SHARED calc/pyrwfs_calc_ext.c ${PYRWFS_CORE_SOURCES})
    target_include_directories(
        cacaopyrwfs_calc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                                 "${CMAKE_SOURCE_DIR}/src/calc"
                                 "${CMAKE_SOURCE_DIR}/src/engine/libfps"
                                 "${CMAKE_SOURCE_DIR}/src/engine")
    target_compile_options(
        cacaopyrwfs_calc PRIVATE -O3 -march=native -fopenmp -fopenmp-simd
                                 -fno-finite-math-only -fvisibility=hidden -Wall -Wextra -Werror
                                 -Wno-unused-parameter)
    target_link_libraries(cacaopyrwfs_calc PRIVATE OpenMP::OpenMP_C m)
    install(TARGETS cacaopyrwfs_calc LIBRARY DESTINATION lib/milk/calc.d)
endif()

# Standalone zero-Python pure-C17 calibration CLIs (fast startup, no FPS/SHM overhead)
if(OPENBLAS_FOUND OR MKL_FOUND OR LAPACKE_FOUND)
    add_executable(cacao-calib-maskslave tools/cacao_calib_maskslave.c)
    target_compile_options(cacao-calib-maskslave PRIVATE -O3 -march=native -fno-finite-math-only -Wall -Wextra -Wno-unused-parameter)
    target_link_libraries(cacao-calib-maskslave PRIVATE cfitsio m)
    apply_blas_to_target(cacao-calib-maskslave)
    apply_lapacke_to_target(cacao-calib-maskslave)
    install(TARGETS cacao-calib-maskslave RUNTIME DESTINATION bin)

    add_executable(cacao-pyrwfs-biascal tools/cacao_pyrwfs_biascal.c)
    target_compile_options(cacao-pyrwfs-biascal PRIVATE -O3 -march=native -fno-finite-math-only -Wall -Wextra -Wno-unused-parameter)
    target_link_libraries(cacao-pyrwfs-biascal PRIVATE cfitsio fftw3 m)
    apply_blas_to_target(cacao-pyrwfs-biascal)
    apply_lapacke_to_target(cacao-pyrwfs-biascal)
    install(TARGETS cacao-pyrwfs-biascal RUNTIME DESTINATION bin)
endif()
