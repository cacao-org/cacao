set(LIBNAME "cacaoAOloopControl")
set(SRCNAME "AOloopControl")

message("")
message(" SRCNAME = ${SRCNAME} -> LIBNAME = ${LIBNAME}")

file(GLOB SOURCEFILES "*.c" "*.cpp")
file(GLOB MFILT_ADDON_SOURCES "modalfilter/*.c")
list(APPEND SOURCEFILES ${MFILT_ADDON_SOURCES})
file(GLOB INCLUDEFILES "*.h" "*.hpp")
list(REMOVE_ITEM INCLUDEFILES "${CMAKE_CURRENT_SOURCE_DIR}/modalopt_internal.h")

file(GLOB_RECURSE SCRIPTS LIST_DIRECTORIES false "scripts/*")
list(FILTER SCRIPTS EXCLUDE REGEX "/\\..+")

project(lib_${LIBNAME}_project)

include_directories("${PROJECT_SOURCE_DIR}/src")
include_directories("${PROJECT_SOURCE_DIR}/..")

milk_add_runnable_module(${LIBNAME} SOURCES ${SOURCEFILES} LINK_LIBS milklinoptimtools_static
                         milkstatistic_static)
set_source_files_properties(
    "${CMAKE_CURRENT_SOURCE_DIR}/modalfilter.c"
    ${MFILT_ADDON_SOURCES}
    PROPERTIES COMPILE_OPTIONS "-fno-finite-math-only"
)
target_include_directories(${LIBNAME}_objs PRIVATE ${CMAKE_SOURCE_DIR}/plugins/milk-extra-src)
# Keep IEEE finiteness checks on SHM-sanitizing modalopt units intact under -Ofast
set_source_files_properties(
    "${CMAKE_CURRENT_SOURCE_DIR}/modalopt.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/modalopt_psd.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/modalopt_select.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/modalopt_diag_rot.c"
    PROPERTIES COMPILE_OPTIONS "-fno-finite-math-only"
)
milk_add_fpsexec_stubs(${LIBNAME})

# CUSTOM ===========
target_link_libraries(${LIBNAME} PUBLIC milklinoptimtools milkstatistic)
# ==================

install(FILES ${INCLUDEFILES} DESTINATION include/${SRCNAME})
install(FILES modalfilter/mfilt_fgate.h DESTINATION include/${SRCNAME}/modalfilter)
install(PROGRAMS ${SCRIPTS} DESTINATION bin)
install(FILES commands.d/cacaoloop.bash DESTINATION share/milk/commands.d)

# Standalone engine-tier ANSI TUI (no CLIcore / ncurses linkage)
add_executable(cacao-modalstatsTUI-bin tui/modalstatsTUI.c)
target_include_directories(cacao-modalstatsTUI-bin PRIVATE
    ${CMAKE_SOURCE_DIR}/src/tui
    ${CMAKE_SOURCE_DIR}/src/engine/libfps
    ${PROJECT_SOURCE_DIR}/tui)
target_link_libraries(cacao-modalstatsTUI-bin PRIVATE ImageStreamIO m)
milk_pgo_target(cacao-modalstatsTUI-bin)
milk_lto_target(cacao-modalstatsTUI-bin)
install(TARGETS cacao-modalstatsTUI-bin DESTINATION bin)
