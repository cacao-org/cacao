set(LIBNAME "cacaoAOloopControlacquireCalib")
set(SRCNAME "AOloopControl_acquireCalib")

message("")
message(" SRCNAME = ${SRCNAME} -> LIBNAME = ${LIBNAME}")




file(GLOB SOURCEFILES "*.c" "*.cpp")
file(GLOB INCLUDEFILES "*.h" "*.hpp")
list(FILTER INCLUDEFILES EXCLUDE REGEX "_internal\\.h$")
file(GLOB SCRIPTS "scripts/*")

# DEFAULT SETTINGS
# Do not change unless needed
# =====================================================================

project(lib_${LIBNAME}_project)

include_directories("${PROJECT_SOURCE_DIR}/src")
include_directories("${PROJECT_SOURCE_DIR}/..")

milk_add_runnable_module(${LIBNAME} SOURCES ${SOURCEFILES}
                         LINK_LIBS milkinfo_static milkimagegen_static cacaoAOloopControl_static
                         cacaocomputeCalib_static milkCOREMODiofits_static)
target_include_directories(${LIBNAME}_objs PRIVATE ${CMAKE_SOURCE_DIR}/plugins/milk-extra-src)
milk_add_fpsexec_stubs(${LIBNAME})

# CUSTOM ===========
target_link_libraries(${LIBNAME} PUBLIC milkinfo milkimagegen cacaoAOloopControl
                      cacaocomputeCalib milkCOREMODiofits)
# ==================

install(TARGETS ${LIBNAME} DESTINATION lib)
install(FILES ${INCLUDEFILES} DESTINATION include/${SRCNAME})
install(PROGRAMS ${SCRIPTS} DESTINATION bin)
