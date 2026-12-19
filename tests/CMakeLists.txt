# Add individual tests as executables in separate directories at the bottom of this file

# Parallel slicer code writes to stdout. Catch's default JUnit capture replaces
# cout with an unsynchronized string buffer; capture file descriptors instead
# so native parallel tests keep the standard streams' synchronization.
set(CATCH_CONFIG_EXPERIMENTAL_REDIRECT ON CACHE BOOL "Use file descriptor capture for parallel slicer tests" FORCE)
add_subdirectory(catch2)

# The top-level project defines _UNICODE globally, which makes Catch2's bundled
# main emit wmain instead of main. Test executables link with the default
# /SUBSYSTEM:CONSOLE entry point (mainCRTStartup, which calls main), so force
# Catch2 to emit main to keep the CRT entry point happy.
if(MSVC)
    target_compile_definitions(Catch2WithMain PRIVATE DO_NOT_USE_WMAIN)
endif()

set(TEST_DATA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/data)
file(TO_NATIVE_PATH "${TEST_DATA_DIR}" TEST_DATA_DIR)

# Shipped vendor profiles, so tests can exercise the real machine/filament gcode.
set(PROFILES_DIR ${CMAKE_SOURCE_DIR}/resources/profiles)
file(TO_NATIVE_PATH "${PROFILES_DIR}" PROFILES_DIR)

include(CTest)
include(Catch)

set(CATCH_EXTRA_ARGS "" CACHE STRING "Extra arguments ctest passes to every Catch2 test case, as a command line.")
separate_arguments(CATCH_EXTRA_ARGS_LIST NATIVE_COMMAND "${CATCH_EXTRA_ARGS}")

# Optional Linux/CTest CPU allocation for suites whose tests are TBB-heavy.
# Keep zero as the default so existing scheduling is unchanged; Parallel labels are additive.
set(SLICER_TEST_PROCESSORS "0" CACHE STRING
    "CTest CPU slots per test; 0 leaves scheduling and affinity unrestricted")
if (NOT SLICER_TEST_PROCESSORS MATCHES "^[0-9]+$")
    message(FATAL_ERROR
        "SLICER_TEST_PROCESSORS must be a non-negative integer (0 disables per-test affinity)")
endif()


set(SLICER_TEST_GNU_LTO_JOBS "0" CACHE STRING
    "GNU LTO jobs for Release test links; 0 preserves existing linker flags")
if (NOT "${SLICER_TEST_GNU_LTO_JOBS}" MATCHES "^[0-9]+$")
    message(FATAL_ERROR
        "SLICER_TEST_GNU_LTO_JOBS must be a non-negative integer (0 preserves existing linker flags)")
endif ()
if (SLICER_TEST_GNU_LTO_JOBS GREATER 0 AND
    NOT "${CMAKE_CXX_COMPILER_ID}" STREQUAL "GNU")
    message(FATAL_ERROR "SLICER_TEST_GNU_LTO_JOBS requires the GNU C++ compiler")
endif ()

option(SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY
    "Register focused test targets with unique CTest names" OFF)

option(SLICER_FAST_FOCUSED_TEST_COMPILE
    "Use -O1 for Release C++ sources in excluded focused test executables" OFF)
if (SLICER_FAST_FOCUSED_TEST_COMPILE)
    if (MSVC OR CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC"
        OR CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
        message(FATAL_ERROR
            "SLICER_FAST_FOCUSED_TEST_COMPILE does not support the MSVC frontend, including clang-cl")
    elseif (NOT CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
        message(FATAL_ERROR
            "SLICER_FAST_FOCUSED_TEST_COMPILE requires a GNU or native Clang compiler")
    endif ()
endif ()

add_library(test_common INTERFACE)
if (SLICER_TEST_GNU_LTO_JOBS GREATER 0)
    target_link_options(test_common INTERFACE
        "$<$<CONFIG:Release>:-flto=${SLICER_TEST_GNU_LTO_JOBS}>")
endif ()

target_compile_definitions(test_common INTERFACE TEST_DATA_DIR=R"\(${TEST_DATA_DIR}\)" PROFILES_DIR=R"\(${PROFILES_DIR}\)" CATCH_CONFIG_FAST_COMPILE)
target_include_directories(test_common INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

if (APPLE)
    target_link_libraries(test_common INTERFACE "-liconv -framework IOKit" "-framework CoreFoundation" -lc++)
endif()

# Copies runtime shared libraries next to each test executable. Handles both
# single-config generators (CMAKE_BUILD_TYPE set) and multi-config generators
# (Ninja Multi-Config, Visual Studio) where CMAKE_BUILD_TYPE is empty and DLLs
# must land in every per-config output directory. On Windows the loader finds
# DLLs in the executable's directory; the Linux branch below does the same for
# the deps-built FFmpeg libraries and adds an $ORIGIN rpath, since the ELF
# loader does not search the executable's directory and the CI unit-test runner
# only receives the tests artifact (no deps install).
function(orcaslicer_copy_test_dlls)
    # Optional first arg: the target to patch, for directories that define more than one
    # test executable. Defaults to ${_TEST_NAME}_tests so existing single-executable
    # callers don't need to pass it.
    if (ARGC GREATER 0)
        set(_target ${ARGV0})
    else()
        set(_target ${_TEST_NAME}_tests)
    endif()

    if (WIN32)
        # COPY_DLLS is defined with the GUI executable in src/CMakeLists.txt. Headless
        # (SLIC3R_GUI=OFF) builds don't have it, so they use the test executable. Neither
        # target sets RUNTIME_OUTPUT_DIRECTORY, so the DLLs go to the same directory either way.
        if (TARGET COPY_DLLS)
            set(_dll_target COPY_DLLS)
        else()
            set(_dll_target ${_TEST_NAME}_tests)
        endif()
        set(_configs ${CMAKE_CONFIGURATION_TYPES})
        if (NOT _configs)
            set(_configs "${CMAKE_BUILD_TYPE}")
        endif()
        foreach(_cfg IN LISTS _configs)
            if (_cfg STREQUAL "Debug")
                orcaslicer_copy_dlls(${_dll_target} "Debug" "d" _unused_dlls)
            else()
                orcaslicer_copy_dlls(${_dll_target} "${_cfg}" "" _unused_dlls)
            endif()
        endforeach()
    elseif (UNIX AND NOT APPLE)
        # Only test executables that link libslic3r_gui pull in the FFmpeg
        # shared libraries (src/slic3r/CMakeLists.txt links PkgConfig::LIBAV
        # into it). Copy them next to the executable and give it an $ORIGIN
        # rpath so the loader finds them when the tests run on the CI unit-test
        # runner, which only receives this build/tests tree.
        get_target_property(_linked_libs ${_target} LINK_LIBRARIES)
        if (NOT "libslic3r_gui" IN_LIST _linked_libs)
            return()
        endif()

        set_property(TARGET ${_target} PROPERTY BUILD_RPATH "$ORIGIN")
        set(_configs ${CMAKE_CONFIGURATION_TYPES})
        if (NOT _configs)
            set(_configs "${CMAKE_BUILD_TYPE}")
        endif()
        foreach(_cfg IN LISTS _configs)
            orcaslicer_copy_sos(${_target} "${_cfg}" "" _unused_sos)
        endforeach()
    elseif (APPLE)
        # Only test executables that link libslic3r_gui pull in the Sparkle framework.
        # libslic3r_gui links it by @rpath and puts @executable_path/../Frameworks on the
        # executable's link line, which resolves inside the .app the tests are built into
        # (CMAKE_MACOSX_BUNDLE is on for macOS). The CI unit-test runner receives only the
        # tests tree, not the deps install, so the framework has to travel with the
        # binary. ditto, not copy_directory: the framework is a versioned bundle whose
        # symlinks and signature must survive the copy.
        get_target_property(_linked_libs ${_target} LINK_LIBRARIES)
        if (NOT "libslic3r_gui" IN_LIST _linked_libs)
            return()
        endif()

        orca_find_sparkle_framework()
        if (CMAKE_MACOSX_BUNDLE AND ORCA_SPARKLE_FRAMEWORK)
            add_custom_command(TARGET ${_target} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E make_directory
                    "$<TARGET_BUNDLE_CONTENT_DIR:${_target}>/Frameworks"
                COMMAND ditto "${ORCA_SPARKLE_FRAMEWORK}"
                    "$<TARGET_BUNDLE_CONTENT_DIR:${_target}>/Frameworks/Sparkle.framework"
                COMMENT "Copying Sparkle.framework beside ${_target}")
        endif()
    endif()
endfunction()

# Register Catch2 tags as CTest labels so `ctest -L`/`-LE` can filter by tag. A case or section
# that runs no assertion fails.
# Targets with original [Parallel] contracts. Gated partitions may be empty;
# Catch discovery writes an empty list without NOT_BUILT placeholders.
set(SLICER_TEST_TARGETS_WITH_PARALLEL
    libslic3r_tests
    fff_print_tests
    slic3rutils_tests
    fff_print_composite_focused_tests)

function(orcaslicer_discover_tests TARGET)
    # PROPERTIES given by the caller (e.g. RESOURCE_LOCK <name>) are added to every registration.
    cmake_parse_arguments(REGISTER "" "TEST_PREFIX" "PROPERTIES" ${ARGN})
    set(_test_prefix_args)
    if (REGISTER_TEST_PREFIX)
        list(APPEND _test_prefix_args TEST_PREFIX "${REGISTER_TEST_PREFIX}")
    endif()
    list(FIND SLICER_TEST_TARGETS_WITH_PARALLEL "${TARGET}" _parallel_target_index)
    if (SLICER_TEST_PROCESSORS GREATER 0)
        if (SLICER_TEST_PROCESSORS EQUAL 1 AND _parallel_target_index GREATER -1)
            # Keep explicitly concurrent tests at two slots even in a one-slot run.
            # Separate TEST_SPEC values are required so Catch discovery generates
            # distinct CTest test names/files for the two partitions.
            catch_discover_tests(${TARGET} ${_test_prefix_args}
                TEST_SPEC "~[Parallel]"
                EXTRA_ARGS --warn NoAssertions ${CATCH_EXTRA_ARGS_LIST}
                ADD_TAGS_AS_LABELS
                PROPERTIES PROCESSOR_AFFINITY TRUE PROCESSORS 1 ${REGISTER_PROPERTIES})
            catch_discover_tests(${TARGET} ${_test_prefix_args}
                TEST_SPEC "[Parallel]~[.]"
                EXTRA_ARGS --warn NoAssertions ${CATCH_EXTRA_ARGS_LIST}
                ADD_TAGS_AS_LABELS
                PROPERTIES PROCESSOR_AFFINITY TRUE PROCESSORS 2 ${REGISTER_PROPERTIES})
        else()
            catch_discover_tests(${TARGET} ${_test_prefix_args}
                EXTRA_ARGS --warn NoAssertions ${CATCH_EXTRA_ARGS_LIST}
                ADD_TAGS_AS_LABELS
                PROPERTIES PROCESSOR_AFFINITY TRUE PROCESSORS ${SLICER_TEST_PROCESSORS} ${REGISTER_PROPERTIES})
        endif()
    else()
        set(_properties_args)
        if (REGISTER_PROPERTIES)
            set(_properties_args PROPERTIES ${REGISTER_PROPERTIES})
        endif()
        catch_discover_tests(${TARGET} ${_test_prefix_args} EXTRA_ARGS --warn NoAssertions ${CATCH_EXTRA_ARGS_LIST} ADD_TAGS_AS_LABELS ${_properties_args})
    endif()
endfunction()

add_subdirectory(libnest2d)
add_subdirectory(libslic3r)
# automation_tests links libslic3r_automation and slic3rutils_tests links libslic3r_gui; both
# libraries only exist in GUI builds.
if (SLIC3R_GUI)
    add_subdirectory(automation)
    add_subdirectory(slic3rutils)
endif ()
add_subdirectory(fff_print)
add_subdirectory(sla_print)
add_subdirectory(filament_group)

# End-to-end checks of the orca-slicer binary. Linux only: they read result.json, which the CLI
# writes on Linux only. src/ is added before tests/, so the target is known here.
if (UNIX AND NOT APPLE AND TARGET OrcaSlicer)
    add_subdirectory(cli)
endif ()


# Keep this opt-in limited to standalone test executables. Their target-level
# Release option follows CMAKE_CXX_FLAGS_RELEASE, so -O1 overrides -O3 there.
if (SLICER_FAST_FOCUSED_TEST_COMPILE)
    foreach (_test_suite IN ITEMS libslic3r fff_print sla_print)
        get_property(_suite_targets
            DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/${_test_suite}"
            PROPERTY BUILDSYSTEM_TARGETS)
        foreach (_target IN LISTS _suite_targets)
            get_target_property(_target_type "${_target}" TYPE)
            get_target_property(_exclude_from_all "${_target}" EXCLUDE_FROM_ALL)
            if (_target_type STREQUAL "EXECUTABLE"
                AND _exclude_from_all
                AND _target MATCHES "_tests$")
                target_compile_options("${_target}" PRIVATE
                    "$<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:CXX>>:-O1>")
            endif ()
        endforeach ()
    endforeach ()
endif ()

