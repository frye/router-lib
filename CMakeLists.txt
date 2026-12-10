cmake_minimum_required(VERSION 3.20)

project(sailroute VERSION 0.6.1 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(SAILROUTE_BUILD_TESTS "Build sailroute tests" ON)
option(SAILROUTE_BUILD_BENCHMARKS "Build sailroute benchmarks" OFF)
option(SAILROUTE_ENABLE_LTO "Enable link-time optimization when supported" OFF)
option(SAILROUTE_ENABLE_ENSEMBLE "Build optional ensemble/racing workflows" ON)
option(SAILROUTE_ENABLE_LAND_DATA "Build the optional local GSHHG adapter" ON)
option(SAILROUTE_BUILD_LEGACY_CORPUS "Build the archived compatibility output tool" OFF)

find_package(Threads REQUIRED)
include(FetchContent)
FetchContent_Declare(sailroute_fast_float
    GIT_REPOSITORY https://github.com/fastfloat/fast_float.git
    GIT_TAG 34164f547b7df3f5d794ff67e9f885c36819ebfc
    GIT_SHALLOW OFF)
FetchContent_MakeAvailable(sailroute_fast_float)

# fast_float v8.2.10 keeps decimal parsing independent of the system libc++.
find_package(eccodes CONFIG QUIET)

if(NOT TARGET eccodes AND NOT TARGET eccodes_shared AND NOT TARGET ECCODES::eccodes)
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(ECCODES REQUIRED IMPORTED_TARGET eccodes)
    add_library(ECCODES::eccodes ALIAS PkgConfig::ECCODES)
elseif(TARGET eccodes)
    add_library(ECCODES::eccodes ALIAS eccodes)
elseif(TARGET eccodes_shared)
    add_library(ECCODES::eccodes ALIAS eccodes_shared)
endif()

add_library(sailroute STATIC
    src/error.cpp
    src/time.cpp
    src/weather/weather_dataset.cpp
    src/polar/vessel_polar.cpp
    src/environment/environment.cpp
    src/environment/exclusions.cpp
    src/environment/fields.cpp
    src/environment/grid.cpp
    src/environment/landmask.cpp
    src/environment/spherical.cpp
    src/routing/contours.cpp
    src/routing/coastal_pruning.cpp
    src/routing/front.cpp
    src/routing/geodesy.cpp
    src/routing/intervals.cpp
    src/routing/integration.cpp
    src/routing/lattice.cpp
    src/routing/lattice_solver.cpp
    src/routing/environment_context.cpp
    src/routing/mixed_lattice.cpp
    src/routing/router.cpp
    src/routing/transition.cpp
    src/serialization/json.cpp
    src/serialization/gpx.cpp
    src/serialization/isochrones.cpp
)
add_library(sailroute::sailroute ALIAS sailroute)
if(SAILROUTE_ENABLE_ENSEMBLE)
    target_sources(sailroute PRIVATE
        src/ensemble/beam_solver.cpp src/ensemble/dataset.cpp
        src/ensemble/lattice_solver.cpp src/ensemble/objective.cpp
        src/ensemble/policy.cpp src/ensemble/sampling.cpp
        src/ensemble/search_state.cpp src/ensemble/transition.cpp
        src/serialization/ensemble_json.cpp)
    target_compile_definitions(sailroute PUBLIC SAILROUTE_ENABLE_ENSEMBLE=1)
endif()
if(SAILROUTE_ENABLE_LAND_DATA)
    target_sources(sailroute PRIVATE src/adapters/land_data.cpp)
    target_compile_definitions(sailroute PUBLIC SAILROUTE_ENABLE_LAND_DATA=1)
endif()

target_compile_features(sailroute PUBLIC cxx_std_20)
target_include_directories(sailroute
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(sailroute PRIVATE ECCODES::eccodes Threads::Threads)
target_link_libraries(sailroute PRIVATE $<BUILD_INTERFACE:FastFloat::fast_float>)

if(MSVC)
    target_compile_options(sailroute PRIVATE /W4 /permissive-)
else()
    target_compile_options(sailroute PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

if(SAILROUTE_ENABLE_LTO)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT sailroute_ipo_supported)
    if(sailroute_ipo_supported)
        set_property(TARGET sailroute PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
    endif()
endif()

add_executable(sailroute_cli apps/sailroute.cpp)
set_target_properties(sailroute_cli PROPERTIES OUTPUT_NAME sailroute)
target_link_libraries(sailroute_cli PRIVATE sailroute::sailroute)
target_link_libraries(sailroute_cli PRIVATE FastFloat::fast_float)

if(SAILROUTE_BUILD_TESTS)
    enable_testing()
    add_executable(sailroute_tests
        tests/test_main.cpp
        tests/test_contours.cpp
        tests/test_coastal_pruning.cpp
        tests/test_environment.cpp
        tests/test_exclusions.cpp
        tests/test_front.cpp
        tests/test_landmask.cpp
        tests/test_lattice.cpp
        tests/test_physics_routing.cpp
        tests/test_polar.cpp
        tests/test_routing.cpp
        tests/test_routing_contracts.cpp
        tests/test_strategic_routing.cpp
        benchmarks/strategic_benchmark.cpp
        tests/test_serialization.cpp
        tests/test_time.cpp
        tests/test_transition.cpp
        tests/test_weather.cpp
    )
    if(SAILROUTE_ENABLE_ENSEMBLE)
        target_sources(sailroute_tests PRIVATE
            tests/test_ensemble_beam.cpp tests/test_ensemble_dataset.cpp
            tests/test_ensemble_lattice.cpp tests/test_ensemble_objective.cpp
            tests/test_ensemble_policy.cpp tests/test_ensemble_search_state.cpp
            tests/test_ensemble_serialization.cpp tests/test_ensemble_progress.cpp)
    endif()
    if(SAILROUTE_ENABLE_LAND_DATA)
        target_sources(sailroute_tests PRIVATE tests/test_land_data.cpp)
    endif()
    target_link_libraries(sailroute_tests PRIVATE sailroute::sailroute ECCODES::eccodes)
    target_include_directories(sailroute_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(
        sailroute_tests
        PRIVATE SAILROUTE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
            "SAILROUTE_CLI_PATH=\"$<TARGET_FILE:sailroute_cli>\"")
    add_dependencies(sailroute_tests sailroute_cli)

    if(SAILROUTE_BUILD_LEGACY_CORPUS)
    add_executable(
        sailroute_compatibility_corpus
        tests/compatibility_corpus.cpp)
    target_link_libraries(
        sailroute_compatibility_corpus
        PRIVATE sailroute::sailroute ECCODES::eccodes)
    endif()

    if(SAILROUTE_ENABLE_ENSEMBLE)
    add_executable(
        sailroute_ensemble_cli_positive
        tests/test_ensemble_cli_positive.cpp)
    target_link_libraries(
        sailroute_ensemble_cli_positive
        PRIVATE sailroute::sailroute ECCODES::eccodes)
    target_compile_definitions(
        sailroute_ensemble_cli_positive
        PRIVATE
            "SAILROUTE_CLI_PATH=\"$<TARGET_FILE:sailroute_cli>\""
            "SAILROUTE_SOURCE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}\"")
    add_dependencies(sailroute_ensemble_cli_positive sailroute_cli)
    endif()

    function(add_cli_failure_test test_name expected_output)
        add_test(
            NAME ${test_name}
            COMMAND
                ${CMAKE_COMMAND}
                "-DCOMMAND_PATH=$<TARGET_FILE:sailroute_cli>"
                "-DCOMMAND_ARGUMENTS=${ARGN}"
                "-DEXPECTED_OUTPUT=${expected_output}"
                -P
                "${CMAKE_CURRENT_SOURCE_DIR}/cmake/ExpectCommandFailure.cmake")
    endfunction()

    add_test(NAME sailroute_tests COMMAND sailroute_tests)
    if(SAILROUTE_ENABLE_ENSEMBLE)
    add_test(
        NAME sailroute_ensemble_cli_positive
        COMMAND sailroute_ensemble_cli_positive)
    endif()
    add_test(NAME sailroute_cli_help COMMAND sailroute_cli --help)
    add_cli_failure_test(sailroute_cli_scientific_number
        "cannot open GRIB file"
        --grib sailroute-missing-forecast.grib
        --start 0,0 --destination 0,1 --boat-speed-factor 9e-1)
    foreach(token IN ITEMS 1e309 1e-9999 NaN 0.9junk)
        add_cli_failure_test("sailroute_cli_invalid_number_${token}"
            "--boat-speed-factor has an invalid numeric value"
            --boat-speed-factor "${token}")
    endforeach()
    add_test(NAME sailroute_cli_cruising COMMAND sailroute_cli
        --grib "${CMAKE_CURRENT_SOURCE_DIR}/samples/sample.grib"
        --polar "${CMAKE_CURRENT_SOURCE_DIR}/samples/sample.pol"
        --start 48.294300,-123.531697 --destination 48.141100,-123.402687
        --departure 2026-07-14T20:19:01Z --quality balanced --boat-speed-factor 0.9)
    set_tests_properties(sailroute_cli_cruising PROPERTIES
        PASS_REGULAR_EXPRESSION "\"completion\":\"destination_reached\"")
    add_cli_failure_test(sailroute_cli_requires_polar
        "provide --polar or explicitly select --demo-polar"
        --grib "${CMAKE_CURRENT_SOURCE_DIR}/samples/sample.grib"
        --start 48.294300,-123.531697 --destination 48.141100,-123.402687
        --departure 2026-07-14T20:19:01Z)
    add_cli_failure_test(sailroute_cli_invalid_quality
        "--quality must be fast, balanced or high" --quality unknown)
    add_cli_failure_test(sailroute_cli_duplicate_quality
        "--quality may only be specified once" --quality fast --quality high)
    add_cli_failure_test(sailroute_cli_land_options_need_data
        "land clearance/resolution options require --land"
        --grib missing.grib --start 0,0 --destination 1,1 --land-clearance-nm 1)
    add_cli_failure_test(sailroute_cli_lattice_rejects_beam_options
        "beam heading, interval and pruning controls are not used"
        --grib missing.grib --start 0,0 --destination 1,1 --solver lattice
        --heading-step-degrees 5)
    add_cli_failure_test(
        sailroute_cli_custom_intervals
        "cannot open GRIB file"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --routing-intervals 5m@10m,15m)
    add_cli_failure_test(
        sailroute_cli_constant_interval
        "cannot open GRIB file"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --time-step-minutes 5)
    add_cli_failure_test(
        sailroute_cli_interval_too_short
        "at least 5 minutes"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --routing-intervals 4m)
    add_cli_failure_test(
        sailroute_cli_interval_conflict
        "mutually exclusive"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --routing-intervals 30m
        --time-step-minutes 30)
    add_cli_failure_test(
        sailroute_cli_lattice_option_requires_solver
        "require explicit --solver lattice"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --lattice-level 4)
    add_cli_failure_test(
        sailroute_cli_explicit_lattice_options
        "cannot open GRIB file"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --solver lattice
        --lattice-level 4
        --lattice-time-bucket-minutes 30
        --lattice-refinement-levels 2
        --lattice-corridor-nm 120
        --lattice-corridor-retries 0
        --lattice-progress-expansions 50
        --lattice-search dijkstra)
    add_cli_failure_test(
        sailroute_cli_lattice_search_requires_solver
        "lattice options require explicit --solver lattice selection"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --lattice-search dijkstra)
    add_cli_failure_test(
        sailroute_cli_duplicate_lattice_search
        "--lattice-search may only be specified once"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --solver lattice
        --lattice-search a-star
        --lattice-search dijkstra)
    add_cli_failure_test(
        sailroute_cli_invalid_lattice_search
        "--lattice-search must be a-star or dijkstra"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --solver lattice
        --lattice-search greedy)
    add_cli_failure_test(
        sailroute_cli_invalid_interval_cutoffs
        "strictly increasing"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --routing-intervals 30m@4h,1h@3h,3h)
    add_cli_failure_test(
        sailroute_cli_empty_interval_tier
        "must not contain empty tiers"
        --grib sailroute-missing-forecast.grib
        --start 0,0
        --destination 0,1
        --routing-intervals 5m@10m,)
    add_cli_failure_test(
        sailroute_cli_removed_upwind_twa
        "unknown option: --upwind-twa-degrees"
        --upwind-twa-degrees 90)
    if(SAILROUTE_ENABLE_ENSEMBLE)
    # Ensemble mode rejection tests.
    add_cli_failure_test(
        sailroute_cli_ensemble_rejects_grib
        "not supported in ensemble mode"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --grib deterministic.grib)
    add_cli_failure_test(
        sailroute_cli_ensemble_rejects_gpx
        "not supported in ensemble mode"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --gpx out.gpx)
    add_cli_failure_test(
        sailroute_cli_ensemble_rejects_isochrones_json
        "not supported in ensemble mode"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --isochrones-json out.json)
    add_cli_failure_test(
        sailroute_cli_ensemble_rejects_isochrones_gpx
        "not supported in ensemble mode"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --isochrones-gpx out.gpx)
    add_cli_failure_test(
        sailroute_cli_ensemble_invalid_member_format
        "requires ID:WEIGHT:PATH format"
        --ensemble-member invalid_no_colons
        --start 0,0
        --destination 0,1)
    add_cli_failure_test(
        sailroute_cli_ensemble_invalid_member_weight
        "non-negative finite number"
        --ensemble-member gfs:zero:gfs.grib
        --start 0,0
        --destination 0,1)
    add_cli_failure_test(
        sailroute_cli_ensemble_zero_total_weight
        "total weight must be positive"
        --ensemble-member gfs:0.0:gfs.grib
        --demo-polar
        --start 0,0
        --destination 0,1)
    add_cli_failure_test(
        sailroute_cli_ensemble_lattice_rejects_beam_controls
        "require --experimental-ensemble-beam"
        --ensemble-member gfs:1.0:gfs.grib
        --start 0,0
        --destination 0,1
        --time-step-minutes 15)
    add_cli_failure_test(
        sailroute_cli_ensemble_beam_rejects_lattice_controls
        "lattice controls are not used"
        --ensemble-member gfs:1.0:gfs.grib
        --start 0,0
        --destination 0,1
        --experimental-ensemble-beam
        --lattice-time-bucket-minutes 15)
    add_cli_failure_test(
        sailroute_cli_ensemble_missing_members
        "at least one --ensemble-member"
        --ensemble-objective weighted_mean_elapsed_arrival
        --start 0,0
        --destination 0,1)
    add_cli_failure_test(
        sailroute_cli_ensemble_invalid_objective
        "--ensemble-objective must be one of"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --ensemble-objective not_a_real_objective)
    add_cli_failure_test(
        sailroute_cli_ensemble_target_without_objective
        "only used with probability_before_target"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --ensemble-target-seconds 7200)
    add_cli_failure_test(
        sailroute_cli_ensemble_rival_without_objective
        "only used with probability_beating_rival"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --ensemble-rival rival.json)
    add_cli_failure_test(
        sailroute_cli_ensemble_missing_target
        "requires --ensemble-target-seconds"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --ensemble-objective probability_before_target)
    add_cli_failure_test(
        sailroute_cli_ensemble_missing_rival
        "requires --ensemble-rival"
        --ensemble-member gfs:1.0:gfs.grib
        --ensemble-member ecmwf:1.0:ecmwf.grib
        --start 0,0
        --destination 0,1
        --ensemble-objective probability_beating_rival)
    endif()
    set_tests_properties(
        sailroute_cli_help
        PROPERTIES PASS_REGULAR_EXPRESSION "--routing-intervals SPEC")
endif()

if(SAILROUTE_BUILD_BENCHMARKS)
    execute_process(
        COMMAND git rev-parse HEAD
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        RESULT_VARIABLE sailroute_git_result
        OUTPUT_VARIABLE sailroute_git_revision
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    if(NOT sailroute_git_result EQUAL 0)
        set(sailroute_git_revision "unknown")
    endif()

    add_executable(sailroute_benchmarks
        benchmarks/benchmark_main.cpp
        benchmarks/strategic_benchmark.cpp
        benchmarks/lattice_comparison.cpp
    )
    if(SAILROUTE_ENABLE_ENSEMBLE)
        target_sources(sailroute_benchmarks PRIVATE benchmarks/ensemble_benchmark.cpp)
    endif()
    target_link_libraries(sailroute_benchmarks PRIVATE sailroute::sailroute ECCODES::eccodes)
    target_include_directories(
        sailroute_benchmarks
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(
        sailroute_benchmarks
        PRIVATE
            SAILROUTE_BASELINE_REVISION="cd99342cdaeb6725639f6ae53a384db50b0e0ad0"
            SAILROUTE_BUILD_TYPE="${CMAKE_BUILD_TYPE}"
            SAILROUTE_COMPILER="${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
            SAILROUTE_SOURCE_REVISION="${sailroute_git_revision}"
            SAILROUTE_SYSTEM="${CMAKE_SYSTEM_NAME} ${CMAKE_SYSTEM_PROCESSOR}")
endif()

install(TARGETS sailroute sailroute_cli
    EXPORT sailrouteTargets
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES licenses/fast_float-MIT.txt
    DESTINATION ${CMAKE_INSTALL_DATADIR}/sailroute/licenses)
install(EXPORT sailrouteTargets
    FILE sailrouteTargets.cmake
    NAMESPACE sailroute::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sailroute
)

configure_package_config_file(
    cmake/sailrouteConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/sailrouteConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sailroute
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/sailrouteConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/sailrouteConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/sailrouteConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/sailroute
)
