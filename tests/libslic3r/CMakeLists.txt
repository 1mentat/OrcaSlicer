get_filename_component(_TEST_NAME ${CMAKE_CURRENT_LIST_DIR} NAME)

# Observe the geometry backend's actual CGAL layout without duplicating its flags.
# This source is only added when the test suite is enabled.
target_sources(libslic3r_cgal PRIVATE texture_import_cgal.cpp)

add_executable(${_TEST_NAME}_tests
    ${_TEST_NAME}_tests.cpp
    test_3mf.cpp
    test_amf.cpp
    # Import naming policy is independent of the GUI and slicing pipeline.
    test_import_names.cpp
    # Round-trip seam metadata and active/dormant volume settings in both formats.
    test_precise_seam_3mf.cpp
    # Pure perimeter extraction is independent of Print/Layer fixtures.
    test_precise_seam.cpp
    # Contour correspondence is pure geometry; Print integration stays in fff_print.
    test_seam_contour.cpp
    test_aabbindirect.cpp
    test_adaptive_pa.cpp
    test_appconfig.cpp
    test_arachne_walls.cpp
    test_arrange.cpp
    test_assemble_list.cpp
    test_assimp_import.cpp
    test_bambu_networking.cpp
    test_belt_brim.cpp
    test_bridge_detector.cpp
    # Mouse ear detection is pure contour geometry; the slicing pipeline stays in fff_print.
    test_brim.cpp
    test_buildvolume.cpp
    test_calib.cpp
    test_circle.cpp
    test_clipper_offset.cpp
    test_clipper_utils.cpp
    test_cut_utils.cpp
    test_color.cpp
    test_color_decompose_recipe.cpp
    test_color_utils_contracts.cpp
    test_normal_utils_contracts.cpp
    test_cut_connectors.cpp
    test_cut.cpp
    test_config.cpp
    test_conflict_checker_contracts.cpp
    test_config_variant_expansion.cpp
    test_cut_surface_contracts.cpp
    test_parameter_utils.cpp
    test_locales_utils.cpp
    test_drc.cpp
    test_drop_oldest_queue.cpp
    test_frame_pacer.cpp
    test_gcodereader.cpp
    test_filament_group.cpp
    test_filament_group_utils.cpp
    test_tool_order_utils.cpp
    test_toolordering_nozzle_group.cpp
    test_parallel_for_first_error.cpp
    test_parallel_resolve.cpp
    test_printconfigcardinality.cpp
    test_preset_bundle_loading.cpp
    test_preset_collection.cpp
    test_printer_asset_ref.cpp
    test_preset_setting_id.cpp
    test_preset_diff.cpp
    test_printer_preset_collection.cpp
    test_profile_library.cpp
    test_publish_settings.cpp
    test_small_area_infill_flow_compensation.cpp
    test_vendor_cache.cpp
    test_preset_options.cpp
    test_edge_grid.cpp
    test_elephant_foot_compensation.cpp
    test_emboss_contracts.cpp
    test_expolygon_contracts.cpp
    test_expolygons_index_contracts.cpp
    test_extrusion_simulator.cpp
    test_gcode_class_contracts.cpp
    test_extrusion_entity.cpp
    test_extrusion_processor.cpp
    test_belt_transform.cpp
    test_intersection_points_contracts.cpp
    test_emboss.cpp
    test_expolygon.cpp
    test_exclusion_volumes.cpp
    test_fill_corner_smoothing.cpp
    test_aabb_mesh.cpp
    test_filament_mixer.cpp
    test_flush_vol_predictor.cpp
    test_flush_volume_contracts.cpp
    test_lane_feeds.cpp
    test_fill_plane_path.cpp
    test_fill_lateral_honeycomb.cpp
    test_flow.cpp
    test_fuzzy_skin.cpp
    test_small_area_infill_flow_compensator.cpp
    test_adaptive_infill_field.cpp
    test_geometry.cpp
    test_measure.cpp
    test_kdtree.cpp
    test_lightning.cpp
    test_imex_arrange.cpp
    test_imex_helpers.cpp
    test_imex_zones.cpp
    test_multimaterial_segmentation.cpp
    test_machine_topology.cpp
    test_placeholder_parser.cpp
    test_png_read_write.cpp
    test_point.cpp
    test_polygon.cpp
    test_polyline.cpp
    test_multipoint.cpp
    test_portable_random.cpp
    test_mutable_polygon.cpp
    test_mutable_priority_queue.cpp
    test_minimum_spanning_tree.cpp
    test_nozzle_volume_type.cpp
    test_multi_nozzle_diameter.cpp
    test_obj.cpp
    test_obj_color_utils.cpp
    test_orient.cpp
    test_sl1.cpp
    test_slicing.cpp
    test_zipper_archive_import.cpp
    test_painted_modifier.cpp
    test_step.cpp
    test_stl.cpp
    test_nsvg_utils.cpp
    test_surface_collection.cpp
    test_svg.cpp
    test_svg_import.cpp
    test_short_edge_collapse.cpp
    test_triangle_mesh_deal.cpp
    test_triangle_selector.cpp
    test_measure_utils.cpp
    test_meshboolean.cpp
    test_trianglemesh.cpp
    test_mesh_repair.cpp
    test_trianglemesh_slicer.cpp
    test_machine.cpp
    test_marchingsquares.cpp
    test_texture_to_color_contracts.cpp
    test_texture_painting.cpp
    test_measure_contracts.cpp
    test_lay_on_face.cpp
    test_model.cpp
    test_project_task.cpp
    test_rotfinder.cpp
    test_utils.cpp
    test_miniz_extension.cpp
    test_timeutils.cpp
    test_semver.cpp
    test_update_channel.cpp
    test_update_handoff.cpp
    test_update_helper.cpp
    test_voronoi.cpp
    test_voxel_utils.cpp
    test_wipe_tower_estimate.cpp
    test_wipe_tower.cpp
    test_wipe_path.cpp
    test_slicing.cpp
    test_optimizers.cpp
    test_ordering_strategies.cpp
    test_parameter_utils.cpp
    test_shortest_path.cpp
    # test_png_io.cpp
    test_indexed_triangle_set.cpp
    test_connected_bodies.cpp
    test_texture_displacement.cpp
    test_texture_bake_regularize.cpp
    test_texture_bake_relocate.cpp
    test_texture_bake_debug.cpp
    test_texture_to_color_cluster.cpp
    test_texture_to_color_repair.cpp
    test_texture_import.cpp
    test_instance_lock.cpp
    ../libnest2d/printer_parts.cpp
    )

if (SLIC3R_CAD)
    target_sources(${_TEST_NAME}_tests PRIVATE
        test_caddocument.cpp
        test_geometryengine.cpp
        test_sketchengine.cpp
        test_quotes.cpp
        test_sketchconstraints.cpp
        test_sketchedit.cpp
        test_sketchprofile.cpp
        test_sketchimport.cpp
        test_sketchinference.cpp
        test_slvs_constraints.cpp)
    # Explicitly built sketch-engine contracts, without duplicate CTest registration.
    add_executable(libslic3r_sketch_engine_tests EXCLUDE_FROM_ALL test_sketchengine.cpp)
    target_link_libraries(libslic3r_sketch_engine_tests test_common libslic3r Catch2::Catch2WithMain)
    target_include_directories(libslic3r_sketch_engine_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
    set_property(TARGET libslic3r_sketch_engine_tests PROPERTY FOLDER "tests")
    orcaslicer_copy_test_dlls(libslic3r_sketch_engine_tests)
    slicer_enable_llvm_source_coverage(libslic3r_sketch_engine_tests)

endif ()

if (TARGET OpenVDB::openvdb)
    target_sources(${_TEST_NAME}_tests PRIVATE test_hollowing.cpp)
endif()

# libslic3r links Draco privately; test_drc.cpp encodes its own fixtures.
find_package(Draco REQUIRED)
# FlushVolCalc obtains RGB2HSV from this production translation unit, which also
# contains wxColour helpers. Link only that unit and its base/core dependencies.
if (CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(wxWidgets_USE_UNICODE ON)
    set(wxWidgets_USE_STATIC ${SLIC3R_STATIC})
    set(wxWidgets_CONFIG_OPTIONS "--toolkit=gtk${SLIC3R_GTK}")
    find_package(wxWidgets 3.3 REQUIRED COMPONENTS base core)
else ()
    find_package(wxWidgets 3.3 CONFIG REQUIRED COMPONENTS base core)
endif ()
add_library(slic3r_test_color_support STATIC
    ${CMAKE_SOURCE_DIR}/src/slic3r/Utils/ColorSpaceConvert.cpp)
target_include_directories(slic3r_test_color_support SYSTEM PRIVATE ${wxWidgets_INCLUDE_DIRS})
target_compile_definitions(slic3r_test_color_support PRIVATE
    ${wxWidgets_DEFINITIONS} "$<$<CONFIG:Debug>:${wxWidgets_DEFINITIONS_DEBUG}>")
target_compile_options(slic3r_test_color_support PRIVATE ${wxWidgets_CXX_FLAGS})
# Preserve module-mode search/rpath usage on the final executable.
target_link_directories(slic3r_test_color_support INTERFACE ${wxWidgets_LIBRARY_DIRS})
if (SLIC3R_STATIC)
    # Match the canonical static wx dependency even in Debug.
    target_compile_definitions(slic3r_test_color_support PRIVATE wxDEBUG_LEVEL=0)
endif ()
target_link_libraries(slic3r_test_color_support PRIVATE Boost::headers ${wxWidgets_LIBRARIES})
target_link_libraries(${_TEST_NAME}_tests test_common libslic3r draco::draco Catch2::Catch2WithMain
    slic3r_test_color_support)
# The TextureToColor headers include "Point.hpp" without the libslic3r/ prefix.
set_property(SOURCE test_color_utils_contracts.cpp test_texture_to_color_cluster.cpp test_texture_to_color_contracts.cpp
                    test_texture_to_color_repair.cpp APPEND PROPERTY
    INCLUDE_DIRECTORIES "${CMAKE_SOURCE_DIR}/src/libslic3r")
target_include_directories(${_TEST_NAME}_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
# Older production revisions resolve this header relative to the library root.
# Keep the PR validation compatibility path limited to its consuming test TU.
file(READ "${CMAKE_SOURCE_DIR}/src/libslic3r/Algorithm/LineSplit.hpp" _line_split_header)
string(FIND "${_line_split_header}" "#include \"ClipperZUtils.hpp\"" _line_split_legacy_clipperz_include)
if (_line_split_legacy_clipperz_include GREATER -1)
    set_property(SOURCE test_geometry.cpp APPEND PROPERTY INCLUDE_DIRECTORIES
        "${CMAKE_SOURCE_DIR}/src/libslic3r")
endif ()
unset(_line_split_header)
unset(_line_split_legacy_clipperz_include)

# Keep feature-dependent test identities tied to declarations in the exact
# source revision under test. Definitions apply only to the relevant TU.
file(READ "${CMAKE_SOURCE_DIR}/src/libslic3r/MeshBoolean.hpp" _meshboolean_header)
string(FIND "${_meshboolean_header}" "bool repair(TriangleMesh &mesh" _meshboolean_repair_api)
if (_meshboolean_repair_api GREATER -1)
    set_property(SOURCE test_meshboolean.cpp APPEND PROPERTY COMPILE_DEFINITIONS
        ORCASLICER_TEST_HAS_MESHBOOLEAN_CGAL_REPAIR)
endif ()
unset(_meshboolean_header)

file(READ "${CMAKE_SOURCE_DIR}/src/libslic3r/TriangleMesh.hpp" _trianglemesh_header)
string(FIND "${_trianglemesh_header}" "its_make_torus(double r, double h, double fa_major, double fa_minor)" _torus_split_steps_api)
if (_torus_split_steps_api GREATER -1)
    set_property(SOURCE test_trianglemesh.cpp APPEND PROPERTY COMPILE_DEFINITIONS
        ORCASLICER_TEST_TORUS_HAS_SPLIT_STEPS)
endif ()
unset(_trianglemesh_header)
if (SLIC3R_PCH AND NOT SLIC3R_SYNTAXONLY)
    add_precompiled_header(${_TEST_NAME}_tests ${CMAKE_SOURCE_DIR}/src/libslic3r/pchheader.hpp FORCEINCLUDE)
endif ()

set_property(TARGET ${_TEST_NAME}_tests PROPERTY FOLDER "tests")

orcaslicer_copy_test_dlls()

orcaslicer_discover_tests(${_TEST_NAME}_tests)

# Explicitly built by the inventory audit; it is not an extra Catch test.
add_executable(slicer_settings_inventory EXCLUDE_FROM_ALL settings_inventory_main.cpp)
target_link_libraries(slicer_settings_inventory libslic3r nlohmann_json)
target_include_directories(slicer_settings_inventory PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/deps_src)
set_property(TARGET slicer_settings_inventory PROPERTY FOLDER "tests")

# Focused Preset bundle tests, without duplicate CTest registration.
# Keep the four-line NanoSVG implementation available to linked libslic3r objects.
add_executable(libslic3r_preset_bundle_tests EXCLUDE_FROM_ALL
    test_preset_bundle_loading.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_preset_bundle_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_preset_bundle_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_preset_bundle_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_preset_bundle_tests)
slicer_enable_llvm_source_coverage(libslic3r_preset_bundle_tests)

# Focused preset collection contracts without duplicate CTest registration.
# Reuse the standalone NanoSVG provider required by the linked libslic3r archive.
add_executable(libslic3r_preset_collection_tests EXCLUDE_FROM_ALL
    test_preset_diff.cpp
    test_printer_preset_collection.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_preset_collection_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_preset_collection_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_preset_collection_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_preset_collection_tests)
slicer_enable_llvm_source_coverage(libslic3r_preset_collection_tests)

# Explicitly built .3mf format tests, without duplicate CTest registration.
# Reuse the standalone NanoSVG implementation needed by linked libslic3r objects.
add_executable(libslic3r_3mf_tests EXCLUDE_FROM_ALL
    test_3mf.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_3mf_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_3mf_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_3mf_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_3mf_tests)
slicer_enable_llvm_source_coverage(libslic3r_3mf_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_3mf_tests TEST_PREFIX "Focused3MF::")
endif()

# Focused AMF import and archive contracts. Reuse the standalone NanoSVG
# implementation needed by the linked Model import paths.
add_executable(libslic3r_amf_tests EXCLUDE_FROM_ALL
    test_amf.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_amf_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_amf_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_amf_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_amf_tests)
slicer_enable_llvm_source_coverage(libslic3r_amf_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_amf_tests TEST_PREFIX "FocusedAMF::")
endif()

# Explicitly built parser tests, without duplicate CTest registration.
add_executable(libslic3r_placeholder_parser_tests EXCLUDE_FROM_ALL test_placeholder_parser.cpp)
target_link_libraries(libslic3r_placeholder_parser_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_placeholder_parser_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_placeholder_parser_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_placeholder_parser_tests)
slicer_enable_llvm_source_coverage(libslic3r_placeholder_parser_tests)

# Explicitly built Model tests, without duplicate CTest registration.
# Reuse the standalone NanoSVG implementation needed by Model's import paths.
add_executable(libslic3r_model_tests EXCLUDE_FROM_ALL
    test_model.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_model_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_model_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_model_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_model_tests)
slicer_enable_llvm_source_coverage(libslic3r_model_tests)

# Focused ToolOrdering contracts, reusing the existing TU and NanoSVG implementation without CTest registration.
add_executable(libslic3r_toolordering_tests EXCLUDE_FROM_ALL
    test_toolordering_nozzle_group.cpp
    libslic3r_tests.cpp)
target_link_libraries(libslic3r_toolordering_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_toolordering_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_toolordering_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_toolordering_tests)
slicer_enable_llvm_source_coverage(libslic3r_toolordering_tests)

# Explicitly built Arachne contracts, without duplicate CTest registration.
add_executable(libslic3r_arachne_tests EXCLUDE_FROM_ALL test_arachne_walls.cpp)
target_link_libraries(libslic3r_arachne_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_arachne_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_arachne_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_arachne_tests)
slicer_enable_llvm_source_coverage(libslic3r_arachne_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_arachne_tests TEST_PREFIX "FocusedArachne::")
endif()

# Focused filesystem and utility contracts, without duplicate default CTest registration.
# Reuse the standalone NanoSVG implementation needed by linked libslic3r objects.
add_executable(libslic3r_utils_tests EXCLUDE_FROM_ALL
    test_utils.cpp
    libslic3r_tests.cpp)
target_link_libraries(libslic3r_utils_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_utils_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_utils_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_utils_tests)
slicer_enable_llvm_source_coverage(libslic3r_utils_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_utils_tests TEST_PREFIX "FocusedUtils::")
endif()

# Explicitly built texture-displacement contracts, without duplicate CTest registration.
# Model import paths need the existing standalone NanoSVG implementation.
add_executable(libslic3r_texture_displacement_tests EXCLUDE_FROM_ALL
    test_texture_displacement.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_texture_displacement_tests test_common libslic3r Catch2::Catch2WithMain)
set_property(TARGET libslic3r_texture_displacement_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_texture_displacement_tests)
slicer_enable_llvm_source_coverage(libslic3r_texture_displacement_tests)

# Explicitly built TextureToColor contracts, without duplicate CTest registration.
add_executable(libslic3r_texture_to_color_tests EXCLUDE_FROM_ALL
    test_texture_to_color_contracts.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_texture_to_color_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_texture_to_color_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_texture_to_color_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_texture_to_color_tests)
slicer_enable_llvm_source_coverage(libslic3r_texture_to_color_tests)

# Explicitly built TextureBake stage-debug contracts, without duplicate CTest registration.
add_executable(libslic3r_texture_bake_debug_tests EXCLUDE_FROM_ALL test_texture_bake_debug.cpp)
target_link_libraries(libslic3r_texture_bake_debug_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_texture_bake_debug_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_texture_bake_debug_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_texture_bake_debug_tests)
slicer_enable_llvm_source_coverage(libslic3r_texture_bake_debug_tests)

# Focused ISO 8601 millisecond conversion contracts, without duplicate CTest registration.
add_executable(libslic3r_timeutils_tests EXCLUDE_FROM_ALL test_timeutils.cpp)
target_link_libraries(libslic3r_timeutils_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_timeutils_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_timeutils_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_timeutils_tests)
slicer_enable_llvm_source_coverage(libslic3r_timeutils_tests)

# Focused flush volume and predictor contracts, without duplicate CTest registration.
add_executable(libslic3r_flush_volume_tests EXCLUDE_FROM_ALL
    test_flush_volume_contracts.cpp
    test_flush_vol_predictor.cpp)
target_link_libraries(libslic3r_flush_volume_tests test_common libslic3r slic3r_test_color_support Catch2::Catch2WithMain)
target_include_directories(libslic3r_flush_volume_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_flush_volume_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_flush_volume_tests)
slicer_enable_llvm_source_coverage(libslic3r_flush_volume_tests)

# Explicitly built PNG writer/scaling tests, without duplicate CTest registration.
add_executable(libslic3r_png_tests EXCLUDE_FROM_ALL test_png_read_write.cpp)
target_link_libraries(libslic3r_png_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_png_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_png_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_png_tests)
slicer_enable_llvm_source_coverage(libslic3r_png_tests)

# Focused SL1 archive and raster settings contracts, without duplicate CTest registration.
# Keep the standalone NanoSVG implementation TU available to linked libslic3r objects.
add_executable(libslic3r_sl1_raster_settings_tests EXCLUDE_FROM_ALL
    test_sl1.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_sl1_raster_settings_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_sl1_raster_settings_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_sl1_raster_settings_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_sl1_raster_settings_tests)
slicer_enable_llvm_source_coverage(libslic3r_sl1_raster_settings_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_sl1_raster_settings_tests TEST_PREFIX "FocusedSL1Raster::")
endif ()

# Focused SVG export and import contracts, without duplicate CTest registration.
# Keep the standalone NanoSVG implementation TU used by SVG import tests.
add_executable(libslic3r_svg_tests EXCLUDE_FROM_ALL
    test_svg.cpp
    test_svg_import.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_svg_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_svg_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_svg_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_svg_tests)
slicer_enable_llvm_source_coverage(libslic3r_svg_tests)

# Explicitly built orientation contracts, without duplicate CTest registration.
add_executable(libslic3r_orient_tests EXCLUDE_FROM_ALL
    test_orient.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_orient_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_orient_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_orient_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_orient_tests)
slicer_enable_llvm_source_coverage(libslic3r_orient_tests)

# Explicitly built ExPolygon contract tests, without duplicate CTest registration.
add_executable(libslic3r_expolygon_tests EXCLUDE_FROM_ALL
    test_expolygon_contracts.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_expolygon_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_expolygon_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_expolygon_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_expolygon_tests)
slicer_enable_llvm_source_coverage(libslic3r_expolygon_tests)

# Explicitly built EdgeGrid tests, without duplicate CTest registration.
add_executable(libslic3r_edgegrid_tests EXCLUDE_FROM_ALL
    test_edge_grid.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_edgegrid_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_edgegrid_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_edgegrid_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_edgegrid_tests)
slicer_enable_llvm_source_coverage(libslic3r_edgegrid_tests)

# Explicitly built utility contracts, without duplicate CTest registration.
add_executable(libslic3r_filament_group_utils_tests EXCLUDE_FROM_ALL
    test_filament_group_utils.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_filament_group_utils_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_filament_group_utils_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_filament_group_utils_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_filament_group_utils_tests)
slicer_enable_llvm_source_coverage(libslic3r_filament_group_utils_tests)

# Keep the shared polygon fixtures available to the focused geometry tests.
add_executable(libslic3r_geometry_tests EXCLUDE_FROM_ALL
    test_geometry.cpp
    test_point.cpp
    test_polygon.cpp
    test_trianglemesh_slicer.cpp
    ../libnest2d/printer_parts.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_geometry_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_geometry_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_geometry_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_geometry_tests)
slicer_enable_llvm_source_coverage(libslic3r_geometry_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_geometry_tests TEST_PREFIX "FocusedGeometry::")
endif()

# Explicitly built Voronoi tests, without duplicate CTest registration.
add_executable(libslic3r_voronoi_tests EXCLUDE_FROM_ALL
    test_voronoi.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_voronoi_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_voronoi_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_voronoi_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_voronoi_tests)
slicer_enable_llvm_source_coverage(libslic3r_voronoi_tests)

# Focused Config tests, with opt-in CTest registration.
# Reuse the standalone NanoSVG implementation TU needed by linked libslic3r objects.
add_executable(libslic3r_config_tests EXCLUDE_FROM_ALL
    test_config.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_config_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_config_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_config_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_config_tests)
slicer_enable_llvm_source_coverage(libslic3r_config_tests)
if (SLICER_ENABLE_FOCUSED_PR_CTEST_DISCOVERY)
    orcaslicer_discover_tests(libslic3r_config_tests TEST_PREFIX "FocusedConfig::")
endif()

# Focused config-variant tests, without duplicate CTest registration.
# Use the standalone NanoSVG provider required by the linked libslic3r archive.
add_executable(libslic3r_config_variant_expansion_tests EXCLUDE_FROM_ALL
    test_config_variant_expansion.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_config_variant_expansion_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_config_variant_expansion_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_config_variant_expansion_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_config_variant_expansion_tests)
slicer_enable_llvm_source_coverage(libslic3r_config_variant_expansion_tests)


# Explicitly built SurfaceCollection contracts, without duplicate CTest registration.
# The standalone NanoSVG implementation satisfies SVG symbols pulled by libslic3r.
add_executable(libslic3r_surface_collection_tests EXCLUDE_FROM_ALL
    test_surface_collection.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_surface_collection_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_surface_collection_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_surface_collection_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_surface_collection_tests)
slicer_enable_llvm_source_coverage(libslic3r_surface_collection_tests)

# Focused TriangleMesh contracts, without duplicate CTest registration.
# Keep the established FFF test helpers and printer-parts fixture object available.
add_executable(libslic3r_trianglemesh_tests EXCLUDE_FROM_ALL
    test_trianglemesh.cpp
    ../fff_print/fff_print_tests.cpp
    ../fff_print/test_helpers.cpp
    ../libnest2d/printer_parts.cpp)
target_link_libraries(libslic3r_trianglemesh_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_trianglemesh_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_trianglemesh_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_trianglemesh_tests)
slicer_enable_llvm_source_coverage(libslic3r_trianglemesh_tests)

# Focused TriangleMeshSlicer contour-repair contracts, without duplicate CTest registration.
# Reuse the standalone NanoSVG implementation needed by linked libslic3r objects.
add_executable(libslic3r_trianglemesh_slicer_tests EXCLUDE_FROM_ALL
    test_trianglemesh_slicer.cpp
    ../fff_print/fff_print_tests.cpp)
target_link_libraries(libslic3r_trianglemesh_slicer_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_trianglemesh_slicer_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_trianglemesh_slicer_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_trianglemesh_slicer_tests)
slicer_enable_llvm_source_coverage(libslic3r_trianglemesh_slicer_tests)

# Focused ZIP-path and archive-diagnostic contracts, without duplicate CTest registration.
# Reuse the accepted FFF helper/printer-parts link support for the full test TU.
add_executable(libslic3r_miniz_extension_tests EXCLUDE_FROM_ALL
    test_miniz_extension.cpp
    ../fff_print/fff_print_tests.cpp
    ../fff_print/test_helpers.cpp
    ../libnest2d/printer_parts.cpp)
target_link_libraries(libslic3r_miniz_extension_tests test_common libslic3r Catch2::Catch2WithMain)
target_include_directories(libslic3r_miniz_extension_tests PRIVATE ${CMAKE_SOURCE_DIR}/src)
set_property(TARGET libslic3r_miniz_extension_tests PROPERTY FOLDER "tests")
orcaslicer_copy_test_dlls(libslic3r_miniz_extension_tests)
slicer_enable_llvm_source_coverage(libslic3r_miniz_extension_tests)
