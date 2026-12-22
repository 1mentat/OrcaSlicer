#include <array>
#include <sstream>
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include <initializer_list>
#include "libslic3r/MultiNozzleUtils.hpp"
#include <numeric>
#include <optional>
#include <tuple>
#include "libslic3r/GCode/WipeTower2.hpp"
#include <limits>
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/GCode/ToolOrdering.hpp"
#include "libslic3r/CustomGCode.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Flow.hpp"
#include <cmath>
#include <cctype>
#include <string_view>
#include <set>
#include <utility>
#include <stdexcept>
#include <algorithm>
#include <catch2/catch_all.hpp>

#include "libslic3r/Config.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include <cstddef>
#include <initializer_list>
#include <limits>
#include "libslic3r/Model.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Machine.hpp"
#include "libslic3r/Print.hpp"
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCode/WipeTower.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r/ModelArrange.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Slicing.hpp"

#include "test_helpers.hpp"
#include "test_utils.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;
using namespace Slic3r::Test;

// Taken from the config enum map rather than hand-listed, so a flavor added to GCodeFlavor later
// is covered here without editing this file.
static std::vector<GCodeFlavor> non_klipper_flavors()
{
    std::vector<GCodeFlavor> flavors;
    for (const auto &[name, value] : ConfigOptionEnum<GCodeFlavor>::get_enum_values())
        if (GCodeFlavor(value) != gcfKlipper)
            flavors.push_back(GCodeFlavor(value));
    return flavors;
}

static std::string flavor_name(GCodeFlavor flavor)
{
    return ConfigOptionEnum<GCodeFlavor>::get_enum_names()[int(flavor)];
}

TEST_CASE("Klipper flushes the wipe tower planner queue with M400", "[WipeTower]")
{
    CHECK(std::string(flush_planner_queue_command(gcfKlipper)) == "M400\n");
}

TEST_CASE("Other flavors flush the wipe tower planner queue with a zero dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(std::string(flush_planner_queue_command(flavor)) == "G4 S0\n");
}

// 1.5s is exactly representable as a float, so neither form can drift when rounded.
TEST_CASE("Klipper waits in the wipe tower with a millisecond dwell", "[WipeTower]")
{
    CHECK(wait_command(gcfKlipper, 1.5f) == "G4 P1500\n");
}

TEST_CASE("Other flavors wait in the wipe tower with a seconds dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(wait_command(flavor, 1.5f) == "G4 S1.500\n");
}

// The prime tower is validated against the real printable outline, so the placement clamps have to
// agree with it wherever that outline is not a rectangle. A regular hexagon inscribed in a 200mm
// circle stands in for the shipped delta beds.
TEST_CASE("The wipe tower placement clamp follows a non-rectangular bed outline", "[WipeTower]")
{
    const coord_t margin = scaled<coord_t>(1.);
    auto square_at = [](double x, double y, double side) {
        return BoundingBox(Point::new_scale(x, y), Point::new_scale(x + side, y + side));
    };
    // Does the footprint, padded by pad, sit inside the outline once the returned move is applied?
    auto lands_inside = [](BoundingBox box, const Polygons &bed, const Vec2f &move, coord_t pad) {
        box.translate(Point::new_scale(move.x(), move.y()));
        return diff(Polygons{box.inflated(pad).polygon()}, bed).empty();
    };

    const Polygons hex_bed{make_circle_num_segments(scaled<double>(100.), 6)};
    const Polygons square_bed{Polygon::new_scale(Pointfs{{0., 0.}, {200., 0.}, {200., 200.}, {0., 200.}})};

    SECTION("a rectangular bed is left to the bounding box clamp") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(50., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // Dragging the tower off one edge may not pull it away from the other, or it would jump out from
    // under the cursor instead of sliding along the edge.
    SECTION("only the violated axis is clamped") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(185., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(-16., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint already inside the outline is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-15., -15., 30.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint in the bounding box corner is pulled onto the bed") {
        const BoundingBox box = square_at(55., 50., 30.);
        REQUIRE_FALSE(lands_inside(box, hex_bed, Vec2f::Zero(), margin)); // in the bbox, off the hexagon
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, margin), margin));
    }

    // An unresolved auto brim width reaches the drag clamp as a negative margin. Padding by it would
    // shrink the footprint and hand back a position the slice validation still rejects.
    SECTION("a negative margin still lands the footprint inside the outline") {
        const BoundingBox box = square_at(55., 50., 30.);
        const coord_t     brim = scaled<coord_t>(-0.5);
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, brim), 0));
    }

    SECTION("a footprint too large for the bed is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-200., -200., 400.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }
}

// The cases above only exercise the helpers in isolation. The one below slices a real
// two-filament print, so it also covers the binding constraint of both changes: that the
// configured `gcode_flavor` reaches the wipe tower writer and lands in the exported G-code.

// The G-code inside each WIPE_TOWER_START/WIPE_TOWER_END pair, concatenated, so an M400 emitted
// outside the tower (e.g. GCodeProcessor's pre-heat injector) cannot create a false match.
static std::string wipe_tower_regions(const std::string &gcode)
{
    const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    std::string regions;
    size_t pos = 0;
    while (true) {
        size_t start = gcode.find(start_tag, pos);
        if (start == std::string::npos)
            break;
        size_t end = gcode.find(end_tag, start);
        if (end == std::string::npos)
            break;
        regions.append(gcode, start, end - start);
        pos = end + 1;
    }
    return regions;
}

// A per-layer toolchange between the wall and infill filaments, same shape as
// test_multifilament.cpp's "Each feature prints with its assigned filament", so the wipe tower
// runs its toolchange path (and so `flush_planner_queue()`) on every layer.
static DynamicPrintConfig wipe_tower_toolchange_config(const std::string &gcode_flavor)
{
    return multifilament_config(2, {
        { "sparse_infill_filament_id",  1 },
        { "internal_solid_filament_id", 1 },
        { "top_surface_filament_id",    1 },
        { "bottom_surface_filament_id", 1 },
        { "outer_wall_filament_id",     2 },
        { "inner_wall_filament_id",     2 },
        { "enable_prime_tower",         true },
        { "wipe_tower_x",               50 }, // inside the 200x200 test bed
        { "wipe_tower_y",               50 }, // (the default y, 220, is not)
        { "layer_height",               0.3 },
        { "gcode_flavor",               gcode_flavor },
    });
}

// Slices a 10mm cube under `config`. Not plain Test::slice: a brand-new Print's first `apply()`
// counts one filament in use, and DynamicPrintConfig::normalize_fdm_2's single-filament rule then
// clears `enable_prime_tower`. A second apply, once init_print's regions have settled, sees both
// filaments and the tower survives.
static std::string slice_with_prime_tower(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    return gcode(print);
}

// change_filament_gcode for the Klipper sections: a marker comment, so no slicer output changes.
static const char *const toolchange_mark = "; TOOLCHANGE_MARK\n";

// On Klipper the tower syncs motion only right before a temperature command and, with
// `sync_before_change`, once per toolchange at the end of the unload, so change_filament_gcode
// can't run while the unload is still queued. Any other M400 just stalls the toolhead.
static bool m400_only_where_needed(const std::string &gcode, bool sync_before_change)
{
    bool synced = false; // a bare M400 since the last change_filament_gcode
    std::istringstream lines(gcode);
    for (std::string line, prev; std::getline(lines, line); prev = line) {
        if (prev == "M400" && line.rfind("M104", 0) != 0 && line.rfind("M109", 0) != 0) {
            if (!sync_before_change || synced)
                return false;
            synced = true;
        }
        if (line.find("; TOOLCHANGE_MARK") != std::string::npos) {
            if (sync_before_change && !synced)
                return false;
            synced = false;
        }
    }
    return true;
}

// The cooldown back to the base temperature after an interface wipe closes the toolchange, so a
// wipe tower region ends right after it. Returns how many there are, or 0 if any of them is synced.
static size_t unsynced_interface_cooldowns(const std::string &tower)
{
    const std::string next_region = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    size_t cooldowns = 0;
    for (size_t pos = tower.find("\nM104 "); pos != std::string::npos; pos = tower.find("\nM104 ", pos + 1)) {
        const size_t eol = tower.find('\n', pos + 1);
        if (eol == std::string::npos
            || (tower.compare(eol + 1, std::string::npos, ";") != 0 && tower.compare(eol + 1, next_region.size(), next_region) != 0))
            continue; // not the last line of its region
        if (pos >= 4 && tower.compare(pos - 4, 4, "M400") == 0)
            return 0;
        ++cooldowns;
    }
    return cooldowns;
}

// The wipe tower regions of a slice under `config`. Post-processed tower moves start with "G1  "
// (two spaces); a bare "G1 Y" is a move glued to a placeholder line, which skipped
// post_process_wipe_tower_moves and kept tower-local coordinates.
static std::string sliced_wipe_tower(const DynamicPrintConfig &config)
{
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_FALSE(tower.empty());
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("\nG1 Y"));
    return tower;
}

// Two filaments on a rack of two hotends on one toolhead, changing filament on every layer.
static DynamicPrintConfig one_toolhead_rack_config()
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "extruder_max_nozzle_count", "2" },
        { "handle_hotend_as_extruder", true },
    });
    return config;
}

TEST_CASE("A one-toolhead hotend rack writes every nozzle change the tower plans", "[WipeTower]")
{
    // nozzle_diameter has one entry per toolhead, so a rack on one toolhead has one entry and its nozzle changes
    // must not depend on that count.
    const DynamicPrintConfig config = one_toolhead_rack_config();
    Print print;
    print.set_machine(Machine::from_bambu_flag(true));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const std::string output = gcode(print);

    size_t planned = 0;
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes)
        for (const WipeTower::ToolChangeResult &tcr : layer)
            if (!tcr.nozzle_change_result.gcode.empty())
                ++planned;
    REQUIRE(planned > 1);

    const std::string start_tag = ";" + GCodeProcessor::Nozzle_Change_Start_Tag;
    size_t written = 0;
    std::istringstream lines(output);
    for (std::string line; std::getline(lines, line);)
        if (line.rfind(start_tag, 0) == 0)
            ++written;
    CHECK(written == planned);
}

// From #18241. The limits fit this tower's prime volume and line width.
TEST_CASE("Rack hotends use their normal prime volume and configured tower geometry", "[WipeTower][Regression]")
{
    const bool line_ironing = GENERATE(false, true);
    CAPTURE(line_ironing);
    constexpr double filament_area = PI * 1.75 * 1.75 / 4.;
    constexpr double layer_height = 0.2;
    constexpr double line_width = 0.8;
    constexpr double filament_flow = 15.;
    constexpr double feedrate_factor = 0.8;
    constexpr double line_area = layer_height * (line_width - layer_height * (1. - PI / 4.));
    constexpr double target_feedrate = filament_flow * feedrate_factor * 60. / line_area;

    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "layer_height", layer_height },
        { "initial_layer_print_height", layer_height },
        { "extruder_max_nozzle_count", "2" },
        { "handle_hotend_as_extruder", true },
        { "filament_prime_volume", "30,30" },
        { "filament_prime_volume_nc", "60,60" },
        { "filament_max_volumetric_speed", "15,15" },
        { "filament_prime_tower_speed_factor_curve", "0.50, 1;0.50, 1" },
        { "machine_max_speed_x", "200,200" },
        { "machine_max_speed_y", "200,200" },
        { "prime_tower_width", 60. },
        { "prime_tower_skip_points", true },
        { "prime_tower_line_width", line_width },
        { "prime_tower_feedrate_factor", feedrate_factor },
        { "prime_tower_line_ironing", line_ironing },
        { "use_relative_e_distances", true },
    });
    Print print;
    print.set_machine(Machine::from_bambu_flag(true));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    const std::string output = gcode(print);

    const std::string wipe_tag = ";" + GCodeProcessor::Toolchange_Wipe_Tag + " CT0 FL0";
    const std::string wipe_end = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, true);
    GCodeReader parser;
    parser.apply_config(config);
    bool in_wipe = false;
    bool uses_configured_width = false;
    bool has_ironing_move = false;
    double filament_length = 0.;
    size_t ordinary_wipes = 0;
    size_t wipe_lines = 0;
    parser.parse_buffer(output, [&](GCodeReader &reader, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw == wipe_tag) {
            in_wipe = true;
            filament_length = 0.;
            wipe_lines = 0;
        } else if (in_wipe && raw == wipe_end) {
            const double volume = filament_length * filament_area;
            CHECK(volume > 25.);
            CHECK(volume < 45.); // Room for the full wipe strokes without using the 60 mm³ carousel prime.
            CHECK(wipe_lines > 1);
            in_wipe = false;
            ++ordinary_wipes;
        } else if (in_wipe && line.cmd_is("G1") && (line.has_x() || line.has_y())) {
            if (line.extruding(reader)) {
                const double length = line.dist_E(reader);
                const double distance = line.dist_XY(reader);
                filament_length += length;
                if (distance > 10.) {
                    const double width = length * filament_area / (distance * layer_height) + layer_height * (1. - PI / 4.);
                    uses_configured_width |= std::abs(width - line_width) < 0.005;
                }
                // Every stroke moves in X and the steps between them only in Y. The first stroke starts where the
                // hotend swap left the nozzle, so it is told by its X word rather than by its length.
                if (line.has_x()) {
                    // Ironing can split the first stroke into multiple moves. With ironing off,
                    // each X move is a full stroke and can be matched to the configured ramp.
                    if (!line_ironing) {
                        const double expected_feedrate = wipe_lines == 0 ? 0.5 * target_feedrate : target_feedrate;
                        CHECK_THAT(line.new_F(reader), Catch::Matchers::WithinAbs(expected_feedrate, 1.));
                    }
                    ++wipe_lines;
                }
            } else if (!line.has_e() && raw.find(" F600") != std::string_view::npos)
                has_ironing_move = true;
        }
    });
    CHECK(ordinary_wipes > 1);
    CHECK_FALSE(in_wipe);
    CHECK(uses_configured_width);
    CHECK(has_ironing_move == line_ironing);
}

TEST_CASE("Tower consumption is classified separately for each printer kind", "[WipeTower][Regression]")
{
    const auto [is_bbl, tower_type] = GENERATE(table<bool, std::string>({
        { false, "type1" }, { false, "type2" }, { true, "type1" } }));
    CAPTURE(is_bbl, tower_type);

    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", tower_type } });
    Print print;
    print.set_machine(Machine::from_bambu_flag(is_bbl));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();

    GCodeProcessorResult result;
    gcode(print, &result);
    const auto &statistics = result.print_statistics;
    REQUIRE(statistics.wipe_tower_volumes_per_extruder.size() == 2);
    for (size_t filament_id : { size_t(0), size_t(1) }) {
        CAPTURE(filament_id);
        REQUIRE(statistics.wipe_tower_volumes_per_extruder.count(filament_id) == 1);
        CHECK(statistics.wipe_tower_volumes_per_extruder.at(filament_id) > 0.);
        REQUIRE(statistics.model_volumes_per_extruder.count(filament_id) == 1);
        CHECK(statistics.model_volumes_per_extruder.at(filament_id) > 0.);
    }
}

// The points of the first wipe after each prime tower region, in G-code coordinates.
static std::vector<Vec2d> wipes_after_tower(const std::string &gcode)
{
    const std::string &tower_start = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &tower_end   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    const std::string &wipe_start  = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Start, false);
    const std::string &wipe_end    = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_End, false);
    std::vector<Vec2d> points;
    for (size_t pos = gcode.find(tower_end); pos != std::string::npos; pos = gcode.find(tower_end, pos + 1)) {
        const size_t start = gcode.find(wipe_start, pos);
        const size_t end   = gcode.find(wipe_end, start);
        if (start == std::string::npos || end == std::string::npos || gcode.find(tower_start, pos) < start)
            continue;
        GCodeReader reader;
        reader.parse_buffer(gcode.substr(start, end - start), [&points](GCodeReader &, const GCodeReader::GCodeLine &line) {
            if (line.has_x() && line.has_y())
                points.emplace_back(double(line.x()), double(line.y()));
        });
    }
    return points;
}

TEST_CASE("A Type1 tower wipes the same way after a toolchange on every plate", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" }, { "wipe", "1" }, { "wipe_distance", "2" } });
    auto tower_wipes = [&config](const Vec3d &plate_origin) {
        Print print;
        Model model;
        init_print({ cube(10) }, print, model, config);
        print.apply(model, config);
        // The tower position is relative to the plate, so its G-code is the same on every plate.
        print.set_plate_origin(plate_origin);
        return wipes_after_tower(gcode(print));
    };
    const std::vector<Vec2d> first_plate = tower_wipes(Vec3d::Zero());
    const std::vector<Vec2d> other_plate = tower_wipes(Vec3d(300., 300., 0.));
    REQUIRE_FALSE(first_plate.empty());
    REQUIRE(other_plate.size() == first_plate.size());
    for (size_t i = 0; i < first_plate.size(); ++i) {
        CAPTURE(i);
        CHECK_THAT(other_plate[i].x(), Catch::Matchers::WithinAbs(first_plate[i].x(), 0.01));
        CHECK_THAT(other_plate[i].y(), Catch::Matchers::WithinAbs(first_plate[i].y(), 0.01));
    }
}

static std::vector<double> lowest_purge_y_per_toolchange(const std::string &gcode)
{
    const std::string purge_start = ";" + GCodeProcessor::Toolchange_Wipe_Tag;
    const std::string purge_end   = "; CP TOOLCHANGE END";
    std::vector<double> rows;
    for (size_t pos = gcode.find(purge_start); pos != std::string::npos; pos = gcode.find(purge_start, pos + 1)) {
        const size_t end = gcode.find(purge_end, pos);
        REQUIRE(end != std::string::npos);
        double lowest = std::numeric_limits<double>::max();
        GCodeReader reader;
        reader.parse_buffer(gcode.substr(pos, end - pos), [&lowest](GCodeReader &parser, const GCodeReader::GCodeLine &line) {
            if (line.has_e() && line.e() > 0.f)
                lowest = std::min(lowest, double(line.new_Y(parser)));
        });
        rows.push_back(lowest);
    }
    return rows;
}

TEST_CASE("A Type 1 tower without sparse layers purges its first layer from the front of the tower", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" },
                                    { "wipe_tower_no_sparse_layers", "1" },
                                    { "layer_height", "0.2" },
                                    { "enable_support", "1" },
                                    { "raft_layers", "2" },
                                    { "support_filament", "1" },
                                    { "support_interface_filament", "1" } });
    const std::vector<double> rows = lowest_purge_y_per_toolchange(slice_with_prime_tower(config));
    REQUIRE(rows.size() > 2);
    // With one tool change per layer, every purge's lowest row is the front of the tower.
    const double front = *std::min_element(rows.begin(), rows.end());
    const double line_width = 0.5;
    for (size_t i = 0; i < rows.size(); ++i) {
        CAPTURE(i);
        CHECK_THAT(rows[i], Catch::Matchers::WithinAbs(front, line_width));
    }
}

TEST_CASE("The wipe tower's toolchange planner flush follows the gcode flavor", "[WipeTower]")
{
    SECTION("klipper") {
        const std::string tower_type = GENERATE("type1", "type2");
        CAPTURE(tower_type);
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "wipe_tower_type", tower_type }, { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("G4 S0"));
        // Only type2 syncs at the end of the unload; type1's toolchange_Unload is compiled out.
        CHECK(m400_only_where_needed(tower, tower_type == std::string("type2")));
    }
    SECTION("marlin") {
        const std::string tower = sliced_wipe_tower(wipe_tower_toolchange_config("marlin"));
        CHECK_THAT(tower, Catch::Matchers::ContainsSubstring("G4 S0"));
        CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("M400"));
    }
    SECTION("klipper, single extruder multi material") {
        // The SEMM path changes the temperature inside the tower; the sync before M104 must stay.
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "single_extruder_multi_material", "1" }, { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK_THAT(tower, Catch::Matchers::ContainsSubstring("M400\nM104"));
        CHECK(m400_only_where_needed(tower, true));
    }
    SECTION("klipper, tower interface features") {
        // The interface M109 is stripped from the tower by GCode.cpp; its sync line must go with it.
        // The cooldown back to the base temperature after the wipe isn't synced either; other M104s
        // (the single extruder multi material path of this config) still are.
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "enable_tower_interface_features", "1" },
                                        { "nozzle_temperature_range_high", "250,250" },
                                        { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK(m400_only_where_needed(tower, true));
        CHECK(unsynced_interface_cooldowns(tower) > 0);
    }
}

TEST_CASE("A Type 1 tower reheats for the purge without stopping the toolhead", "[WipeTower][Regression]")
{
    const std::string flavor = GENERATE("marlin", "klipper");
    CAPTURE(flavor);
    DynamicPrintConfig config = wipe_tower_toolchange_config(flavor);
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" }, { "filament_cooling_before_tower", "10,10" } });
    const std::string tower = sliced_wipe_tower(config);
    const std::string reheat = ";Wipe tower reheat before wipe";
    size_t reheats = 0;
    for (size_t pos = tower.find(reheat); pos != std::string::npos; pos = tower.find(reheat, pos + 1), ++reheats) {
        const size_t line_start = tower.rfind('\n', pos);
        REQUIRE(line_start != std::string::npos);
        CHECK(tower.compare(line_start + 1, 4, "M104") == 0);
        CHECK(tower.compare(line_start >= 4 ? line_start - 4 : 0, 4, "M400") != 0);
    }
    CHECK(reheats > 0);
}

TEST_CASE("The wipe tower sets Klipper's acceleration and accel_to_decel on one line", "[WipeTower]")
{
    // On separate lines, current Klipper finds nothing it reads on the ACCEL_TO_DECEL one and 0.13
    // derives the cruise ratio from the acceleration before the change.
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 2 towers leave the acceleration to the main G-code writer.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" },
                                    { "accel_to_decel_enable", "1" }, { "accel_to_decel_factor", "50%" },
                                    { "default_acceleration", "1000" }, { "travel_acceleration", "2000" },
                                    { "machine_max_acceleration_extruding", "5000" } });
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_THAT(tower, Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL="));
    CHECK_THAT(tower, Catch::Matchers::ContainsSubstring(" MINIMUM_CRUISE_RATIO=0.5\n"));
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL_TO_DECEL") &&
                      !Catch::Matchers::ContainsSubstring("M204"));
}

TEST_CASE("The wipe tower's G-code moves keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    // The GUI slices on a thread that keeps the user's numeric locale.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 1 towers join their toolchange blocks with a travel move of their own.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    const std::string gcode = slice_with_prime_tower(config);
    REQUIRE_FALSE(wipe_tower_regions(gcode).empty());
    std::istringstream lines(gcode);
    for (std::string line; std::getline(lines, line);)
        if (! line.empty() && line.front() == 'G' && line.find(',') != std::string::npos)
            FAIL_CHECK(line);
}

TEST_CASE("The wipe tower's flow tags keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    const bool is_bbl = GENERATE(false, true);
    CAPTURE(is_bbl);
    // GCodeProcessor parses these values with the C locale: a comma makes it log an error and
    // ignore the tag, leaving the extrusion width and height it assumes to its own defaults.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    Print print;
    print.set_machine(Machine::from_bambu_flag(is_bbl));
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    std::string tower_gcode;
    for (const auto &layer : print.wipe_tower_data().tool_changes)
        for (const auto &change : layer)
            tower_gcode += change.gcode;
    // The width and height tags are both written by the writer's constructor, before the
    // tower's start tag, so scan the complete tower blocks without the model's tags.
    const std::string height_tag = is_bbl ? "; LAYER_HEIGHT: " : ";HEIGHT:";
    const std::string width_tag  = is_bbl ? "; LINE_WIDTH: " : ";WIDTH:";
    size_t heights = 0;
    size_t widths  = 0;
    std::istringstream lines(tower_gcode);
    for (std::string line; std::getline(lines, line);) {
        const bool is_height = line.compare(0, height_tag.size(), height_tag) == 0;
        const bool is_width  = line.compare(0, width_tag.size(), width_tag) == 0;
        if (! is_height && ! is_width)
            continue;
        if (is_height)
            ++heights;
        else
            ++widths;
        if (line.find(',') != std::string::npos)
            FAIL_CHECK(line);
    }
    CHECK(heights > 0);
    CHECK(widths > 0);
}

// What Print feeds the shared estimate. The libslic3r WipeTowerEstimate cases cannot see this:
// they call the estimator directly. The estimate counts the filaments the print really uses,
// so the two-filament shape gives the outer wall the second one.
static DynamicPrintConfig tower_estimate_config(const char *wall_type, unsigned int filaments = 2)
{
    // 100 mm3 per purge on a 50 mm wide tower: one purge is 100/(layer_height * 50) of depth.
    return multifilament_config(filaments, {
        { "outer_wall_filament_id",         filaments == 2 ? "2" : "1" },
        { "enable_prime_tower",             "1"       },
        { "wipe_tower_wall_type",           wall_type },
        { "prime_tower_width",              "50"      },
        { "prime_volume",                   "100"     },
        { "prime_tower_infill_gap",         "100%"    },
        { "prime_tower_brim_width",         "3"       },
        { "purge_in_prime_tower",           "0"       },
        { "single_extruder_multi_material", "0"       },
        { "timelapse_type",                 "0"       },
        { "layer_height",                   "0.2"     },
        { "enable_wrapping_detection",      "0"       },
        { "raft_layers",                    "0"       } });
}

// The filament a Type 1 tower extrudes for two 20 mm cubes on filaments 1 and 2, so every layer changes
// filament, given the process prime volume and the prime volume of each filament.
static double type1_tower_filament(const char *prime_volume, const char *filament_prime_volume)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "wipe_tower_type",       "type1" },
                                    { "prime_volume",          prime_volume },
                                    { "filament_prime_volume", filament_prime_volume },
                                    { "wipe_tower_x",          "120" },
                                    { "wipe_tower_y",          "120" } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    Print print;
    Model model;
    init_print({ cube(20), cube(20) }, print, model, config, &overrides);
    const std::string gcode = Slic3r::Test::gcode(print);

    // The filament extruded under the prime tower's role tag.
    double      extruded = 0.;
    bool        in_tower = false;
    GCodeReader parser;
    parser.apply_config(print.config());
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self))
            extruded += line.dist_E(self);
    });
    return extruded;
}

TEST_CASE("The Type 1 tower purges the prime volume of each filament, not the process one", "[WipeTower]")
{
    const double filament_45 = type1_tower_filament("45", "45,45");
    REQUIRE(filament_45 > 0.);
    CHECK_THAT(type1_tower_filament("5", "45,45"), Catch::Matchers::WithinRel(filament_45, 1e-6));
    CHECK_THAT(type1_tower_filament("60", "45,45"), Catch::Matchers::WithinRel(filament_45, 1e-6));
    CHECK(type1_tower_filament("45", "15,15") < filament_45);
}

TEST_CASE("The tower is sized for the thinnest layer any object on the plate is sliced at", "[WipeTower]")
{
    // The tower has to survive its thinnest layer, so an override finer than the preset drives
    // the estimate even on the second object. Two 20 mm cubes, the second at 0.1 mm.
    const DynamicPrintConfig config = tower_estimate_config("rectangle");
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {}, { { "layer_height", "0.1" } } };

    Print print;
    Model model;
    init_print({ cube(20), cube(20) }, print, model, config, &overrides);

    // One purge at 0.1 mm: 100 / (0.1 * 50) = 20 mm, above the 20 mm-tall tower's stability
    // floor. At the preset's 0.2 mm it would be half that, so the two are easy to tell apart.
    const float floor_20mm = WipeTower::get_limit_depth_by_height(20.f);
    REQUIRE(floor_20mm < 10.f);
    CHECK_THAT(print.wipe_tower_data(2).depth, Catch::Matchers::WithinAbs(20., 1e-4));
}

// A 20 mm and a 10 mm tall box sharing one variable layer height profile: 0.2 mm layers up to
// 5 mm, thinning to 0.1 mm at 10 mm and staying there. `fit` says whether the lower box gets the
// profile cut to its own height, or the tall box's profile as it is. Each box prints with its own
// filament, which is what makes the tower real.
static std::string validate_two_heights_with_variable_layers(bool fit, bool precise_z_height = false,
                                                             std::vector<StringObjectException> *warnings = nullptr)
{
    const DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",         "1"         },
        { "wipe_tower_x",               "50"        }, // inside the 200x200 test bed
        { "wipe_tower_y",               "50"        }, // (the default y, 220, is not)
        { "layer_change_gcode",         "G92 E0\n" }, // validate() wants the relative-E reset
        { "layer_height",               "0.2"       },
        { "initial_layer_print_height", "0.2"       },
        { "precise_z_height",           precise_z_height ? "1" : "0" },
        { "raft_layers",                "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{ { { "extruder", "1" } }, { { "extruder", "2" } } };
    const std::vector<coordf_t> profile = { 0., 0.2, 5., 0.2, 10., 0.1, 20., 0.1 };

    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ make_cube(20, 20, 20), make_cube(20, 20, 10) }, print, model, config, &overrides);
    model.objects[0]->layer_height_profile.set(profile);
    model.objects[1]->layer_height_profile.set(fit ? layer_height_profile_fit_to_height(profile, 10.) : profile);
    print.apply(model, config);
    REQUIRE(print.has_wipe_tower());
    // Precise Z height would fit the last layers of each box to its own height, so it is left out when it is on.
    REQUIRE(print.precise_z_height_overridden() == precise_z_height);
    // Leaving it out slices the boxes again, which must not leave them without slicing parameters.
    for (const PrintObject *object : print.objects())
        REQUIRE(object->slicing_parameters().valid);
    return print.validate(warnings).string;
}

TEST_CASE("Objects of different heights keep the prime tower when they share a variable layer height profile", "[WipeTower]")
{
    CHECK_THAT(validate_two_heights_with_variable_layers(true), !Catch::Matchers::ContainsSubstring("layer height"));
}

TEST_CASE("Precise Z height is left out when objects of different heights share their layers under the prime tower", "[WipeTower]")
{
    CHECK_THAT(validate_two_heights_with_variable_layers(true, true), !Catch::Matchers::ContainsSubstring("layer height"));
}

TEST_CASE("Leaving precise Z height out is reported only when it is on", "[WipeTower]")
{
    const auto reported = [](bool precise_z_height) {
        std::vector<StringObjectException> warnings;
        validate_two_heights_with_variable_layers(true, precise_z_height, &warnings);
        return std::any_of(warnings.begin(), warnings.end(), [](const StringObjectException &warning) {
            return warning.string.find("Precise Z height is not applied") != std::string::npos;
        });
    };
    CHECK(reported(true));
    CHECK_FALSE(reported(false));
}

TEST_CASE("Precise Z height applies again once the prime tower is turned off", "[WipeTower]")
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",         "1"         },
        { "wipe_tower_x",               "50"        },
        { "wipe_tower_y",               "50"        },
        { "layer_change_gcode",         "G92 E0\n" },
        { "layer_height",               "0.2"       },
        { "initial_layer_print_height", "0.2"       },
        { "precise_z_height",           "1"         },
        { "raft_layers",                "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{ { { "extruder", "1" } }, { { "extruder", "2" } } };
    const std::vector<coordf_t> profile = { 0., 0.2, 5., 0.2, 10., 0.1, 20., 0.1 };

    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ make_cube(20, 20, 20), make_cube(20, 20, 10.05) }, print, model, config, &overrides);
    model.objects[0]->layer_height_profile.set(profile);
    model.objects[1]->layer_height_profile.set(layer_height_profile_fit_to_height(profile, 10.05));
    print.apply(model, config);
    REQUIRE(print.precise_z_height_overridden());
    REQUIRE(print.objects().size() == 2);
    CHECK_FALSE(print.get_object(1)->precise_z_height());

    config.set_deserialize_strict({ { "enable_prime_tower", "0" } });
    print.apply(model, config);
    REQUIRE_FALSE(print.has_wipe_tower());
    CHECK_FALSE(print.precise_z_height_overridden());
    REQUIRE(print.objects().size() == 2);
    PrintObject &lower = *print.get_object(1);
    CHECK(lower.precise_z_height());
    REQUIRE(lower.slicing_parameters().valid);
    lower.slice();
    REQUIRE(lower.layer_count() > 50);
    CHECK_THAT(lower.get_layer(int(lower.layer_count()) - 1)->print_z, Catch::Matchers::WithinAbs(10.05, 1e-4));
}

TEST_CASE("A variable layer height profile that does not end at the object's top is rejected with the prime tower", "[WipeTower]")
{
    // The profile is dropped for the lower box, which is then sliced at a constant 0.2 mm.
    CHECK_THAT(validate_two_heights_with_variable_layers(false), Catch::Matchers::ContainsSubstring("same variable layer height"));
}

// Two boxes of different heights, both with a height range modifier over the same 2 to 5 mm.
// `range_layer_height` is the layer height the modifier asks for on the lower box; the tall one keeps
// the 0.2 mm of the print, so 0.2 leaves every layer where it was.
static std::string validate_two_heights_with_height_ranges(double range_layer_height)
{
    const DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",         "1"         },
        { "wipe_tower_x",               "50"        },
        { "wipe_tower_y",               "50"        },
        { "layer_change_gcode",         "G92 E0\n" },
        { "layer_height",               "0.2"       },
        { "initial_layer_print_height", "0.2"       },
        { "raft_layers",                "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{ { { "extruder", "1" } }, { { "extruder", "2" } } };

    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ make_cube(20, 20, 20), make_cube(20, 20, 10) }, print, model, config, &overrides);
    for (size_t idx = 0; idx < 2; ++idx) {
        DynamicPrintConfig range_config;
        // Every layer range carries a layer height, also one that only changes another setting.
        range_config.set_key_value("layer_height", new ConfigOptionFloat(idx == 1 ? range_layer_height : 0.2));
        range_config.set_key_value("wall_loops", new ConfigOptionInt(3));
        model.objects[idx]->layer_config_ranges[{ 2., 5. }].assign_config(std::move(range_config));
    }
    print.apply(model, config);
    REQUIRE(print.has_wipe_tower());
    return print.validate().string;
}

TEST_CASE("Height range modifiers that leave the layers alone keep the prime tower on objects of different heights", "[WipeTower]")
{
    CHECK_THAT(validate_two_heights_with_height_ranges(0.2), !Catch::Matchers::ContainsSubstring("layer height"));
}

TEST_CASE("Height range modifiers that put the objects on different layers are rejected with the prime tower", "[WipeTower]")
{
    CHECK_THAT(validate_two_heights_with_height_ranges(0.1), Catch::Matchers::ContainsSubstring("same variable layer height"));
}

TEST_CASE("Objects of different heights sharing a profile are sliced on the same layers under the prime tower", "[WipeTower]")
{
    // What the prime tower needs is that the objects are sliced at the same Z, which this checks on the
    // sliced layers rather than on validate() alone. The lower box is 10.05 mm tall, between two layers
    // of the shared profile: with precise Z height on, its last layers would be fitted to end at
    // 10.05 mm and leave the tall box's, if only by a micrometre or so. The print leaves precise Z height
    // out, so they must not.
    const DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",         "1"         },
        { "wipe_tower_x",               "50"        },
        { "wipe_tower_y",               "50"        },
        { "layer_change_gcode",         "G92 E0\n" },
        { "layer_height",               "0.2"       },
        { "initial_layer_print_height", "0.2"       },
        { "precise_z_height",           "1"         },
        { "raft_layers",                "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{ { { "extruder", "1" } }, { { "extruder", "2" } } };
    const std::vector<coordf_t> profile = { 0., 0.2, 5., 0.2, 10., 0.1, 20., 0.1 };

    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ make_cube(20, 20, 20), make_cube(20, 20, 10.05) }, print, model, config, &overrides);
    model.objects[0]->layer_height_profile.set(profile);
    model.objects[1]->layer_height_profile.set(layer_height_profile_fit_to_height(profile, 10.05));
    print.apply(model, config);
    REQUIRE(print.has_wipe_tower());
    REQUIRE(print.precise_z_height_overridden());
    REQUIRE(print.validate().string.empty());
    REQUIRE(print.objects().size() == 2);

    // Slicing the objects is where precise Z height would act, so their layers are compared right
    // after it, before the tower is generated from them.
    PrintObject &tall  = *print.get_object(0);
    PrintObject &lower = *print.get_object(1);
    tall.slice();
    lower.slice();
    REQUIRE(lower.layer_count() > 50);
    REQUIRE(lower.layer_count() < tall.layer_count());
    for (size_t idx = 0; idx < lower.layer_count(); ++idx) {
        INFO("layer " << idx);
        CHECK_THAT(lower.get_layer(int(idx))->print_z, Catch::Matchers::WithinAbs(tall.get_layer(int(idx))->print_z, 1e-6));
    }

    // And the tower is generated from those layers.
    print.process();
    CHECK(print.is_step_done(psWipeTower));
}

TEST_CASE("Precise Z height still fits objects of different heights when there is no prime tower", "[WipeTower]")
{
    // The same plate as above without the tower: nothing asks the objects to share their layers, so
    // precise Z height stays on and fits the last layers of the 10.05 mm box to end at its top, where
    // the shared profile alone would stop at about 10.0515 mm.
    const DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",         "0"         },
        { "layer_change_gcode",         "G92 E0\n" },
        { "layer_height",               "0.2"       },
        { "initial_layer_print_height", "0.2"       },
        { "precise_z_height",           "1"         },
        { "raft_layers",                "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{ { { "extruder", "1" } }, { { "extruder", "2" } } };
    const std::vector<coordf_t> profile = { 0., 0.2, 5., 0.2, 10., 0.1, 20., 0.1 };

    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ make_cube(20, 20, 20), make_cube(20, 20, 10.05) }, print, model, config, &overrides);
    model.objects[0]->layer_height_profile.set(profile);
    model.objects[1]->layer_height_profile.set(layer_height_profile_fit_to_height(profile, 10.05));
    print.apply(model, config);
    REQUIRE_FALSE(print.has_wipe_tower());
    REQUIRE_FALSE(print.precise_z_height_overridden());
    REQUIRE(print.objects().size() == 2);

    PrintObject &lower = *print.get_object(1);
    CHECK(lower.precise_z_height());
    lower.slice();
    REQUIRE(lower.layer_count() > 50);
    CHECK_THAT(lower.get_layer(int(lower.layer_count()) - 1)->print_z, Catch::Matchers::WithinAbs(10.05, 1e-4));
}

TEST_CASE("Validation is given the tower's effective width, not the configured one", "[WipeTower]")
{
    // A rib wall squares the tower, so its width is its depth. Validation reads this rather
    // than re-deriving the rule from the wall type.
    Print print;
    Model model;

    SECTION("a rectangle wall keeps the configured width") {
        const DynamicPrintConfig config = tower_estimate_config("rectangle");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(50., 1e-4));
        CHECK(data.depth < data.width);
    }

    SECTION("a rib wall reports the squared footprint") {
        const DynamicPrintConfig config = tower_estimate_config("rib");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(data.depth, 1e-4));
        CHECK(data.width > 0.f);
    }
}

TEST_CASE("Generating the tower keeps its reported width current", "[WipeTower]")
{
    // width is handed out after the slice, so leaving it at the estimate reports a zero-width
    // tower to every post-generation consumer.
    const DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    REQUIRE(print.wipe_tower_data(2).width > 0.f);

    print.process();
    REQUIRE(print.is_step_done(psWipeTower));
    const WipeTowerData &data = print.wipe_tower_data();
    // A width the generator never wrote reads as zero. A rib wall squares the tower, so the
    // generated width is the body square: under the configured 50 mm, and inside the depth.
    CHECK(data.width > 0.f);
    CHECK(data.width < 50.f);
    CHECK(data.width <= data.depth + EPSILON);
}

TEST_CASE("A single-filament plate reserves a tower only when one is actually printed", "[WipeTower]")
{
    // The estimate has to answer this the way Print::apply does: reporting no tower for one
    // that is built collapses the validation hull to a point, and reporting one for a tower
    // that is not built takes that bed area away from the arranger and draws a preview box
    // over nothing.
    Print print;
    Model model;

    SECTION("no tool change and nothing else that prints one") {
        const DynamicPrintConfig config = tower_estimate_config("rib", 1);
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // A raft puts the tower on every layer below the object, but only where there is a tower:
    // Print::apply runs normalize_fdm_2, which clears enable_prime_tower for a plate that
    // purges one filament and has neither smooth timelapse nor wrapping detection on.
    SECTION("a raft alone does not print one") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "raft_layers", "3" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.config().enable_prime_tower.value);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("smooth timelapse prints one, and keeps enable_prime_tower on") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "timelapse_type", "1" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE(print.has_wipe_tower());
        CHECK(print.wipe_tower_data(1).depth > 0.f);
    }
}

// Filament 2 on the top surface only, so every layer below it is a toolchange-free tower layer: the
// run "Combine sparse layers" folds. The two heights decide whether anything folds, so they are the
// caller's business.
static DynamicPrintConfig sparse_run_config(double layer_height, const char *max_layer_height, bool combine)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",        2     },
        { "enable_prime_tower",             true  },
        { "wipe_tower_x",                   50    }, // inside the 200x200 test bed
        { "wipe_tower_y",                   50    },
        { "prime_tower_width",              35    },
        { "min_layer_height",               "0.08"},
        { "single_extruder_multi_material", true  },
        { "timelapse_type",                 "0"   },
        { "enable_wrapping_detection",      false },
        { "raft_layers",                    "0"   } });
    // A taller first layer would top the plan and hide what the run does, so slice at one height.
    config.set_deserialize_strict({ { "layer_height",               std::to_string(layer_height) },
                                    { "initial_layer_print_height", std::to_string(layer_height) },
                                    { "max_layer_height", max_layer_height },
                                    { "wipe_tower_sparse_layers_combination", combine ? "1" : "0" } });
    return config;
}

// What a sliced tower did with its sparse run.
struct SparseRunResult { size_t planned, sparse, folded; float tallest_printed, printed_height; std::string gcode; };

static SparseRunResult slice_sparse_run(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    SparseRunResult r{};
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes) {
        if (layer.empty())
            continue;
        ++r.planned;
        if (wipe_tower_layer_is_sparse(layer))
            ++r.sparse;
        if (wipe_tower_layer_is_combined_away(layer)) {
            ++r.folded;
        } else {
            r.tallest_printed = std::max(r.tallest_printed, layer.front().layer_height);
            r.printed_height += layer.front().layer_height;
        }
    }
    r.gcode = Slic3r::Test::gcode(print);
    return r;
}

// How often the G-code of a non-Bambu print declares `height` in its height tag.
static size_t count_height_tags(const std::string &gcode, const char *height)
{
    const std::string tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Height, false) + height + "\n";
    size_t n = 0;
    for (size_t p = gcode.find(tag); p != std::string::npos; p = gcode.find(tag, p + 1))
        ++n;
    return n;
}

TEST_CASE("Combining sparse layers folds a run into whole layers the nozzle can lay down", "[WipeTower]")
{
    // 0.1 mm layers under a 0.32 mm cap: three fit (0.3), a fourth does not, so a run prints once
    // every three layers at 0.3 mm.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.1, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.1, "0.32", true));

    REQUIRE(plain.planned == combined.planned); // the plan still has one layer per object layer
    REQUIRE(plain.sparse > 10);
    CHECK(plain.folded == 0);
    CHECK_THAT(plain.tallest_printed, Catch::Matchers::WithinAbs(0.1f, 1e-4f));

    CHECK(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.3f, 1e-4f));
    // Two of every three sparse layers fold away, leaving the toolchange layers untouched.
    CHECK(combined.folded <= plain.sparse);
    CHECK(combined.folded >= plain.sparse / 2);
    // What folds away comes back as height on the layer that prints the run: no gap, nothing twice.
    CHECK_THAT(combined.printed_height, Catch::Matchers::WithinAbs(plain.printed_height, 1e-3f));
}

TEST_CASE("A run too thin to reach the nozzle's layer height is left alone", "[WipeTower]")
{
    // Only whole layers merge, so two 0.2 mm layers (0.4) do not fit a 0.32 mm maximum and the tower
    // prints as if the option were off. This is the common 0.4 nozzle case; the tooltip says so.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.32", true));

    REQUIRE(plain.sparse > 10);
    CHECK(combined.folded == 0);
    CHECK(combined.planned == plain.planned);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.2f, 1e-4f));
}

TEST_CASE("A merged tower layer declares its own height to the G-code processor", "[WipeTower]")
{
    // The processor must read the merged tower's height rather than the object's layer height.
    // 0.2 mm layers under a 0.42 mm maximum merge in pairs.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.42", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.42", true));

    REQUIRE(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.4f, 1e-4f));
    // Every layer that prints a merged run has to say so, and nothing may say so without the option.
    CHECK(count_height_tags(combined.gcode, "0.4") - count_height_tags(plain.gcode, "0.4") == combined.folded);
}

// Filament 2 only for the bottom 2mm of a 10mm cube, nothing changes for the remaining ~8mm, so the
// wipe tower's last active layer sits well below the object's last printed layer.
static std::string slice_short_tower_cube(Print &print, const DynamicPrintConfig &config)
{
    Model model;
    auto *obj = model.add_object();
    obj->add_volume(cube(10));
    obj->add_instance();
    DynamicPrintConfig range_config;
    range_config.set_key_value("extruder", new ConfigOptionInt(2));
    range_config.set_key_value("layer_height", new ConfigOptionFloat(0.3));
    obj->layer_config_ranges[{0.0, 2.0}].assign_config(std::move(range_config));

    arrange_objects(model, InfiniteBed{}, ArrangeParams{ scaled(min_object_distance(config)) });
    for (auto *mo : model.objects) {
        mo->ensure_on_bed();
        print.auto_assign_extruders(mo);
    }
    print.apply(model, config);
    print.apply(model, config); // second apply, same reason as slice_with_prime_tower
    print.validate();
    print.set_status_silent();
    print.process();
    return Slic3r::Test::gcode(print);
}

static DynamicPrintConfig short_tower_config(bool ramming)
{
    return multifilament_config(2, {
        { "enable_prime_tower",             true },
        { "wipe_tower_x",                   50 },
        { "wipe_tower_y",                   50 },
        { "layer_height",                   0.3 },
        { "gcode_flavor",                   "marlin" },
        { "single_extruder_multi_material", ramming ? "1" : "0" },
        { "enable_filament_ramming",        ramming ? "1" : "0" },
        { "purge_in_prime_tower",           "1" },
    });
}

// A SEMM/MMU print with ramming must still ram+unload the last filament at print end even when
// the tower's last real toolchange isn't on the object's very last layer (the common case).
TEST_CASE("The final unload ramming still prints when the wipe tower stops growing before the last layer", "[WipeTower]")
{
    Print print;
    const std::string g = slice_short_tower_cube(print, short_tower_config(true));
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);

    // One ramming block for the mid-print toolchange, one more for the final end-of-print unload.
    const size_t first_ramming = g.find("Ramming start");
    REQUIRE(first_ramming != std::string::npos);
    const size_t final_ramming = g.find("Ramming start", first_ramming + 1);
    REQUIRE(final_ramming != std::string::npos);
    CHECK(g.find("Ramming start", final_ramming + 1) == std::string::npos);

    // The final unload comes after every per-layer "current Z" comment, i.e. after the object has
    // finished printing, not interleaved with it.
    const size_t last_layer_z_comment = g.rfind(";Z:");
    REQUIRE(last_layer_z_comment != std::string::npos);
    CHECK(last_layer_z_comment < final_ramming);

    // The unload is done at the object's top layer over the tower: the head must not descend
    // below it on the way there, which would cut through the part.
    const double top_z = std::stod(g.substr(last_layer_z_comment + 3));
    // The ";Z:" comment precedes the move up to that layer, so only measure once the head is there.
    double min_z_since_top_layer = std::numeric_limits<double>::max();
    bool   at_top_layer          = false;
    GCodeReader reader;
    reader.parse_buffer(g, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().rfind(";Z:", 0) == 0) {
            at_top_layer          = false;
            min_z_since_top_layer = std::numeric_limits<double>::max();
        } else {
            at_top_layer = at_top_layer || self.z() >= top_z - EPSILON;
            if (at_top_layer)
                min_z_since_top_layer = std::min(min_z_since_top_layer, double(self.z()));
        }
    });
    REQUIRE(at_top_layer);
    CHECK(min_z_since_top_layer >= top_z - EPSILON);
}

// Without ramming nothing needs the final unload, and it would only add a move down to a tower
// that stopped below the top of the object.
TEST_CASE("No final unload is generated when the tower stops short and nothing rams", "[WipeTower]")
{
    Print print;
    slice_short_tower_cube(print, short_tower_config(false));
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);
    REQUIRE(print.wipe_tower_data(2).final_purge);
    CHECK(print.wipe_tower_data(2).final_purge->gcode.empty());
}

// Without SEMM the final purge only rams, with no retraction or parking, so on a short tower it would just
// print ramming lines in mid-air.
TEST_CASE("No final unload is generated for a short tower when a toolchanger's last filament rams", "[WipeTower]")
{
    DynamicPrintConfig config = short_tower_config(false);
    config.set_deserialize_strict({ { "filament_multitool_ramming", "1,1" } });
    Print print;
    slice_short_tower_cube(print, config);
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);
    REQUIRE(print.wipe_tower_data(2).final_purge);
    CHECK(print.wipe_tower_data(2).final_purge->gcode.empty());
}

TEST_CASE("A tower printed without a tool change is still validated against the bed", "[WipeTower]")
{
    // Wrapping detection prints a tower on a plate that purges one filament. Neither the old
    // estimate (which read the wall type and smooth timelapse) nor the old containment gate (the
    // filament count or smooth timelapse) knew about it, so between them that tower was never
    // checked against the bed.
    Print print;
    Model model;
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    // Relative E without a per-layer G92 is rejected before the tower is ever looked at, and
    // has_wipe_tower() wants a real exclusion polygon before it honours wrapping detection.
    config.set_deserialize_strict({ { "enable_wrapping_detection", "1" },
                                    { "wrapping_exclude_area", "180x180,190x180,190x190,180x190" },
                                    { "wipe_tower_x", "500" }, { "wipe_tower_y", "500" },                                    { "use_relative_e_distances", "0" } });

    init_print({ cube(20) }, print, model, config);
    REQUIRE(print.extruders(true).size() == 1);
    REQUIRE(print.has_wipe_tower());
    CHECK(print.wipe_tower_data(1).depth > 0.f);
    CHECK_THAT(print.validate().string, Catch::Matchers::ContainsSubstring("printable area"));
}

namespace wipe_tower_pipeline_contracts {

namespace {

// Two roles deliberately use different filament slots.  A single physical
// nozzle is enough to exercise ToolOrdering's logical filament transitions and
// both purge-tower implementations, while keeping every case small and deterministic.
DynamicPrintConfig tower_config(double prime_volume = 80., bool semm = false, bool top_only = false)
{
    const int wall_filament = top_only ? 1 : 2;
    DynamicPrintConfig config = multifilament_config(2, {
        { "sparse_infill_filament_id",       1 },
        { "internal_solid_filament_id",      1 },
        { "top_surface_filament_id",         top_only ? 2 : 1 },
        { "bottom_surface_filament_id",      1 },
        { "outer_wall_filament_id",          wall_filament },
        { "inner_wall_filament_id",          wall_filament },
        { "enable_prime_tower",              true },
        { "wipe_tower_x",                    50 },
        { "wipe_tower_y",                    50 },
        { "prime_tower_width",               35 },
        { "wipe_tower_type",                 "type2" },
        { "layer_height",                    0.2 },
        { "skirt_loops",                     0 },
        { "brim_type",                       "no_brim" },
        { "single_extruder_multi_material",  semm },
        { "single_extruder_multi_material_priming", semm },
        { "use_relative_e_distances",        true },
        { "layer_change_gcode",             "G92 E0\n" },
        { "wipe_tower_sparse_layers_combination", false },
        { "prime_volume",                    prime_volume },
    });
    // Keep this explicit: init_print's first apply can normalize a one-filament
    // plate before the object regions have settled.  The helper below reapplies
    // the same complete configuration once both slots are known to be used.
    return config;
}

struct TowerMetrics {
    std::size_t planned_layers = 0;
    std::size_t active_blocks = 0;
    std::size_t sparse_layers = 0;
    std::size_t combined_layers = 0;
    std::size_t transition_events = 0;
    std::size_t same_tool_blocks = 0;
    std::size_t invalid_results = 0;
    std::size_t gcode_tool_commands = 0;
    std::size_t arc_commands = 0;
    double extrusion_length = 0.;
    double elapsed_time = 0.;
    std::size_t bad_print_z = 0;
    std::size_t bad_layer_height = 0;
    std::size_t bad_elapsed = 0;
    std::size_t bad_purge = 0;
    std::size_t bad_endpoint = 0;
    std::size_t bad_extrusion = 0;
    std::set<std::pair<int, int>> transition_pairs;
    std::set<int> gcode_tools;
    FilamentChangeStats stats;
    std::vector<unsigned int> all_extruders;
};

void collect_gcode_tools(const std::string &gcode, TowerMetrics &metrics)
{
    GCodeReader reader;
    reader.parse_buffer(gcode, [&metrics](GCodeReader &, const GCodeReader::GCodeLine &line) {
        const std::string command(line.cmd());
        if (command.size() < 2 || command.front() != 'T' || command[1] < '0' || command[1] > '9')
            return;
        metrics.gcode_tool_commands++;
        metrics.gcode_tools.insert(std::stoi(command.substr(1)));
    });
}

TowerMetrics process_tower(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    // See test_wipe_tower.cpp: the first apply may normalize the prime tower
    // away before the second filament is observed by the print regions.
    print.apply(model, config);
    const auto validation = print.validate();
    INFO("validation: " << validation.string);
    REQUIRE(validation.string.empty());
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    TowerMetrics metrics;
    const WipeTowerData &tower = print.wipe_tower_data();
    for (const std::vector<WipeTower::ToolChangeResult> &layer : tower.tool_changes) {
        if (layer.empty())
            continue;
        ++metrics.planned_layers;
        if (wipe_tower_layer_is_sparse(layer))
            ++metrics.sparse_layers;
        if (wipe_tower_layer_is_combined_away(layer))
            ++metrics.combined_layers;

        for (const WipeTower::ToolChangeResult &change : layer) {
            if (change.combined_away)
                continue;
            ++metrics.active_blocks;
            if (change.initial_tool == change.new_tool)
                ++metrics.same_tool_blocks;
            else {
                ++metrics.transition_events;
                metrics.transition_pairs.emplace(change.initial_tool, change.new_tool);
            }

            for (std::size_t i = 1; i < change.extrusions.size(); ++i) {
                const WipeTower::Extrusion &extrusion = change.extrusions[i];
                if (extrusion.width <= 0.f)
                    continue;
                const Vec2f delta = extrusion.pos - change.extrusions[i - 1].pos;
                metrics.extrusion_length += std::hypot(double(delta.x()), double(delta.y()));
            }

            GCodeReader change_reader;
            change_reader.parse_buffer(change.gcode, [&metrics](GCodeReader &, const GCodeReader::GCodeLine &line) {
                if (line.cmd() == "G2" || line.cmd() == "G3")
                    ++metrics.arc_commands;
            });

            const auto finite = [](float value) { return std::isfinite(double(value)); };
            metrics.elapsed_time += change.elapsed_time;
            if (!finite(change.print_z)) { ++metrics.invalid_results; ++metrics.bad_print_z; }
            if (!finite(change.layer_height) || change.layer_height <= 0.f) {
                ++metrics.invalid_results; ++metrics.bad_layer_height;
            }
            if (!finite(change.elapsed_time)) { ++metrics.invalid_results; ++metrics.bad_elapsed; }
            if (!finite(change.purge_volume)) { ++metrics.invalid_results; ++metrics.bad_purge; }
            if (!finite(change.start_pos.x()) || !finite(change.start_pos.y()) ||
                !finite(change.end_pos.x()) || !finite(change.end_pos.y()) ||
                (change.is_tool_change && (!finite(change.tool_change_start_pos.x()) ||
                                           !finite(change.tool_change_start_pos.y()))))
            {
                ++metrics.invalid_results;
                ++metrics.bad_endpoint;
            }
            for (const WipeTower::Extrusion &extrusion : change.extrusions)
                if (!finite(extrusion.pos.x()) || !finite(extrusion.pos.y()) || !finite(extrusion.width))
                {
                    ++metrics.invalid_results;
                    ++metrics.bad_extrusion;
                }
        }
    }

    metrics.stats = const_cast<ToolOrdering &>(print.tool_ordering())
                        .get_filament_change_stats(ToolOrdering::SingleExt);
    metrics.all_extruders = print.tool_ordering().all_extruders();
    collect_gcode_tools(gcode(print), metrics);
    INFO("invalid categories print_z=" << metrics.bad_print_z
         << " layer_height=" << metrics.bad_layer_height
         << " elapsed=" << metrics.bad_elapsed
         << " purge=" << metrics.bad_purge
         << " endpoint=" << metrics.bad_endpoint
         << " extrusion=" << metrics.bad_extrusion);
    CHECK(metrics.invalid_results == 0);
    return metrics;
}

} // namespace

using ObjectSegmentKey = std::array<long long, 9>;

struct SparsePipelineRun {
    std::size_t planned_layers = 0;
    std::size_t sparse_layers = 0;
    std::size_t transition_events = 0;
    std::size_t same_tool_blocks = 0;
    std::set<std::size_t> sparse_layer_indices;
    std::set<std::size_t> transition_layer_indices;
    std::size_t tower_extrusion_moves = 0;
    double tower_extrusion = 0.;
    std::string tower_gcode;
    std::vector<ObjectSegmentKey> object_segments;
};

static long long quantize_object_value(float value)
{
    return std::llround(double(value) * 10000.);
}

struct SparseGCodeEvidence {
    std::string tower_gcode;
    std::vector<ObjectSegmentKey> object_segments;
    std::size_t tower_extrusion_moves = 0;
    double tower_extrusion = 0.;
    bool invalid_motion = false;
    bool unknown_object_tool = false;
};

static bool is_wipe_tower_role_line(std::string_view raw)
{
    static const std::string type_tag = ";TYPE:" + ExtrusionEntity::role_to_string(erWipeTower);
    static const std::string feature_tag = "; FEATURE: " + ExtrusionEntity::role_to_string(erWipeTower);
    return raw.rfind(std::string_view(type_tag), 0) == 0 || raw.rfind(std::string_view(feature_tag), 0) == 0;
}

static bool is_any_role_line(std::string_view raw)
{
    return raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE:", 0) == 0;
}

// Parse the complete public stream once. WipeTower2's tool-change purge uses reserved markers,
// while finish_layer() uses the Prime tower role without those markers. Keeping both the modal
// role/marker state and the GCodeReader E/position state in this pass prevents finish-layer tower
// paths from leaking into the object oracle or being counted by a second parser with stale E state.
static SparseGCodeEvidence collect_sparse_gcode(const std::string &gcode,
                                                 const DynamicPrintConfig &config,
                                                 int initial_tool,
                                                 std::size_t known_tool_count)
{
    const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    SparseGCodeEvidence evidence;
    GCodeReader reader;
    reader.apply_config(config);
    bool in_tower = false;
    int current_tool = initial_tool;
    reader.parse_buffer(gcode, [&evidence, &in_tower, &current_tool, &start_tag, &end_tag, known_tool_count](GCodeReader &self,
                                                                                                               const GCodeReader::GCodeLine &line) {
        const std::string_view command = line.cmd();
        if (command.size() >= 2 && command.front() == 'T' && std::isdigit(static_cast<unsigned char>(command[1]))) {
            try {
                current_tool = std::stoi(std::string(command.substr(1)));
            } catch (...) {
                current_tool = -1;
            }
        }
        const std::string raw = line.raw();
        const std::string_view raw_view(raw);
        if (is_wipe_tower_role_line(raw_view))
            in_tower = true;
        else if (is_any_role_line(raw_view))
            in_tower = false;
        if (raw_view.find(std::string_view(start_tag)) != std::string_view::npos)
            in_tower = true;
        const bool tower_line = in_tower;
        if (tower_line) {
            evidence.tower_gcode += raw;
            evidence.tower_gcode.push_back('\n');
        }
        if (raw_view.find(std::string_view(end_tag)) != std::string_view::npos)
            in_tower = false;

        // This fixture disables arc fitting; endpoint pairs are exact geometry only for lines.
        if (line.cmd_is("G2") || line.cmd_is("G3")) {
            evidence.invalid_motion = true;
            return;
        }
        if (!line.cmd_is("G1") || !line.has_e() || (!line.has_x() && !line.has_y()))
            return;
        const float x0 = self.x();
        const float y0 = self.y();
        const float z0 = self.z();
        const float x1 = line.new_X(self);
        const float y1 = line.new_Y(self);
        const float z1 = line.new_Z(self);
        const double dE = line.dist_E(self);
        if (!std::isfinite(double(x0)) || !std::isfinite(double(y0)) || !std::isfinite(double(z0)) ||
            !std::isfinite(double(x1)) || !std::isfinite(double(y1)) || !std::isfinite(double(z1)) ||
            !std::isfinite(dE)) {
            evidence.invalid_motion = true;
            return;
        }
        const double xy_length = std::hypot(double(x1 - x0), double(y1 - y0));
        if (dE <= 0. || xy_length <= 1e-6)
            return;
        if (tower_line) {
            ++evidence.tower_extrusion_moves;
            evidence.tower_extrusion += dE;
            return;
        }
        if (current_tool < 0 || static_cast<std::size_t>(current_tool) >= known_tool_count) {
            evidence.unknown_object_tool = true;
            return;
        }
        std::array<long long, 3> start = {quantize_object_value(x0), quantize_object_value(y0), quantize_object_value(z0)};
        std::array<long long, 3> end = {quantize_object_value(x1), quantize_object_value(y1), quantize_object_value(z1)};
        if (end < start)
            std::swap(start, end);
        evidence.object_segments.push_back({static_cast<long long>(current_tool), quantize_object_value(z1), start[0], start[1], start[2],
                                             end[0], end[1], end[2], quantize_object_value(float(dE))});
    });
    std::sort(evidence.object_segments.begin(), evidence.object_segments.end());
    return evidence;
}

// Bottom and top surfaces use filament 2. The middle layers use only filament 1, creating real
// lower and upper transitions with a sparse same-tool gap between them.
static DynamicPrintConfig sparse_pipeline_config(bool no_sparse_layers)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "sparse_infill_filament_id",        1 },
        { "internal_solid_filament_id",       1 },
        { "top_surface_filament_id",          2 },
        { "bottom_surface_filament_id",       2 },
        { "outer_wall_filament_id",           1 },
        { "inner_wall_filament_id",           1 },
        { "enable_prime_tower",               true },
        { "wipe_tower_x",                     50 },
        { "wipe_tower_y",                     50 },
        { "prime_tower_width",                35 },
        { "wipe_tower_type",                  "type2" },
        { "prime_volume",                     80 },
        { "layer_height",                     0.2 },
        { "initial_layer_print_height",        0.2 },
        { "top_shell_layers",                 2 },
        { "bottom_shell_layers",              2 },
        { "top_shell_thickness",              0.0 },
        { "bottom_shell_thickness",           0.0 },
        { "top_surface_density",              "100%" },
        { "bottom_surface_density",           "100%" },
        { "sparse_infill_density",            "20%" },
        { "wall_loops",                       1 },
        { "skirt_loops",                      0 },
        { "brim_type",                        "no_brim" },
        { "raft_layers",                      0 },
        { "timelapse_type",                   "0" }, // registered tlTraditional
        { "enable_wrapping_detection",        false },
        { "wipe_tower_no_sparse_layers",      no_sparse_layers },
        { "wipe_tower_sparse_layers_combination", false },
        { "enable_arc_fitting",              false },
        { "use_relative_e_distances",         true },
        { "layer_change_gcode",               "G92 E0\n" },
    });
    return config;
}

static SparsePipelineRun run_sparse_pipeline(bool no_sparse_layers)
{
    const DynamicPrintConfig config = sparse_pipeline_config(no_sparse_layers);
    Print print;
    Model model;
    init_print({ make_cube(10., 10., 2.) }, print, model, config);
    // init_print's first normalization sees one role; reapply after regions know both filaments.
    print.apply(model, config);
    const auto validation = print.validate();
    INFO("validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    SparsePipelineRun result;
    std::size_t layer_index = 0;
    for (const auto &layer : print.wipe_tower_data().tool_changes) {
        if (layer.empty()) {
            ++layer_index;
            continue;
        }
        ++result.planned_layers;
        if (wipe_tower_layer_is_sparse(layer)) {
            ++result.sparse_layers;
            result.sparse_layer_indices.insert(layer_index);
        }
        for (const auto &change : layer) {
            if (change.combined_away)
                continue;
            if (change.initial_tool == change.new_tool)
                ++result.same_tool_blocks;
            else {
                ++result.transition_events;
                result.transition_layer_indices.insert(layer_index);
            }
        }
        ++layer_index;
    }
    const std::string output = gcode(print);
    const unsigned int first_extruder = print.tool_ordering().first_extruder();
    const int initial_tool = first_extruder == static_cast<unsigned int>(-1) ? -1 : static_cast<int>(first_extruder);
    const SparseGCodeEvidence evidence = collect_sparse_gcode(output, config, initial_tool, print.extruders().size());
    REQUIRE_FALSE(evidence.invalid_motion);
    REQUIRE_FALSE(evidence.unknown_object_tool);
    result.tower_gcode = evidence.tower_gcode;
    result.object_segments = evidence.object_segments;
    result.tower_extrusion_moves = evidence.tower_extrusion_moves;
    result.tower_extrusion = evidence.tower_extrusion;
    return result;
}

TEST_CASE("Skipping sparse wipe-tower layers preserves object output and reduces tower paths",
          "[WipeTower][WipeTowerSparsePipeline]")
{
    const SparsePipelineRun ordinary = run_sparse_pipeline(false);
    const SparsePipelineRun compacted = run_sparse_pipeline(true);

    REQUIRE(ordinary.planned_layers == compacted.planned_layers);
    REQUIRE(ordinary.sparse_layers == compacted.sparse_layers);
    REQUIRE(ordinary.sparse_layers > 0);
    REQUIRE(ordinary.transition_events > 0);
    REQUIRE(ordinary.transition_layer_indices.size() >= 2);
    REQUIRE(ordinary.same_tool_blocks > 0);
    const auto first_transition = *ordinary.transition_layer_indices.begin();
    const auto last_transition = *ordinary.transition_layer_indices.rbegin();
    CHECK(std::any_of(ordinary.sparse_layer_indices.begin(), ordinary.sparse_layer_indices.end(),
                      [first_transition, last_transition](std::size_t index) {
                          return first_transition < index && index < last_transition;
                      }));
    REQUIRE(ordinary.tower_extrusion_moves > 0);
    REQUIRE(compacted.tower_extrusion_moves > 0);
    CHECK(compacted.tower_extrusion_moves < ordinary.tower_extrusion_moves);
    CHECK(compacted.tower_extrusion < ordinary.tower_extrusion);
    CHECK_FALSE(ordinary.tower_gcode.empty());
    CHECK_FALSE(compacted.tower_gcode.empty());
    REQUIRE(ordinary.object_segments.size() == compacted.object_segments.size());
    REQUIRE_FALSE(ordinary.object_segments.empty());
    CHECK(compacted.object_segments == ordinary.object_segments);
}

TEST_CASE("A real two-filament print emits coherent wipe-tower transitions", "[WipeTower][WipeTowerVariance]")
{
    const TowerMetrics metrics = process_tower(tower_config());

    REQUIRE(metrics.planned_layers > 0);
    REQUIRE(metrics.active_blocks > 0);
    REQUIRE(metrics.transition_events > 0);
    CHECK(metrics.transition_pairs.count({ 0, 1 }) + metrics.transition_pairs.count({ 1, 0 }) > 0);
    CHECK(metrics.extrusion_length > 0.);
    CHECK(metrics.elapsed_time > 0.);
    CHECK(metrics.gcode_tool_commands >= metrics.transition_events);
    CHECK(metrics.gcode_tools.count(0) > 0);
    CHECK(metrics.gcode_tools.count(1) > 0);
    CHECK(metrics.stats.filament_change_count > 0);
    CHECK(metrics.stats.flush_filament_change_count > 0);
    CHECK_FALSE(metrics.all_extruders.empty());
    CHECK(metrics.invalid_results == 0);
}

TEST_CASE("Increasing prime volume increases extrusion without changing tool transitions", "[WipeTower][WipeTowerVariance]")
{
    const TowerMetrics low  = process_tower(tower_config(35.));
    const TowerMetrics high = process_tower(tower_config(120.));

    REQUIRE(low.transition_events > 0);
    REQUIRE(high.transition_events > 0);
    CHECK(high.extrusion_length > low.extrusion_length);
    CHECK(high.transition_events == low.transition_events);
    CHECK(high.transition_pairs == low.transition_pairs);
    CHECK(high.gcode_tools == low.gcode_tools);
}

TEST_CASE("Minimum prime volume preserves a positive tower transition",
          "[WipeTower][WipeTowerVariance][SettingsBoundary][WipeTowerTransitionBoundaries]")
{
    // prime_volume is registered with a minimum of 1 mm^3.  Keep both rows
    // valid while exercising that endpoint through Print and emitted G-code.
    const TowerMetrics minimum = process_tower(tower_config(1.));
    const TowerMetrics positive_control = process_tower(tower_config(120.));

    REQUIRE(minimum.transition_events > 0);
    REQUIRE(positive_control.transition_events > 0);
    CHECK(minimum.extrusion_length > 0.);
    CHECK(positive_control.extrusion_length > minimum.extrusion_length);
    CHECK(positive_control.transition_events == minimum.transition_events);
    CHECK(positive_control.transition_pairs == minimum.transition_pairs);
}

TEST_CASE("Sparse tower blocks retain same-tool layers beside real changes", "[WipeTower][WipeTowerVariance]")
{
    const TowerMetrics metrics = process_tower(tower_config(80., false, true));

    REQUIRE(metrics.planned_layers > 0);
    CHECK(metrics.sparse_layers > 0);
    CHECK(metrics.same_tool_blocks > 0);
    CHECK(metrics.transition_events > 0);
    CHECK(metrics.invalid_results == 0);
}

TEST_CASE("SEMM still records material transitions and extrusion geometry", "[WipeTower][WipeTowerVariance]")
{
    const TowerMetrics metrics = process_tower(tower_config(80., true));

    REQUIRE(metrics.planned_layers > 0);
    CHECK(metrics.transition_events > 0);
    CHECK(metrics.extrusion_length > 0.);
    CHECK(metrics.elapsed_time > 0.);
    CHECK(metrics.stats.filament_change_count > 0);
    INFO("invalid categories print_z=" << metrics.bad_print_z
         << " layer_height=" << metrics.bad_layer_height
         << " elapsed=" << metrics.bad_elapsed
         << " purge=" << metrics.bad_purge
         << " endpoint=" << metrics.bad_endpoint
         << " extrusion=" << metrics.bad_extrusion);
    CHECK(metrics.invalid_results == 0);
}

TEST_CASE("Type1 wipe towers retain finite positive timing for linear and arc motion", "[WipeTower][WipeTowerVariance][WipeTowerLegacyVariance]")
{
    DynamicPrintConfig config = tower_config();
    config.set_deserialize_strict({{"wipe_tower_type", "type1"}, {"enable_arc_fitting", true}});
    const TowerMetrics metrics = process_tower(config);
    REQUIRE(metrics.planned_layers > 0);
    REQUIRE(metrics.transition_events > 0);
    CHECK(metrics.elapsed_time > 0.);
    CHECK(metrics.arc_commands > 0);
    CHECK(metrics.invalid_results == 0);
}

} // namespace wipe_tower_pipeline_contracts


namespace extended_tower_contracts {

using namespace Slic3r;
using namespace Slic3r::Test;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

DynamicPrintConfig extraction_config(bool semm, bool purge)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", semm},
        {"purge_in_prime_tower", purge},
        {"flush_volumes_matrix", "0,10,20,0"},
        {"flush_multiplier", "2"},
        {"filament_minimal_purge_on_wipe_tower", "3,7"},
    });
    return config;
}

FullPrintConfig direct_tower_config(WipeTowerWallType wall_type = WipeTowerWallType::wtwRectangle)
{
    DynamicPrintConfig dynamic = multifilament_config(2, {
        {"single_extruder_multi_material", false},
        {"enable_prime_tower", true},
        {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_wall_type", wall_type == WipeTowerWallType::wtwRib ? "rib" : "rectangle"},
        {"prime_tower_skip_points", false},
        {"wipe_tower_no_sparse_layers", false},
        {"wipe_tower_extra_flow", 100},
        {"wipe_tower_extra_spacing", 100},
        {"enable_arc_fitting", false},
    });
    FullPrintConfig full;
    full.apply(dynamic);
    return full;
}

struct PlannedLayer {
    float z;
    float height;
    unsigned int old_tool;
    unsigned int new_tool;
    float wipe_volume;
};

struct DirectRun {
    std::size_t planned_layers = 0;
    std::size_t active_layers = 0;
    int tool_changes = 0;
    float depth = 0.f;
    float height = 0.f;
    float width = 0.f;
    float brim = 0.f;
    std::vector<float> used_filament;
    std::vector<std::pair<float, std::vector<float>>> used_until_layer;
    std::vector<std::pair<float, float>> z_depth;
    std::vector<std::vector<WipeTower::ToolChangeResult>> result;
};

DirectRun run_direct_tower(const std::vector<PlannedLayer> &layers,
                           WipeTowerWallType wall_type = WipeTowerWallType::wtwRectangle)
{
    FullPrintConfig config = direct_tower_config(wall_type);
    const std::vector<std::vector<float>> wiping_matrix{{0.f, 280.f}, {280.f, 0.f}};
    WipeTower2 tower(config, static_cast<const PrintRegionConfig &>(config), 0, Vec3d::Zero(), wiping_matrix, 0, true);
    tower.set_extruder(0, config);
    tower.set_extruder(1, config);
    for (const PlannedLayer &layer : layers)
        tower.plan_toolchange(layer.z, layer.height, layer.old_tool, layer.new_tool, layer.wipe_volume);

    DirectRun run;
    tower.generate(run.result);
    for (const auto &layer : run.result) {
        ++run.planned_layers;
        if (!layer.empty())
            ++run.active_layers;
    }
    run.tool_changes = tower.get_number_of_toolchanges();
    run.depth = tower.get_depth();
    run.height = tower.get_wipe_tower_height();
    run.width = tower.width();
    run.brim = tower.get_brim_width();
    run.used_filament = tower.get_used_filament();
    run.used_until_layer = tower.get_used_filament_until_layer();
    run.z_depth = tower.get_z_and_depth_pairs();
    return run;
}

void require_finite_result(const DirectRun &run)
{
    REQUIRE(run.planned_layers > 0);
    REQUIRE(run.active_layers > 0);
    CHECK(std::isfinite(double(run.depth)));
    CHECK(std::isfinite(double(run.height)));
    CHECK(std::isfinite(double(run.width)));
    CHECK(std::isfinite(double(run.brim)));
    for (const auto &layer : run.result)
        for (const auto &tcr : layer) {
            CHECK(std::isfinite(double(tcr.print_z)));
            CHECK(std::isfinite(double(tcr.layer_height)));
            CHECK(std::isfinite(double(tcr.elapsed_time)));
            CHECK(std::isfinite(double(tcr.purge_volume)));
            CHECK(tcr.layer_height > 0.f);
            CHECK(std::isfinite(double(tcr.start_pos.x())));
            CHECK(std::isfinite(double(tcr.start_pos.y())));
            CHECK(std::isfinite(double(tcr.end_pos.x())));
            CHECK(std::isfinite(double(tcr.end_pos.y())));
        }
}

TEST_CASE("WipeTower2 rib wall keeps purge room for a small purge on a wide nozzle", "[WipeTower][WipeTower2]")
{
    // A 3 mm nozzle makes the tower lines 3.75 mm wide. Squaring a 15 mm3 purge used to shrink the
    // tower to three line widths, all of them reserved, which left no width to purge into.
    FullPrintConfig config = direct_tower_config(WipeTowerWallType::wtwRib);
    config.nozzle_diameter.values = {3., 3.};
    config.prime_tower_width.value = 30.; // one 3.75 mm row squares to sqrt(3.75 * 30) = 10.6 -> 11.25 mm, three lines
    const std::vector<std::vector<float>> wiping_matrix{{0.f, 15.f}, {15.f, 0.f}};
    WipeTower2 tower(config, static_cast<const PrintRegionConfig &>(config), 0, Vec3d::Zero(), wiping_matrix, 0, true);
    tower.set_extruder(0, config);
    tower.set_extruder(1, config);
    tower.plan_toolchange(1.75f, 1.75f, 0, 1, 15.f);

    std::vector<std::vector<WipeTower::ToolChangeResult>> result;
    REQUIRE_NOTHROW(tower.generate(result));
    CHECK(tower.width() >= 4.f * 3.75f - 1e-4f);
    CHECK(std::isfinite(double(tower.get_depth())));
    CHECK(tower.get_depth() > 0.f);
}

} // namespace

TEST_CASE("WipeTower2 extracts SEMM flush volumes and preserves minimum purge floors", "[WipeTower][WipeTowerExtended]")
{
    const DynamicPrintConfig config = extraction_config(true, true);
    const auto matrix = WipeTower2::extract_wipe_volumes(config);
    REQUIRE(matrix.size() == 2);
    REQUIRE(matrix[0].size() == 2);
    REQUIRE(matrix[1].size() == 2);
    CHECK_THAT(matrix[0][0], WithinAbs(3.f, 1e-6f));
    CHECK_THAT(matrix[0][1], WithinAbs(20.f, 1e-6f));
    CHECK_THAT(matrix[1][0], WithinAbs(40.f, 1e-6f));
    CHECK_THAT(matrix[1][1], WithinAbs(7.f, 1e-6f));
}

TEST_CASE("WipeTower2 uses minimum purge volumes unless both SEMM and matrix purging are enabled", "[WipeTower][WipeTowerExtended]")
{
    const auto [semm, purge] = GENERATE(std::pair<bool, bool>{true, false},
                                       std::pair<bool, bool>{false, true},
                                       std::pair<bool, bool>{false, false});
    const DynamicPrintConfig config = extraction_config(semm, purge);
    const auto matrix = WipeTower2::extract_wipe_volumes(config);
    REQUIRE(matrix.size() == 2);
    REQUIRE(matrix[0].size() == 2);
    REQUIRE(matrix[1].size() == 2);
    CHECK_THAT(matrix[0][0], WithinAbs(3.f, 1e-6f));
    CHECK_THAT(matrix[0][1], WithinAbs(7.f, 1e-6f));
    CHECK_THAT(matrix[1][0], WithinAbs(3.f, 1e-6f));
    CHECK_THAT(matrix[1][1], WithinAbs(7.f, 1e-6f));
}

TEST_CASE("WipeTower2 folds multiple nozzle flush blocks by the worst scaled pair", "[WipeTower][WipeTowerExtended]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", true},
        {"nozzle_diameter", "0.4,0.8"},
        // Different nozzles determine each direction: max(51, 21*2) and
        // max(12, 22*2). Both folding and per-nozzle scaling are observable.
        {"flush_volumes_matrix", "0,51,12,0,0,21,22,0"},
        {"flush_multiplier", "1,2"},
        {"filament_minimal_purge_on_wipe_tower", "0,0"},
    });
    const auto matrix = WipeTower2::extract_wipe_volumes(config);
    REQUIRE(matrix.size() == 2);
    REQUIRE(matrix[0].size() == 2);
    REQUIRE(matrix[1].size() == 2);
    CHECK_THAT(matrix[0][1], WithinAbs(51.f, 1e-6f));
    CHECK_THAT(matrix[1][0], WithinAbs(44.f, 1e-6f));
}

TEST_CASE("WipeTower2 accepts an old single-nozzle matrix when nozzle count changed", "[WipeTower][WipeTowerExtended]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", true},
        {"nozzle_diameter", "0.4,0.8"},
        {"flush_volumes_matrix", "0,11,12,0"},
        {"flush_multiplier", "1,2"},
        {"filament_minimal_purge_on_wipe_tower", "0,0"},
    });
    const auto matrix = WipeTower2::extract_wipe_volumes(config);
    REQUIRE(matrix.size() == 2);
    REQUIRE(matrix[0].size() == 2);
    REQUIRE(matrix[1].size() == 2);
    CHECK_THAT(matrix[0][1], WithinAbs(11.f, 1e-6f));
    CHECK_THAT(matrix[1][0], WithinAbs(12.f, 1e-6f));
}

TEST_CASE("WipeTower2 returns an empty flush estimate for an empty matrix", "[WipeTower][WipeTowerExtended]")
{
    DynamicPrintConfig config = extraction_config(true, true);
    config.option<ConfigOptionFloats>("flush_volumes_matrix")->values.clear();
    CHECK_THAT(WipeTower2::estimate_semm_flush_volume(config, 2), WithinAbs(0.f, 1e-6f));
}

TEST_CASE("WipeTower2 SEMM estimate averages row maxima and scales by filament count", "[WipeTower][WipeTowerExtended]")
{
    const DynamicPrintConfig config = extraction_config(true, true);
    // The configured flush multiplier scales the reverse pair to 40 mm3, so the
    // row maxima are 20 and 40: (20 + 40) / 2 * 0.6 = 18 mm3 per filament.
    CHECK_THAT(WipeTower2::estimate_semm_flush_volume(config, 1), WithinAbs(18.f, 1e-5f));
    CHECK_THAT(WipeTower2::estimate_semm_flush_volume(config, 2), WithinAbs(36.f, 1e-5f));
    CHECK_THAT(WipeTower2::estimate_semm_flush_volume(config, 0), WithinAbs(0.f, 1e-6f));
}

TEST_CASE("WipeTower2 gap walls are disabled for cone walls", "[WipeTower][WipeTowerExtended][WipeTowerGapWall]")
{
    FullPrintConfig config;
    config.prime_tower_skip_points.value = true;
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwRectangle;
    CHECK(WipeTower2::use_gap_wall(config));
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwRib;
    CHECK(WipeTower2::use_gap_wall(config));
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwCone;
    CHECK_FALSE(WipeTower2::use_gap_wall(config));
    config.prime_tower_skip_points.value = false;
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwRectangle;
    CHECK_FALSE(WipeTower2::use_gap_wall(config));
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwRib;
    CHECK_FALSE(WipeTower2::use_gap_wall(config));
    config.wipe_tower_wall_type.value = WipeTowerWallType::wtwCone;
    CHECK_FALSE(WipeTower2::use_gap_wall(config));
}

TEST_CASE("WipeTower2 tower temperature wait is only enabled for multi-extruder prints", "[WipeTower][WipeTowerExtended]")
{
    FullPrintConfig config;
    config.wait_for_temp_on_wipe_tower.value = true;
    config.single_extruder_multi_material.value = false;
    CHECK(WipeTower2::wait_for_temp_enabled(config));
    config.single_extruder_multi_material.value = true;
    CHECK_FALSE(WipeTower2::wait_for_temp_enabled(config));
    config.wait_for_temp_on_wipe_tower.value = false;
    config.single_extruder_multi_material.value = false;
    CHECK_FALSE(WipeTower2::wait_for_temp_enabled(config));
}

TEST_CASE("WipeTower2 direct planning keeps layers ordered and records every transition", "[WipeTower][WipeTowerExtended]")
{
    const DirectRun run = run_direct_tower({
        {0.2f, 0.2f, 0, 1, 35.f},
        {0.4f, 0.2f, 1, 0, 20.f},
        {0.6f, 0.2f, 0, 1, 50.f},
    });
    require_finite_result(run);
    CHECK(run.planned_layers == 3);
    CHECK(run.active_layers == 3);
    CHECK(run.tool_changes == 3);
    CHECK_THAT(run.height, WithinAbs(0.6f, 1e-4f));
    REQUIRE(run.used_until_layer.size() >= 3);
    CHECK_THAT(run.used_until_layer[1].first, WithinAbs(0.2f, 1e-4f));
    CHECK_THAT(run.used_until_layer[2].first, WithinAbs(0.4f, 1e-4f));
    REQUIRE(run.z_depth.size() >= 2);
    CHECK(run.z_depth.front().second >= run.z_depth.back().second);
}

TEST_CASE("WipeTower2 reserves more depth for a larger requested purge", "[WipeTower][WipeTowerExtended]")
{
    const DirectRun small = run_direct_tower({{0.2f, 0.2f, 0, 1, 15.f}});
    const DirectRun large = run_direct_tower({{0.2f, 0.2f, 0, 1, 150.f}});
    require_finite_result(small);
    require_finite_result(large);
    CHECK(large.depth > small.depth);
}

TEST_CASE("WipeTower2 same-tool layers still produce a finite finishing layer", "[WipeTower][WipeTowerExtended]")
{
    const DirectRun run = run_direct_tower({
        {0.2f, 0.2f, 0, 0, 0.f},
        {0.4f, 0.2f, 0, 0, 0.f},
    });
    require_finite_result(run);
    CHECK(run.planned_layers == 2);
    CHECK(run.tool_changes == 0);
    REQUIRE(run.used_filament.size() >= 1);
    CHECK(run.used_filament.front() > 0.f);
}

TEST_CASE("WipeTower2 respects the configured width, layer height, and zero brim", "[WipeTower][WipeTowerExtended]")
{
    const DirectRun run = run_direct_tower({{0.2f, 0.2f, 0, 1, 60.f}});
    require_finite_result(run);
    CHECK_THAT(run.width, WithinAbs(35.f, 1e-4f));
    CHECK(run.depth > 0.f);
    CHECK_THAT(run.height, WithinAbs(0.2f, 1e-4f));
    CHECK_THAT(run.brim, WithinAbs(0.f, 1e-4f));
}

TEST_CASE("WipeTower2 used filament is cumulative by planned layer", "[WipeTower][WipeTowerExtended]")
{
    const DirectRun run = run_direct_tower({
        {0.2f, 0.2f, 0, 1, 35.f},
        {0.4f, 0.2f, 1, 0, 35.f},
    });
    require_finite_result(run);
    REQUIRE(run.used_until_layer.size() >= 3);
    REQUIRE(run.used_until_layer[0].second.size() >= 2);
    REQUIRE(run.used_until_layer[1].second.size() >= 2);
    REQUIRE(run.used_until_layer[2].second.size() >= 2);
    CHECK(run.used_until_layer[1].second[0] >= run.used_until_layer[0].second[0]);
    CHECK(run.used_until_layer[1].second[1] >= run.used_until_layer[0].second[1]);
    CHECK(run.used_until_layer[2].second[0] >= run.used_until_layer[1].second[0]);
    CHECK(run.used_until_layer[2].second[1] >= run.used_until_layer[1].second[1]);
    REQUIRE(run.used_filament.size() == 2);
    for (size_t tool = 0; tool < 2; ++tool) {
        CHECK_THAT(run.used_until_layer.front().second[tool], WithinAbs(0.f, 1e-6f));
        CHECK(run.used_filament[tool] > 0.f);
        CHECK_THAT(run.used_until_layer.back().second[tool], WithinAbs(run.used_filament[tool], 1e-5f));
    }
}

} // namespace extended_tower_contracts

namespace legacy_tower_direct_contracts {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

FullPrintConfig legacy_config(bool semm = false,
                              WipeTowerWallType wall = WipeTowerWallType::wtwRectangle,
                              bool sparse = false,
                              bool arc_fitting = false,
                              bool same_extruder = false)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", semm},
        {"enable_prime_tower", true},
        {"prime_tower_width", 35},
        {"prime_tower_infill_gap", 150},
        {"nozzle_diameter", "0.4"},
        {"filament_diameter", "1.75,1.75"},
        {"prime_tower_brim_width", 0},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_wall_type", wall == WipeTowerWallType::wtwRib ? "rib" : "rectangle"},
        {"prime_tower_skip_points", false},
        {"wipe_tower_no_sparse_layers", !sparse},
        {"wipe_tower_extra_flow", 100},
        {"wipe_tower_extra_spacing", 100},
        {"enable_arc_fitting", arc_fitting},
        {"filament_prime_volume", "80,80"},
        {"filament_prime_volume_nc", "80,80"},
        {"filament_change_length", "10,10"},
        {"filament_change_length_nc", "30,30"},
        {"flush_volumes_matrix", "0,80,80,0"},
        {"filament_adhesiveness_category", "0,1"},
    });
    // Match the physical extruders in group_for_two_filaments, after the nozzle override.
    config.set_num_extruders(same_extruder ? 1 : 2);
    config.set_deserialize_strict({
        {"filament_map", same_extruder ? "1,1" : "1,2"},
        {"physical_extruder_map", same_extruder ? "0" : "0,1"},
        {"extruder_max_nozzle_count", same_extruder ? "2" : "1,1"},
    });
    FullPrintConfig full;
    // Extruder normalization adds dynamic-only metadata; copy the static print columns.
    full.apply(config, true);
    REQUIRE(full.filament_ramming_volumetric_speed.size() == 1);
    REQUIRE(full.filament_ramming_volumetric_speed_nc.size() == 1);
    return full;
}

struct DirectRun {
    std::vector<std::vector<WipeTower::ToolChangeResult>> layers;
    float depth = 0.f;
    float width = 0.f;
    float height = 0.f;
    float brim = 0.f;
    int toolchanges = 0;
};

std::optional<MultiNozzleUtils::LayeredNozzleGroupResult> group_for_two_filaments(bool same_extruder)
{
    std::vector<MultiNozzleUtils::NozzleInfo> nozzles;
    nozzles.push_back({"0.4", nvtStandard, 0, 0});
    nozzles.push_back({"0.4", nvtStandard, same_extruder ? 0 : 1, 1});
    return MultiNozzleUtils::LayeredNozzleGroupResult::create(
        std::vector<int>{0, 1}, nozzles, std::vector<unsigned int>{0, 1});
}

void require_legacy_topology(const FullPrintConfig &config,
                             const MultiNozzleUtils::LayeredNozzleGroupResult &group)
{
    REQUIRE(config.nozzle_diameter.size() == size_t(group.get_extruder_count()));
    REQUIRE(config.physical_extruder_map.size() == config.nozzle_diameter.size());
    REQUIRE(config.extruder_printable_height.size() == config.nozzle_diameter.size());
    for (int extruder : group.get_used_extruders()) {
        REQUIRE(extruder >= 0);
        REQUIRE(size_t(extruder) < config.nozzle_diameter.size());
        REQUIRE(config.physical_extruder_map.get_at(size_t(extruder)) == extruder);
        REQUIRE(config.extruder_max_nozzle_count.get_at(size_t(extruder)) >= int(group.get_used_nozzles_in_extruder(extruder).size()));
    }
    for (unsigned int filament : group.get_used_filaments())
        REQUIRE(config.filament_map.get_at(filament) == group.get_extruder_id(int(filament)) + 1);
    // These variant columns deliberately retain singleton defaults: the producer must
    // resolve their fallback before checking nil, just as it does before using the value.
    REQUIRE_FALSE(config.filament_ramming_volumetric_speed.empty());
    REQUIRE_FALSE(config.filament_ramming_volumetric_speed_nc.empty());
    REQUIRE_FALSE(config.filament_ramming_travel_time.empty());
    REQUIRE_FALSE(config.filament_ramming_travel_time_nc.empty());
    REQUIRE_FALSE(config.nozzle_temperature.empty());
    REQUIRE_FALSE(config.nozzle_temperature_initial_layer.empty());
    REQUIRE_FALSE(config.hotend_cooling_rate.empty());
    REQUIRE_FALSE(config.filament_pre_cooling_temperature.empty());
    REQUIRE_FALSE(config.filament_pre_cooling_temperature_nc.empty());
}

DirectRun run_direct(const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> &plan,
                     bool semm = false,
                     WipeTowerWallType wall = WipeTowerWallType::wtwRectangle,
                     bool sparse = false,
                     bool arc_fitting = false,
                     bool same_extruder = false)
{
    FullPrintConfig config = legacy_config(semm, wall, sparse, arc_fitting, same_extruder);
    auto group = group_for_two_filaments(same_extruder);
    REQUIRE(group.has_value());
    legacy_tower_direct_contracts::require_legacy_topology(config, *group);
    WipeTower tower(config, 0, Vec3d::Zero(), 0, 8.f,
                    std::vector<unsigned int>{0, 1}, true);
    tower.set_nozzle_group_result(*group);
    tower.set_used_filament_ids({0, 1});
    tower.set_filament_categories({0, 1});
    tower.set_extruder(0, config, 0);
    tower.set_extruder(1, config, 1);
    for (const auto &[z, h, old_tool, new_tool, purge] : plan)
        tower.plan_toolchange(z, h, old_tool, new_tool, purge, purge, purge);

    DirectRun run;
    tower.generate_new(run.layers);
    run.depth = tower.get_depth();
    run.width = tower.width();
    run.height = tower.get_height();
    run.brim = tower.get_brim_width();
    run.toolchanges = tower.get_number_of_toolchanges();
    return run;
}

float extruded_length(WipeTower::ToolChangeResult tcr)
{
    return tcr.total_extrusion_length_in_plane();
}

std::size_t nonempty_layers(const DirectRun &run)
{
    return static_cast<std::size_t>(std::count_if(run.layers.begin(), run.layers.end(),
        [](const auto &layer) { return !layer.empty(); }));
}

void require_finite_run(const DirectRun &run)
{
    REQUIRE_FALSE(run.layers.empty());
    REQUIRE(run.width > 0.f);
    REQUIRE(run.depth > 0.f);
    CHECK(run.height > 0.f);
    for (const auto &layer : run.layers) {
        for (const auto &tcr : layer) {
            CHECK(std::isfinite(double(tcr.print_z)));
            CHECK(std::isfinite(double(tcr.layer_height)));
            CHECK(std::isfinite(double(tcr.elapsed_time)));
            CHECK(std::isfinite(double(tcr.purge_volume)));
            CHECK(tcr.layer_height > 0.f);
            CHECK(tcr.elapsed_time >= 0.f);
            CHECK(extruded_length(tcr) > 0.f);
            CHECK(std::isfinite(double(tcr.start_pos.x())));
            CHECK(std::isfinite(double(tcr.start_pos.y())));
            CHECK(std::isfinite(double(tcr.end_pos.x())));
            CHECK(std::isfinite(double(tcr.end_pos.y())));
        }
    }
}

} // namespace

TEST_CASE("Legacy WipeTower emits one planned result for every requested layer", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 0, 80.f},
        {0.6f, 0.2f, 0, 1, 80.f},
    });
    require_finite_run(run);
    REQUIRE(run.layers.size() == 3);
    CHECK(nonempty_layers(run) == 3);
    CHECK(run.toolchanges == 3);
    REQUIRE_FALSE(run.layers[0].empty());
    REQUIRE_FALSE(run.layers[1].empty());
    REQUIRE_FALSE(run.layers[2].empty());
    CHECK(run.layers[0].front().initial_tool == 0);
    CHECK(run.layers[0].front().new_tool == 1);
    CHECK(run.layers[1].front().initial_tool == 1);
    CHECK(run.layers[1].front().new_tool == 0);
    CHECK(run.layers[2].front().initial_tool == 0);
    CHECK(run.layers[2].front().new_tool == 1);
}

TEST_CASE("Legacy WipeTower records the configured purge volume on each transition", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun run = run_direct({{0.2f, 0.2f, 0, 1, 55.f}});
    require_finite_run(run);
    REQUIRE_FALSE(run.layers.front().empty());
    CHECK_THAT(run.layers.front().front().purge_volume, WithinAbs(55.f, 1e-4f));
}

TEST_CASE("Legacy WipeTower does not create a tool change for an unchanged tool", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 0, 80.f},
        {0.4f, 0.2f, 0, 0, 80.f},
    });
    // Every planned layer keeps a slot, empty here, so later G-code stays indexed by planned layer.
    CHECK(run.layers.size() == 2);
    CHECK_THAT(run.depth, WithinAbs(0.f, 1e-5f));
    CHECK(run.toolchanges == 0);
    CHECK(nonempty_layers(run) == 0);
}

TEST_CASE("Legacy WipeTower preserves layer heights in generated results", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun run = run_direct({
        {0.25f, 0.25f, 0, 1, 80.f},
        {0.55f, 0.30f, 1, 0, 80.f},
    });
    require_finite_run(run);
    REQUIRE(run.layers.size() == 2);
    REQUIRE_FALSE(run.layers[0].empty());
    REQUIRE_FALSE(run.layers[1].empty());
    CHECK_THAT(run.layers[0].front().layer_height, WithinAbs(0.25f, 1e-5f));
    CHECK_THAT(run.layers[1].front().layer_height, WithinAbs(0.30f, 1e-5f));
    CHECK_THAT(run.layers[0].front().print_z, WithinAbs(0.25f, 1e-5f));
    CHECK_THAT(run.layers[1].front().print_z, WithinAbs(0.55f, 1e-5f));
    CHECK_THAT(run.height, WithinAbs(0.55f, 1e-5f));
}

TEST_CASE("Legacy WipeTower geometry responds to purge demand", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun low = run_direct({{0.2f, 0.2f, 0, 1, 20.f}});
    const DirectRun high = run_direct({{0.2f, 0.2f, 0, 1, 160.f}});
    require_finite_run(low);
    require_finite_run(high);
    CHECK(high.depth >= low.depth);
    // Oval extrusion area is a rectangle plus two semicircular ends. At
    // 0.2mm height and 0.5mm width, 20/160mm3 require 7/52 whole purge lines.
    // Ramming 10mm of 1.75mm filament requires four wider (1mm) lines.
    // The explicit 150% infill gap adds 0.25mm to both line spacings.
    const double pi = std::acos(-1.0);
    const auto oval_area = [pi](double width) {
        return 0.2 * (width - 0.2) + pi * 0.1 * 0.1;
    };
    const double ramming_lines = std::ceil(10.0 * pi * 1.75 * 1.75 / 4.0 /
                                           oval_area(1.0) / (35.0 - 1.0 - 0.5));
    const auto expected_depth = [&](double volume) {
        const double purge_lines = std::ceil(volume / oval_area(0.5) / (35.0 - 1.0));
        return 0.5 + purge_lines * 0.75 + ramming_lines * 1.25;
    };
    CHECK_THAT(low.depth, WithinAbs(expected_depth(20.0), 1e-3));
    CHECK_THAT(high.depth, WithinAbs(expected_depth(160.0), 1e-3));

}

TEST_CASE("Legacy WipeTower emits a rectangle footprint for rectangle walls", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun run = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false,
                                     WipeTowerWallType::wtwRectangle);
    require_finite_run(run);
    CHECK_THAT(run.width, WithinAbs(35.f, 1e-4f));
    CHECK(run.depth > 0.f);
    CHECK_THAT(run.brim, WithinAbs(0.f, 1e-5f));
}

TEST_CASE("Legacy WipeTower rib wall remains finite and changes the footprint contract", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun rectangle = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false,
                                           WipeTowerWallType::wtwRectangle);
    const DirectRun rib = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false,
                                     WipeTowerWallType::wtwRib);
    require_finite_run(rectangle);
    require_finite_run(rib);
    CHECK(rib.width < rectangle.width);
    CHECK(rib.depth >= rectangle.depth);
}

TEST_CASE("Legacy WipeTower separates same-extruder nozzle changes from extruder changes", "[WipeTower][WipeTowerLegacyExtended]")
{
    const DirectRun extruder = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false,
                                          WipeTowerWallType::wtwRectangle, false, false, false);
    const DirectRun nozzle = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false,
                                        WipeTowerWallType::wtwRectangle, false, false, true);
    require_finite_run(extruder);
    require_finite_run(nozzle);
    REQUIRE_FALSE(extruder.layers.front().empty());
    REQUIRE_FALSE(nozzle.layers.front().empty());
    CHECK(extruder.layers.front().front().is_tool_change);
    CHECK(nozzle.layers.front().front().is_tool_change);
    // Changing 30mm rather than 10mm of filament requires twelve rather
    // than four ramming lines, each spaced at the configured 1.25mm.
    CHECK_THAT(nozzle.depth - extruder.depth, WithinAbs(8.f * 1.25f, 1e-4f));
}


namespace {

struct PrimeTowerSettingRun {
    std::vector<std::vector<WipeTower::ToolChangeResult>> layers;
    std::vector<double> layer_extrusion;
    std::vector<float> layer_positive_y_span;
    std::string gcode;
    std::size_t travel_moves = 0;
    std::size_t extrusion_moves = 0;
    float depth = 0.f;
    float height = 0.f;
};

FullPrintConfig prime_tower_setting_config(bool framework, bool flat_ironing, bool gap_wall,
                                           float ironing_area = 16.f)
{
    FullPrintConfig config = legacy_config();
    config.prime_tower_enable_framework.value = framework;
    config.prime_tower_flat_ironing.value = flat_ironing;
    config.prime_tower_skip_points.value = gap_wall;
    config.filament_tower_ironing_area.values.assign(2, ironing_area);
    config.filament_adhesiveness_category.values.assign(2, 0);
    return config;
}

PrimeTowerSettingRun run_prime_tower_settings(
    const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> &plan,
    bool framework, bool flat_ironing, bool gap_wall, float ironing_area = 16.f)
{
    const FullPrintConfig config = prime_tower_setting_config(framework, flat_ironing, gap_wall, ironing_area);
    const auto group = group_for_two_filaments(false);
    REQUIRE(group.has_value());

    legacy_tower_direct_contracts::require_legacy_topology(config, *group);
    WipeTower tower(config, 0, Vec3d::Zero(), 0, 8.f, {0, 1}, true);
    tower.set_nozzle_group_result(*group);
    tower.set_used_filament_ids({0, 1});
    tower.set_filament_categories({0, 0});
    tower.set_extruder(0, config, 0);
    tower.set_extruder(1, config, 1);
    for (const auto &[z, height, old_tool, new_tool, purge] : plan)
        tower.plan_toolchange(z, height, old_tool, new_tool, purge, purge, purge);

    PrimeTowerSettingRun result;
    tower.generate_new(result.layers);
    result.depth = tower.get_depth();
    result.height = tower.get_height();
    result.layer_extrusion.reserve(result.layers.size());
    result.layer_positive_y_span.reserve(result.layers.size());
    for (const auto &layer : result.layers) {
        double length = 0.;
        float min_y = std::numeric_limits<float>::infinity();
        float max_y = -std::numeric_limits<float>::infinity();
        for (const auto &change : layer) {
            result.gcode += change.gcode;
            for (size_t i = 1; i < change.extrusions.size(); ++i) {
                if (change.extrusions[i].width > 0.f) {
                    length += (change.extrusions[i].pos - change.extrusions[i - 1].pos).norm();
                    min_y = std::min({min_y, change.extrusions[i - 1].pos.y(), change.extrusions[i].pos.y()});
                    max_y = std::max({max_y, change.extrusions[i - 1].pos.y(), change.extrusions[i].pos.y()});
                }
            }
        }
        result.layer_extrusion.push_back(length);
        result.layer_positive_y_span.push_back(max_y - min_y);
    }

    GCodeReader parser;
    parser.parse_buffer(result.gcode, [&result](GCodeReader &, const GCodeReader::GCodeLine &line) {
        if (!line.cmd_is("G1") || (!line.has_x() && !line.has_y()))
            return;
        if (line.has_e())
            ++result.extrusion_moves;
        else
            ++result.travel_moves;
    });
    return result;
}

void require_prime_tower_run(const PrimeTowerSettingRun &run, std::size_t expected_layers)
{
    REQUIRE(run.layers.size() == expected_layers);
    REQUIRE(run.layer_extrusion.size() == expected_layers);
    REQUIRE(run.layer_positive_y_span.size() == expected_layers);
    REQUIRE_FALSE(run.gcode.empty());
    REQUIRE(run.travel_moves > 0);
    REQUIRE(run.extrusion_moves > 0);
    CHECK(std::isfinite(double(run.depth)));
    CHECK(std::isfinite(double(run.height)));
    CHECK(run.depth > 0.f);
    CHECK(run.height > 0.f);
    for (const auto &layer : run.layer_extrusion) {
        CHECK(std::isfinite(layer));
        CHECK(layer > 0.);
    }
    for (const float span : run.layer_positive_y_span) {
        CHECK(std::isfinite(double(span)));
        CHECK(span > 0.f);
    }
}

} // namespace

TEST_CASE("Prime tower framework keeps later direct layers at the first purge depth", "[WipeTower][PrimeTowerFramework]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 160.f},
        {0.4f, 0.2f, 1, 0, 20.f},
        {0.6f, 0.2f, 0, 1, 20.f},
    };
    const PrimeTowerSettingRun disabled = run_prime_tower_settings(plan, false, false, false);
    const PrimeTowerSettingRun enabled = run_prime_tower_settings(plan, true, false, false);
    require_prime_tower_run(disabled, 3);
    require_prime_tower_run(enabled, 3);

    CHECK_THAT(enabled.depth, WithinAbs(disabled.depth, 1e-4f));
    CHECK_THAT(enabled.height, WithinAbs(disabled.height, 1e-4f));
    CHECK(enabled.layer_extrusion[1] > disabled.layer_extrusion[1] + 0.5);
    CHECK(enabled.layer_extrusion[2] > disabled.layer_extrusion[2] + 0.5);
    CHECK(enabled.layer_positive_y_span[1] > disabled.layer_positive_y_span[1] + 0.5f);
    CHECK(enabled.layer_positive_y_span[2] > disabled.layer_positive_y_span[2] + 0.5f);
    CHECK_THAT(enabled.layer_positive_y_span[1], WithinAbs(enabled.layer_positive_y_span[0], 0.5f));
    CHECK_THAT(enabled.layer_positive_y_span[2], WithinAbs(enabled.layer_positive_y_span[0], 0.5f));
}

TEST_CASE("Prime tower flat ironing adds area dependent travel after the gap wall", "[WipeTower][PrimeTowerFlatIroning]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f},
    };
    const PrimeTowerSettingRun disabled = run_prime_tower_settings(plan, false, false, true);
    const PrimeTowerSettingRun small_area = run_prime_tower_settings(plan, false, true, true, 4.f);
    const PrimeTowerSettingRun large_area = run_prime_tower_settings(plan, false, true, true, 16.f);
    require_prime_tower_run(disabled, 1);
    require_prime_tower_run(small_area, 1);
    require_prime_tower_run(large_area, 1);

    CHECK(small_area.travel_moves > disabled.travel_moves);
    CHECK(large_area.travel_moves > small_area.travel_moves);
    CHECK(small_area.extrusion_moves == disabled.extrusion_moves);
    CHECK(large_area.extrusion_moves == disabled.extrusion_moves);
    CHECK(small_area.layer_extrusion.front() > 0.);
    CHECK(large_area.layer_extrusion.front() > 0.);
}

namespace type1_ramming_contracts {

FullPrintConfig type1_ramming_config(double ramming_rate, double ramming_rate_nc,
                                     double reverse_time, double reverse_time_nc,
                                     bool enable_pre_heating,
                                     int pre_cooling_temperature,
                                     int pre_cooling_temperature_nc,
                                     double cooling_rate = 2.,
                                     int initial_temperature = 200)
{
    FullPrintConfig config = legacy_config();
    config.nozzle_diameter.values = {0.4, 0.4};
    config.filament_diameter.values = {1.75, 1.75};
    config.filament_map.values = {1, 2};
    config.physical_extruder_map.values = {0, 1};
    config.extruder_printable_height.values = {250., 250.};
    config.filament_max_volumetric_speed.values = {6., 6.};
    config.filament_ramming_volumetric_speed.values = {ramming_rate, 4.};
    config.filament_ramming_volumetric_speed_nc.values = {ramming_rate_nc, 4.};
    config.filament_change_length.values = {10., 10.};
    config.filament_change_length_nc.values = {10., 10.};
    config.filament_ramming_travel_time.values = {reverse_time, 0.};
    config.filament_ramming_travel_time_nc.values = {reverse_time_nc, 0.};
    config.filament_pre_cooling_temperature.values = {pre_cooling_temperature, pre_cooling_temperature};
    config.filament_pre_cooling_temperature_nc.values = {pre_cooling_temperature_nc, pre_cooling_temperature_nc};
    config.hotend_cooling_rate.values = {cooling_rate, cooling_rate};
    config.enable_pre_heating.value = enable_pre_heating;
    config.filament_adhesiveness_category.values = {0, 0};
    config.filament_is_support.values = {false, false};
    config.filament_soluble.values = {false, false};
    config.nozzle_temperature.values = {200, 200};
    config.nozzle_temperature_initial_layer.values = {initial_temperature, initial_temperature};
    config.use_relative_e_distances.value = true;
    config.enable_arc_fitting.value = ArcFittingMode::Disabled;
    config.wipe_tower_no_sparse_layers.value = true;
    config.timelapse_type.value = TimelapseType::tlTraditional;
    config.enable_wrapping_detection.value = false;
    return config;
}

struct Type1Run {
    std::vector<WipeTower::ToolChangeResult> changes;
};

Type1Run run_type1(const FullPrintConfig &config, bool same_extruder)
{
    const auto group = group_for_two_filaments(same_extruder);
    REQUIRE(group.has_value());

    FullPrintConfig effective_config = config;
    effective_config.physical_extruder_map.values = same_extruder ? std::vector<int>{0, 0} : std::vector<int>{0, 1};
    WipeTower tower(effective_config, 0, Vec3d::Zero(), 0, 0.6f, {0, 1}, true);
    tower.set_nozzle_group_result(*group);
    tower.set_used_filament_ids({0, 1});
    tower.set_filament_categories({0, 0});
    tower.set_extruder(0, effective_config, 0);
    tower.set_extruder(1, effective_config, 1);
    tower.plan_toolchange(0.2f, 0.2f, 0, 1, 80.f, 80.f, 80.f);
    tower.plan_toolchange(0.4f, 0.2f, 1, 0, 80.f, 80.f, 80.f);
    tower.plan_toolchange(0.6f, 0.2f, 0, 1, 80.f, 80.f, 80.f);

    std::vector<std::vector<WipeTower::ToolChangeResult>> layers;
    tower.generate_new(layers);
    REQUIRE(layers.size() == 3);

    Type1Run result;
    for (const auto &layer : layers)
        for (const auto &change : layer)
            if (change.is_tool_change)
                result.changes.push_back(change);
    return result;
}

struct RammingMetrics {
    bool finite = true;
    std::size_t positive_moves = 0;
    std::size_t travel_moves = 0;
    std::size_t m106_count = 0;
    std::vector<double> m106_duties;
    std::vector<double> m104_temperatures;
    double positive_volume = 0.;
    double positive_extrusion_time = 0.;
    double positive_rate_max = 0.;
    double travel_xy = 0.;
    double motion_time = 0.;
    double reverse_travel_time = 0.;
    bool saw_positive_motion = false;
    bool saw_initial_travel = false;
};

RammingMetrics parse_ramming(const WipeTower::ToolChangeResult &change)
{
    RammingMetrics metrics;
    GCodeReader reader;
    DynamicPrintConfig reader_config = DynamicPrintConfig::full_print_config();
    reader_config.set_key_value("use_relative_e_distances", new ConfigOptionBool(true));
    reader.apply_config(reader_config);
    // WipeTowerWriter does not emit its initial position; the public nozzle result
    // carries the rotated starting point used by the emitted coordinates.
    reader.x() = change.nozzle_change_result.start_pos.x();
    reader.y() = change.nozzle_change_result.start_pos.y();
    reader.z() = change.print_z;
    reader.e() = 0.f;
    reader.f() = 0.f;
    const double filament_area = std::acos(-1.0) * 1.75 * 1.75 / 4.;

    reader.parse_buffer(change.nozzle_change_result.gcode,
        [&metrics, filament_area](GCodeReader &reader, const GCodeReader::GCodeLine &line) {
            if (line.cmd_is("M106")) {
                ++metrics.m106_count;
                float duty = 0.f;
                if (line.has_value('S', duty) && std::isfinite(duty))
                    metrics.m106_duties.push_back(duty);
                else
                    metrics.finite = false;
                return;
            }
            if (line.cmd_is("M104")) {
                float temperature = 0.f;
                if (line.has_value('S', temperature) && std::isfinite(temperature))
                    metrics.m104_temperatures.push_back(temperature);
                else
                    metrics.finite = false;
                return;
            }
            if (!line.cmd_is("G0") && !line.cmd_is("G1"))
                return;

            const double distance = line.dist_XY(reader);
            const double delta_e = line.dist_E(reader);
            const double feedrate = line.new_F(reader);
            if (!std::isfinite(distance) || !std::isfinite(delta_e) || !std::isfinite(feedrate)) {
                metrics.finite = false;
                return;
            }
            if (distance <= EPSILON)
                return;
            if (feedrate <= 0.) {
                metrics.finite = false;
                return;
            }
            const double seconds = distance / feedrate * 60.;
            if (!std::isfinite(seconds)) {
                metrics.finite = false;
                return;
            }
            metrics.motion_time += seconds;
            if (delta_e > 0. && line.has_e()) {
                ++metrics.positive_moves;
                metrics.saw_positive_motion = true;
                metrics.positive_extrusion_time += seconds;
                metrics.positive_volume += delta_e * filament_area;
                metrics.positive_rate_max = std::max(metrics.positive_rate_max,
                    delta_e * filament_area * feedrate / (distance * 60.));
            } else if (!line.has_e()) {
                ++metrics.travel_moves;
                metrics.travel_xy += distance;
                if (metrics.saw_positive_motion) {
                    if (!metrics.saw_initial_travel) {
                        metrics.saw_initial_travel = true;
                    } else {
                        metrics.reverse_travel_time += seconds;
                    }
                }
            }
        });
    return metrics;
}

std::vector<RammingMetrics> parse_all_ramming(const Type1Run &run)
{
    std::vector<RammingMetrics> metrics;
    metrics.reserve(run.changes.size());
    for (const auto &change : run.changes)
        metrics.push_back(parse_ramming(change));
    return metrics;
}

void require_ramming_result(const Type1Run &run, bool same_extruder)
{
    REQUIRE(run.changes.size() == 3);
    const std::array<int, 3> initial_tools = {{0, 1, 0}};
    const std::array<int, 3> new_tools = {{1, 0, 1}};
    for (std::size_t i = 0; i < run.changes.size(); ++i) {
        const auto &change = run.changes[i];
        REQUIRE(change.is_tool_change);
        REQUIRE(change.initial_tool == initial_tools[i]);
        REQUIRE(change.new_tool == new_tools[i]);
        REQUIRE_THAT(change.print_z, Catch::Matchers::WithinAbs(0.2 * (i + 1), 1e-6));
        REQUIRE(change.nozzle_change_result.is_extruder_change == !same_extruder);
        REQUIRE_FALSE(change.nozzle_change_result.gcode.empty());
    }
}

} // namespace type1_ramming_contracts

TEST_CASE("Type1 ramming uses explicit, -1 and nil volumetric fallbacks", "[WipeTower][Type1WipeRamming]")
{
    using namespace type1_ramming_contracts;
    const double nil_rate = ConfigOptionFloatsNullable::nil_value();
    const Type1Run explicit_rate = run_type1(type1_ramming_config(2., 2., 0., 0., false, 100, 100), false);
    const Type1Run fallback_rate = run_type1(type1_ramming_config(-1., -1., 0., 0., false, 100, 100), false);
    const Type1Run nil_fallback = run_type1(type1_ramming_config(nil_rate, nil_rate, 0., 0., false, 100, 100), false);
    require_ramming_result(explicit_rate, false);
    require_ramming_result(fallback_rate, false);
    require_ramming_result(nil_fallback, false);
    const RammingMetrics explicit_metrics = parse_ramming(explicit_rate.changes.front());
    const RammingMetrics fallback_metrics = parse_ramming(fallback_rate.changes.front());
    const RammingMetrics nil_metrics = parse_ramming(nil_fallback.changes.front());
    REQUIRE(explicit_metrics.finite);
    REQUIRE(fallback_metrics.finite);
    REQUIRE(nil_metrics.finite);
    REQUIRE(explicit_metrics.positive_moves > 0);
    REQUIRE(fallback_metrics.positive_moves > 0);
    REQUIRE(nil_metrics.positive_moves > 0);
    CHECK_THAT(explicit_metrics.positive_rate_max, Catch::Matchers::WithinAbs(2., 0.10));
    CHECK_THAT(fallback_metrics.positive_rate_max, Catch::Matchers::WithinAbs(6., 0.10));
    CHECK_THAT(nil_metrics.positive_rate_max, Catch::Matchers::WithinAbs(6., 0.10));
    CHECK(fallback_metrics.positive_rate_max > explicit_metrics.positive_rate_max + 1.5);
    CHECK_THAT(nil_metrics.positive_rate_max, Catch::Matchers::WithinAbs(fallback_metrics.positive_rate_max, 0.10));
    CHECK_THAT(fallback_metrics.positive_volume, Catch::Matchers::WithinAbs(explicit_metrics.positive_volume, 0.05));
    CHECK_THAT(nil_metrics.positive_volume, Catch::Matchers::WithinAbs(fallback_metrics.positive_volume, 0.05));
}

TEST_CASE("Type1 nozzle ramming uses the hotend rate and cooling commands", "[WipeTower][Type1WipeRamming]")
{
    using namespace type1_ramming_contracts;
    const double nil_rate = ConfigOptionFloatsNullable::nil_value();
    const Type1Run explicit_rate = run_type1(type1_ramming_config(2., 1.5, 0., 0., false, 0, 100), true);
    const Type1Run fallback_rate = run_type1(type1_ramming_config(2., -1., 0., 0., false, 0, 100), true);
    const Type1Run nil_fallback = run_type1(type1_ramming_config(2., nil_rate, 0., 0., false, 0, 100), true);
    require_ramming_result(explicit_rate, true);
    require_ramming_result(fallback_rate, true);
    require_ramming_result(nil_fallback, true);
    const RammingMetrics explicit_metrics = parse_ramming(explicit_rate.changes.front());
    const RammingMetrics fallback_metrics = parse_ramming(fallback_rate.changes.front());
    const RammingMetrics nil_metrics = parse_ramming(nil_fallback.changes.front());
    REQUIRE(explicit_metrics.finite);
    REQUIRE(fallback_metrics.finite);
    REQUIRE(nil_metrics.finite);
    REQUIRE(explicit_metrics.positive_moves > 0);
    REQUIRE(fallback_metrics.positive_moves > 0);
    REQUIRE(nil_metrics.positive_moves > 0);
    CHECK_THAT(explicit_metrics.positive_rate_max, Catch::Matchers::WithinAbs(1.5, 0.10));
    CHECK_THAT(fallback_metrics.positive_rate_max, Catch::Matchers::WithinAbs(6., 0.10));
    CHECK_THAT(nil_metrics.positive_rate_max, Catch::Matchers::WithinAbs(6., 0.10));
    CHECK(fallback_metrics.positive_rate_max > explicit_metrics.positive_rate_max + 2.5);
    CHECK_THAT(nil_metrics.positive_rate_max, Catch::Matchers::WithinAbs(fallback_metrics.positive_rate_max, 0.10));
    CHECK_THAT(fallback_metrics.positive_volume, Catch::Matchers::WithinAbs(explicit_metrics.positive_volume, 0.05));
    CHECK_THAT(nil_metrics.positive_volume, Catch::Matchers::WithinAbs(fallback_metrics.positive_volume, 0.05));

    const Type1Run cooling_off = run_type1(type1_ramming_config(2., 1.5, 0., 0., false, 100, 100), true);
    const Type1Run cooling_on = run_type1(type1_ramming_config(2., 1.5, 0., 0., true, 100, 100), true);
    require_ramming_result(cooling_off, true);
    require_ramming_result(cooling_on, true);
    const RammingMetrics off_metrics = parse_ramming(cooling_off.changes.front());
    const RammingMetrics on_metrics = parse_ramming(cooling_on.changes.front());
    REQUIRE(off_metrics.finite);
    REQUIRE(on_metrics.finite);
    CHECK(off_metrics.m104_temperatures.empty());
    CHECK(off_metrics.m106_count == 0);
    REQUIRE_FALSE(on_metrics.m104_temperatures.empty());
    CHECK_THAT(on_metrics.m104_temperatures.front(), Catch::Matchers::WithinAbs(100., 0.01));
    REQUIRE_FALSE(on_metrics.m106_duties.empty());
    CHECK_THAT(on_metrics.m106_duties.front(), Catch::Matchers::WithinAbs(255., 0.01));
    CHECK_THAT(on_metrics.positive_volume, Catch::Matchers::WithinAbs(off_metrics.positive_volume, 0.05));
}

TEST_CASE("Type1 physical cooling time follows target delta and cooling rate", "[WipeTower][Type1WipeRamming]")
{
    using namespace type1_ramming_contracts;
    const Type1Run target_zero = run_type1(type1_ramming_config(2., 2., 0., 0., true, 0, 0, 1., 240), false);
    const Type1Run disabled = run_type1(type1_ramming_config(2., 2., 0., 0., false, 100, 100, 1., 240), false);
    const Type1Run target_slow = run_type1(type1_ramming_config(2., 2., 0., 0., true, 100, 100, 1., 240), false);
    const Type1Run target_fast = run_type1(type1_ramming_config(2., 2., 0., 0., true, 100, 100, 5., 240), false);
    require_ramming_result(target_zero, false);
    require_ramming_result(disabled, false);
    require_ramming_result(target_slow, false);
    require_ramming_result(target_fast, false);
    const std::vector<RammingMetrics> zero_metrics = parse_all_ramming(target_zero);
    const std::vector<RammingMetrics> disabled_metrics = parse_all_ramming(disabled);
    const std::vector<RammingMetrics> slow_metrics = parse_all_ramming(target_slow);
    const std::vector<RammingMetrics> fast_metrics = parse_all_ramming(target_fast);
    REQUIRE(zero_metrics.size() == 3);
    REQUIRE(disabled_metrics.size() == 3);
    REQUIRE(slow_metrics.size() == 3);
    REQUIRE(fast_metrics.size() == 3);
    for (const auto &metrics : zero_metrics) {
        REQUIRE(metrics.finite);
        REQUIRE(metrics.positive_moves > 0);
    }
    for (const auto &metrics : disabled_metrics) {
        REQUIRE(metrics.finite);
        REQUIRE(metrics.positive_moves > 0);
    }
    for (const auto &metrics : slow_metrics) {
        REQUIRE(metrics.finite);
        REQUIRE(metrics.positive_moves > 0);
    }
    for (const auto &metrics : fast_metrics) {
        REQUIRE(metrics.finite);
        REQUIRE(metrics.positive_moves > 0);
    }

    // First-layer cooling uses (240-100)/rate; later layers use (200-100)/rate.
    // The writer's integer F and four-decimal E give a small output-quantization allowance.
    const double slow_first_minimum = 140. - (0.02 * 140. + 0.25);
    const double slow_later_minimum = 100. - (0.02 * 100. + 0.25);
    const double fast_first_minimum = 28. - (0.02 * 28. + 0.25);
    const double fast_later_minimum = 20. - (0.02 * 20. + 0.25);
    CHECK(slow_metrics[0].positive_extrusion_time >= slow_first_minimum);
    CHECK(slow_metrics[1].positive_extrusion_time >= slow_later_minimum);
    CHECK(slow_metrics[2].positive_extrusion_time >= slow_later_minimum);
    CHECK(fast_metrics[0].positive_extrusion_time >= fast_first_minimum);
    CHECK(fast_metrics[1].positive_extrusion_time >= fast_later_minimum);
    CHECK(fast_metrics[2].positive_extrusion_time >= fast_later_minimum);
    CHECK(slow_metrics[0].positive_extrusion_time > slow_metrics[1].positive_extrusion_time);
    CHECK(fast_metrics[0].positive_extrusion_time > fast_metrics[1].positive_extrusion_time);
    CHECK(slow_metrics[0].positive_extrusion_time > fast_metrics[0].positive_extrusion_time);
    CHECK(slow_metrics[1].positive_extrusion_time > fast_metrics[1].positive_extrusion_time);
    CHECK(target_zero.changes.front().nozzle_change_result.is_extruder_change);
    CHECK(zero_metrics[0].positive_extrusion_time < slow_metrics[0].positive_extrusion_time);
    CHECK(disabled_metrics[0].positive_extrusion_time < slow_metrics[0].positive_extrusion_time);

    for (std::size_t i = 0; i < 3; ++i) {
        CHECK_THAT(slow_metrics[i].positive_volume, Catch::Matchers::WithinAbs(zero_metrics[i].positive_volume, 0.05));
        CHECK_THAT(fast_metrics[i].positive_volume, Catch::Matchers::WithinAbs(zero_metrics[i].positive_volume, 0.05));
        CHECK_THAT(disabled_metrics[i].positive_volume, Catch::Matchers::WithinAbs(zero_metrics[i].positive_volume, 0.05));
    }
}

TEST_CASE("Type1 ramming reverse travel duration follows the active change channel", "[WipeTower][Type1WipeRamming]")
{
    using namespace type1_ramming_contracts;
    for (const bool same_extruder : {false, true}) {
        INFO("same extruder = " << (same_extruder ? "true" : "false"));
        const Type1Run no_reverse = run_type1(type1_ramming_config(2., 1.5,
            0., 0., false, 0, 0), same_extruder);
        const Type1Run short_reverse = run_type1(type1_ramming_config(2., 1.5,
            same_extruder ? 0. : 0.5, same_extruder ? 0.5 : 0., false, 0, 0), same_extruder);
        const Type1Run long_reverse = run_type1(type1_ramming_config(2., 1.5,
            same_extruder ? 0. : 40., same_extruder ? 40. : 0., false, 0, 0), same_extruder);
        require_ramming_result(no_reverse, same_extruder);
        require_ramming_result(short_reverse, same_extruder);
        require_ramming_result(long_reverse, same_extruder);
        const RammingMetrics no_metrics = parse_ramming(no_reverse.changes.front());
        const RammingMetrics short_metrics = parse_ramming(short_reverse.changes.front());
        const RammingMetrics long_metrics = parse_ramming(long_reverse.changes.front());
        REQUIRE(no_metrics.finite);
        REQUIRE(short_metrics.finite);
        REQUIRE(long_metrics.finite);
        REQUIRE(no_metrics.positive_moves > 0);
        REQUIRE(short_metrics.positive_moves > 0);
        REQUIRE(long_metrics.positive_moves > 0);
        CHECK(no_reverse.changes.front().nozzle_change_result.wipe_path.size() == 2);
        CHECK(short_reverse.changes.front().nozzle_change_result.wipe_path.empty());
        CHECK(long_reverse.changes.front().nozzle_change_result.wipe_path.empty());
        CHECK_THAT(no_metrics.reverse_travel_time, Catch::Matchers::WithinAbs(0., 0.01));
        CHECK(short_metrics.reverse_travel_time > no_metrics.reverse_travel_time + 0.1);
        CHECK(long_metrics.reverse_travel_time > short_metrics.reverse_travel_time);
        CHECK(short_metrics.reverse_travel_time >= 0.5 - (0.10 + 0.02 * 0.5));
        CHECK(long_metrics.reverse_travel_time >= 40. - (0.10 + 0.02 * 40.));
        // Reverse travel changes the nozzle-result wipe route. Its requested
        // duration must not change the material emitted by the ramming lines.
        // The reverse flag also selects reverse-aware block infill spacing in
        // calc_block_infill_gap() before toolchange depth is recalculated, so
        // the cross-route no_reverse volume is not an equality oracle here.
        CHECK_THAT(short_metrics.positive_volume, Catch::Matchers::WithinAbs(long_metrics.positive_volume, 0.05));
        CHECK(short_metrics.positive_moves == long_metrics.positive_moves);
        CHECK(short_metrics.positive_volume > 0.);
        CHECK(long_metrics.positive_volume > 0.);
    }
}

} // namespace legacy_tower_direct_contracts

namespace multimaterial_wipe_variance_contracts {
using namespace Slic3r;
using namespace Slic3r::Test;
using Catch::Matchers::WithinAbs;

namespace {

DynamicPrintConfig tower_dynamic(std::initializer_list<ConfigBase::SetDeserializeItem> extra = {})
{
    DynamicPrintConfig config = multifilament_config(2, {
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", true},
        {"enable_prime_tower", true},
        {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_wall_type", "rectangle"},
        {"prime_tower_skip_points", false},
        {"wipe_tower_no_sparse_layers", false},
        {"wipe_tower_extra_flow", 100},
        {"wipe_tower_extra_spacing", 100},
        {"wipe_tower_bridging", 10},
        {"wipe_tower_max_purge_speed", 90},
        {"enable_arc_fitting", false},
        {"filament_ramming_parameters", "100 100 20 20 20"},
        {"filament_cooling_moves", "0,0"},
        {"filament_diameter", "1.75,1.75"},
    });
    if (!extra.size())
        return config;
    config.set_deserialize_strict(extra);
    return config;
}

struct DirectRun {
    std::vector<std::vector<WipeTower::ToolChangeResult>> layers;
    float depth = 0.f;
    float height = 0.f;
    float width = 0.f;
    float brim = 0.f;
    float rib_width = 0.f;
    float rib_length = 0.f;
    BoundingBoxf box;
    double elapsed = 0.;
    double extrusion_length = 0.;
    size_t extrusion_count = 0;
    std::string gcode;
};

DirectRun run_tower(const DynamicPrintConfig &dynamic,
                    const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> &plan)
{
    FullPrintConfig full;
    full.apply(dynamic);
    const std::vector<std::vector<float>> wipe_matrix{{0.f, 120.f}, {120.f, 0.f}};
    WipeTower2 tower(full, static_cast<const PrintRegionConfig &>(full), 0, Vec3d::Zero(), wipe_matrix, 0, true);
    tower.set_extruder(0, full);
    tower.set_extruder(1, full);
    for (const auto &[z, h, old_tool, new_tool, purge] : plan)
        tower.plan_toolchange(z, h, old_tool, new_tool, purge);

    DirectRun result;
    tower.generate(result.layers);
    result.depth = tower.get_depth();
    result.height = tower.get_wipe_tower_height();
    result.width = tower.width();
    result.brim = tower.get_brim_width();
    result.rib_width = tower.get_rib_width();
    result.rib_length = tower.get_rib_length();
    result.box = tower.get_bbx();
    for (const auto &layer : result.layers)
        for (const auto &change : layer) {
            result.elapsed += change.elapsed_time;
            result.gcode += change.gcode;
            for (size_t i = 1; i < change.extrusions.size(); ++i) {
                if (change.extrusions[i].width > 0.f) {
                    result.extrusion_length += (change.extrusions[i].pos - change.extrusions[i - 1].pos).norm();
                    ++result.extrusion_count;
                }
            }
        }
    return result;
}

void require_finite(const DirectRun &run)
{
    REQUIRE(run.depth > 0.f);
    REQUIRE(run.height > 0.f);
    REQUIRE(run.extrusion_count > 0);
    CHECK(std::isfinite(double(run.depth)));
    CHECK(std::isfinite(double(run.elapsed)));
    CHECK(std::isfinite(run.box.min.x()));
    CHECK(std::isfinite(run.box.max.y()));
    CHECK_FALSE(run.gcode.empty());
}

struct RibOutlineSize {
    double x = 0.;
    double y = 0.;
};

// The two rib walls are diagonal bands centered on the rectangle's opposite-corner diagonals.
// A band of width r projects r*b/L onto X and r*a/L onto Y; extra rib length extends both ends
// by e, adding 2*e*a/L and 2*e*b/L. The box also contains the body rectangle.
RibOutlineSize expected_rib_outline_size(const DirectRun &run, double requested_rib_width,
                                         double configured_extra_length, double first_layer_z)
{
    const double a = run.width;
    const double b = run.depth;
    const double diagonal = std::hypot(a, b);
    const double effective_rib_width = std::min(requested_rib_width, std::min(a, b) / 2.);
    const double height_fraction = std::abs(double(run.height) - first_layer_z) / double(run.height);
    const double per_end_extension = height_fraction * configured_extra_length / 2.;
    return {a + 2. * per_end_extension * a / diagonal + effective_rib_width * b / diagonal,
            b + 2. * per_end_extension * b / diagonal + effective_rib_width * a / diagonal};
}

std::vector<std::vector<float>> folded_flush_config(const DynamicPrintConfig &dynamic)
{
    return WipeTower2::extract_wipe_volumes(dynamic);
}

} // namespace

namespace {
std::set<int> feedrates(const std::string &gcode);
}

TEST_CASE("SEMM flush matrix folds every nozzle block and keeps destination purge floors", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(3);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", true},
        {"nozzle_diameter", "0.4,0.8"},
        {"flush_volumes_matrix", "0,10,11,12,0,13,14,15,0,0,41,42,43,0,44,45,46,0"},
        {"flush_multiplier", "1,2"},
        {"filament_minimal_purge_on_wipe_tower", "3,7,17"},
    });

    const auto folded = folded_flush_config(config);
    REQUIRE(folded.size() == 3);
    REQUIRE(folded[0].size() == 3);
    // The second nozzle block is scaled by 2 and dominates each non-diagonal pair.
    CHECK_THAT(folded[0][1], WithinAbs(82.f, 1e-5f));
    CHECK_THAT(folded[1][0], WithinAbs(86.f, 1e-5f));
    CHECK_THAT(folded[1][2], WithinAbs(88.f, 1e-5f));
    CHECK_THAT(folded[2][1], WithinAbs(92.f, 1e-5f));
    // A destination floor applies even where the matrix entry is zero.
    CHECK_THAT(folded[0][0], WithinAbs(3.f, 1e-5f));
    CHECK_THAT(folded[0][2], WithinAbs(84.f, 1e-5f));
    CHECK_THAT(folded[2][2], WithinAbs(17.f, 1e-5f));

    config.set_deserialize_strict({{"purge_in_prime_tower", false}});
    const auto minimum_only = folded_flush_config(config);
    CHECK_THAT(minimum_only[0][1], WithinAbs(7.f, 1e-5f));
    CHECK_THAT(minimum_only[2][0], WithinAbs(3.f, 1e-5f));
}

TEST_CASE("Zero purge scaling and destination floor follow the tower volume rules",
          "[WipeTower][MultimaterialWipe][SettingsBoundary][WipeTowerTransitionBoundaries]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", true},
        {"flush_volumes_matrix", "0,10,20,0"},
        {"flush_multiplier", 0.0},
        {"filament_minimal_purge_on_wipe_tower", "0,0"},
    });

    const auto require_two_by_two = [](const std::vector<std::vector<float>> &matrix) {
        REQUIRE(matrix.size() == 2);
        REQUIRE(matrix[0].size() == 2);
        REQUIRE(matrix[1].size() == 2);
    };

    const auto scaled_to_zero = folded_flush_config(config);
    require_two_by_two(scaled_to_zero);
    CHECK_THAT(scaled_to_zero[0][1], WithinAbs(0.f, 1e-5f));
    CHECK_THAT(scaled_to_zero[1][0], WithinAbs(0.f, 1e-5f));

    config.set_deserialize_strict({{"flush_multiplier", 1.0}});
    const auto matrix_values = folded_flush_config(config);
    require_two_by_two(matrix_values);
    CHECK_THAT(matrix_values[0][1], WithinAbs(10.f, 1e-5f));
    CHECK_THAT(matrix_values[1][0], WithinAbs(20.f, 1e-5f));

    config.set_deserialize_strict({{"flush_volumes_matrix", "0,0,0,0"}});
    const auto zero_matrix = folded_flush_config(config);
    require_two_by_two(zero_matrix);
    CHECK_THAT(zero_matrix[0][1], WithinAbs(0.f, 1e-5f));
    CHECK_THAT(zero_matrix[1][0], WithinAbs(0.f, 1e-5f));

    config.set_deserialize_strict({{"filament_minimal_purge_on_wipe_tower", "3,7"}});
    const auto minimum_only = folded_flush_config(config);
    require_two_by_two(minimum_only);
    CHECK_THAT(minimum_only[0][1], WithinAbs(7.f, 1e-5f));
    CHECK_THAT(minimum_only[1][0], WithinAbs(3.f, 1e-5f));
}

TEST_CASE("WipeTower2 purge flow and spacing alter emitted tower geometry", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f}, {0.4f, 0.2f, 1, 0, 80.f}};
    const DirectRun baseline = run_tower(tower_dynamic(), plan);
    const DirectRun spaced = run_tower(tower_dynamic({{"wipe_tower_extra_spacing", 200}}), plan);
    const DirectRun high_flow = run_tower(tower_dynamic({{"wipe_tower_extra_flow", 200}}), plan);
    require_finite(baseline);
    require_finite(spaced);
    require_finite(high_flow);
    CHECK(spaced.depth > baseline.depth);
    CHECK(high_flow.extrusion_count != baseline.extrusion_count);
    CHECK(std::abs(high_flow.extrusion_length - baseline.extrusion_length) > 1e-6);
    CHECK(high_flow.gcode.find("G1") != std::string::npos);
}

TEST_CASE("WipeTower2 wall geometry honors brim, rib, fillet, cone and width settings", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 70.f}};
    const DirectRun rectangle = run_tower(tower_dynamic({
        {"prime_tower_brim_width", 0}, {"prime_tower_width", 32}, {"wipe_tower_wall_type", "rectangle"}}), plan);
    const DirectRun brim = run_tower(tower_dynamic({
        {"prime_tower_brim_width", 4}, {"prime_tower_width", 32}, {"wipe_tower_wall_type", "rectangle"}}), plan);
    const DirectRun rib = run_tower(tower_dynamic({
        {"prime_tower_width", 32}, {"wipe_tower_wall_type", "rib"},
        {"wipe_tower_rib_width", 6}, {"wipe_tower_extra_rib_length", 8}, {"wipe_tower_fillet_wall", true}}), plan);
    const DirectRun rib_plain = run_tower(tower_dynamic({
        {"prime_tower_width", 32}, {"wipe_tower_wall_type", "rib"},
        {"wipe_tower_rib_width", 6}, {"wipe_tower_extra_rib_length", 0}, {"wipe_tower_fillet_wall", false}}), plan);
    const auto tall_plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 70.f}, {10.f, 0.2f, 1, 0, 70.f}};
    const DirectRun cone0 = run_tower(tower_dynamic({
        {"prime_tower_width", 32}, {"wipe_tower_wall_type", "cone"}, {"wipe_tower_cone_angle", 0}}), tall_plan);
    const DirectRun cone90 = run_tower(tower_dynamic({
        {"prime_tower_width", 32}, {"wipe_tower_wall_type", "cone"}, {"wipe_tower_cone_angle", 90}}), tall_plan);
    require_finite(rectangle);
    require_finite(brim);
    require_finite(rib);
    require_finite(rib_plain);
    require_finite(cone0);
    require_finite(cone90);
    CHECK_THAT(rectangle.width, WithinAbs(32.f, 1e-4f));
    CHECK(brim.brim > rectangle.brim);
    CHECK(rib.rib_width > 0.f);
    CHECK(rib.rib_length > rib_plain.rib_length);
    CHECK(std::abs(rib.extrusion_length - rib_plain.extrusion_length) > 1e-6);
    CHECK(cone90.box.size().y() > cone0.box.size().y());
}

TEST_CASE("WipeTower2 ramming gate and cooling settings change unload geometry", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    const DynamicPrintConfig enabled = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "2,2"},
        {"filament_cooling_initial_speed", "2,2"},
        {"filament_cooling_final_speed", "6,6"},
        {"filament_stamping_distance", "2,2"},
        {"filament_stamping_loading_speed", "20,20"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"filament_toolchange_delay", "1,1"},
    });
    const DynamicPrintConfig disabled = tower_dynamic({
        {"enable_filament_ramming", false},
        {"filament_cooling_moves", "0,0"},
    });
    const DirectRun rammed = run_tower(enabled, plan);
    const DirectRun plain = run_tower(disabled, plan);
    require_finite(rammed);
    require_finite(plain);
    CHECK(rammed.gcode.find("; Ramming start") != std::string::npos);
    CHECK(rammed.gcode.find("; Cooling") != std::string::npos);
    CHECK(plain.gcode.find("; Ramming start") == std::string::npos);
    CHECK(rammed.extrusion_length > plain.extrusion_length);
    CHECK(rammed.elapsed > plain.elapsed);
}

TEST_CASE("WipeTower2 multi-tool ramming uses volume and flow as a finite purge move", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 50.f}};
    const DirectRun low = run_tower(tower_dynamic({
        {"single_extruder_multi_material", false},
        {"filament_multitool_ramming", true},
        {"filament_multitool_ramming_volume", "4,4"},
        {"filament_multitool_ramming_flow", "2,2"},
    }), plan);
    const DirectRun high = run_tower(tower_dynamic({
        {"single_extruder_multi_material", false},
        {"filament_multitool_ramming", true},
        {"filament_multitool_ramming_volume", "16,16"},
        {"filament_multitool_ramming_flow", "8,8"},
    }), plan);
    require_finite(low);
    require_finite(high);
    CHECK(high.extrusion_length > low.extrusion_length);
    CHECK(high.elapsed >= low.elapsed);
}

TEST_CASE("Zero multi-tool ramming inputs suppress the ramming move",
          "[WipeTower][MultimaterialWipe][SettingsBoundary][WipeTowerTransitionBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 50.f}};
    const auto run = [&plan](const char *volume, const char *flow, bool enabled = true) {
        return run_tower(tower_dynamic({
            {"single_extruder_multi_material", false},
            {"filament_multitool_ramming", enabled},
            {"filament_multitool_ramming_volume", volume},
            {"filament_multitool_ramming_flow", flow},
        }), plan);
    };

    const DirectRun positive = run("16,16", "8,8");
    const DirectRun zero_volume = run("0,0", "8,8");
    const DirectRun zero_flow = run("16,16", "0,0");
    const DirectRun disabled_zero_volume = run("0,0", "8,8", false);
    const DirectRun disabled_zero_flow = run("16,16", "0,0", false);
    require_finite(positive);
    require_finite(zero_volume);
    require_finite(zero_flow);
    require_finite(disabled_zero_volume);
    require_finite(disabled_zero_flow);
    CHECK(positive.depth > zero_volume.depth);
    CHECK(positive.depth > zero_flow.depth);
    CHECK(positive.extrusion_length > zero_volume.extrusion_length);
    CHECK(positive.extrusion_length > zero_flow.extrusion_length);
    CHECK_THAT(zero_volume.depth, WithinAbs(disabled_zero_volume.depth, 1e-5f));
    CHECK_THAT(zero_volume.extrusion_length, WithinAbs(disabled_zero_volume.extrusion_length, 1e-6));
    CHECK(zero_volume.extrusion_count == disabled_zero_volume.extrusion_count);
    CHECK_THAT(zero_flow.depth, WithinAbs(disabled_zero_flow.depth, 1e-5f));
    CHECK_THAT(zero_flow.extrusion_length, WithinAbs(disabled_zero_flow.extrusion_length, 1e-6));
    CHECK(zero_flow.extrusion_count == disabled_zero_flow.extrusion_count);
}

TEST_CASE("SEMM optional loading moves use parking and configured load rates", "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 50.f}};
    const DynamicPrintConfig plain_config = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "0,0"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"parking_pos_retraction", 0},
        {"extra_loading_move", 0},
        {"high_current_on_filament_swap", false},
    });
    const DynamicPrintConfig loaded_config = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "0,0"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"parking_pos_retraction", 4},
        {"extra_loading_move", 8},
        {"filament_loading_speed", "12,12"},
        {"filament_loading_speed_start", "12,12"},
        {"filament_unloading_speed", "35,35"},
        {"filament_unloading_speed_start", "55,55"},
        {"high_current_on_filament_swap", true},
    });
    const DirectRun plain = run_tower(plain_config, plan);
    const DirectRun loaded = run_tower(loaded_config, plan);
    require_finite(plain);
    require_finite(loaded);
    CHECK(plain.gcode.find("; CP TOOLCHANGE LOAD") == std::string::npos);
    CHECK(loaded.gcode.find("; CP TOOLCHANGE LOAD") != std::string::npos);
    CHECK(feedrates(loaded.gcode).count(2297) == 1);
    CHECK(feedrates(loaded.gcode).count(720) == 1);
    CHECK(feedrates(loaded.gcode).count(2100) == 1);
    CHECK(feedrates(loaded.gcode).count(3300) == 1);
    CHECK(feedrates(loaded.gcode).count(1608) == 1);
    CHECK(loaded.gcode.find("M907 E550") != std::string::npos);
    CHECK(loaded.gcode != plain.gcode);
}

namespace {

std::string command_section(const std::string &gcode, const std::string &begin, const std::string &end)
{
    const size_t first = gcode.find(begin);
    if (first == std::string::npos)
        return {};
    const size_t start = first + begin.size();
    const size_t last = gcode.find(end, start);
    const std::string body = gcode.substr(start, last == std::string::npos ? std::string::npos : last - start);
    std::string result;
    size_t line_start = 0;
    while (line_start < body.size()) {
        size_t line_end = body.find('\n', line_start);
        if (line_end == std::string::npos)
            line_end = body.size();
        const std::string line = body.substr(line_start, line_end - line_start);
        if (!line.empty() && line.front() != ';') {
            result += line;
            result.push_back('\n');
        }
        line_start = line_end + (line_end < body.size() ? 1 : 0);
    }
    return result;
}

std::set<int> feedrates(const std::string &gcode)
{
    std::set<int> result;
    GCodeReader reader;
    reader.parse_buffer(gcode, [&result](GCodeReader &, const GCodeReader::GCodeLine &line) {
        if (line.has_f())
            result.insert(static_cast<int>(std::lround(line.f())));
    });
    return result;
}

std::string cooling_motion(const DirectRun &run)
{
    return command_section(run.gcode, "; Cooling\n", "; Cooling park\n");
}

std::string load_motion(const DirectRun &run)
{
    return command_section(run.gcode, "; CP TOOLCHANGE LOAD\n", "; CP TOOLCHANGE WIPE\n");
}

std::string unload_motion(const DirectRun &run)
{
    return command_section(run.gcode, "; CP TOOLCHANGE UNLOAD\n", "[change_filament_gcode]\n");
}

std::string cooling_park_motion(const DirectRun &run)
{
    return command_section(run.gcode, "; Cooling park\n", "; Ramming end\n");
}

}

TEST_CASE("WipeTower2 cooling moves, rates and stamping settings alter emitted cooling motions",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    const DynamicPrintConfig active = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "2,2"},
        {"filament_cooling_initial_speed", "2,2"},
        {"filament_cooling_final_speed", "6,6"},
        {"filament_stamping_distance", "2,2"},
        {"filament_stamping_loading_speed", "20,20"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"filament_toolchange_delay", "1,1"},
    });
    const auto variant = [&](const char *key, const char *value) {
        DynamicPrintConfig changed = active;
        changed.set_deserialize_strict({{key, value}});
        return run_tower(changed, plan);
    };
    const DirectRun enabled = run_tower(active, plan);
    const DirectRun no_moves = variant("filament_cooling_moves", "0,0");
    const DirectRun initial_variant = variant("filament_cooling_initial_speed", "4,4");
    const DirectRun final_variant = variant("filament_cooling_final_speed", "8,8");
    const DirectRun no_stamp = variant("filament_stamping_distance", "0,0");
    const DirectRun faster_stamp = variant("filament_stamping_loading_speed", "50,50");
    require_finite(enabled);
    REQUIRE_FALSE(cooling_motion(enabled).empty());
    CHECK(cooling_motion(no_moves).empty());
    CHECK(cooling_motion(enabled) != cooling_motion(initial_variant));
    CHECK(cooling_motion(enabled) != cooling_motion(final_variant));
    CHECK(cooling_motion(enabled) != cooling_motion(no_stamp));
    CHECK(cooling_motion(enabled) != cooling_motion(faster_stamp));
    CHECK(feedrates(cooling_motion(enabled)).count(80) == 1);
    CHECK(feedrates(cooling_motion(enabled)).count(240) == 1);
}

namespace {

struct CoolingXYExtrusion {
    double absolute_e = 0.0;
    double xy_distance = 0.0;
    double feed_mm_min = 0.0;
};

struct CoolingMotionEvidence {
    size_t e_moves = 0;
    size_t positive_e_moves = 0;
    size_t negative_e_moves = 0;
    size_t positive_xy_e_moves = 0;
    double net_e = 0.0;
    double absolute_e = 0.0;
    double xy_path = 0.0;
    std::vector<double> effective_feeds;
    std::vector<CoolingXYExtrusion> xy_extrusions;
    bool finite = true;
};

DynamicPrintConfig cooling_motion_config(const int move_count, const float initial_speed, const float final_speed)
{
    DynamicPrintConfig config = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_stamping_distance", "0,0"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"filament_toolchange_delay", "1,1"},
        {"use_relative_e_distances", true},
    });
    config.set_key_value("filament_cooling_moves", new ConfigOptionInts{move_count, move_count});
    config.set_key_value("filament_cooling_initial_speed", new ConfigOptionFloats{initial_speed, initial_speed});
    config.set_key_value("filament_cooling_final_speed", new ConfigOptionFloats{final_speed, final_speed});
    return config;
}

CoolingMotionEvidence cooling_motion_evidence(const DirectRun &run, const DynamicPrintConfig &config)
{
    CoolingMotionEvidence evidence;
    GCodeReader reader;
    reader.apply_config(config);
    bool in_cooling = false;
    bool first_cooling_complete = false;
    reader.parse_buffer(run.gcode, [&evidence, &in_cooling, &first_cooling_complete](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view comment = line.comment();
        if (comment == " Cooling") {
            if (!first_cooling_complete)
                in_cooling = true;
            return;
        }
        if (comment == " Cooling park") {
            if (in_cooling)
                first_cooling_complete = true;
            in_cooling = false;
            return;
        }
        if (!in_cooling || !line.cmd_is("G1") || !line.has_e())
            return;

        const double delta_e = line.dist_E(self);
        if (std::abs(delta_e) <= EPSILON)
            return;
        const double xy = line.dist_XY(self);
        const double feed = line.has_f() ? line.f() : self.f();
        ++evidence.e_moves;
        if (delta_e > 0.0)
            ++evidence.positive_e_moves;
        else
            ++evidence.negative_e_moves;
        if (xy > EPSILON)
            ++evidence.positive_xy_e_moves;
        if (xy > EPSILON)
            evidence.xy_extrusions.push_back({std::abs(delta_e), xy, feed});
        evidence.net_e += delta_e;
        evidence.absolute_e += std::abs(delta_e);
        evidence.xy_path += xy;
        evidence.effective_feeds.push_back(feed);
        evidence.finite = evidence.finite && std::isfinite(delta_e) && std::isfinite(xy) &&
                          std::isfinite(feed) && feed >= 0.0 && xy >= 0.0;
    });
    return evidence;
}

void require_same_wipe_geometry(const DirectRun &reference, const DirectRun &observed)
{
    CHECK(observed.extrusion_count == reference.extrusion_count);
    CHECK_THAT(observed.extrusion_length, WithinAbs(reference.extrusion_length, 1e-4));
    CHECK_THAT(observed.depth, WithinAbs(reference.depth, 1e-4f));
    CHECK_THAT(observed.height, WithinAbs(reference.height, 1e-4f));
}

void require_balanced_cooling_path(const CoolingMotionEvidence &evidence, const int move_count)
{
    REQUIRE(evidence.finite);
    CHECK(evidence.e_moves == static_cast<size_t>(2 * move_count));
    CHECK(evidence.positive_e_moves == static_cast<size_t>(move_count));
    CHECK(evidence.negative_e_moves == static_cast<size_t>(move_count));
    CHECK(evidence.positive_xy_e_moves == static_cast<size_t>(2 * move_count));
    CHECK_THAT(evidence.net_e, WithinAbs(0.0, 1e-4));
    CHECK_THAT(evidence.absolute_e, WithinAbs(80.0 * move_count, 1e-3));
    if (move_count > 0)
        CHECK(evidence.xy_path > 0.0);
    else
        CHECK_THAT(evidence.xy_path, WithinAbs(0.0, 1e-6));
}

void require_positive_effective_cooling_feeds(const CoolingMotionEvidence &evidence)
{
    for (const double feed : evidence.effective_feeds) {
        CHECK(std::isfinite(feed));
        CHECK(feed > 0.0);
    }
}

double effective_filament_rate(const CoolingXYExtrusion &move)
{
    REQUIRE(std::isfinite(move.absolute_e));
    REQUIRE(std::isfinite(move.xy_distance));
    REQUIRE(std::isfinite(move.feed_mm_min));
    REQUIRE(move.absolute_e > EPSILON);
    REQUIRE(move.xy_distance > EPSILON);
    REQUIRE(move.feed_mm_min > 0.0);

    const double duration_seconds = 60.0 * move.xy_distance / move.feed_mm_min;
    REQUIRE(std::isfinite(duration_seconds));
    REQUIRE(duration_seconds > 0.0);
    return move.absolute_e / duration_seconds;
}

void require_endpoint_cooling_rates(const CoolingMotionEvidence &evidence,
                                    const double initial_speed,
                                    const double final_speed)
{
    REQUIRE(evidence.xy_extrusions.size() >= 2);
    REQUIRE(initial_speed > 0.0);
    REQUIRE(final_speed > 0.0);

    const double first_rate = effective_filament_rate(evidence.xy_extrusions.front());
    const double last_rate = effective_filament_rate(evidence.xy_extrusions.back());
    INFO("first cooling filament rate=" << first_rate << " mm/s, configured initial="
         << initial_speed << " mm/s; last cooling filament rate=" << last_rate
         << " mm/s, configured final=" << final_speed << " mm/s");

    // WipeTowerWriter2 rounds F to the nearest 1 mm/min. At the smallest tested
    // endpoint (2 mm/s, F=80 mm/min), this contributes at most 0.0125 mm/s;
    // 0.02 mm/s also covers the 0.001 mm XY serialization. It remains narrow
    // enough to detect a wrong endpoint rate.
    constexpr double kRateToleranceMmPerSecond = 0.02;
    CHECK_THAT(first_rate, WithinAbs(initial_speed, kRateToleranceMmPerSecond));
    CHECK_THAT(last_rate, WithinAbs(final_speed, kRateToleranceMmPerSecond));
}

void require_same_material_motion(const DirectRun &reference, const DirectRun &observed,
                                 const CoolingMotionEvidence &evidence, const int move_count)
{
    require_same_wipe_geometry(reference, observed);
    require_balanced_cooling_path(evidence, move_count);
    require_positive_effective_cooling_feeds(evidence);
}

} // namespace

TEST_CASE("WipeTower2 cooling move counts preserve balanced filament and wipe geometry",
          "[WipeTower][MultimaterialWipe][CoolingMotionBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    constexpr std::array<int, 3> move_counts{{0, 2, 20}};
    const DirectRun geometry_reference = run_tower(cooling_motion_config(0, 2.f, 6.f), plan);
    require_finite(geometry_reference);

    for (const int move_count : move_counts) {
        CAPTURE(move_count);
        const DynamicPrintConfig config = cooling_motion_config(move_count, 2.f, 6.f);
        const DirectRun run = run_tower(config, plan);
        require_finite(run);
        const CoolingMotionEvidence evidence = cooling_motion_evidence(run, config);
        require_same_material_motion(geometry_reference, run, evidence, move_count);
        if (move_count == 0)
            CHECK(cooling_motion(run).empty());
        else
            CHECK_FALSE(cooling_motion(run).empty());
    }
}

TEST_CASE("WipeTower2 positive cooling speed representatives reach physical motion",
          "[WipeTower][MultimaterialWipe][CoolingMotionBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    struct Row {
        const char *name;
        float initial_speed;
        float final_speed;
    };
    // Zero is registered but is not a safe cooling witness: the emitter divides
    // by the speed, and the separate zero-final diagnostic produced F0. These
    // rows exercise the lowest positive rate while leaving zero-boundary credit
    // open.
    constexpr std::array<Row, 2> rows{{
        {"representative initial speed", 4.f, 6.f},
        {"representative final speed", 2.f, 8.f},
    }};
    const DirectRun reference = run_tower(cooling_motion_config(2, 2.f, 6.f), plan);
    require_finite(reference);
    const CoolingMotionEvidence reference_evidence = cooling_motion_evidence(
        reference, cooling_motion_config(2, 2.f, 6.f));
    require_same_material_motion(reference, reference, reference_evidence, 2);
    const std::string reference_motion = cooling_motion(reference);

    for (const Row &row : rows) {
        CAPTURE(row.name, row.initial_speed, row.final_speed);
        const DynamicPrintConfig config = cooling_motion_config(2, row.initial_speed, row.final_speed);
        const DirectRun run = run_tower(config, plan);
        require_finite(run);
        const CoolingMotionEvidence evidence = cooling_motion_evidence(run, config);
        require_same_material_motion(reference, run, evidence, 2);
        require_endpoint_cooling_rates(evidence, row.initial_speed, row.final_speed);
        CHECK(cooling_motion(run) != reference_motion);
    }
}

TEST_CASE("WipeTower2 short stamping spreads the configured filament load over a bounded return path",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}};
    const DynamicPrintConfig active = tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "2,2"},
        {"filament_cooling_initial_speed", "2,2"},
        {"filament_cooling_final_speed", "6,6"},
        {"filament_stamping_distance", "2,2"},
        {"filament_stamping_loading_speed", "20,20"},
        {"travel_speed", "60,60"},
        {"cooling_tube_length", 4},
        {"cooling_tube_retraction", 20},
    });
    DynamicPrintConfig unstamped_config = active;
    unstamped_config.set_deserialize_strict({{"filament_stamping_distance", "0,0"}});
    const DirectRun stamped = run_tower(active, plan);
    const DirectRun unstamped = run_tower(unstamped_config, plan);
    require_finite(stamped);
    require_finite(unstamped);

    struct PositiveXMove {
        double from_x;
        double to_x;
        double filament_mm;
    };
    struct ReturnPathEvidence {
        std::size_t pairs = 0;
        double filament_mm = 0.;
        double x_path_mm = 0.;
        bool finite = true;
    };
    const auto return_path = [](const DirectRun &run) {
        struct MotionEvent {
            std::optional<PositiveXMove> positive_x_move;
        };

        std::vector<MotionEvent> events;
        ReturnPathEvidence evidence;
        bool in_cooling = false;
        GCodeReader reader;
        reader.parse_buffer(run.gcode, [&events, &evidence, &in_cooling](GCodeReader &self,
                                                                          const GCodeReader::GCodeLine &line) {
            const std::string_view comment = line.comment();
            if (comment.rfind(" Cooling park", 0) == 0) {
                in_cooling = false;
                events.push_back({std::nullopt});
                return;
            }
            if (comment.rfind(" Cooling", 0) == 0) {
                in_cooling = true;
                events.push_back({std::nullopt});
                return;
            }
            if (!in_cooling)
                return;

            // Feedrate-only commands do not interrupt a physical pair. Any other
            // motion or extrusion is an event, and only a positive-E X-only leg
            // can participate in an out-and-back stamping pair.
            const bool has_position = line.has_x() || line.has_y() || line.has_z();
            const bool has_extrusion = line.has_e();
            if (!has_position && !has_extrusion) {
                if (line.cmd().empty())
                    return;

                const bool feedrate_only_command =
                    (line.cmd_is("G0") || line.cmd_is("G1")) && line.has_f() &&
                    !line.has_i() && !line.has_j() && !line.has_p() && !line.has_unknown_axis();
                if (feedrate_only_command)
                    return;

                // Non-motion commands between strokes also end physical adjacency;
                // only a feedrate-only G0/G1 is transparent to the pair.
                events.push_back({std::nullopt});
                return;
            }

            if (line.cmd_is("G1") && line.has_x() && line.has_e() &&
                !line.has_y() && !line.has_z()) {
                const double from_x = self.x();
                const double to_x = line.new_X(self);
                const double filament_mm = line.e(); // WipeTower2 emits relative E for this sequence.
                if (!std::isfinite(from_x) || !std::isfinite(to_x) || !std::isfinite(filament_mm)) {
                    evidence.finite = false;
                    events.push_back({std::nullopt});
                    return;
                }
                if (filament_mm > 0. && std::abs(to_x - from_x) > 1e-4) {
                    events.push_back({PositiveXMove{from_x, to_x, filament_mm}});
                    return;
                }
            }

            // Negative-E returns, travel moves, zero-E moves, and non-X extrusion
            // all break adjacency between positive stamping legs.
            events.push_back({std::nullopt});
        });

        for (std::size_t i = 0; i + 1 < events.size(); ++i) {
            if (!events[i].positive_x_move || !events[i + 1].positive_x_move)
                continue;
            const PositiveXMove &out = *events[i].positive_x_move;
            const PositiveXMove &back = *events[i + 1].positive_x_move;
            if (std::abs(out.to_x - back.from_x) > 0.002 ||
                std::abs(out.from_x - back.to_x) > 0.002)
                continue;
            ++evidence.pairs;
            evidence.filament_mm += out.filament_mm + back.filament_mm;
            evidence.x_path_mm += std::abs(out.to_x - out.from_x) + std::abs(back.to_x - back.from_x);
            ++i;
        }
        return evidence;
    };

    const ReturnPathEvidence stamped_path = return_path(stamped);
    const ReturnPathEvidence unstamped_path = return_path(unstamped);
    REQUIRE(stamped_path.finite);
    REQUIRE(unstamped_path.finite);
    REQUIRE(stamped_path.pairs > 0);
    CHECK(unstamped_path.pairs == 0);

    // The tube contributes 2 mm and stamping contributes 2 mm of filament
    // travel. At 20 mm/s that takes 0.2 s; 60 mm/s of X travel yields 12 mm
    // of total horizontal out-and-back motion, independent of loop subdivision.
    CHECK_THAT(stamped_path.filament_mm, WithinAbs(4., 0.02));
    CHECK_THAT(stamped_path.x_path_mm, WithinAbs(12., 0.03));
}

TEST_CASE("WipeTower2 multi-tool flow is observed with fixed purge volume",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 50.f}};
    const auto multi = [&](float flow) {
        return run_tower(tower_dynamic({
            {"single_extruder_multi_material", false},
            {"filament_multitool_ramming", true},
            {"filament_multitool_ramming_volume", "16,16"},
            {"filament_multitool_ramming_flow", std::to_string(flow) + "," + std::to_string(flow)},
        }), plan);
    };
    const DirectRun slow = multi(2.f);
    const DirectRun fast = multi(8.f);
    require_finite(slow);
    require_finite(fast);
    CHECK(unload_motion(slow) != unload_motion(fast));
    CHECK(std::abs(slow.elapsed - fast.elapsed) > 1e-6);
}

TEST_CASE("WipeTower2 cooling delay appears as an independent wait command",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 60.f}};
    const auto with_delay = [&](float delay) {
        return run_tower(tower_dynamic({
            {"enable_filament_ramming", true},
            {"filament_ramming_parameters", "100 100 30 30 30 30"},
            {"filament_cooling_moves", "2,2"},
            {"filament_cooling_initial_speed", "2,2"},
            {"filament_cooling_final_speed", "6,6"},
            {"cooling_tube_length", 40},
            {"cooling_tube_retraction", 10},
            {"filament_toolchange_delay", std::to_string(delay) + "," + std::to_string(delay)},
        }), plan);
    };
    const DirectRun zero = with_delay(0.f);
    const DirectRun two = with_delay(2.f);
    require_finite(zero);
    require_finite(two);
    CHECK(cooling_park_motion(zero).find("G4") == std::string::npos);
    CHECK(cooling_park_motion(zero) != cooling_park_motion(two));
    CHECK(cooling_park_motion(two).find("G4") != std::string::npos);
}

TEST_CASE("WipeTower2 initial loading speed is observed in the load motion",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 50.f}};
    const auto loaded = [&](float start_speed) {
        return run_tower(tower_dynamic({
            {"enable_filament_ramming", true},
            {"filament_ramming_parameters", "100 100 30 30 30 30"},
            {"filament_cooling_moves", "0,0"},
            {"cooling_tube_length", 40},
            {"cooling_tube_retraction", 10},
            {"parking_pos_retraction", 4},
            {"extra_loading_move", 8},
            {"filament_loading_speed", "12,12"},
            {"filament_loading_speed_start", std::to_string(start_speed) + "," + std::to_string(start_speed)},
        }), plan);
    };
    const DirectRun twelve = loaded(12.f);
    const DirectRun twenty_four = loaded(24.f);
    require_finite(twelve);
    require_finite(twenty_four);
    REQUIRE_FALSE(load_motion(twelve).empty());
    CHECK(load_motion(twelve) != load_motion(twenty_four));
    CHECK(feedrates(load_motion(twelve)).count(720) == 1);
}

TEST_CASE("WipeTower2 extra flow changes purge motion at fixed requested volume",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{{0.2f, 0.2f, 0, 1, 120.f}};
    const DirectRun nominal = run_tower(tower_dynamic({{"wipe_tower_extra_flow", 100}}), plan);
    const DirectRun high = run_tower(tower_dynamic({{"wipe_tower_extra_flow", 200}}), plan);
    require_finite(nominal);
    require_finite(high);
    const std::string nominal_wipe = command_section(nominal.gcode, "; CP TOOLCHANGE WIPE\n", "; CP TOOLCHANGE END\n");
    const std::string high_wipe = command_section(high.gcode, "; CP TOOLCHANGE WIPE\n", "; CP TOOLCHANGE END\n");
    REQUIRE_FALSE(nominal_wipe.empty());
    CHECK(nominal_wipe != high_wipe);
}

TEST_CASE("WipeTower2 extra spacing changes later-layer purge depth",
          "[WipeTower][MultimaterialWipe][WipeTowerVariance]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f}, {0.4f, 0.2f, 1, 0, 900.f}};
    const DirectRun nominal = run_tower(tower_dynamic({{"enable_filament_ramming", false}, {"wipe_tower_extra_spacing", 100}}), plan);
    const DirectRun wide = run_tower(tower_dynamic({{"enable_filament_ramming", false}, {"wipe_tower_extra_spacing", 300}}), plan);
    require_finite(nominal);
    require_finite(wide);
    CHECK(wide.depth > nominal.depth);
}
namespace wipe_tower_solid_finish_contracts {
namespace {

struct GridTrace {
    bool saw_begin = false;
    bool saw_end = false;
    std::size_t extrusion_moves = 0;
    std::size_t invalid_motion = 0;
    std::size_t invalid_feedrate_moves = 0;
    double path_length = 0.;
    double extrusion_delta = 0.;
    double max_feedrate_mm_min = 0.;
};

static std::string layer_gcode(const std::vector<WipeTower::ToolChangeResult> &layer)
{
    std::string out;
    for (const WipeTower::ToolChangeResult &change : layer)
        out += change.gcode;
    return out;
}

static GridTrace trace_feedrate_region(const std::vector<WipeTower::ToolChangeResult> &layer,
                                       const DynamicPrintConfig &config,
                                       const std::string_view begin_marker,
                                       const std::string_view end_marker)
{
    GridTrace trace;
    bool in_region = false;
    double active_feedrate_mm_min = std::numeric_limits<double>::quiet_NaN();
    GCodeReader reader;
    reader.apply_config(config);
    reader.parse_buffer(layer_gcode(layer),
                        [&trace, &in_region, &active_feedrate_mm_min, begin_marker, end_marker](
                            GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view comment = line.comment();
        if (comment.find(begin_marker) != std::string_view::npos) {
            in_region = true;
            trace.saw_begin = true;
            return;
        }
        if (in_region && comment.find(end_marker) != std::string_view::npos) {
            in_region = false;
            trace.saw_end = true;
            return;
        }
        if (line.has_f())
            active_feedrate_mm_min = line.f();
        if (!in_region || !line.cmd_is("G1") || !line.has_e() || (!line.has_x() && !line.has_y()))
            return;
        const float distance = line.dist_XY(self);
        const float extrusion = line.dist_E(self);
        if (!std::isfinite(double(distance)) || !std::isfinite(double(extrusion))) {
            ++trace.invalid_motion;
            return;
        }
        if (!line.extruding(self) || distance <= 0.f || extrusion <= 0.f)
            return;
        ++trace.extrusion_moves;
        trace.path_length += double(distance);
        trace.extrusion_delta += double(extrusion);
        if (!std::isfinite(active_feedrate_mm_min) || active_feedrate_mm_min <= 0.)
            ++trace.invalid_feedrate_moves;
        else
            trace.max_feedrate_mm_min = std::max(trace.max_feedrate_mm_min, active_feedrate_mm_min);
    });
    return trace;
}

struct PurgeDepositTrace {
    bool saw_wipe_begin = false;
    bool saw_toolchange_end = false;
    std::size_t wipe_xy_moves = 0;
    std::size_t finish_xy_moves = 0;
    std::size_t invalid_motion = 0;
    double wipe_filament_mm = 0.;
    double finish_filament_mm = 0.;
};

static PurgeDepositTrace trace_purge_and_finish_deposits(
    const std::vector<WipeTower::ToolChangeResult> &layer, const DynamicPrintConfig &config)
{
    PurgeDepositTrace trace;
    bool in_wipe = false;
    bool in_finish = false;
    GCodeReader reader;
    reader.apply_config(config);
    reader.parse_buffer(layer_gcode(layer), [&trace, &in_wipe, &in_finish](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view comment = line.comment();
        if (comment.find("CP TOOLCHANGE START") != std::string_view::npos) {
            in_wipe = false;
            in_finish = false;
            return;
        }
        if (comment.find("CP TOOLCHANGE WIPE") != std::string_view::npos) {
            in_wipe = true;
            in_finish = false;
            trace.saw_wipe_begin = true;
            return;
        }
        if (in_wipe && comment.find("CP TOOLCHANGE END") != std::string_view::npos) {
            in_wipe = false;
            in_finish = true;
            trace.saw_toolchange_end = true;
            return;
        }
        if ((!in_wipe && !in_finish) || !line.cmd_is("G1") || !line.has_e() ||
            (!line.has_x() && !line.has_y()))
            return;
        const double distance = line.dist_XY(self);
        const double extrusion = line.dist_E(self);
        if (!std::isfinite(distance) || !std::isfinite(extrusion)) {
            ++trace.invalid_motion;
            return;
        }
        // Retractions, zero-length moves, and other non-deposit moves are outside this volume trace.
        if (distance <= 0. || extrusion <= 0.)
            return;
        if (in_wipe) {
            ++trace.wipe_xy_moves;
            trace.wipe_filament_mm += extrusion;
        } else {
            ++trace.finish_xy_moves;
            trace.finish_filament_mm += extrusion;
        }
    });
    return trace;
}

static void require_positive_region(const GridTrace &trace)
{
    REQUIRE(trace.saw_begin);
    REQUIRE(trace.invalid_motion == 0);
    REQUIRE(trace.extrusion_moves > 0);
    REQUIRE(trace.path_length > 0.);
    REQUIRE(trace.extrusion_delta > 0.);
    CHECK(std::isfinite(trace.path_length));
    CHECK(std::isfinite(trace.extrusion_delta));
}

} // namespace

TEST_CASE("WipeTower2 honors the minimum prime tower width",
          "[WipeTower][MultimaterialWipe][WipeTowerGeometryEndpoints]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f}};
    const DirectRun minimum = run_tower(tower_dynamic({
        {"enable_filament_ramming", false}, {"prime_tower_width", 2},
        {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rectangle"}}), plan);
    const DirectRun nominal = run_tower(tower_dynamic({
        {"enable_filament_ramming", false}, {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rectangle"}}), plan);
    require_finite(minimum);
    require_finite(nominal);
    CHECK_THAT(minimum.width, WithinAbs(2.f, 1e-4f));
    CHECK(minimum.box.size().x() < nominal.box.size().x());
}

TEST_CASE("WipeTower2 derives auto brim width from tower height",
          "[WipeTower][MultimaterialWipe][WipeTowerGeometryEndpoints]")
{
    constexpr float plan_max_z = 10.2f;
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f}, {plan_max_z, 0.2f, 1, 0, 80.f}};
    const auto run = [&](float brim_width) {
        return run_tower(tower_dynamic({
            {"enable_filament_ramming", false}, {"prime_tower_width", 35},
            {"prime_tower_brim_width", brim_width}, {"wipe_tower_wall_type", "rectangle"}}), plan);
    };
    const DirectRun no_brim = run(0.f);
    const DirectRun automatic = run(-1.f);
    require_finite(no_brim);
    require_finite(automatic);
    CHECK_THAT(automatic.height, WithinAbs(plan_max_z, 1e-4f));
    REQUIRE(automatic.height < 100.f);
    const float requested_auto_width = plan_max_z * 8.f / 100.f;
    const DirectRun explicit_auto_width = run(requested_auto_width);
    require_finite(explicit_auto_width);
    CHECK(automatic.brim > no_brim.brim);
    CHECK_THAT(automatic.brim, WithinAbs(explicit_auto_width.brim, 1e-4f));
    CHECK(automatic.box.size().x() > no_brim.box.size().x());
    CHECK(automatic.box.size().y() > no_brim.box.size().y());
}

TEST_CASE("WipeTower2 reaches requested purge volume at maximum extra flow",
          "[WipeTower][MultimaterialWipe][WipeTowerGeometryEndpoints]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f}};
    const DynamicPrintConfig nominal_config = tower_dynamic({
        {"enable_filament_ramming", false}, {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rectangle"},
        {"wipe_tower_extra_spacing", 100}, {"wipe_tower_extra_flow", 100},
        {"use_relative_e_distances", true}});
    const DynamicPrintConfig maximum_config = tower_dynamic({
        {"enable_filament_ramming", false}, {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rectangle"},
        {"wipe_tower_extra_spacing", 100}, {"wipe_tower_extra_flow", 300},
        {"use_relative_e_distances", true}});
    const DirectRun nominal = run_tower(nominal_config, plan);
    const DirectRun maximum = run_tower(maximum_config, plan);
    require_finite(nominal);
    require_finite(maximum);
    REQUIRE_FALSE(nominal.layers.empty());
    REQUIRE_FALSE(maximum.layers.empty());
    const GridTrace nominal_wipe = trace_feedrate_region(
        nominal.layers.front(), nominal_config, "CP TOOLCHANGE WIPE", "CP TOOLCHANGE END");
    const GridTrace maximum_wipe = trace_feedrate_region(
        maximum.layers.front(), maximum_config, "CP TOOLCHANGE WIPE", "CP TOOLCHANGE END");
    require_positive_region(nominal_wipe);
    require_positive_region(maximum_wipe);
    CHECK(nominal_wipe.invalid_feedrate_moves == 0);
    CHECK(maximum_wipe.invalid_feedrate_moves == 0);
    const PurgeDepositTrace nominal_deposit = trace_purge_and_finish_deposits(nominal.layers.front(), nominal_config);
    const PurgeDepositTrace maximum_deposit = trace_purge_and_finish_deposits(maximum.layers.front(), maximum_config);
    REQUIRE(nominal_deposit.saw_wipe_begin);
    REQUIRE(nominal_deposit.saw_toolchange_end);
    REQUIRE(maximum_deposit.saw_wipe_begin);
    REQUIRE(maximum_deposit.saw_toolchange_end);
    REQUIRE(nominal_deposit.wipe_xy_moves > 0);
    REQUIRE(nominal_deposit.finish_xy_moves > 0);
    REQUIRE(maximum_deposit.wipe_xy_moves > 0);
    REQUIRE(maximum_deposit.finish_xy_moves > 0);
    CHECK(nominal_deposit.invalid_motion == 0);
    CHECK(maximum_deposit.invalid_motion == 0);

    // save_on_last_wipe() credits finish_layer() material toward the requested budget.
    // The wipe loop rounds depth up to complete rows (get_wipe_depth() uses int(...) + 1),
    // so the public contract is reaching the total budget, not exact volume conservation.
    const double filament_area = std::acos(-1.) * 1.75 * 1.75 / 4.;
    const double volume_format_epsilon = 0.02; // E formatting contributes <0.007mm3 for at most 51 moves.
    const double nominal_total_volume =
        (nominal_deposit.wipe_filament_mm + nominal_deposit.finish_filament_mm) * filament_area;
    const double maximum_total_volume =
        (maximum_deposit.wipe_filament_mm + maximum_deposit.finish_filament_mm) * filament_area;
    CHECK(nominal_total_volume >= 80. - volume_format_epsilon);
    CHECK(maximum_total_volume >= 80. - volume_format_epsilon);

    const double nominal_e_per_xy_mm = nominal_wipe.extrusion_delta / nominal_wipe.path_length;
    const double maximum_e_per_xy_mm = maximum_wipe.extrusion_delta / maximum_wipe.path_length;
    // XY serializes to 0.001mm and E to 0.0001mm; worst-case accumulation over these
    // 47/15 moves shifts the ratio by <0.001, so this 0.003 bound remains a 0.1% check.
    CHECK_THAT(maximum_e_per_xy_mm / nominal_e_per_xy_mm, WithinAbs(3., 0.003));
    CHECK(maximum_wipe.path_length < nominal_wipe.path_length);
}

TEST_CASE("WipeTower2 extends rib geometry at maximum extra length",
          "[WipeTower][MultimaterialWipe][WipeTowerGeometryEndpoints]")
{
    constexpr float first_layer_z = 0.2f;
    constexpr float top_layer_z = 0.4f;
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {first_layer_z, 0.2f, 0, 1, 80.f}, {top_layer_z, 0.2f, 1, 1, 0.f}};
    const auto run = [&](float extra_length) {
        return run_tower(tower_dynamic({
            {"enable_filament_ramming", false}, {"prime_tower_width", 35},
            {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rib"},
            {"wipe_tower_fillet_wall", false}, {"wipe_tower_extra_rib_length", extra_length},
            {"wipe_tower_rib_width", 6}}), plan);
    };
    const DirectRun nominal = run(0.f);
    const DirectRun maximum = run(300.f);
    require_finite(nominal);
    require_finite(maximum);
    CHECK_THAT(nominal.height, WithinAbs(top_layer_z, 1e-4f));
    CHECK_THAT(maximum.height, WithinAbs(top_layer_z, 1e-4f));
    // At H=.4 the height-based minimum depth is 5 mm; this purge is deeper, so the
    // diagonal body length is the base and the configured extra length is unambiguous.
    REQUIRE(nominal.depth > 5.1f);
    REQUIRE(maximum.depth > 5.1f);
    const double nominal_diagonal = std::hypot(double(nominal.width), double(nominal.depth));
    const double maximum_diagonal = std::hypot(double(maximum.width), double(maximum.depth));
    CHECK_THAT(nominal.rib_length, WithinAbs(nominal_diagonal, 0.01));
    CHECK_THAT(maximum.rib_length, WithinAbs(maximum_diagonal + 300., 0.01));
    CHECK_THAT(maximum.rib_length - nominal.rib_length, WithinAbs(300.f, 1e-3f));
    CHECK_THAT(maximum.width, WithinAbs(nominal.width, 1e-4f));
    CHECK_THAT(maximum.depth, WithinAbs(nominal.depth, 1e-4f));
    CHECK(maximum.box.size().x() > nominal.box.size().x());

    const RibOutlineSize nominal_outline = expected_rib_outline_size(nominal, 6., 0., first_layer_z);
    const RibOutlineSize maximum_outline = expected_rib_outline_size(maximum, 6., 300., first_layer_z);
    // get_bbx() measures the emitted first-layer outline; no brim is configured. The
    // expected growth comes from both extended endpoints, not a comparison of stored lengths.
    CHECK_THAT(nominal.box.size().x(), WithinAbs(nominal_outline.x, 0.02));
    CHECK_THAT(nominal.box.size().y(), WithinAbs(nominal_outline.y, 0.02));
    CHECK_THAT(maximum.box.size().x(), WithinAbs(maximum_outline.x, 0.02));
    CHECK_THAT(maximum.box.size().y(), WithinAbs(maximum_outline.y, 0.02));
}

TEST_CASE("WipeTower2 clips rib width at its registered endpoints",
          "[WipeTower][MultimaterialWipe][WipeTowerGeometryEndpoints]")
{
    constexpr float first_layer_z = 0.2f;
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {first_layer_z, 0.2f, 0, 1, 80.f}};
    const auto run = [&](float rib_width) {
        return run_tower(tower_dynamic({
            {"enable_filament_ramming", false}, {"prime_tower_width", 35},
            {"prime_tower_brim_width", 0}, {"wipe_tower_wall_type", "rib"},
            {"wipe_tower_fillet_wall", false}, {"wipe_tower_extra_rib_length", 0},
            {"wipe_tower_rib_width", rib_width}}), plan);
    };
    const DirectRun zero = run(0.f);
    const DirectRun maximum = run(300.f);
    require_finite(zero);
    require_finite(maximum);
    const float zero_attachment_limit = std::min(zero.depth, zero.width) / 2.f;
    const float maximum_attachment_limit = std::min(maximum.depth, maximum.width) / 2.f;
    CHECK_THAT(zero.rib_width, WithinAbs(0.f, 1e-6f));
    CHECK_THAT(maximum.rib_width, WithinAbs(maximum_attachment_limit, 1e-4f));
    REQUIRE(zero_attachment_limit > 0.f);
    REQUIRE(maximum_attachment_limit > 0.f);

    const RibOutlineSize zero_outline = expected_rib_outline_size(zero, 0., 0., first_layer_z);
    const RibOutlineSize maximum_outline = expected_rib_outline_size(maximum, 300., 0., first_layer_z);
    // The 0-width bands leave the body rectangle. At the 300 mm endpoint, the two
    // diagonal bands add their analytically projected width; each run uses its own
    // auto-squared body dimensions because finish-layer accounting can change that body.
    CHECK_THAT(zero.box.size().x(), WithinAbs(zero_outline.x, 0.02));
    CHECK_THAT(zero.box.size().y(), WithinAbs(zero_outline.y, 0.02));
    CHECK_THAT(maximum.box.size().x(), WithinAbs(maximum_outline.x, 0.02));
    CHECK_THAT(maximum.box.size().y(), WithinAbs(maximum_outline.y, 0.02));
}

TEST_CASE("WipeTower2 purge and sparse extrusion respect cap and region speed limits",
          "[WipeTower][MultimaterialWipe][WipeTowerPurgeSpeedVariance]")
{
    const std::vector<double> caps_mm_s{10., 40., 200.};
    const std::vector<double> expected_region_speeds_mm_s{10., 40., 160.};
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f},   // first-layer transition; excluded from the speed oracle
        {0.4f, 0.2f, 1, 1, 0.f},    // empty plan layer emits later-layer sparse finish paths
        {0.6f, 0.2f, 1, 0, 300.f},  // fixed high-volume purge lets the ramp reach its ceiling
    };
    std::vector<DirectRun> runs;
    std::vector<GridTrace> purge_traces;
    std::vector<GridTrace> sparse_traces;
    for (std::size_t i = 0; i < caps_mm_s.size(); ++i) {
        const DynamicPrintConfig config = tower_dynamic({
            {"enable_filament_ramming", false},
            {"wipe_tower_no_sparse_layers", false},
            {"wipe_tower_max_purge_speed", caps_mm_s[i]},
            {"sparse_infill_speed", 160},
            {"inner_wall_speed", 160},
            {"initial_layer_speed", 160},
            {"filament_max_volumetric_speed", "200,200"},
            {"enable_tower_interface_features", false},
        });
        DirectRun run = run_tower(config, plan);
        require_finite(run);
        REQUIRE(run.layers.size() == plan.size());
        REQUIRE_FALSE(run.layers.at(0).empty());
        REQUIRE_FALSE(run.layers.at(2).empty());
        CHECK(run.layers.at(0).front().initial_tool == 0);
        CHECK(run.layers.at(0).front().new_tool == 1);
        CHECK(run.layers.at(2).front().initial_tool == 1);
        CHECK(run.layers.at(2).front().new_tool == 0);

        GridTrace purge = trace_feedrate_region(
            run.layers.at(2), config, "CP TOOLCHANGE WIPE", "CP TOOLCHANGE END");
        GridTrace sparse = trace_feedrate_region(
            run.layers.at(1), config, "CP EMPTY GRID START", "CP EMPTY GRID END");
        require_positive_region(purge);
        require_positive_region(sparse);
        REQUIRE(purge.saw_end);
        REQUIRE(sparse.saw_end);
        CHECK(purge.invalid_feedrate_moves == 0);
        CHECK(sparse.invalid_feedrate_moves == 0);
        CHECK_THAT(purge.max_feedrate_mm_min,
                   WithinAbs(expected_region_speeds_mm_s[i] * 60., 1.));
        CHECK_THAT(sparse.max_feedrate_mm_min,
                   WithinAbs(expected_region_speeds_mm_s[i] * 60., 1.));
        runs.push_back(std::move(run));
        purge_traces.push_back(purge);
        sparse_traces.push_back(sparse);
    }

    CHECK_THAT(purge_traces[1].max_feedrate_mm_min - purge_traces[0].max_feedrate_mm_min,
               WithinAbs((expected_region_speeds_mm_s[1] - expected_region_speeds_mm_s[0]) * 60., 1.));
    CHECK_THAT(purge_traces[2].max_feedrate_mm_min - purge_traces[1].max_feedrate_mm_min,
               WithinAbs((expected_region_speeds_mm_s[2] - expected_region_speeds_mm_s[1]) * 60., 1.));
    CHECK_THAT(sparse_traces[1].max_feedrate_mm_min - sparse_traces[0].max_feedrate_mm_min,
               WithinAbs((expected_region_speeds_mm_s[1] - expected_region_speeds_mm_s[0]) * 60., 1.));
    CHECK_THAT(sparse_traces[2].max_feedrate_mm_min - sparse_traces[1].max_feedrate_mm_min,
               WithinAbs((expected_region_speeds_mm_s[2] - expected_region_speeds_mm_s[1]) * 60., 1.));
    for (std::size_t i = 1; i < runs.size(); ++i) {
        CHECK_THAT(double(runs[i].depth), WithinAbs(double(runs[0].depth), 1e-4));
        CHECK(runs[i].extrusion_count == runs[0].extrusion_count);
        CHECK_THAT(runs[i].extrusion_length, WithinAbs(runs[0].extrusion_length, 1e-3));
    }
}

TEST_CASE("Soluble toolchanges on the next layer produce denser wipe-tower finish infill",
          "[WipeTower][WipeTowerSolidInfill][MultimaterialWipe]")
{
    // Row 1 looks ahead to 0 -> 1 (new tool soluble); row 2 looks ahead to
    // 1 -> 0 (old tool soluble). The 120 mm3 purge on the later row is
    // intentionally larger than row 2's 80 mm3 purge, so plan_tower() gives
    // rows 1 and 2 positive free depth for the marked grid.
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 0, 80.f},
        {0.6f, 0.2f, 0, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 120.f},
    };
    const DynamicPrintConfig soluble_config = tower_dynamic({
        {"filament_soluble", "0,1"},
        {"filament_is_support", "0,0"},
        {"nozzle_diameter", "0.4"},
        {"enable_filament_ramming", true},
        {"use_relative_e_distances", true},
    });
    const DynamicPrintConfig control_config = tower_dynamic({
        {"filament_soluble", "0,0"},
        {"filament_is_support", "0,0"},
        {"nozzle_diameter", "0.4"},
        {"enable_filament_ramming", true},
        {"use_relative_e_distances", true},
    });
    const DirectRun soluble = run_tower(soluble_config, plan);
    const DirectRun control = run_tower(control_config, plan);
    require_finite(soluble);
    require_finite(control);
    REQUIRE(soluble.layers.size() == plan.size());
    REQUIRE(control.layers.size() == plan.size());

    const GridTrace soluble_new_only = trace_feedrate_region(
        soluble.layers[1], soluble_config, "CP EMPTY GRID START", "CP EMPTY GRID END");
    const GridTrace soluble_old_only = trace_feedrate_region(
        soluble.layers[2], soluble_config, "CP EMPTY GRID START", "CP EMPTY GRID END");
    const GridTrace control_new_only = trace_feedrate_region(
        control.layers[1], control_config, "CP EMPTY GRID START", "CP EMPTY GRID END");
    const GridTrace control_old_only = trace_feedrate_region(
        control.layers[2], control_config, "CP EMPTY GRID START", "CP EMPTY GRID END");
    require_positive_region(soluble_new_only);
    require_positive_region(soluble_old_only);
    require_positive_region(control_new_only);
    require_positive_region(control_old_only);

    // Solid infill uses repeated long rows while the all-insoluble control uses
    // the inverse-U and sparse zig-zag. These are emitted geometry/material
    // properties for each independent soluble direction.
    CHECK(soluble_new_only.path_length > control_new_only.path_length);
    CHECK(soluble_new_only.extrusion_moves > control_new_only.extrusion_moves);
    CHECK(soluble_new_only.extrusion_delta > control_new_only.extrusion_delta);
    CHECK(soluble_old_only.path_length > control_old_only.path_length);
    CHECK(soluble_old_only.extrusion_moves > control_old_only.extrusion_moves);
    CHECK(soluble_old_only.extrusion_delta > control_old_only.extrusion_delta);
}

} // namespace wipe_tower_solid_finish_contracts

} // namespace multimaterial_wipe_variance_contracts

namespace multimaterial_wipe_variance_contracts {
using namespace Slic3r;
using namespace Slic3r::Test;
using Catch::Matchers::WithinAbs;

namespace {

struct FilamentSpeedMove {
    double rate_mm_s = 0.;
    double feed_mm_min = 0.;
    double previous_feed_mm_min = 0.;
    double e_mm = 0.;
    double xy_mm = 0.;
    bool has_xy = false;
    bool explicit_feed = false;
};

struct FilamentSpeedSection {
    double incoming_feed_mm_min = 0.;
    std::vector<FilamentSpeedMove> e_only;
    std::vector<FilamentSpeedMove> xy_extrusions;
    std::size_t nonfinite_extrusions = 0;
    std::size_t nonpositive_feed_extrusions = 0;
};

FilamentSpeedSection filament_speed_section(const DirectRun &run,
                                             const DynamicPrintConfig &config,
                                             const std::string_view begin_comment,
                                             const std::string_view end_comment = {})
{
    FilamentSpeedSection section;
    GCodeReader reader;
    reader.apply_config(config);
    bool active = false;
    bool complete = false;
    double last_explicit_feed_mm_min = 0.;
    reader.parse_buffer(run.gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view comment = line.comment();
        if (complete)
            return;
        if (comment == begin_comment && !active) {
            active = true;
            section.incoming_feed_mm_min = last_explicit_feed_mm_min;
            return;
        }
        if (active && !end_comment.empty() && comment == end_comment) {
            active = false;
            complete = true;
            return;
        }
        if (active && end_comment.empty() && comment.rfind(" CP TOOLCHANGE ", 0) == 0) {
            active = false;
            complete = true;
            return;
        }
        if (active && line.cmd_is("G1") && line.has_e()) {
            const double e = line.dist_E(self);
            const double xy = line.dist_XY(self);
            const double previous_feed = last_explicit_feed_mm_min;
            const double feed = line.has_f() ? line.f() : previous_feed;
            if (!std::isfinite(e) || !std::isfinite(xy) || !std::isfinite(feed))
                ++section.nonfinite_extrusions;
            else if (std::abs(e) > EPSILON && feed <= 0.)
                ++section.nonpositive_feed_extrusions;
            if (std::isfinite(e) && std::isfinite(xy) && std::isfinite(feed) &&
                std::abs(e) > EPSILON && xy >= 0.) {
                const bool has_xy = xy > EPSILON;
                const double rate = has_xy ? std::abs(e) * feed / (xy * 60.) : feed / 60.;
                FilamentSpeedMove move{rate, feed, previous_feed, e, xy, has_xy, line.has_f()};
                if (has_xy)
                    section.xy_extrusions.push_back(move);
                else
                    section.e_only.push_back(move);
            }
        }
        if (line.has_f() && std::isfinite(line.f()))
            last_explicit_feed_mm_min = line.f();
    });
    if (!end_comment.empty())
        REQUIRE(complete);
    REQUIRE(section.nonfinite_extrusions == 0);
    REQUIRE(section.nonpositive_feed_extrusions == 0);
    return section;
}

bool has_rate(const std::vector<FilamentSpeedMove> &moves, const double target_mm_s,
              const double tolerance_mm_s = 0.04)
{
    return std::any_of(moves.begin(), moves.end(), [target_mm_s, tolerance_mm_s](const FilamentSpeedMove &move) {
        return std::abs(move.rate_mm_s - target_mm_s) <= tolerance_mm_s;
    });
}

std::size_t count_rate(const std::vector<FilamentSpeedMove> &moves, const double target_mm_s,
                       const double tolerance_mm_s = 0.04)
{
    return static_cast<std::size_t>(std::count_if(moves.begin(), moves.end(), [target_mm_s, tolerance_mm_s](const FilamentSpeedMove &move) {
        return std::abs(move.rate_mm_s - target_mm_s) <= tolerance_mm_s;
    }));
}

DynamicPrintConfig semm_loading_config(const double loading_speed, const double loading_speed_start)
{
    const std::string load = std::to_string(loading_speed) + "," + std::to_string(loading_speed);
    const std::string start = std::to_string(loading_speed_start) + "," + std::to_string(loading_speed_start);
    return tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "0,0"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"parking_pos_retraction", 4},
        {"extra_loading_move", 8},
        {"filament_loading_speed", load},
        {"filament_loading_speed_start", start},
        {"use_relative_e_distances", true},
    });
}

DynamicPrintConfig semm_unloading_config(const double unloading_speed, const double unloading_speed_start)
{
    const std::string unload = std::to_string(unloading_speed) + "," + std::to_string(unloading_speed);
    const std::string start = std::to_string(unloading_speed_start) + "," + std::to_string(unloading_speed_start);
    return tower_dynamic({
        {"enable_filament_ramming", true},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_cooling_moves", "0,0"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"parking_pos_retraction", 0},
        {"extra_loading_move", 0},
        {"filament_unloading_speed", unload},
        {"filament_unloading_speed_start", start},
        {"use_relative_e_distances", true},
    });
}

} // namespace

TEST_CASE("Cooling speed positive edges reach physical cooling strokes",
          "[WipeTower][MultimaterialWipe][WipeTowerFilamentSpeedBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    struct Row {
        const char *name;
        float initial_speed;
        float final_speed;
    };
    constexpr std::array<Row, 2> rows{{
        {"initial at 1 mm/s", 1.f, 6.f},
        {"final at 1 mm/s", 2.f, 1.f},
    }};
    const DynamicPrintConfig reference_config = cooling_motion_config(2, 2.f, 6.f);
    const DirectRun reference = run_tower(reference_config, plan);
    require_finite(reference);
    const CoolingMotionEvidence reference_evidence = cooling_motion_evidence(reference, reference_config);
    require_same_material_motion(reference, reference, reference_evidence, 2);

    for (const Row &row : rows) {
        CAPTURE(row.name, row.initial_speed, row.final_speed);
        const DynamicPrintConfig config = cooling_motion_config(2, row.initial_speed, row.final_speed);
        const DirectRun run = run_tower(config, plan);
        require_finite(run);
        const CoolingMotionEvidence evidence = cooling_motion_evidence(run, config);
        require_same_material_motion(reference, run, evidence, 2);
        require_endpoint_cooling_rates(evidence, row.initial_speed, row.final_speed);
    }
}

TEST_CASE("Loading zero speeds inherit the active modal feed and positive rates remain observable",
          "[WipeTower][MultimaterialWipe][WipeTowerFilamentSpeedBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 50.f}};
    const DynamicPrintConfig positive_config = semm_loading_config(12., 12.);
    const DirectRun positive = run_tower(positive_config, plan);
    const DynamicPrintConfig zero_loading_config = semm_loading_config(0., 12.);
    const DirectRun zero_loading = run_tower(zero_loading_config, plan);
    const DynamicPrintConfig zero_start_config = semm_loading_config(12., 0.);
    const DirectRun zero_start = run_tower(zero_start_config, plan);
    require_finite(positive);
    require_finite(zero_loading);
    require_finite(zero_start);

    const FilamentSpeedSection positive_section = filament_speed_section(
        positive, positive_config, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    const FilamentSpeedSection zero_loading_section = filament_speed_section(
        zero_loading, zero_loading_config, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    const FilamentSpeedSection zero_start_section = filament_speed_section(
        zero_start, zero_start_config, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");

    REQUIRE(positive_section.e_only.size() >= 1);
    REQUIRE(positive_section.xy_extrusions.size() >= 2);
    REQUIRE(zero_loading_section.e_only.size() >= 1);
    REQUIRE(zero_loading_section.xy_extrusions.size() >= 2);
    REQUIRE(zero_start_section.e_only.size() >= 1);
    CHECK_THAT(positive_section.e_only.front().rate_mm_s, WithinAbs(12., 0.01));
    CHECK(has_rate(positive_section.xy_extrusions, 12.));
    CHECK(has_rate(positive_section.xy_extrusions, 1.2));

    // A zero loading speed suppresses a new F token. The preceding 12 mm/s
    // start stroke establishes F720; both positive-E XY load moves inherit it.
    CHECK_THAT(zero_loading_section.e_only.front().feed_mm_min, WithinAbs(720., 0.5));
    for (const FilamentSpeedMove &move : zero_loading_section.xy_extrusions) {
        CHECK_FALSE(move.explicit_feed);
        CHECK_THAT(move.feed_mm_min, WithinAbs(720., 0.5));
        CHECK(std::isfinite(move.rate_mm_s));
        CHECK(move.rate_mm_s > 0.);
    }

    // With a zero start speed, the first E-only stroke keeps the feed already
    // active at the load marker instead of writing F0 or replacing that feed.
    CHECK_FALSE(zero_start_section.e_only.front().explicit_feed);
    REQUIRE(zero_start_section.incoming_feed_mm_min > 0.);
    CHECK_THAT(zero_start_section.e_only.front().feed_mm_min,
               WithinAbs(zero_start_section.incoming_feed_mm_min, 0.5));
}

TEST_CASE("Unloading zero speeds inherit modal feed while positive phases retain their rates",
          "[WipeTower][MultimaterialWipe][WipeTowerFilamentSpeedBoundaries]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 50.f}};
    const DynamicPrintConfig positive_config = semm_unloading_config(35., 55.);
    const DirectRun positive = run_tower(positive_config, plan);
    const DynamicPrintConfig zero_unloading_config = semm_unloading_config(0., 55.);
    const DirectRun zero_unloading = run_tower(zero_unloading_config, plan);
    const DynamicPrintConfig zero_start_config = semm_unloading_config(35., 0.);
    const DirectRun zero_start = run_tower(zero_start_config, plan);
    require_finite(positive);
    require_finite(zero_unloading);
    require_finite(zero_start);

    const FilamentSpeedSection positive_section = filament_speed_section(
        positive, positive_config, " CP TOOLCHANGE UNLOAD");
    const FilamentSpeedSection zero_unloading_section = filament_speed_section(
        zero_unloading, zero_unloading_config, " CP TOOLCHANGE UNLOAD");
    const FilamentSpeedSection zero_start_section = filament_speed_section(
        zero_start, zero_start_config, " CP TOOLCHANGE UNLOAD");
    REQUIRE(positive_section.e_only.size() >= 4);
    REQUIRE(zero_unloading_section.e_only.size() >= 4);
    REQUIRE(zero_start_section.e_only.size() >= 4);

    const std::array<double, 4> expected_positive{{55., 35., 17.5, 10.5}};
    for (std::size_t i = 0; i < expected_positive.size(); ++i)
        CHECK_THAT(positive_section.e_only[i].rate_mm_s, WithinAbs(expected_positive[i], 0.01));

    // The initial 55 mm/s retract establishes F3300. All three zero-speed
    // unload phases omit a new feed token and inherit that finite modal rate.
    CHECK_THAT(zero_unloading_section.e_only.front().rate_mm_s, WithinAbs(55., 0.01));
    for (std::size_t i = 1; i < 4; ++i) {
        CHECK_FALSE(zero_unloading_section.e_only[i].explicit_feed);
        CHECK_THAT(zero_unloading_section.e_only[i].rate_mm_s, WithinAbs(55., 0.01));
    }

    // A zero initial-unload speed inherits the last ramming feed. Later phases
    // still use the separately configured positive unload speed and its ratios.
    const FilamentSpeedMove &first_zero_start = zero_start_section.e_only.front();
    CHECK_FALSE(first_zero_start.explicit_feed);
    REQUIRE(first_zero_start.previous_feed_mm_min > 0.);
    CHECK_THAT(first_zero_start.feed_mm_min,
               WithinAbs(first_zero_start.previous_feed_mm_min, 0.5));
    CHECK_THAT(zero_start_section.e_only[1].rate_mm_s, WithinAbs(35., 0.01));
    CHECK_THAT(zero_start_section.e_only[2].rate_mm_s, WithinAbs(17.5, 0.01));
    CHECK_THAT(zero_start_section.e_only[3].rate_mm_s, WithinAbs(10.5, 0.01));
}

TEST_CASE("Stamping speed at the lowest positive rate reaches its physical return strokes",
          "[WipeTower][MultimaterialWipe][WipeTowerFilamentSpeedBoundaries]")
{
    // The registered zero value is not exercised here: stamping computes travel
    // time by dividing by this speed. This checks a finite low positive rate.
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}};
    const auto run_at_speed = [&](const float stamping_speed) {
        return tower_dynamic({
            {"enable_filament_ramming", true},
            {"filament_ramming_parameters", "100 100 30 30 30 30"},
            {"filament_cooling_moves", "2,2"},
            {"filament_cooling_initial_speed", "2,2"},
            {"filament_cooling_final_speed", "6,6"},
            {"filament_stamping_distance", "10,10"},
            {"filament_stamping_loading_speed", std::to_string(stamping_speed) + "," + std::to_string(stamping_speed)},
            {"cooling_tube_length", 4},
            {"cooling_tube_retraction", 20},
            {"travel_speed", "60,60"},
            {"use_relative_e_distances", true},
        });
    };
    const DynamicPrintConfig low_config = run_at_speed(1.f);
    const DynamicPrintConfig positive_config = run_at_speed(20.f);
    const DirectRun low = run_tower(low_config, plan);
    const DirectRun positive = run_tower(positive_config, plan);
    require_finite(low);
    require_finite(positive);
    require_same_wipe_geometry(positive, low);

    const FilamentSpeedSection low_cooling = filament_speed_section(low, low_config, " Cooling", " Cooling park");
    const FilamentSpeedSection positive_cooling = filament_speed_section(positive, positive_config, " Cooling", " Cooling park");
    REQUIRE(low_cooling.xy_extrusions.size() >= 4);
    REQUIRE(positive_cooling.xy_extrusions.size() >= 4);
    CHECK(count_rate(low_cooling.xy_extrusions, 1.) == 2);
    CHECK(count_rate(positive_cooling.xy_extrusions, 20.) == 2);
}

} // namespace multimaterial_wipe_variance_contracts

namespace legacy_wipe_toolordering_contracts {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

using legacy_tower_direct_contracts::legacy_config;

using legacy_tower_direct_contracts::group_for_two_filaments;





struct DirectRun {
    std::vector<std::vector<WipeTower::ToolChangeResult>> layers;
    float depth = 0.f;
    float width = 0.f;
};

DirectRun run_direct(const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> &plan,
                     bool semm = false,
                     WipeTowerWallType wall = WipeTowerWallType::wtwRectangle,
                     bool sparse = false,
                     bool arc_fitting = false,
                     bool same_extruder = false)
{
    FullPrintConfig config = legacy_config(semm, wall, sparse, arc_fitting, same_extruder);
    auto group = group_for_two_filaments(same_extruder);
    REQUIRE(group.has_value());
    legacy_tower_direct_contracts::require_legacy_topology(config, *group);
    WipeTower tower(config, 0, Vec3d::Zero(), 0, 8.f, {0, 1}, true);
    tower.set_nozzle_group_result(*group);
    tower.set_used_filament_ids({0, 1});
    tower.set_filament_categories({0, 1});
    tower.set_extruder(0, config, 0);
    tower.set_extruder(1, config, 1);
    for (const auto &[z, h, old_tool, new_tool, purge] : plan)
        tower.plan_toolchange(z, h, old_tool, new_tool, purge, purge, purge);
    DirectRun result;
    tower.generate_new(result.layers);
    result.depth = tower.get_depth();
    result.width = tower.width();
    return result;
}

void require_finite_result(const DirectRun &run)
{
    REQUIRE_FALSE(run.layers.empty());
    REQUIRE(run.width > 0.f);
    REQUIRE(run.depth > 0.f);
    for (const auto &layer : run.layers) {
        REQUIRE_FALSE(layer.empty());
        for (const auto &tcr : layer) {
            CHECK(std::isfinite(double(tcr.print_z)));
            CHECK(std::isfinite(double(tcr.layer_height)));
            CHECK(std::isfinite(double(tcr.elapsed_time)));
            CHECK(std::isfinite(double(tcr.purge_volume)));
            CHECK(tcr.layer_height > 0.f);
            CHECK(tcr.elapsed_time >= 0.f);
            float length = 0.f;
            for (size_t i = 1; i < tcr.extrusions.size(); ++i) {
                if (tcr.extrusions[i].width > 0.f)
                    length += (tcr.extrusions[i].pos - tcr.extrusions[i - 1].pos).norm();
            }
            CHECK(length > 0.f);
            CHECK(std::isfinite(double(tcr.start_pos.x())));
            CHECK(std::isfinite(double(tcr.start_pos.y())));
            CHECK(std::isfinite(double(tcr.end_pos.x())));
            CHECK(std::isfinite(double(tcr.end_pos.y())));
        }
    }
}

PrintRegion make_region()
{
    PrintRegionConfig config;
    config.outer_wall_filament_id.value = 1;
    config.inner_wall_filament_id.value = 2;
    config.sparse_infill_filament_id.value = 3;
    config.internal_solid_filament_id.value = 4;
    config.top_surface_filament_id.value = 5;
    config.bottom_surface_filament_id.value = 6;
    return PrintRegion(config);
}

ExtrusionEntityCollection one_path(ExtrusionRole role)
{
    ExtrusionPath path(role, 0.4, 0.5f, 0.2f);
    path.polyline = Polyline3(Polyline({Point::new_scale(0., 0.), Point::new_scale(10., 0.)}));
    ExtrusionEntityCollection collection;
    collection.append(std::move(path));
    return collection;
}

} // namespace













TEST_CASE("Sparse tower layer predicates and compacted heights agree", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    WipeTower::ToolChangeResult sparse;
    sparse.initial_tool = 1;
    sparse.new_tool = 1;
    WipeTower::ToolChangeResult change;
    change.initial_tool = 0;
    change.new_tool = 1;
    change.layer_height = 0.4f;
    REQUIRE(wipe_tower_layer_is_sparse({sparse}));
    REQUIRE_FALSE(wipe_tower_layer_is_sparse({change}));
    REQUIRE_FALSE(wipe_tower_layer_is_sparse({}));
    sparse.combined_away = true;
    REQUIRE(wipe_tower_layer_is_combined_away({sparse}));
    CHECK_FALSE(wipe_tower_layer_is_combined_away({}));
    const std::vector<std::vector<WipeTower::ToolChangeResult>> layers = {{change}, {sparse}, {change}};
    const auto z = compute_compacted_wipe_tower_z(layers, 0.1f);
    REQUIRE(z.size() == 3);
    CHECK_THAT(z[0], WithinAbs(0.5f, 1e-6f));
    CHECK_THAT(z[1], WithinAbs(0.5f, 1e-6f));
    CHECK_THAT(z[2], WithinAbs(0.9f, 1e-6f));
}

TEST_CASE("Sparse tower combination folds only layers within nozzle caps", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    std::vector<float> heights{0.2f, 0.2f, 0.2f, 0.2f, 0.2f};
    const std::vector<char> sparse{0, 1, 1, 0, 1};
    const std::vector<float> caps{0.2f, 0.4f, 0.4f, 0.2f, 0.4f};
    const auto folded = combine_sparse_wipe_tower_layers(heights, sparse, caps, 0);
    REQUIRE(folded.size() == heights.size());
    CHECK(folded[0] == 0);
    CHECK(folded[1] == 1);
    CHECK(folded[2] == 0);
    CHECK_THAT(heights[2], WithinAbs(0.4f, 1e-6f));
    CHECK(folded[4] == 0);
}

TEST_CASE("Sparse tower plan applies filament-specific layer-height caps", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    struct Change {
        unsigned int old_tool;
        unsigned int new_tool;
    };
    struct Layer {
        float height;
        std::vector<Change> tool_changes;
        bool combined_away = false;
    };
    std::vector<Layer> plan(4);
    for (auto &layer : plan) layer.height = 0.2f;
    plan[0].tool_changes.push_back({0, 0});
    plan[3].tool_changes.push_back({0, 0});
    std::vector<WipeTower::FilamentParameters> filpar(2);
    filpar[0].max_layer_height = 0.4f;
    filpar[1].max_layer_height = 0.2f;
    combine_sparse_wipe_tower_plan(plan, filpar, 0, 0);
    CHECK(plan[1].combined_away);
    CHECK_FALSE(plan[2].combined_away);
    CHECK_THAT(plan[2].height, WithinAbs(0.4f, 1e-6f));
}

TEST_CASE("Legacy tower direct generation keeps purge, timing, and layer invariants", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 50.f},
        {0.4f, 0.2f, 1, 0, 120.f},
        {0.6f, 0.3f, 0, 1, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, false, true);
    require_finite_result(run);
    REQUIRE(run.layers.size() == 3);
    CHECK_THAT(run.layers[0].front().purge_volume, WithinAbs(50.f, 1e-5f));
    CHECK_THAT(run.layers[1].front().purge_volume, WithinAbs(120.f, 1e-5f));
    CHECK_THAT(run.layers[2].front().layer_height, WithinAbs(0.3f, 1e-5f));
    CHECK(run.layers[0].front().gcode.find("WIPE_TOWER_START") != std::string::npos);
    CHECK(run.layers[0].front().gcode.find("WIPE_TOWER_END") != std::string::npos);
}

TEST_CASE("Legacy tower rib generation changes wall footprint while preserving transitions", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    const DirectRun rectangle_run = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false, WipeTowerWallType::wtwRectangle);
    const DirectRun rib_run = run_direct({{0.2f, 0.2f, 0, 1, 80.f}}, false, WipeTowerWallType::wtwRib);
    require_finite_result(rectangle_run);
    require_finite_result(rib_run);
    REQUIRE_FALSE(rectangle_run.layers.front().empty());
    REQUIRE_FALSE(rib_run.layers.front().empty());
    CHECK(rectangle_run.layers.front().front().initial_tool == rib_run.layers.front().front().initial_tool);
    CHECK(rectangle_run.layers.front().front().new_tool == rib_run.layers.front().front().new_tool);
    float rib_length = 0.f;
    for (size_t i = 1; i < rib_run.layers.front().front().extrusions.size(); ++i)
        if (rib_run.layers.front().front().extrusions[i].width > 0.f)
            rib_length += (rib_run.layers.front().front().extrusions[i].pos - rib_run.layers.front().front().extrusions[i - 1].pos).norm();
    CHECK(rib_length > 0.f);
    CHECK(rib_run.depth >= rectangle_run.depth);
}

TEST_CASE("Legacy tower sparse generation keeps compacted layer state finite", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.6f, 0.4f, 1, 0, 80.f},
        {1.0f, 0.4f, 0, 1, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true);
    require_finite_result(run);
    CHECK(run.layers.size() >= 2);
    for (const auto &layer : run.layers)
        for (const auto &tcr : layer)
            CHECK(tcr.layer_height > 0.f);
}

TEST_CASE("LayerTools resolves role filaments and explicit overrides", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    PrintRegion region = make_region();
    LayerTools tools(0.2);
    tools.extruders = {2, 0, 1};
    CHECK(tools.is_extruder_order(2, 0));
    CHECK(tools.is_extruder_order(0, 1));
    CHECK_FALSE(tools.is_extruder_order(1, 0));
    CHECK_FALSE(tools.is_extruder_order(7, 0));
    CHECK(tools.wall_extruder_id(region) == 0u);
    CHECK(tools.sparse_infill_filament_id(region) == 2u);
    CHECK(tools.internal_solid_filament_id(region) == 3u);
    tools.mixed_filament_resolution[2] = 0;
    CHECK(tools.sparse_infill_filament_id(region) == 0u);
    tools.extruder_override = 5;
    CHECK(tools.wall_extruder_id(region) == 4u);
    CHECK(tools.has_extruder(2));
    CHECK_FALSE(tools.has_extruder(8));
}

TEST_CASE("LayerTools selects role-specific extrusion filaments", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    PrintRegion region = make_region();
    LayerTools tools(0.2);
    auto perimeter = one_path(erPerimeter);
    auto sparse = one_path(erInternalInfill);
    auto top = one_path(erTopSolidInfill);
    auto bottom = one_path(erBottomSurface);
    CHECK(tools.extruder(perimeter, region) == 1u);
    CHECK(tools.extruder(sparse, region) == 2u);
    CHECK(tools.extruder(top, region) == 4u);
    CHECK(tools.extruder(bottom, region) == 5u);
    tools.extruder_override = 6;
    CHECK(tools.extruder(perimeter, region) == 5u);
}

TEST_CASE("ToolOrdering locates the nearest layer and honors custom order", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    ToolOrdering ordering;
    ordering.layer_tools().emplace_back(0.2);
    ordering.layer_tools().emplace_back(0.4);
    ordering.layer_tools().emplace_back(0.8);
    ordering.layer_tools()[0].extruders = {2, 0, 1};
    CHECK_THAT(ordering.tools_for_layer(0.4).print_z, WithinAbs(0.4, 1e-9));
    CHECK_THAT(ordering.tools_for_layer(0.8).print_z, WithinAbs(0.8, 1e-9));
    CHECK_THAT(ordering.tools_for_layer(0.4 + 0.25 * EPSILON).print_z, WithinAbs(0.4, 1e-9));
    CHECK(ordering.layer_tools()[0].is_extruder_order(2, 1));
}

TEST_CASE("WipingExtrusions gates object and support wiping by role", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_num_filaments(2);
    config.set_deserialize_strict({
        {"flush_into_objects", true}, {"flush_into_infill", true}, {"flush_into_support", true},
        {"support_filament", 0}, {"support_interface_filament", 0},
        {"filament_soluble", "0,0"}, {"filament_is_support", "0,0"},
        {"sparse_infill_filament_id", 1}, {"outer_wall_filament_id", 1},
        {"inner_wall_filament_id", 1}, {"internal_solid_filament_id", 1},
        {"top_surface_filament_id", 1}, {"bottom_surface_filament_id", 1},
    });
    Model model;
    model.add_object("cube", "", make_cube(10, 10, 10))->add_instance();
    Print print;
    print.apply(model, config);
    REQUIRE_FALSE(print.objects().empty());
    const PrintObject *object = print.objects().front();
    LayerTools tools(0.2);
    tools.extruders = {0, 1};
    WipingExtrusions &wiping = tools.wiping_extrusions();
    PrintRegionConfig region_config;
    region_config.apply(config, true);
    PrintRegion region(region_config);
    auto infill = one_path(erInternalInfill);
    auto perimeter = one_path(erPerimeter);
    CHECK(wiping.is_overriddable(infill, print.config(), *object, region));
    CHECK(wiping.is_overriddable(perimeter, print.config(), *object, region));
    DynamicPrintConfig no_objects = config;
    no_objects.set_deserialize_strict({{"flush_into_objects", false}, {"flush_into_infill", true}});
    print.apply(model, no_objects);
    object = print.objects().front();
    CHECK(wiping.is_overriddable(infill, print.config(), *object, region));
    CHECK_FALSE(wiping.is_overriddable(perimeter, print.config(), *object, region));
    CHECK(wiping.is_support_overriddable(erSupportMaterial, *object));
    CHECK(wiping.is_support_overriddable(erSupportMaterialInterface, *object));
    CHECK_FALSE(wiping.is_support_overriddable(erPerimeter, *object));
}

TEST_CASE("WipingExtrusions support role gates follow dedicated filament assignment", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"flush_into_support", true}, {"support_filament", 0}, {"support_interface_filament", 0}});
    Model model;
    model.add_object("cube", "", make_cube(10, 10, 10))->add_instance();
    Print print;
    print.apply(model, config);
    REQUIRE_FALSE(print.objects().empty());
    const PrintObject *object = print.objects().front();
    LayerTools tools(0.2);
    WipingExtrusions &wiping = tools.wiping_extrusions();
    CHECK(wiping.is_support_overriddable(erMixed, *object));
    CHECK(wiping.is_support_overriddable(erSupportMaterial, *object));
    CHECK(wiping.is_support_overriddable(erSupportMaterialInterface, *object));
    CHECK_FALSE(wiping.is_support_overriddable(erNone, *object));
}



TEST_CASE("Wipe tower sparse config gates distinguish skip and combine modes", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"wipe_tower_no_sparse_layers", true}, {"wipe_tower_sparse_layers_combination", true}});
    FullPrintConfig full;
    full.apply(config);
    CHECK(wipe_tower_sparse_layers_skipped(full));
    CHECK_FALSE(wipe_tower_sparse_layers_combined(full));
    full.timelapse_type.value = TimelapseType::tlSmooth;
    CHECK_FALSE(wipe_tower_sparse_layers_skipped(full));
    CHECK_FALSE(wipe_tower_sparse_layers_combined(full));
    full.timelapse_type.value = TimelapseType::tlTraditional;
    full.enable_wrapping_detection.value = true;
    CHECK_FALSE(wipe_tower_sparse_layers_skipped(full));
    CHECK_FALSE(wipe_tower_sparse_layers_combined(full));
}

TEST_CASE("Legacy direct tower preserves changing tool and purge records", "[WipeTower][WipeTowerLegacy][WipeTowerBroad]")
{
    const DirectRun run = run_direct({{0.2f, 0.2f, 0, 1, 40.f}}, true,
                                     WipeTowerWallType::wtwRectangle, false, false, true);
    require_finite_result(run);
    REQUIRE_FALSE(run.layers.front().empty());
    const auto &change = run.layers.front().front();
    CHECK(change.is_tool_change);
    CHECK(change.initial_tool == 0);
    CHECK(change.new_tool == 1);
    CHECK_THAT(change.purge_volume, WithinAbs(40.f, 1e-5f));
    CHECK_FALSE(change.gcode.empty());
}

TEST_CASE("ToolOrdering cyclic parser remains strict and 1-based", "[WipeTower][ToolOrderingLegacy][WipeTowerBroad]")
{
    CHECK(parse_cyclic_order("4, 2, 2, 0, 9, abc, 1x, 3", 4) == std::vector<unsigned int>{3, 1, 2});
    CHECK(parse_cyclic_order("", 4).empty());
    CHECK(parse_cyclic_order("-1,0,5", 4).empty());
}
} // namespace legacy_wipe_toolordering_contracts

namespace toolordering_public_routes_contracts {

TEST_CASE("Public ToolOrdering preserves extruder and logical nozzle-group assignments", "[WipeTower][ToolOrderingPublicRoutes]")
{
    SECTION("non-BBL multi-extruder maps each used filament to its matching extruder")
    {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.option<ConfigOptionFloats>("nozzle_diameter", true)->values = {0.4, 0.4};
        config.option<ConfigOptionStrings>("extruder_nozzle_stats", true)->values = {"Standard#1", "Standard#1"};
        config.option<ConfigOptionFloats>("filament_diameter", true)->values = {1.75, 1.75};
        config.option<ConfigOptionStrings>("filament_colour", true)->values = {"#FF0000", "#00FF00"};
        config.option<ConfigOptionInts>("filament_map", true)->values = {1, 2};
        config.option<ConfigOptionFloats>("flush_volumes_matrix", true)->values = std::vector<double>(8, 0.0);
        config.option<ConfigOptionFloats>("flush_multiplier", true)->values = {1.0, 1.0};

        Model model;
        model.add_object("cube", "", make_cube(4, 4, 0.8))->add_instance();
        Print print;
        print.apply(model, config);
        REQUIRE_FALSE(print.is_BBL_printer());
        REQUIRE(print.config().filament_colour.values.size() == 2);
        REQUIRE(print.config().nozzle_diameter.values.size() == 2);

        const auto result = ToolOrdering::get_recommended_filament_maps(
            {{0, 1}, {1}}, &print, FilamentMapMode::fmmAutoForFlush, {}, {});
        REQUIRE(result.get_used_filaments() == std::vector<unsigned int>{0, 1});
        CHECK(result.get_extruder_map(false) == std::vector<int>{1, 2});
        CHECK(result.get_extruder_id(0) == 0);
        CHECK(result.get_extruder_id(1) == 1);
    }

    SECTION("fully-manual multi-nozzle mapping preserves distinct and shared logical groups")
    {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.option<ConfigOptionFloats>("nozzle_diameter", true)->values = {0.4};
        config.option<ConfigOptionIntsNullable>("extruder_max_nozzle_count", true)->values = {3};
        config.option<ConfigOptionStrings>("extruder_nozzle_stats", true)->values = {"Standard#3"};
        config.option<ConfigOptionFloats>("filament_diameter", true)->values = {1.75, 1.75, 1.75};
        config.option<ConfigOptionStrings>("filament_colour", true)->values = {"#FF0000", "#00FF00", "#0000FF"};
        config.option<ConfigOptionInts>("filament_map", true)->values = {1, 1, 1};
        config.option<ConfigOptionInts>("filament_volume_map", true)->values = {
            static_cast<int>(nvtStandard), static_cast<int>(nvtStandard), static_cast<int>(nvtStandard)};
        // Input ids are logical equivalence classes: filaments 1 and 2 share id 2,
        // while filament 0 requests a distinct class. The resolver assigns those
        // classes to available matching physical nozzles in canonical order.
        config.option<ConfigOptionInts>("filament_nozzle_map", true)->values = {0, 2, 2};

        Model model;
        model.add_object("cube", "", make_cube(4, 4, 0.8))->add_instance();
        Print print;
        print.apply(model, config);
        REQUIRE(print.config().filament_colour.values.size() == 3);
        REQUIRE(print.config().extruder_nozzle_stats.values == std::vector<std::string>{"Standard#3"});
        REQUIRE(print.config().filament_nozzle_map.values == std::vector<int>{0, 2, 2});
        REQUIRE(print.config().extruder_max_nozzle_count.values == std::vector<int>{3});

        const auto result = ToolOrdering::get_recommended_filament_maps(
            {{0, 1, 2}}, &print, FilamentMapMode::fmmNozzleManual, {}, {});
        REQUIRE(result.get_used_filaments() == std::vector<unsigned int>{0, 1, 2});
        CHECK(result.get_extruder_map(false) == std::vector<int>{1, 1, 1});
        const auto nozzle_map = result.get_nozzle_map();
        REQUIRE(nozzle_map.size() == 3);
        CHECK(nozzle_map[0] != nozzle_map[1]);
        CHECK(nozzle_map[1] == nozzle_map[2]);
        CHECK(result.get_nozzle_id(0) != result.get_nozzle_id(1));
        CHECK(result.get_nozzle_id(1) == result.get_nozzle_id(2));
        CHECK(result.get_extruder_id(0) == 0);
        CHECK(result.get_extruder_id(1) == 0);
        CHECK(result.get_extruder_id(2) == 0);
        CHECK(result.get_volume_map() == std::vector<int>{static_cast<int>(nvtStandard), static_cast<int>(nvtStandard), static_cast<int>(nvtStandard)});
    }
}

namespace toolordering_support_interface_contracts {

namespace {

// Two separated overhangs keep the mixed-role witness independent of the
// ordinary object layer grid: each cap starts at a grid height, while the
// independent 0.1 mm contact gap puts its support contact at a non-grid Z.
// Their footprints differ, so a lower cap interface and higher cap base can
// coexist in the support slab without relying on a single-cap shortcut.
static TriangleMesh support_interface_capital()
{
    TriangleMesh base = make_cube(16., 16., 1.2);

    TriangleMesh lower_stem = make_cube(4., 4., 2.8);
    lower_stem.translate(2., 2., 1.2); // z = 1.2 .. 4.0
    TriangleMesh lower_cap = make_cube(10., 10., 1.2);
    lower_cap.translate(0., 0., 4.0); // z = 4.0 .. 5.2

    TriangleMesh upper_stem = make_cube(3., 3., 2.8);
    upper_stem.translate(6.5, 6.5, 5.2); // z = 5.2 .. 8.0
    TriangleMesh upper_cap = make_cube(14., 14., 1.2);
    upper_cap.translate(1., 1., 8.0); // z = 8.0 .. 9.2

    base.merge(lower_stem);
    base.merge(lower_cap);
    base.merge(upper_stem);
    base.merge(upper_cap);
    return base;
}

struct SupportInterfaceRun {
    std::vector<std::vector<unsigned int>> support_only_sequences;
    double support_volume = 0.;
    size_t non_grid_mixed_rows = 0;
};

static SupportInterfaceRun run_support_interface_case(bool interface_not_for_body)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_support",                    true },
        { "enable_prime_tower",                 false },
        { "independent_support_layer_height",   true },
        { "support_type",                      "normal(auto)" },
        { "support_on_build_plate_only",       false },
        { "support_interface_top_layers",      3 },
        { "support_interface_bottom_layers",    0 },
        { "support_top_z_distance",             0.1 },
        { "support_bottom_z_distance",          0.0 },
        { "support_base_pattern_spacing",       2.5 },
        { "support_filament",                   0 },
        { "support_interface_filament",         2 },
        { "support_interface_not_for_body",    interface_not_for_body },
        { "filament_is_support",                "0,1" },
        { "filament_soluble",                   "0,0" },
        // The interface filament is row 1.  Its distinct rows make the
        // interface-tool choice observable without relying on a tie-break.
        { "flush_volumes_matrix",               "0,100,100,0" },
        { "layer_height",                       0.2 },
        { "initial_layer_print_height",         0.2 },
        { "wall_loops",                         1 },
        { "sparse_infill_density",              0 },
        { "top_shell_layers",                  0 },
        { "bottom_shell_layers",               0 },
        { "skirt_loops",                        0 },
        { "brim_width",                         0.0 },
        { "raft_layers",                        0 },
        { "use_relative_e_distances",           true },
        { "layer_change_gcode",                 "G92 E0\n" },
    });

    Print print;
    Model model;
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(support_interface_capital());
    init_print(std::move(meshes), print, model, config, nullptr, false);
    const StringObjectException validation = print.validate();
    INFO("Print validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());
    print.process();

    REQUIRE_FALSE(print.objects().empty());
    const PrintObject *object = print.objects().front();
    REQUIRE(object != nullptr);
    REQUIRE_FALSE(object->layers().empty());
    REQUIRE_FALSE(object->support_layers().empty());

    const ToolOrdering &ordering = print.tool_ordering();
    SupportInterfaceRun out;
    for (const SupportLayer *support_layer : object->support_layers()) {
        bool has_base = false;
        bool has_interface = false;
        for (const ExtrusionEntity *entity : support_layer->support_fills.entities) {
            REQUIRE(entity != nullptr);
            if (entity->role() == erSupportMaterial || entity->role() == erSupportTransition)
                has_base = true;
            if (entity->role() == erSupportMaterialInterface)
                has_interface = true;
        }
        if (!has_base || !has_interface)
            continue;

        const LayerTools &tools = ordering.tools_for_layer(support_layer->print_z);
        REQUIRE(tools.has_support);
        out.support_volume += support_layer->support_fills.total_volume();
        if (tools.has_object)
            continue;
        REQUIRE_FALSE(tools.extruders.empty());
        out.support_only_sequences.push_back(tools.extruders);
        const double layer_units = support_layer->print_z / 0.2;
        if (std::abs(layer_units - std::round(layer_units)) > 1e-4)
            ++out.non_grid_mixed_rows;
    }
    REQUIRE(std::isfinite(out.support_volume));
    REQUIRE(out.support_volume > 0.);
    REQUIRE_FALSE(out.support_only_sequences.empty());
    REQUIRE(out.non_grid_mixed_rows > 0);
    return out;
}

} // namespace

TEST_CASE("Support-only interface fallback honors body exclusion and flush costs",
          "[WipeTower][ToolOrdering][ToolOrderingSupportInterface]")
{
    const SupportInterfaceRun body_allowed = run_support_interface_case(false);
    const SupportInterfaceRun body_excluded = run_support_interface_case(true);

    REQUIRE(body_allowed.support_only_sequences.size() == body_excluded.support_only_sequences.size());
    REQUIRE(body_allowed.support_only_sequences.size() > 0);
    CHECK_THAT(body_allowed.support_volume, Catch::Matchers::WithinAbs(body_excluded.support_volume, 1e-6));

    // With no dedicated support filament, body-allowed support uses the lowest
    // flush-volume destination from the interface row: the pinned matrix makes
    // that the interface filament itself (tool 1 after zero-based reindexing).
    for (const auto &sequence : body_allowed.support_only_sequences)
        CHECK(sequence == std::vector<unsigned int>{1});

    // Excluding the interface tool as the current body filament forces the
    // support fallback to the other physical tool, then appends the interface
    // tool for the interface role.  The later ordering pass may rotate these
    // two tools, so the public contract here is membership rather than order.
    for (const auto &sequence : body_excluded.support_only_sequences) {
        REQUIRE(sequence.size() == 2);
        CHECK(std::find(sequence.begin(), sequence.end(), 0u) != sequence.end());
        CHECK(std::find(sequence.begin(), sequence.end(), 1u) != sequence.end());
    }
}

} // namespace toolordering_support_interface_contracts

} // namespace toolordering_public_routes_contracts

namespace tower_contact_contracts {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

using legacy_tower_direct_contracts::DirectRun;
using legacy_tower_direct_contracts::extruded_length;
using legacy_tower_direct_contracts::nonempty_layers;
using legacy_tower_direct_contracts::require_finite_run;
using legacy_tower_direct_contracts::group_for_two_filaments;

DirectRun run_direct(const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> &plan,
                     bool semm = false,
                     WipeTowerWallType wall = WipeTowerWallType::wtwRectangle,
                     bool sparse = false,
                     bool arc_fitting = false,
                     bool same_extruder = false,
                     bool interface_features = false,
                     float interface_dist = 2.f,
                     float interface_length = 3.f,
                     TimelapseType timelapse = TimelapseType::tlTraditional,
                     bool gap_wall = false)
{
    FullPrintConfig config = legacy_tower_direct_contracts::legacy_config(semm, wall, sparse, arc_fitting, same_extruder);
    config.set_deserialize_strict({
        {"enable_tower_interface_features", interface_features},
        {"filament_tower_interface_print_temp", "215,220"},
        {"filament_tower_interface_pre_extrusion_dist", interface_dist},
        {"filament_tower_interface_pre_extrusion_length", interface_length},
        {"nozzle_temperature", "200,200"},
        {"printable_area", "0x0,200x0,200x200,0x200"},
    });
    config.prime_tower_skip_points.value = gap_wall;
    config.timelapse_type.value = timelapse;
    config.wipe_tower_rotation_angle.value = 0.;
    auto group = group_for_two_filaments(same_extruder);
    REQUIRE(group.has_value());
    legacy_tower_direct_contracts::require_legacy_topology(config, *group);
    WipeTower tower(config, 0, Vec3d::Zero(), 0, 8.f,
                    std::vector<unsigned int>{0, 1}, true);
    Polygon bed;
    for (const Vec2d &point : config.printable_area.values)
        bed.points.emplace_back(scaled(point.x()), scaled(point.y()));
    tower.set_shared_print_bed({bed});
    tower.set_nozzle_group_result(*group);
    tower.set_used_filament_ids({0, 1});
    tower.set_filament_categories({0, 1});
    tower.set_extruder(0, config, 0);
    tower.set_extruder(1, config, 1);
    for (const auto &[z, h, old_tool, new_tool, purge] : plan)
        tower.plan_toolchange(z, h, old_tool, new_tool, purge, purge, purge);

    DirectRun run;
    tower.generate_new(run.layers);
    run.depth = tower.get_depth();
    run.width = tower.width();
    run.height = tower.get_height();
    run.brim = tower.get_brim_width();
    run.toolchanges = tower.get_number_of_toolchanges();
    return run;
}

float total_extrusion(const DirectRun &run)
{
    float total = 0.f;
    for (const auto &layer : run.layers)
        for (const auto &tcr : layer)
            total += extruded_length(tcr);
    return total;
}

std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> gap_wall_contact_plan()
{
    return {
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 80.f},
        {1.0f, 0.2f, 0, 0, 80.f},
        {1.2f, 0.2f, 0, 0, 80.f},
        {1.4f, 0.2f, 0, 1, 80.f},
    };
}

float layer_extrusion(const DirectRun &run, std::size_t layer_id)
{
    REQUIRE(layer_id < run.layers.size());
    float total = 0.f;
    for (const auto &tcr : run.layers[layer_id])
        total += extruded_length(tcr);
    return total;
}

bool has_contact_result(const DirectRun &run, std::size_t layer_id)
{
    REQUIRE(layer_id < run.layers.size());
    return std::any_of(run.layers[layer_id].begin(), run.layers[layer_id].end(),
                       [](const WipeTower::ToolChangeResult &tcr) { return tcr.is_contact; });
}

struct GridStats {
    int grid_starts = 0;
    int grid_ends = 0;
    int positive_extrusions = 0;
    int contact_speed_moves = 0;
    int other_speed_moves = 0;
    int m109_count = 0;
    int m104_count = 0;
    std::vector<float> feedrates;
    std::vector<int> m109_temps;
    std::vector<int> m104_temps;
    Vec2f first_extrusion = Vec2f::Zero();
    Vec2f last_extrusion = Vec2f::Zero();
    float extrusion_length = 0.f;
};

bool parse_float_token(const std::string &token, char prefix, float &value)
{
    if (token.size() < 2 || token.front() != prefix)
        return false;
    try {
        std::size_t used = 0;
        value = std::stof(token.substr(1), &used);
        return used == token.size() - 1 && std::isfinite(double(value));
    } catch (...) {
        return false;
    }
}

GridStats grid_stats(const WipeTower::ToolChangeResult &tcr)
{
    GridStats result;
    bool in_grid = false;
    for (const std::string &raw : [&]() {
        std::vector<std::string> lines;
        std::istringstream stream(tcr.gcode);
        for (std::string line; std::getline(stream, line);)
            lines.push_back(std::move(line));
        return lines;
    }()) {
        const std::string line = raw.substr(0, raw.find(';'));
        if (raw.find("CP EMPTY GRID START") != std::string::npos) {
            ++result.grid_starts;
            in_grid = true;
        }
        if (raw.find("CP EMPTY GRID END") != std::string::npos) {
            ++result.grid_ends;
            in_grid = false;
        }
        if (!in_grid)
            continue;
        std::istringstream words(line);
        std::string word;
        while (words >> word) {
            float value = 0.f;
            if (parse_float_token(word, 'F', value))
                result.feedrates.push_back(value);
        }
    }
    GCodeReader reader;
    reader.parse_buffer(tcr.gcode, [&result](GCodeReader &, const GCodeReader::GCodeLine &line) {
        float temperature = 0.f;
        if (!line.has_value('S', temperature) || !std::isfinite(temperature) ||
            double(temperature) < double(std::numeric_limits<int>::min()) ||
            double(temperature) > double(std::numeric_limits<int>::max()))
            return;
        if (line.cmd_is("M109")) {
            ++result.m109_count;
            result.m109_temps.push_back(int(temperature));
        }
        if (line.cmd_is("M104")) {
            ++result.m104_count;
            result.m104_temps.push_back(int(temperature));
        }
    });
    bool have_first = false;
    for (std::size_t i = 0; i < tcr.extrusions.size(); ++i) {
        const auto &extrusion = tcr.extrusions[i];
        if (extrusion.width <= 0.f)
            continue;
        ++result.positive_extrusions;
        if (!have_first) {
            result.first_extrusion = extrusion.pos;
            have_first = true;
        }
        result.last_extrusion = extrusion.pos;
        if (i > 0)
            result.extrusion_length += (extrusion.pos - tcr.extrusions[i - 1].pos).norm();
    }
    for (float feedrate : result.feedrates) {
        if (std::abs(feedrate - 1200.f) < 1e-3f)
            ++result.contact_speed_moves;
        else if (feedrate > 0.f)
            ++result.other_speed_moves;
    }
    return result;
}

std::pair<float, float> gcode_x_bounds(const DirectRun &run)
{
    float min_x = std::numeric_limits<float>::infinity();
    float max_x = -std::numeric_limits<float>::infinity();
    for (const auto &layer : run.layers)
        for (const auto &tcr : layer) {
            std::istringstream stream(tcr.gcode);
            for (std::string raw; std::getline(stream, raw);) {
                const std::size_t comment = raw.find(';');
                const std::string line = raw.substr(0, comment);
                if (line.find("G1") == std::string::npos && line.find("G0") == std::string::npos)
                    continue;
                std::istringstream words(line);
                for (std::string word; words >> word;) {
                    float value = 0.f;
                    if (parse_float_token(word, 'X', value)) {
                        min_x = std::min(min_x, value);
                        max_x = std::max(max_x, value);
                    }
                }
            }
        }
    return {min_x, max_x};
}

bool has_interface_pre_extrusion_move(const std::string &gcode, float amount = 5.f)
{
    std::istringstream stream(gcode);
    for (std::string raw; std::getline(stream, raw);) {
        const std::size_t comment = raw.find(';');
        const std::string line = raw.substr(0, comment);
        std::istringstream words(line);
        std::string command;
        words >> command;
        if (command != "G1")
            continue;
        bool has_e = false;
        bool has_f = false;
        float e = 0.f;
        float f = 0.f;
        for (std::string word; words >> word;) {
            if (parse_float_token(word, 'E', e))
                has_e = true;
            if (parse_float_token(word, 'F', f))
                has_f = true;
        }
        if (has_e && has_f && std::abs(e - amount) < 1e-4f && std::abs(f - 100.f) < 1e-4f)
            return true;
    }
    return false;
}

std::vector<GridStats> layer_grid_stats(const DirectRun &run)
{
    std::vector<GridStats> result;
    result.reserve(run.layers.size());
    for (const auto &layer : run.layers) {
        GridStats combined;
        for (const auto &tcr : layer) {
            const GridStats current = grid_stats(tcr);
            combined.grid_starts += current.grid_starts;
            combined.grid_ends += current.grid_ends;
            combined.positive_extrusions += current.positive_extrusions;
            combined.contact_speed_moves += current.contact_speed_moves;
            combined.other_speed_moves += current.other_speed_moves;
            combined.m109_count += current.m109_count;
            combined.m104_count += current.m104_count;
            combined.feedrates.insert(combined.feedrates.end(), current.feedrates.begin(), current.feedrates.end());
            combined.m109_temps.insert(combined.m109_temps.end(), current.m109_temps.begin(), current.m109_temps.end());
            combined.m104_temps.insert(combined.m104_temps.end(), current.m104_temps.begin(), current.m104_temps.end());
            combined.extrusion_length += current.extrusion_length;
            if (combined.positive_extrusions == current.positive_extrusions) {
                combined.first_extrusion = current.first_extrusion;
                combined.last_extrusion = current.last_extrusion;
            } else {
                combined.last_extrusion = current.last_extrusion;
            }
        }
        result.push_back(std::move(combined));
    }
    return result;
}

} // namespace


TEST_CASE("Wipe tower category changes create complete intermediate contact layers", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 80.f},
        {1.0f, 0.2f, 0, 0, 80.f},
        {1.2f, 0.2f, 0, 0, 80.f},
        {1.4f, 0.2f, 0, 1, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true);
    require_finite_run(run);
    REQUIRE(run.layers.size() == 7);
    CHECK(nonempty_layers(run) == 7);
    std::string emitted;
    for (const auto &layer : run.layers)
        for (const auto &change : layer)
            emitted += change.gcode;
    CHECK(emitted.find("CP EMPTY GRID START") != std::string::npos);
}

TEST_CASE("Wipe tower category transitions expose grid roles and contact feedrate", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 80.f},
        {1.0f, 0.2f, 0, 0, 80.f},
        {1.2f, 0.2f, 0, 0, 80.f},
        {1.4f, 0.2f, 0, 1, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true);
    require_finite_run(run);
    const auto stats = layer_grid_stats(run);
    REQUIRE(stats.size() == run.layers.size());
    REQUIRE(stats.size() == 7);
    for (std::size_t i = 0; i < stats.size(); ++i) {
        CAPTURE(i, stats[i].grid_starts, stats[i].grid_ends, stats[i].positive_extrusions,
                stats[i].contact_speed_moves, stats[i].other_speed_moves,
                stats[i].m109_count, stats[i].m104_count,
                stats[i].extrusion_length,
                stats[i].first_extrusion.x(), stats[i].first_extrusion.y(),
                stats[i].last_extrusion.x(), stats[i].last_extrusion.y());
        CHECK(stats[i].grid_starts == stats[i].grid_ends);
        CHECK(stats[i].positive_extrusions > 0);
        CHECK(stats[i].extrusion_length > 0.f);
    }
    CHECK(stats[0].contact_speed_moves == 0);
    CHECK(stats[1].contact_speed_moves > 0);
    CHECK(stats[2].contact_speed_moves > 0);
    CHECK(stats[3].contact_speed_moves == 0);
    CHECK(stats[4].contact_speed_moves > 0);
    CHECK(stats[5].contact_speed_moves > 0);
    CHECK(stats[6].contact_speed_moves == 0);
}

TEST_CASE("Wipe tower contact interfaces emit wait, pre-extrusion and temperature restore", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 80.f},
        {1.0f, 0.2f, 0, 0, 80.f},
        {1.2f, 0.2f, 0, 0, 80.f},
        {1.4f, 0.2f, 0, 1, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true, false, false, true, 2.f, 3.f);
    require_finite_run(run);
    int m109_count = 0;
    int m104_count = 0;
    int configured_waits = 0;
    int configured_restores = 0;
    int pre_extrusion_moves = 0;
    for (const auto &layer : run.layers)
        for (const auto &tcr : layer) {
            const GridStats stats = grid_stats(tcr);
            m109_count += stats.m109_count;
            m104_count += stats.m104_count;
            configured_waits += int(std::count(stats.m109_temps.begin(), stats.m109_temps.end(), 215) +
                                    std::count(stats.m109_temps.begin(), stats.m109_temps.end(), 220));
            configured_restores += int(std::count(stats.m104_temps.begin(), stats.m104_temps.end(), 200));
            if (has_interface_pre_extrusion_move(tcr.gcode))
                ++pre_extrusion_moves;
        }
    CHECK(m109_count > 0);
    CHECK(m104_count > 0);
    CHECK(configured_waits == m109_count);
    CHECK(configured_restores == m104_count);
    CHECK(pre_extrusion_moves > 0);
}

TEST_CASE("Wipe tower contact pre-extrusion is clipped to the configured rectangular bed", "[WipeTower][WipeTowerContact]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f},
        {0.8f, 0.2f, 1, 0, 80.f},
        {1.0f, 0.2f, 0, 0, 80.f},
        {1.2f, 0.2f, 0, 0, 80.f},
        {1.4f, 0.2f, 0, 1, 80.f},
    };
    const DirectRun run = run_direct(plan, false, WipeTowerWallType::wtwRectangle,
                                     true, false, false, true, 1000.f, 3.f);
    require_finite_run(run);
    const auto [min_x, max_x] = gcode_x_bounds(run);
    CAPTURE(min_x, max_x);
    // The configured 200 mm bed is translated by the 20 mm tower origin before
    // the extreme interface stop positions are clamped: x is therefore in
    // [-20, 180], while both ends remain inside that translated bed.
    CHECK(min_x >= -20.001f);
    CHECK(max_x <= 180.001f);
    CHECK(min_x < -19.9f);
    CHECK(max_x > 179.9f);
}

TEST_CASE("Smooth timelapse prints a separate closed tower wall before each purge",
          "[WipeTower][WipeTowerContact][WipeTowerTimelapseWall]")
{
    const std::vector<std::tuple<float, float, unsigned int, unsigned int, float>> plan{
        {0.2f, 0.2f, 0, 1, 80.f}, {0.4f, 0.2f, 1, 0, 80.f},
        {0.6f, 0.2f, 0, 1, 80.f}, {0.8f, 0.2f, 1, 0, 80.f},
    };
    const DirectRun ordinary = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true);
    const DirectRun smooth = run_direct(plan, false, WipeTowerWallType::wtwRectangle,
                                       true, false, false, false, 2.f, 3.f,
                                       TimelapseType::tlSmooth);
    require_finite_run(ordinary);
    require_finite_run(smooth);
    REQUIRE(smooth.layers.size() == ordinary.layers.size());
    REQUIRE(smooth.layers.size() == plan.size());
    CHECK(smooth.toolchanges == ordinary.toolchanges);
    for (std::size_t layer = 0; layer < smooth.layers.size(); ++layer) {
        CAPTURE(layer);
        REQUIRE(smooth.layers[layer].size() == ordinary.layers[layer].size() + 1);
        const WipeTower::ToolChangeResult &wall = smooth.layers[layer].front();
        CHECK_FALSE(wall.is_tool_change);
        CHECK(wall.is_finish_first);
        CHECK(wall.initial_tool == wall.new_tool);
        CHECK_THAT(wall.purge_volume, WithinAbs(0.f, 1e-6f));
        CHECK_THAT(wall.print_z, WithinAbs(std::get<0>(plan[layer]), 1e-5f));
        REQUIRE(wall.extrusions.size() >= 5);
        REQUIRE_THAT(wall.extrusions.front().width, WithinAbs(0.f, 1e-7f));
        CHECK_THAT((wall.extrusions.front().pos - wall.extrusions.back().pos).norm(),
                   WithinAbs(0.f, 1e-4f));
        float min_x = std::numeric_limits<float>::infinity();
        float min_y = std::numeric_limits<float>::infinity();
        float max_x = -std::numeric_limits<float>::infinity();
        float max_y = -std::numeric_limits<float>::infinity();
        for (const auto &vertex : wall.extrusions) {
            min_x = std::min(min_x, vertex.pos.x());
            min_y = std::min(min_y, vertex.pos.y());
            max_x = std::max(max_x, vertex.pos.x());
            max_y = std::max(max_y, vertex.pos.y());
        }
        REQUIRE(max_x > min_x);
        REQUIRE(max_y > min_y);
        const float perimeter = 2.f * ((max_x - min_x) + (max_y - min_y));
        CHECK_THAT(extruded_length(wall), WithinAbs(perimeter, 1e-3f));
    }
}

TEST_CASE("Wipe tower generate_new accepts an empty planned layer set", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({});
    CHECK(run.layers.empty());
    CHECK(run.toolchanges == 0);
}

TEST_CASE("Wipe tower solid geometry remains finite for rectangular and rib walls", "[WipeTower][WipeTowerContact]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 0, 80.f},
        {0.8f, 0.2f, 0, 0, 80.f},
    };
    const DirectRun rectangle = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true);
    const DirectRun rib = run_direct(plan, false, WipeTowerWallType::wtwRib, true);
    require_finite_run(rectangle);
    require_finite_run(rib);
    CHECK(total_extrusion(rectangle) > 0.f);
    CHECK(total_extrusion(rib) > 0.f);
    const bool geometry_diff = std::abs(rectangle.width - rib.width) > 1e-3f ||
                               std::abs(rectangle.depth - rib.depth) > 1e-3f ||
                               std::abs(total_extrusion(rectangle) - total_extrusion(rib)) > 1e-3f;
    CHECK(geometry_diff);
}

TEST_CASE("Wipe tower preserves nonuniform planned layer heights in solid results", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.1f, 0, 1, 80.f},
        {0.3f, 0.3f, 1, 0, 80.f},
        {0.6f, 0.15f, 0, 1, 80.f},
        {0.75f, 0.25f, 1, 0, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true);
    require_finite_run(run);
    REQUIRE(run.layers.size() == 4);
    for (std::size_t i = 0; i < run.layers.size(); ++i) {
        REQUIRE_FALSE(run.layers[i].empty());
        CHECK_THAT(run.layers[i].front().print_z, WithinAbs(std::array<float, 4>{0.2f, 0.3f, 0.6f, 0.75f}[i], 1e-4f));
        CHECK_THAT(run.layers[i].front().layer_height, WithinAbs(std::array<float, 4>{0.1f, 0.3f, 0.15f, 0.25f}[i], 1e-4f));
    }
}

TEST_CASE("Wipe tower reserves more solid geometry for a larger purge request", "[WipeTower][WipeTowerContact]")
{
    const DirectRun small = run_direct({{0.2f, 0.2f, 0, 1, 20.f}});
    const DirectRun large = run_direct({{0.2f, 0.2f, 0, 1, 160.f}});
    require_finite_run(small);
    require_finite_run(large);
    CHECK(large.depth > small.depth);
    CHECK(total_extrusion(large) > total_extrusion(small));
    CHECK(large.toolchanges == small.toolchanges);
}

TEST_CASE("Wipe tower logical filament transitions remain valid on one physical extruder", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f},
        {0.4f, 0.2f, 1, 0, 80.f},
        {0.6f, 0.2f, 0, 1, 80.f},
    }, true, WipeTowerWallType::wtwRectangle, true, false, true);
    require_finite_run(run);
    CHECK(run.toolchanges == 3);
    CHECK(nonempty_layers(run) == 3);
    CHECK(total_extrusion(run) > 0.f);
}

TEST_CASE("Disabled tower interfaces omit temperature waits and pre-extrusion", "[WipeTower][WipeTowerContact]")
{
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f}, {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f}, {0.8f, 0.2f, 1, 0, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true, false, false, false);
    require_finite_run(run);
    for (const auto &layer : run.layers)
        for (const auto &change : layer) {
            const GridStats stats = grid_stats(change);
            CHECK(stats.m109_count == 0);
            CHECK(stats.m104_count == 0);
            CHECK_FALSE(has_interface_pre_extrusion_move(change.gcode));
        }
}

TEST_CASE("Tower interface pre-extrusion follows the configured length", "[WipeTower][WipeTowerContact]")
{
    const float length = GENERATE(1.f, 5.f);
    const DirectRun run = run_direct({
        {0.2f, 0.2f, 0, 1, 80.f}, {0.4f, 0.2f, 1, 1, 80.f},
        {0.6f, 0.2f, 1, 1, 80.f}, {0.8f, 0.2f, 1, 0, 80.f},
    }, false, WipeTowerWallType::wtwRectangle, true, false, false, true, 2.f, length);
    require_finite_run(run);
    bool configured_move = false;
    for (const auto &layer : run.layers)
        for (const auto &change : layer) {
            configured_move |= has_interface_pre_extrusion_move(change.gcode, length + 2.f);
            CHECK_FALSE(has_interface_pre_extrusion_move(change.gcode, 5.f));
        }
    CHECK(configured_move);
}

TEST_CASE("Gap-wall skip points shorten walls without interface features",
          "[WipeTower][WipeTowerContact][WipeTowerGapWall]")
{
    const auto plan = gap_wall_contact_plan();
    const DirectRun closed = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, false,
                                        2.f, 3.f, TimelapseType::tlTraditional, false);
    const DirectRun opened = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, false,
                                        2.f, 3.f, TimelapseType::tlTraditional, true);
    require_finite_run(closed);
    require_finite_run(opened);
    REQUIRE(closed.layers.size() == plan.size());
    REQUIRE(opened.layers.size() == closed.layers.size());
    CHECK(opened.toolchanges == closed.toolchanges);
    const float closed_length = total_extrusion(closed);
    const float opened_length = total_extrusion(opened);
    REQUIRE(closed_length > 0.f);
    REQUIRE(opened_length > 0.f);
    // Interface features are disabled in both controls, so this delta observes
    // the public gap-wall perimeter path rather than interface pre-extrusion.
    CHECK(opened_length < closed_length);
}

TEST_CASE("Interface features add skip geometry for an unused departing-category block",
          "[WipeTower][WipeTowerContact][WipeTowerGapWall]")
{
    const auto plan = gap_wall_contact_plan();
    const DirectRun closed_without_interface = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, false,
                                                           2.f, 3.f, TimelapseType::tlTraditional, false);
    const DirectRun opened_without_interface = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, false,
                                                           2.f, 3.f, TimelapseType::tlTraditional, true);
    const DirectRun closed_with_interface = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, true,
                                                       2.f, 3.f, TimelapseType::tlTraditional, false);
    const DirectRun opened_with_interface = run_direct(plan, false, WipeTowerWallType::wtwRectangle, true, false, false, true,
                                                       2.f, 3.f, TimelapseType::tlTraditional, true);
    for (const DirectRun *run : {&closed_without_interface, &opened_without_interface,
                                 &closed_with_interface, &opened_with_interface})
        require_finite_run(*run);
    REQUIRE(closed_without_interface.layers.size() == plan.size());
    REQUIRE(opened_without_interface.layers.size() == plan.size());
    REQUIRE(closed_with_interface.layers.size() == plan.size());
    REQUIRE(opened_with_interface.layers.size() == plan.size());
    CHECK(opened_without_interface.toolchanges == closed_without_interface.toolchanges);
    CHECK(opened_with_interface.toolchanges == closed_with_interface.toolchanges);

    // The layer-3 contact transition remains visible through the public result flag.
    // Layer 4 is an empty layer where category 1 is absent after layer 3; the
    // second source loop classifies that unused departing block as Contact and
    // adds its own layer-4 skip point before propagating it backward.
    REQUIRE(has_contact_result(opened_with_interface, 3));
    REQUIRE_FALSE(has_contact_result(opened_with_interface, 4));
    const float delta_without_interface = layer_extrusion(closed_without_interface, 4) -
                                          layer_extrusion(opened_without_interface, 4);
    const float delta_with_interface = layer_extrusion(closed_with_interface, 4) -
                                       layer_extrusion(opened_with_interface, 4);
    CAPTURE(delta_without_interface, delta_with_interface);
    REQUIRE(delta_without_interface >= 0.f);
    CHECK(delta_with_interface > delta_without_interface);
}

}

namespace toolchange_ordering_contracts {

using namespace Slic3r;
using namespace Slic3r::Test;

TEST_CASE("Toolchange ordering preserves configured first and later layer sequences", "[WipeTower][ToolChangeOrdering][ToolOrderingVariance]")
{
    auto [ordering_name, cyclic_first_layer] = GENERATE(table<std::string, bool>({
        { "default", false },
        { "default", true  },
        { "cyclic",  false },
        { "cyclic",  true  },
    }));
    DYNAMIC_SECTION(ordering_name << " first_layer=" << (cyclic_first_layer ? "enabled" : "disabled")) {
        const bool cyclic = ordering_name == "cyclic";
        const bool expect_cyclic_first = cyclic && cyclic_first_layer;
        const ToolChangeOrderingType expected_ordering = cyclic ? ToolChangeOrderingType::Cyclic : ToolChangeOrderingType::Default;
        const std::vector<unsigned int> expected_first = expect_cyclic_first ? std::vector<unsigned int>{ 1, 0 } : std::vector<unsigned int>{ 0, 1 };
        const std::vector<unsigned int> expected_default_odd{ 1, 0 };
        const std::vector<unsigned int> expected_default_even{ 0, 1 };
        const std::vector<unsigned int> expected_cyclic_later{ 1, 0 };

        DynamicPrintConfig config = multifilament_config(2, {
            { "layer_height",                     0.4 },
            { "initial_layer_print_height",       0.2 },
            { "skin_infill_line_width",           0.5 },
            { "skeleton_infill_line_width",       0.5 },
            { "gcode_flavor",                     "marlin" },
            { "use_relative_e_distances",         true },
            { "layer_change_gcode",               "G92 E0\n" },
            { "bridge_line_width",                0.0 },
            { "wall_loops",                       2 },
            { "top_shell_layers",                 0 },
            { "bottom_shell_layers",              0 },
            { "sparse_infill_density",            0 },
            { "skirt_loops",                      0 },
            { "brim_type",                        "no_brim" },
            { "enable_prime_tower",               false },
            { "wipe_tower_filament",              0 },
            // Asymmetric but finite flush costs make the default later-layer choice non-tied.
            { "flush_volumes_matrix",              "0,100,280,0" },
            { "wipe_tower_type",                  "type1" },
            { "print_sequence",                   "by layer" },
            { "toolchange_ordering",              ordering_name },
            { "toolchange_cyclic_order",          "2,1" },
            { "toolchange_cyclic_first_layer",    cyclic_first_layer },
            { "first_layer_print_sequence",       "" },
            { "other_layers_print_sequence",      "0" },
            { "other_layers_print_sequence_nums", 0 },
        });
        const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
            {},
            {
                { "outer_wall_filament_id",     2 },
                { "inner_wall_filament_id",     2 },
                { "sparse_infill_filament_id",  2 },
                { "internal_solid_filament_id", 2 },
                { "top_surface_filament_id",   2 },
                { "bottom_surface_filament_id", 2 },
            },
        };

        // The height is deliberately large enough to observe at least three successive rows; the
        // assertion still uses the processed layer count rather than assuming an exact rounded count.
        TriangleMesh large = make_cube(24., 24., 2.4);
        TriangleMesh small = make_cube(12., 12., 2.4);
        small.translate(40., 0., 0.);
        Print print;
        Model model;
        init_print(std::vector<TriangleMesh>{ std::move(large), std::move(small) }, print, model, config, &overrides, false);

        const auto validation = print.validate();
        INFO("Print validation: " << validation.string << " [" << validation.opt_key << "]");
        REQUIRE(validation.string.empty());

        const PrintConfig &applied = print.config();
        CHECK(applied.toolchange_ordering == expected_ordering);
        CHECK(applied.toolchange_cyclic_order.value == "2,1");
        CHECK(applied.toolchange_cyclic_first_layer.value == cyclic_first_layer);
        CHECK(applied.wipe_tower_type == WipeTowerType::Type1);
        CHECK_FALSE(applied.enable_prime_tower);
        CHECK(applied.wipe_tower_filament.value == 0);
        CHECK(applied.first_layer_print_sequence.values.empty());
        CHECK(applied.other_layers_print_sequence.values == std::vector<int>{ 0 });
        CHECK(applied.other_layers_print_sequence_nums.value == 0);
        CHECK(applied.print_sequence == PrintSequence::ByLayer);
        CHECK(print.objects().size() == 2);

        // process() is required before layer-region and tool-ordering state is populated.
        print.process();

        size_t object_index = 0;
        size_t observed_layer_count = 0;
        for (const PrintObject *object : print.objects()) {
            const unsigned int expected_filament = static_cast<unsigned int>(object_index + 1);
            size_t positive_layers = 0;
            size_t layer_index = 0;
            for (const Layer *layer : object->layers()) {
                INFO("object=" << object_index << " layer=" << layer_index);
                REQUIRE(layer->has_extrusions());
                bool saw_expected_filament = false;
                double volume = 0.;
                for (const LayerRegion *region : layer->regions()) {
                    if (!region->has_extrusions())
                        continue;
                    volume += region->perimeters.total_volume();
                    volume += region->fills.total_volume();
                    const unsigned int wall_filament = region->region().extruder(FlowRole::frExternalPerimeter);
                    if (wall_filament == expected_filament)
                        saw_expected_filament = true;
                }
                REQUIRE(std::isfinite(volume));
                CHECK(volume > 0.);
                CHECK(saw_expected_filament);
                ++positive_layers;
                ++layer_index;
            }
            REQUIRE(positive_layers >= 2);
            if (object_index == 0)
                observed_layer_count = positive_layers;
            else
                CHECK(positive_layers == observed_layer_count);
            ++object_index;
        }
        REQUIRE(observed_layer_count >= 3);

        const ToolOrdering &ordering = print.tool_ordering();
        std::vector<std::vector<unsigned int>> sequences;
        for (const LayerTools &layer_tools : ordering) {
            REQUIRE(layer_tools.extruders.size() == 2);
            CHECK(layer_tools.has_extruder(0));
            CHECK(layer_tools.has_extruder(1));
            sequences.push_back(layer_tools.extruders);
        }
        REQUIRE(sequences.size() == observed_layer_count);
        CHECK(sequences.front() == expected_first);
        for (size_t layer_index = 1; layer_index < sequences.size(); ++layer_index) {
            if (cyclic)
                CHECK(sequences[layer_index] == expected_cyclic_later);
            else if (layer_index % 2 == 1)
                CHECK(sequences[layer_index] == expected_default_odd);
            else
                CHECK(sequences[layer_index] == expected_default_even);
        }
    }
}

} // namespace toolchange_ordering_contracts

namespace tower_contact_pipeline_contracts {

namespace {

struct PipelineTrace {
    std::size_t tower_blocks = 0;
    std::size_t tower_extrusions = 0;
    std::size_t interface_waits = 0;
    std::size_t targeted_interface_waits = 0;
    std::size_t correctly_targeted_interface_waits = 0;
    std::size_t interface_restores_before_wipe = 0;
    std::size_t interface_restores = 0;
    std::size_t pre_extrusions = 0;
    std::size_t model_extrusions = 0;
    double prewipe_xy_path = 0.;
    double prewipe_filament = 0.;
    double tower_filament = 0.;
    double model_xy_path = 0.;
    double model_filament = 0.;
    bool saw_incoming_tool_wait = false;
};

DynamicPrintConfig contact_pipeline_config(bool enabled, bool cooldown_during_tower = false,
                                           const char *interface_temperatures = "215,220",
                                           const char *pre_extrusion_distances = "2,2",
                                           const char *pre_extrusion_lengths = "3,3",
                                           const char *nozzle_temperature_range_high = nullptr)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "nozzle_diameter",                            "0.4,0.4" },
        { "printer_extruder_id",                        "1,2" },
        // Give each filament a stable identity and a matching nozzle variant so per-filament
        // temperature highs remain distinct through Print's variant expansion.
        { "printer_extruder_variant",                   "Direct Drive Standard;Direct Drive Standard" },
        { "filament_extruder_variant",                  "Direct Drive Standard;Direct Drive Standard" },
        { "filament_self_index",                        "1,2" },
        { "extruder_printable_height",                  "0,0" },
        { "nozzle_temperature_initial_layer",           "200,200" },
        { "nozzle_temperature",                         "200,200" },
        { "filament_tower_interface_print_temp",       interface_temperatures },
        { "filament_tower_interface_pre_extrusion_dist", pre_extrusion_distances },
        { "filament_tower_interface_pre_extrusion_length", pre_extrusion_lengths },
        // Keep the public tool-change template's incoming-tool wait as the one
        // surviving M109.  append_tcr2 must remove the duplicate untagged wait
        // emitted by the contact tower itself when this option is off.
        { "change_filament_gcode",                         "T[next_extruder]\nM109 S[new_filament_temp] T[next_extruder]\n" },
        { "enable_tower_interface_features",           enabled },
        { "enable_tower_interface_cooldown_during_tower", cooldown_during_tower },
        { "enable_filament_ramming",                   false },
        { "enable_prime_tower",                         true },
        { "wipe_tower_type",                            "type2" },
        { "prime_tower_width",                          35 },
        { "wipe_tower_x",                               50 },
        { "wipe_tower_y",                               50 },
        { "prime_volume",                               80 },
        { "wipe_tower_no_sparse_layers",                true },
        { "wipe_tower_sparse_layers_combination",       false },
        { "wait_for_temp_on_wipe_tower",                false },
        { "preheat_time",                               0 },
        { "skirt_loops",                                0 },
        { "brim_type",                                  "no_brim" },
        { "layer_height",                               0.2 },
        { "gcode_flavor",                               "marlin" },
        { "use_relative_e_distances",                   true },
        { "layer_change_gcode",                         "G92 E0\n" },
    });
    if (nozzle_temperature_range_high != nullptr)
        config.set_deserialize_strict({ { "nozzle_temperature_range_high", nozzle_temperature_range_high } });
    return config;
}

std::string export_contact_pipeline(const DynamicPrintConfig &config,
                                    std::vector<double> *applied_interface_purge_lengths = nullptr)
{
    Print print;
    Model model;
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {{ "extruder", 1 }},
        {{ "extruder", 2 }},
    };
    init_print(std::vector<TriangleMesh>{ make_cube(6., 6., 0.6), make_cube(6., 6., 0.6) },
               print, model, config, &overrides);
    const auto validation = print.validate();
    INFO("Print validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());
    const std::string output = gcode(print);
    if (applied_interface_purge_lengths != nullptr)
        *applied_interface_purge_lengths = print.config().filament_tower_interface_purge_volume.values;
    return output;
}

struct LegacyContactPipelineRun {
    std::string gcode;
    std::array<bool, 2> contact_heaters{};
};

LegacyContactPipelineRun export_legacy_contact_pipeline(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    ModelObject *object = model.add_object();
    auto add_slab = [object](double z, int extruder) {
        TriangleMesh mesh = make_cube(8., 8., 0.4);
        mesh.translate(0., 0., z);
        ModelVolume *volume = object->add_volume(std::move(mesh), ModelVolumeType::MODEL_PART, false);
        volume->config.set("extruder", extruder);
    };
    // Four touching regions alternate categories twice, so each incoming heater
    // has a later positive-depth block for its independent contact-grid wait.
    add_slab(0.0, 1);
    add_slab(0.4, 2);
    add_slab(0.8, 1);
    add_slab(1.2, 2);
    object->add_instance();
    object->ensure_on_bed();
    print.auto_assign_extruders(object);
    print.apply(model, config);
    const auto validation = print.validate();
    INFO("Legacy contact validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());

    LegacyContactPipelineRun result;
    result.gcode = gcode(print);
    const auto nozzle_mapping = print.get_layered_nozzle_group_result();
    REQUIRE(nozzle_mapping != nullptr);
    CHECK(nozzle_mapping->get_extruder_id(0) == 0);
    CHECK(nozzle_mapping->get_extruder_id(1) == 1);
    const std::vector<int> expected_physical_map{0, 1};
    CHECK(print.config().physical_extruder_map.values == expected_physical_map);
    for (const auto &layer : print.wipe_tower_data().tool_changes)
        for (const WipeTower::ToolChangeResult &change : layer) {
            if (!change.is_contact || change.new_tool < 0 || change.new_tool >= int(result.contact_heaters.size()))
                continue;
            result.contact_heaters[std::size_t(change.new_tool)] = true;
        }
    return result;
}

PipelineTrace trace_contact_pipeline(const std::string &gcode, const DynamicPrintConfig &config,
                                     int interface_temperature_0 = 215, int interface_temperature_1 = 220)
{
    PipelineTrace result;
    GCodeReader reader;
    reader.apply_config(config);
    bool in_tower = false;
    bool tower_role = false;
    const std::string role_tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role, false);
    const std::string tower_role_tag = role_tag + ExtrusionEntity::role_to_string(erWipeTower);
    bool before_wipe = false;
    int current_tool = -1;
    reader.parse_buffer(gcode, [&result, &in_tower, &tower_role, &role_tag, &tower_role_tag, &before_wipe, &current_tool,
                             interface_temperature_0, interface_temperature_1](GCodeReader &self,
                                                                                  const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        // finish_layer emits tower material after CP TOOLCHANGE END; only a role change
        // returns to model deposition. Toolchange markers still scope waits and pre-wipe moves.
        if (raw.compare(0, role_tag.size(), role_tag) == 0)
            tower_role = raw == tower_role_tag;
        if (raw.find("CP TOOLCHANGE START") != std::string::npos) {
            in_tower = true;
            before_wipe = true;
            ++result.tower_blocks;
        }
        if (raw.find("CP TOOLCHANGE WIPE") != std::string::npos)
            before_wipe = false;

        const std::string_view command = line.cmd();
        if (command.size() >= 2 && command[0] == 'T' && std::isdigit(static_cast<unsigned char>(command[1])))
            current_tool = std::stoi(std::string(command.substr(1)));

        if (in_tower && line.cmd_is("M109")) {
            float temperature = 0.f;
            const bool has_temperature = line.has_value('S', temperature) && std::isfinite(temperature);
            const bool is_interface_wait = has_temperature &&
                                           (std::abs(temperature - float(interface_temperature_0)) <= 1e-4f ||
                                            std::abs(temperature - float(interface_temperature_1)) <= 1e-4f);
            if (is_interface_wait) {
                ++result.interface_waits;
                float target_tool_value = 0.f;
                if (line.has_value('T', target_tool_value) && std::isfinite(target_tool_value)) {
                    const int target_tool = int(std::lround(target_tool_value));
                    if (std::abs(target_tool_value - float(target_tool)) <= 1e-4f) {
                        ++result.targeted_interface_waits;
                        const int expected_temperature = target_tool == 0 ? interface_temperature_0 :
                                                         (target_tool == 1 ? interface_temperature_1 : -1);
                        if (target_tool == current_tool && expected_temperature > 0 &&
                            std::abs(temperature - float(expected_temperature)) <= 1e-4f)
                            ++result.correctly_targeted_interface_waits;
                        if (target_tool == 1)
                            result.saw_incoming_tool_wait = true;
                    }
                }
            }
        }
        if (in_tower && before_wipe && line.cmd_is("M104")) {
            float temperature = 0.f;
            if (line.has_value('S', temperature) && std::isfinite(temperature) &&
                std::abs(temperature - 200.f) <= 1e-4f)
                ++result.interface_restores_before_wipe;
        }
        if (in_tower && !before_wipe && line.cmd_is("M104")) {
            float temperature = 0.f;
            if (line.has_value('S', temperature) && std::isfinite(temperature) &&
                std::abs(temperature - 200.f) <= 1e-4f)
                ++result.interface_restores;
        }

        if (line.extruding(self) && line.dist_XY(self) > 0.f) {
            if (in_tower || tower_role) {
                ++result.tower_extrusions;
                result.tower_filament += line.dist_E(self);
                if (before_wipe) {
                    result.prewipe_xy_path += line.dist_XY(self);
                    result.prewipe_filament += line.dist_E(self);
                    if (line.dist_E(self) > 2.5f && line.dist_E(self) < 3.5f)
                        ++result.pre_extrusions;
                }
            } else {
                ++result.model_extrusions;
                result.model_xy_path += line.dist_XY(self);
                result.model_filament += line.dist_E(self);
            }
        }

        if (raw.find("CP TOOLCHANGE END") != std::string::npos) {
            in_tower = false;
            before_wipe = false;
        }
    });
    return result;
}

void check_model_deposition_unchanged(const PipelineTrace &before, const PipelineTrace &after)
{
    REQUIRE(before.model_extrusions > 0);
    REQUIRE(after.model_extrusions > 0);
    CHECK(before.model_extrusions == after.model_extrusions);
    CHECK_THAT(before.model_xy_path, Catch::Matchers::WithinRel(after.model_xy_path, 1e-6));
    CHECK_THAT(before.model_filament, Catch::Matchers::WithinRel(after.model_filament, 1e-6));
}



struct LegacyContactTrace {
    PipelineTrace model_deposition;
    std::size_t tower_blocks = 0;
    std::size_t contact_grid_markers = 0;
    std::size_t contact_grid_waits = 0;
    std::size_t contact_grid_restores_after_wait = 0;
    std::size_t template_wait_commands = 0;
    std::size_t incorrectly_targeted_template_waits = 0;
    std::size_t incorrectly_targeted_contact_waits = 0;
    std::array<std::vector<int>, 2> template_waits_by_heater;
    std::array<std::vector<int>, 2> contact_grid_waits_by_heater;
    std::array<std::size_t, 2> contact_grid_restores_by_heater{};
    std::string contact_grid_temperature_commands;
};

LegacyContactTrace trace_legacy_contact_commands(const std::string &gcode, const DynamicPrintConfig &config,
                                                  const std::array<int, 2> &expected_interface_temperatures)
{
    LegacyContactTrace result;
    GCodeReader reader;
    reader.apply_config(config);
    bool in_tower = false;
    bool in_wipe_tower = false;
    bool in_contact_grid = false;
    int pending_template_tool = -1;
    std::array<bool, 2> contact_grid_wait_seen{};
    const std::string tower_start = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string tower_end = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);

    auto get_tool = [](const GCodeReader::GCodeLine &line, char parameter) {
        float value = 0.f;
        if (!line.has_value(parameter, value) || !std::isfinite(value))
            return -1;
        const int tool = int(std::lround(value));
        return std::abs(value - float(tool)) <= 1e-4f ? tool : -1;
    };
    auto expected_temperature = [&expected_interface_temperatures](int tool) {
        return tool >= 0 && tool < 2 ? expected_interface_temperatures[tool] : -1;
    };

    reader.parse_buffer(gcode, [&result, &in_tower, &in_wipe_tower, &in_contact_grid, &pending_template_tool,
                                &contact_grid_wait_seen, &get_tool, &expected_temperature,
                                &tower_start, &tower_end](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        if (raw.find(tower_start) != std::string::npos)
            in_wipe_tower = true;
        if (raw.find("CP TOOLCHANGE START") != std::string::npos) {
            in_tower = true;
            ++result.tower_blocks;
        }
        // Contact-grid sections are emitted by finish-block helpers and may sit
        // outside the surrounding tool-change marker pair. Track their raw
        // protocol markers independently from template tool-change parsing.
        if (raw.find("CP EMPTY GRID START") != std::string::npos) {
            in_contact_grid = true;
            contact_grid_wait_seen.fill(false);
            ++result.contact_grid_markers;
        }
        if (raw.find("CP EMPTY GRID END") != std::string::npos)
            in_contact_grid = false;

        const std::string_view command = line.cmd();
        if (in_tower && command.size() >= 2 && command[0] == 'T' &&
            std::isdigit(static_cast<unsigned char>(command[1]))) {
            pending_template_tool = std::stoi(std::string(command.substr(1)));
        } else if (pending_template_tool >= 0 && !command.empty()) {
            // Keep a pending T through blank/comment lines, but only accept its
            // next meaningful M109 outside the generator-owned contact grid.
            if (in_tower && !in_contact_grid && line.cmd_is("M109")) {
                float temperature = 0.f;
                const bool has_temperature = line.has_value('S', temperature) && std::isfinite(temperature);
                const int target = get_tool(line, 'T');
                ++result.template_wait_commands;
                if (!has_temperature || target != pending_template_tool || target < 0 || target > 1)
                    ++result.incorrectly_targeted_template_waits;
                else
                    result.template_waits_by_heater[target].push_back(int(std::lround(temperature)));
            }
            pending_template_tool = -1;
        }

        if (in_contact_grid && (line.cmd_is("M109") || line.cmd_is("M104")))
            result.contact_grid_temperature_commands.append(raw).append("\n");
        if (in_contact_grid && line.cmd_is("M109")) {
            float temperature = 0.f;
            const bool has_temperature = line.has_value('S', temperature) && std::isfinite(temperature);
            const int target = get_tool(line, 'T');
            const int expected = expected_temperature(target);
            if (has_temperature && target >= 0 && target < 2 && expected > 0 &&
                std::abs(temperature - float(expected)) <= 1e-4f) {
                ++result.contact_grid_waits;
                result.contact_grid_waits_by_heater[target].push_back(int(std::lround(temperature)));
                contact_grid_wait_seen[target] = true;
            } else if (has_temperature &&
                       (std::abs(temperature - float(expected_temperature(0))) <= 1e-4f ||
                        std::abs(temperature - float(expected_temperature(1))) <= 1e-4f)) {
                ++result.incorrectly_targeted_contact_waits;
            }
        }
        if (in_contact_grid && line.cmd_is("M104")) {
            float temperature = 0.f;
            const bool has_temperature = line.has_value('S', temperature) && std::isfinite(temperature);
            const int target = get_tool(line, 'T');
            if (has_temperature && std::abs(temperature - 200.f) <= 1e-4f &&
                target >= 0 && target < 2 && contact_grid_wait_seen[target]) {
                ++result.contact_grid_restores_after_wait;
                ++result.contact_grid_restores_by_heater[target];
            }
        }

        // Model conservation excludes the entire reserved wipe-tower region,
        // including finish-block contact grids outside CP TOOLCHANGE markers.
        if (!in_wipe_tower && !in_tower && line.extruding(self) && line.dist_XY(self) > 0.f) {
            ++result.model_deposition.model_extrusions;
            result.model_deposition.model_xy_path += line.dist_XY(self);
            result.model_deposition.model_filament += line.dist_E(self);
        }
        if (raw.find(tower_end) != std::string::npos)
            in_wipe_tower = false;

        if (raw.find("CP TOOLCHANGE END") != std::string::npos) {
            in_tower = false;
            pending_template_tool = -1;
        }
    });
    return result;
}

} // namespace

TEST_CASE("Tower contact temperature override and restore reach exported type-2 tower", "[WipeTower][WipeTowerContact][WipeTowerContactPipeline]")
{
    const DynamicPrintConfig enabled_config = contact_pipeline_config(true);
    const DynamicPrintConfig disabled_config = contact_pipeline_config(false);
    const PipelineTrace enabled = trace_contact_pipeline(export_contact_pipeline(enabled_config), enabled_config);
    const PipelineTrace disabled = trace_contact_pipeline(export_contact_pipeline(disabled_config), disabled_config);

    REQUIRE(enabled.tower_blocks > 0);
    REQUIRE(disabled.tower_blocks == enabled.tower_blocks);
    REQUIRE(enabled.tower_extrusions > 0);
    REQUIRE(disabled.tower_extrusions > 0);
    REQUIRE(enabled.model_extrusions > 0);
    REQUIRE(disabled.model_extrusions > 0);

    CHECK(enabled.interface_waits > 0);
    CHECK(enabled.saw_incoming_tool_wait);
    CHECK(enabled.interface_restores > 0);
    CHECK(enabled.pre_extrusions > 0);
    // The custom template supplies one incoming-tool wait.  The type-2
    // contact block contains a second, untagged interface wait; append_tcr2's
    // deduplication pass must remove that duplicate.
    CHECK(enabled.interface_waits == enabled.pre_extrusions);
    CHECK(enabled.targeted_interface_waits == enabled.interface_waits);
    CHECK(enabled.correctly_targeted_interface_waits == enabled.targeted_interface_waits);
    CHECK(enabled.interface_restores == enabled.pre_extrusions);
    CHECK(disabled.interface_waits == 0);
    CHECK(disabled.targeted_interface_waits == 0);
    CHECK(disabled.correctly_targeted_interface_waits == 0);
    CHECK(disabled.interface_restores == 0);
    CHECK(disabled.pre_extrusions == 0);

    CHECK(enabled.model_extrusions == disabled.model_extrusions);
    CHECK_THAT(enabled.model_xy_path, Catch::Matchers::WithinRel(disabled.model_xy_path, 1e-6));
    CHECK_THAT(enabled.model_filament, Catch::Matchers::WithinRel(disabled.model_filament, 1e-6));
}

TEST_CASE("Tower interface cooldown restores base temperature before wiping when enabled",
          "[WipeTower][WipeTowerContact][WipeTowerContactPipeline]")
{
    const DynamicPrintConfig restore_after_wipe_config = contact_pipeline_config(true, false);
    const DynamicPrintConfig cool_during_wipe_config = contact_pipeline_config(true, true);
    const PipelineTrace restore_after_wipe = trace_contact_pipeline(
        export_contact_pipeline(restore_after_wipe_config), restore_after_wipe_config);
    const PipelineTrace cool_during_wipe = trace_contact_pipeline(
        export_contact_pipeline(cool_during_wipe_config), cool_during_wipe_config);

    REQUIRE(restore_after_wipe.tower_blocks > 0);
    REQUIRE(cool_during_wipe.tower_blocks == restore_after_wipe.tower_blocks);
    REQUIRE(restore_after_wipe.interface_waits > 0);
    CHECK(cool_during_wipe.interface_waits == restore_after_wipe.interface_waits);
    CHECK(cool_during_wipe.interface_restores_before_wipe > restore_after_wipe.interface_restores_before_wipe);
    CHECK(restore_after_wipe.interface_restores > cool_during_wipe.interface_restores);
    CHECK(cool_during_wipe.interface_restores_before_wipe + cool_during_wipe.interface_restores ==
          restore_after_wipe.interface_restores_before_wipe + restore_after_wipe.interface_restores);
    check_model_deposition_unchanged(restore_after_wipe, cool_during_wipe);
}

TEST_CASE("Tower interface temperature uses the configured range high for the minus one sentinel",
          "[WipeTower][WipeTowerContact][WipeTowerContactPipeline]")
{
    // Pin equal range highs so the -1 interface setting is the only changed input.
    const DynamicPrintConfig explicit_config = contact_pipeline_config(
        true, false, "215,220", "2,2", "3,3", "260,265");
    // -1 is the registered sentinel; distinct in-range highs make its fallback observable.
    const DynamicPrintConfig sentinel_config = contact_pipeline_config(
        true, false, "-1,-1", "2,2", "3,3", "260,265");
    const PipelineTrace explicit_output = trace_contact_pipeline(
        export_contact_pipeline(explicit_config), explicit_config);
    const PipelineTrace sentinel_output = trace_contact_pipeline(
        export_contact_pipeline(sentinel_config), sentinel_config, 260, 265);

    REQUIRE(explicit_output.interface_waits > 0);
    CHECK(sentinel_output.interface_waits == explicit_output.interface_waits);
    CHECK(explicit_output.correctly_targeted_interface_waits == explicit_output.interface_waits);
    CHECK(sentinel_output.correctly_targeted_interface_waits == sentinel_output.interface_waits);
    CHECK(explicit_output.interface_restores == explicit_output.interface_waits);
    CHECK(sentinel_output.interface_restores == sentinel_output.interface_waits);
    check_model_deposition_unchanged(explicit_output, sentinel_output);
}

TEST_CASE("Legacy wipe tower routes sentinel interface temperatures to each incoming heater",
          "[WipeTower][WipeTowerContact][LegacyWipeTowerContactPipeline]")
{
    DynamicPrintConfig explicit_config = contact_pipeline_config(true, false, "215,220", "2,2", "3,3", "260,265");
    DynamicPrintConfig sentinel_config = contact_pipeline_config(true, false, "-1,-1", "2,2", "3,3", "260,265");
    explicit_config.set_deserialize_strict({
        { "wipe_tower_type", "type1" },
        { "filament_adhesiveness_category", "0,1" },
        { "physical_extruder_map", "0,1" },
        { "wipe_tower_no_sparse_layers", false },
    });
    sentinel_config.set_deserialize_strict({
        { "wipe_tower_type", "type1" },
        { "filament_adhesiveness_category", "0,1" },
        { "physical_extruder_map", "0,1" },
        { "wipe_tower_no_sparse_layers", false },
    });
    const std::array<int, 2> explicit_temperatures{215, 220};
    const std::array<int, 2> sentinel_temperatures{260, 265};
    const LegacyContactPipelineRun explicit_run = export_legacy_contact_pipeline(explicit_config);
    const LegacyContactPipelineRun sentinel_run = export_legacy_contact_pipeline(sentinel_config);
    const std::string &explicit_gcode = explicit_run.gcode;
    const std::string &sentinel_gcode = sentinel_run.gcode;
    const LegacyContactTrace explicit_commands =
        trace_legacy_contact_commands(explicit_gcode, explicit_config, explicit_temperatures);
    const LegacyContactTrace sentinel_commands =
        trace_legacy_contact_commands(sentinel_gcode, sentinel_config, sentinel_temperatures);
    const PipelineTrace &explicit_deposition = explicit_commands.model_deposition;
    const PipelineTrace &sentinel_deposition = sentinel_commands.model_deposition;

    REQUIRE(explicit_commands.tower_blocks > 0);
    REQUIRE(sentinel_commands.tower_blocks > 0);
    // Bind the emitted template assertion to public Type1 contact results for
    // both incoming filaments before interpreting exported M109 commands.
    REQUIRE(explicit_run.contact_heaters[0]);
    REQUIRE(explicit_run.contact_heaters[1]);
    REQUIRE(sentinel_run.contact_heaters[0]);
    REQUIRE(sentinel_run.contact_heaters[1]);
    INFO("explicit grid markers=" << explicit_commands.contact_grid_markers
         << ", grid waits=" << explicit_commands.contact_grid_waits
         << ", template waits=" << explicit_commands.template_wait_commands
         << "; explicit grid M109/M104:\n" << explicit_commands.contact_grid_temperature_commands
         << "; sentinel grid markers=" << sentinel_commands.contact_grid_markers
         << ", grid waits=" << sentinel_commands.contact_grid_waits
         << ", template waits=" << sentinel_commands.template_wait_commands
         << "; sentinel grid M109/M104:\n" << sentinel_commands.contact_grid_temperature_commands);
    REQUIRE(explicit_commands.contact_grid_markers > 0);
    REQUIRE(sentinel_commands.contact_grid_markers > 0);
    REQUIRE(explicit_commands.contact_grid_waits > 0);
    REQUIRE(sentinel_commands.contact_grid_waits > 0);
    REQUIRE(explicit_commands.template_wait_commands > 0);
    REQUIRE(sentinel_commands.template_wait_commands > 0);

    // The public template's T[next_extruder] is the zero-based filament ID;
    // pinned identities and distinct range highs make each mapping observable.
    for (int heater = 0; heater < 2; ++heater) {
        INFO("incoming heater T" << heater);
        REQUIRE_FALSE(explicit_commands.template_waits_by_heater[heater].empty());
        REQUIRE_FALSE(sentinel_commands.template_waits_by_heater[heater].empty());
        CHECK(std::all_of(explicit_commands.template_waits_by_heater[heater].begin(),
                          explicit_commands.template_waits_by_heater[heater].end(),
                          [&, heater](int temperature) { return temperature == explicit_temperatures[heater]; }));
        CHECK(std::all_of(sentinel_commands.template_waits_by_heater[heater].begin(),
                          sentinel_commands.template_waits_by_heater[heater].end(),
                          [&, heater](int temperature) { return temperature == sentinel_temperatures[heater]; }));
        CHECK_FALSE(explicit_commands.contact_grid_waits_by_heater[heater].empty());
        CHECK_FALSE(sentinel_commands.contact_grid_waits_by_heater[heater].empty());
        CHECK(explicit_commands.contact_grid_restores_by_heater[heater] > 0);
        CHECK(sentinel_commands.contact_grid_restores_by_heater[heater] > 0);
    }
    CHECK(explicit_commands.incorrectly_targeted_template_waits == 0);
    CHECK(sentinel_commands.incorrectly_targeted_template_waits == 0);
    CHECK(explicit_commands.incorrectly_targeted_contact_waits == 0);
    CHECK(sentinel_commands.incorrectly_targeted_contact_waits == 0);
    CHECK(explicit_commands.contact_grid_restores_after_wait > 0);
    CHECK(sentinel_commands.contact_grid_restores_after_wait > 0);
    check_model_deposition_unchanged(explicit_deposition, sentinel_deposition);
}

TEST_CASE("Zero tower interface pre-extrusion distance removes its emitted move",
          "[WipeTower][WipeTowerContact][WipeTowerContactPipeline]")
{
    const DynamicPrintConfig zero_config = contact_pipeline_config(true, false, "215,220", "0,0", "3,3");
    const DynamicPrintConfig positive_config = contact_pipeline_config(true, false, "215,220", "2,2", "3,3");
    const PipelineTrace zero = trace_contact_pipeline(export_contact_pipeline(zero_config), zero_config);
    const PipelineTrace positive = trace_contact_pipeline(
        export_contact_pipeline(positive_config), positive_config);

    REQUIRE(positive.interface_waits > 0);
    CHECK(zero.tower_blocks == positive.tower_blocks);
    CHECK(zero.interface_waits == positive.interface_waits);
    CHECK_THAT(positive.prewipe_xy_path - zero.prewipe_xy_path,
               Catch::Matchers::WithinAbs(2. * double(positive.interface_waits), 1e-3));
    CHECK_THAT(positive.prewipe_filament - zero.prewipe_filament,
               Catch::Matchers::WithinAbs(3. * double(positive.interface_waits), 1e-3));
    check_model_deposition_unchanged(zero, positive);
}

TEST_CASE("Zero tower interface pre-extrusion length removes its emitted material",
          "[WipeTower][WipeTowerContact][WipeTowerContactPipeline]")
{
    const DynamicPrintConfig zero_config = contact_pipeline_config(true, false, "215,220", "2,2", "0,0");
    const DynamicPrintConfig positive_config = contact_pipeline_config(true, false, "215,220", "2,2", "3,3");
    const PipelineTrace zero = trace_contact_pipeline(export_contact_pipeline(zero_config), zero_config);
    const PipelineTrace positive = trace_contact_pipeline(
        export_contact_pipeline(positive_config), positive_config);

    REQUIRE(positive.interface_waits > 0);
    CHECK(zero.tower_blocks == positive.tower_blocks);
    CHECK(zero.interface_waits == positive.interface_waits);
    CHECK_THAT(positive.prewipe_xy_path - zero.prewipe_xy_path,
               Catch::Matchers::WithinAbs(2. * double(positive.interface_waits), 1e-3));
    CHECK_THAT(positive.prewipe_filament - zero.prewipe_filament,
               Catch::Matchers::WithinAbs(3. * double(positive.interface_waits), 1e-3));
    check_model_deposition_unchanged(zero, positive);
}

TEST_CASE("Zero tower interface purge length removes only interface tower material",
          "[WipeTower][WipeTowerContact][WipeTowerContactPipeline][SettingsBoundary]")
{
    DynamicPrintConfig zero_config = contact_pipeline_config(true);
    zero_config.set_deserialize_strict({{"filament_tower_interface_purge_volume", "0,0"}});
    DynamicPrintConfig positive_config = contact_pipeline_config(true);
    positive_config.set_deserialize_strict({{"filament_tower_interface_purge_volume", "20,20"}});

    std::vector<double> applied_zero_purge_lengths;
    std::vector<double> applied_positive_purge_lengths;
    const std::string zero_gcode = export_contact_pipeline(zero_config, &applied_zero_purge_lengths);
    const std::string positive_gcode = export_contact_pipeline(positive_config, &applied_positive_purge_lengths);
    const PipelineTrace zero = trace_contact_pipeline(zero_gcode, zero_config);
    const PipelineTrace positive = trace_contact_pipeline(positive_gcode, positive_config);

    REQUIRE_FALSE(applied_zero_purge_lengths.empty());
    REQUIRE_FALSE(applied_positive_purge_lengths.empty());
    CAPTURE(applied_zero_purge_lengths, applied_positive_purge_lengths);
    CHECK(std::all_of(applied_zero_purge_lengths.begin(), applied_zero_purge_lengths.end(),
                      [](double length) { return std::abs(length) <= 1e-6; }));
    CHECK(std::all_of(applied_positive_purge_lengths.begin(), applied_positive_purge_lengths.end(),
                      [](double length) { return std::abs(length - 20.) <= 1e-6; }));
    REQUIRE(zero.interface_waits > 0);
    REQUIRE(positive.interface_waits == zero.interface_waits);
    REQUIRE(positive.tower_blocks == zero.tower_blocks);
    REQUIRE(zero.tower_extrusions > 0);
    REQUIRE(positive.tower_extrusions > 0);
    REQUIRE(zero.tower_filament > 0.);
    CHECK(positive.tower_filament > zero.tower_filament);
    check_model_deposition_unchanged(zero, positive);
}

TEST_CASE("Tower contact tracing separates finish-layer material from model deposition", "[WipeTower][WipeTowerContactTrace]")
{
    const std::string role_tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role, false);
    const std::string tower_tag = role_tag + ExtrusionEntity::role_to_string(erWipeTower);
    const std::string model_tag = role_tag + ExtrusionEntity::role_to_string(erPerimeter);
    const std::string gcode = "G90\nM83\nG92 E0\nG1 X0 Y0\n" + tower_tag +
        "\n; CP TOOLCHANGE START\nG1 X1 Y0 E1\n; CP TOOLCHANGE END\nG1 X2 Y0 E2\n" +
        model_tag + "\nG1 X3 Y0 E4\n";
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({{"use_relative_e_distances", true}});
    const PipelineTrace trace = trace_contact_pipeline(gcode, config);
    CHECK(trace.tower_blocks == 1);
    CHECK(trace.tower_extrusions == 2);
    CHECK_THAT(trace.tower_filament, Catch::Matchers::WithinAbs(3., 1e-6));
    CHECK(trace.model_extrusions == 1);
    CHECK_THAT(trace.model_filament, Catch::Matchers::WithinAbs(4., 1e-6));
}

TEST_CASE("Tower interface purge rejects an unrepresentable row count", "[WipeTower][WipeTowerContactPipeline]")
{
    DynamicPrintConfig config = contact_pipeline_config(true);
    config.set_deserialize_strict({{"filament_tower_interface_purge_volume", "1000000000000,1000000000000"}});
    CHECK_THROWS_AS(export_contact_pipeline(config), std::invalid_argument);
    CHECK_THROWS_WITH(export_contact_pipeline(config),
                      "Wipe tower purge requires an unrepresentable number of rows.");
}


} // namespace tower_contact_pipeline_contracts

namespace toolordering_custom_gcode_contracts {

TEST_CASE("Custom G-code events follow print mode and layer assignment", "[WipeTower][ToolOrdering][CustomGCodeAssignment]")
{
    auto run = [](bool two_objects, CustomGCode::Mode model_mode,
                  const std::vector<CustomGCode::Type> &expected_types) {
        DynamicPrintConfig config = multifilament_config(2, {
            { "layer_height",                 0.2 },
            { "initial_layer_print_height",    0.2 },
            { "wall_loops",                   1 },
            { "outer_wall_filament_id",        1 },
            { "inner_wall_filament_id",        1 },
            { "sparse_infill_density",        0 },
            { "top_shell_layers",              0 },
            { "bottom_shell_layers",           0 },
            { "enable_support",            false },
            { "skirt_loops",                   0 },
            { "brim_type",              "no_brim" },
            { "enable_prime_tower",        false },
            { "print_sequence",       "by layer" },
            { "use_relative_e_distances",  true },
            { "before_layer_change_gcode", "G92 E0\n" },
        });

        Print print;
        Model model;
        if (two_objects) {
            const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
                {},
                {{ "outer_wall_filament_id", 2 }},
            };
            TriangleMesh second = make_cube(4., 4., 0.8);
            second.translate(8., 0., 0.);
            init_print(std::vector<TriangleMesh>{ make_cube(4., 4., 0.8), std::move(second) }, print, model, config, &overrides, false);
        } else {
            init_print({ make_cube(4., 4., 0.8) }, print, model, config);
        }

        CustomGCode::Info info;
        info.mode = model_mode;
        info.gcodes = {
            { 0.21, CustomGCode::PausePrint, 1, "pause", "pause" },
            { 0.41, CustomGCode::ColorChange, 2, "#00ff00", "color" },
            { 0.79, CustomGCode::Custom, 1, "", "M117 done" },
        };
        model.plates_custom_gcodes[model.curr_plate_index] = info;

        // init_print applied the model before the plate events existed. Reapply
        // so Print's owned model copy receives the same custom-code data.
        print.apply(model, config);
        REQUIRE(print.config().print_sequence == PrintSequence::ByLayer);
        REQUIRE(print.object_extruders().size() == (two_objects ? 2 : 1));
        REQUIRE(print.model().get_curr_plate_custom_gcodes() == info);
        const auto validation = print.validate();
        INFO("Print validation: " << validation.string << " [" << validation.opt_key << "]");
        REQUIRE(validation.string.empty());

        print.process();
        // Print::process uses a local ToolOrdering copy for this assignment.
        // Reuse that production ordering state and invoke the same public method
        // to make the assignment result directly inspectable here.
        ToolOrdering ordering = print.tool_ordering();
        ordering.assign_custom_gcodes(print);
        size_t layer_index = 0;
        for (const LayerTools &layer : ordering) {
            REQUIRE(layer_index < expected_types.size());
            CHECK_THAT(double(layer.print_z), Catch::Matchers::WithinAbs(0.2 + 0.2 * double(layer_index), 1e-6));
            const CustomGCode::Item *event = layer.custom_gcode;
            if (expected_types[layer_index] == CustomGCode::Unknown) {
                CHECK(event == nullptr);
                ++layer_index;
                continue;
            }
            REQUIRE(event != nullptr);
            CHECK(event->type == expected_types[layer_index]);
            if (expected_types[layer_index] == CustomGCode::ColorChange) {
                CHECK(event->extruder == 2);
                CHECK(event->color == "#00ff00");
            }
            if (expected_types[layer_index] == CustomGCode::PausePrint)
                CHECK(event->extra == "pause");
            if (expected_types[layer_index] == CustomGCode::Custom)
                CHECK(event->extra == "M117 done");
            ++layer_index;
        }
        REQUIRE(layer_index == expected_types.size());
    };

    // Two filament slots are configured, but one object uses only slot 1: an active color change
    // for filament 2 is ignored, while pause/custom events remain unconditional.
    run(false, CustomGCode::MultiAsSingle,
        { CustomGCode::PausePrint, CustomGCode::Unknown,
          CustomGCode::Unknown, CustomGCode::Custom });

    // Two objects print above the color-change layer with filament 2. The same
    // event is therefore applied, while the third layer remains an empty control.
    run(true, CustomGCode::MultiExtruder,
        { CustomGCode::PausePrint, CustomGCode::ColorChange,
          CustomGCode::Unknown, CustomGCode::Custom });

    // A model-mode/print-mode mismatch is a negative control for color changes,
    // while the mode-independent events remain assigned.
    run(true, CustomGCode::MultiAsSingle,
        { CustomGCode::PausePrint, CustomGCode::Unknown,
          CustomGCode::Unknown, CustomGCode::Custom });
}

} // namespace toolordering_custom_gcode_contracts

namespace wipe_tower_prime_public_contracts {
using namespace Slic3r;
using namespace Slic3r::Test;

struct PrimeRun
{
    std::vector<WipeTower::ToolChangeResult> results;
    std::vector<float> used_filament;
    std::string gcode;
    int toolchanges = 0;
};

static std::size_t count_token(const std::string &text, const std::string &token)
{
    std::size_t count = 0;
    std::size_t pos = 0;
    while ((pos = text.find(token, pos)) != std::string::npos) {
        ++count;
        pos += token.size();
    }
    return count;
}

static std::string section_between(const std::string &text,
                                   const std::string &begin,
                                   const std::string &end)
{
    const std::size_t begin_pos = text.find(begin);
    if (begin_pos == std::string::npos)
        return {};
    const std::size_t content_pos = begin_pos + begin.size();
    const std::size_t end_pos = text.find(end, content_pos);
    if (end_pos == std::string::npos)
        return {};
    return text.substr(content_pos, end_pos - content_pos);
}

static bool has_extrusion_motion(const std::string &text)
{
    bool found = false;
    GCodeReader reader;
    reader.parse_buffer(text, [&found](GCodeReader &, const GCodeReader::GCodeLine &line) {
        if (!line.cmd_is("G1") || !line.has_e())
            return;
        const float e = line.e();
        if (std::isfinite(double(e)) && e > 0.f)
            found = true;
    });
    return found;
}

static bool has_positive_wait(const std::string &text, float expected_seconds)
{
    bool found = false;
    GCodeReader reader;
    reader.parse_buffer(text, [expected_seconds, &found](GCodeReader &, const GCodeReader::GCodeLine &line) {
        float seconds = 0.f;
        if (!line.cmd_is("G4") || !line.has_value('S', seconds))
            return;
        if (std::isfinite(double(seconds)) && seconds > 0.f &&
            std::abs(seconds - expected_seconds) < 0.01f)
            found = true;
    });
    return found;
}

static DynamicPrintConfig prime_dynamic(unsigned int filament_count,
                                        bool semm,
                                        bool mk4_mmu,
                                        bool high_current,
                                        bool circular_bed = false)
{
    const std::string n = filament_count == 3 ? "0,0,0" : "0,0";
    const std::string cooling_moves = semm ? (filament_count == 3 ? "2,2,2" : "2,2") : n;
    const std::string temperatures = filament_count == 3 ? "200,205,210" : "200,205";
    const std::string printable_area = circular_bed
        ? "110x0,77.781x77.781,0x110,-77.781x77.781,-110x0,-77.781x-77.781,0x-110,77.781x-77.781"
        : "0x0,220x0,220x220,0x220";
    DynamicPrintConfig config = multifilament_config(filament_count, {
        {"single_extruder_multi_material", semm},
        {"enable_prime_tower", true},
        {"purge_in_prime_tower", true},
        {"prime_tower_width", 35},
        {"prime_tower_brim_width", 0},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_wall_type", "rectangle"},
        {"prime_tower_skip_points", false},
        {"wipe_tower_no_sparse_layers", false},
        {"wipe_tower_extra_flow", 100},
        {"wipe_tower_extra_spacing", 100},
        {"wipe_tower_bridging", 10},
        {"wipe_tower_max_purge_speed", 90},
        {"enable_arc_fitting", false},
        {"gcode_flavor", "marlin"},
        {"printable_area", printable_area},
        {"filament_soluble", n},
        {"filament_is_support", n},
        {"filament_minimal_purge_on_wipe_tower", n},
        {"filament_cooling_moves", cooling_moves},
        {"filament_cooling_initial_speed", filament_count == 3 ? "2,2,2" : "2,2"},
        {"filament_cooling_final_speed", filament_count == 3 ? "6,6,6" : "6,6"},
        {"filament_ramming_parameters", "100 100 30 30 30 30"},
        {"filament_diameter", filament_count == 3 ? "1.75,1.75,1.75" : "1.75,1.75"},
        {"nozzle_diameter", filament_count == 3 ? "0.4,0.4,0.4" : "0.4,0.4"},
        {"nozzle_temperature", temperatures},
        {"nozzle_temperature_initial_layer", temperatures},
        {"nozzle_temperature_range_high", filament_count == 3 ? "220,225,230" : "220,225"},
        {"cooling_tube_length", 40},
        {"cooling_tube_retraction", 10},
        {"parking_pos_retraction", semm ? 4 : 0},
        {"extra_loading_move", semm ? 8 : 0},
        {"filament_loading_speed", filament_count == 3 ? "12,12,12" : "12,12"},
        {"filament_loading_speed_start", filament_count == 3 ? "12,12,12" : "12,12"},
        {"filament_unloading_speed", filament_count == 3 ? "35,35,35" : "35,35"},
        {"filament_unloading_speed_start", filament_count == 3 ? "55,55,55" : "55,55"},
        {"filament_toolchange_delay", filament_count == 3 ? "1,1,1" : "1,1"},
        {"filament_stamping_distance", filament_count == 3 ? "0,0,0" : "0,0"},
        {"filament_stamping_loading_speed", filament_count == 3 ? "20,20,20" : "20,20"},
        {"enable_filament_ramming", semm},
        {"high_current_on_filament_swap", high_current},
        {"printer_notes", mk4_mmu ? "PRINTER_MODEL_MK4 MMU" : ""},
    });
    return config;
}

static PrimeRun run_prime(const DynamicPrintConfig &dynamic,
                          const std::vector<unsigned int> &tools)
{
    FullPrintConfig full;
    full.apply(dynamic);
    std::vector<std::vector<float>> wipe_volumes(tools.size(), std::vector<float>(tools.size(), 0.f));
    for (std::size_t from = 0; from < tools.size(); ++from)
        for (std::size_t to = 0; to < tools.size(); ++to)
            if (from != to)
                wipe_volumes[from][to] = 40.f + float(10 * from + to);

    WipeTower2 tower(full, static_cast<const PrintRegionConfig &>(full), 0, Vec3d::Zero(), wipe_volumes, tools.front(), true);
    for (unsigned int tool : tools)
        tower.set_extruder(tool, full);

    PrimeRun run;
    run.results = tower.prime(0.2f, tools, false);
    run.used_filament = tower.get_used_filament();
    run.toolchanges = tower.get_number_of_toolchanges();
    for (const auto &result : run.results)
        run.gcode += result.gcode;
    return run;
}

static double positive_result_length(const WipeTower::ToolChangeResult &result)
{
    double length = 0.;
    for (std::size_t j = 1; j < result.extrusions.size(); ++j)
        if (result.extrusions[j].width > 0.f)
            length += double((result.extrusions[j].pos - result.extrusions[j - 1].pos).norm());
    return length;
}

static void require_prime_contract(const PrimeRun &run,
                                   const std::vector<unsigned int> &tools)
{
    REQUIRE(run.results.size() == tools.size());
    CHECK(run.toolchanges == int(tools.size()));
    REQUIRE_FALSE(run.gcode.empty());
    REQUIRE(run.gcode.find("; CP PRIMING START") != std::string::npos);
    REQUIRE(run.gcode.find("; CP PRIMING END") != std::string::npos);
    CHECK(count_token(run.gcode, "; CP PRIMING START") == 1);
    CHECK(count_token(run.gcode, "; CP PRIMING END") == 1);

    double total_length = 0.;
    for (std::size_t i = 0; i < run.results.size(); ++i) {
        const auto &result = run.results[i];
        REQUIRE(result.priming);
        CHECK_FALSE(result.is_tool_change);
        CHECK(result.initial_tool == int(i == 0 ? tools.front() : tools[i - 1]));
        CHECK(result.new_tool == int(tools[i]));
        CHECK(std::isfinite(double(result.print_z)));
        CHECK(std::isfinite(double(result.layer_height)));
        CHECK(result.layer_height > 0.f);
        CHECK(std::isfinite(double(result.elapsed_time)));
        CHECK(result.elapsed_time > 0.f);
        CHECK(std::isfinite(double(result.start_pos.x())));
        CHECK(std::isfinite(double(result.start_pos.y())));
        CHECK(std::isfinite(double(result.end_pos.x())));
        CHECK(std::isfinite(double(result.end_pos.y())));

        const double result_length = positive_result_length(result);
        REQUIRE(result_length > 0.);
        total_length += result_length;
        bool has_positive_extrusion = false;
        for (const auto &extrusion : result.extrusions) {
            CHECK(std::isfinite(double(extrusion.pos.x())));
            CHECK(std::isfinite(double(extrusion.pos.y())));
            CHECK(std::isfinite(double(extrusion.width)));
            if (extrusion.width > 0.f) {
                has_positive_extrusion = true;
                CHECK(extrusion.tool == tools[i]);
            }
        }
        CHECK(has_positive_extrusion);
    }
    CHECK(total_length > 0.);

    REQUIRE(run.used_filament.size() >= tools.size());
    for (unsigned int tool : tools) {
        CHECK(std::isfinite(double(run.used_filament[tool])));
        CHECK(run.used_filament[tool] > 0.f);
    }
}

static void require_circular_bed_coordinates(const PrimeRun &run)
{
    bool finite = true;
    bool inside = true;
    std::size_t coordinate_moves = 0;
    GCodeReader reader;
    reader.parse_buffer(run.gcode, [&finite, &inside, &coordinate_moves](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (!(line.cmd_is("G0") || line.cmd_is("G1") || line.cmd_is("G2") || line.cmd_is("G3")) ||
            (!line.has_x() && !line.has_y()))
            return;
        const float x = line.new_X(self);
        const float y = line.new_Y(self);
        if (!std::isfinite(double(x)) || !std::isfinite(double(y))) {
            finite = false;
            return;
        }
        ++coordinate_moves;
        if (double(x) * double(x) + double(y) * double(y) > 110.0 * 110.0 + 1.0)
            inside = false;
    });
    REQUIRE(coordinate_moves > 0);
    CHECK(finite);
    CHECK(inside);
}

TEST_CASE("Circular bed priming keeps emitted paths inside the configured radius",
          "[WipeTower][WipeTowerPrimePublic]")
{
    const PrimeRun run = run_prime(prime_dynamic(2, false, false, false, true), {0, 1});
    require_prime_contract(run, {0, 1});
    require_circular_bed_coordinates(run);
}

TEST_CASE("Public priming emits one finite result for each requested tool",
          "[WipeTower][WipeTowerPrimePublic]")
{
    const PrimeRun run = run_prime(prime_dynamic(2, false, false, false), {0, 1});
    require_prime_contract(run, {0, 1});
    CHECK(run.gcode.find("; CP TOOLCHANGE LOAD") == std::string::npos);
    CHECK(run.gcode.find("; CP TOOLCHANGE UNLOAD") != std::string::npos);
    CHECK(run.gcode.find("; CP TOOLCHANGE WIPE") != std::string::npos);
    CHECK(run.gcode.find("M591") == std::string::npos);
    CHECK(run.gcode.find("M907") == std::string::npos);

    // The final result must contain a real positive purge in its own WIPE section.
    // This is the witness for the final-wipe-volume mutation; generic LOAD or
    // earlier unload motion must not satisfy it.
    // prime() terminates the final result with CP PRIMING END; it does not emit
    // the per-toolchange END marker used by tool_change().
    const std::string final_wipe = section_between(run.results.back().gcode,
                                                   "; CP TOOLCHANGE WIPE\n",
                                                   "; CP PRIMING END\n");
    REQUIRE_FALSE(final_wipe.empty());
    CHECK(has_extrusion_motion(final_wipe));

    // With the pinned 0.4 mm nozzle, 1.25 width ratio, 0.2 mm layer and
    // configured 41 mm^3 pairwise volume, the requested WIPE path is about
    // 410 mm before row-turn overhead. A zero-volume mutant still emits one
    // mandatory row, but cannot meet this independent lower bound.
    constexpr double requested_wipe_volume = 41.0;
    constexpr double configured_line_area = 0.4 * 1.25 * 0.2;
    CHECK(positive_result_length(run.results.back()) >
          0.45 * requested_wipe_volume / configured_line_area);
}

TEST_CASE("Single extruder priming emits cooling and loading phases for each handoff",
          "[WipeTower][WipeTowerPrimePublic]")
{
    const PrimeRun run = run_prime(prime_dynamic(2, true, false, false), {0, 1});
    require_prime_contract(run, {0, 1});
    CHECK(run.gcode.find("; CP TOOLCHANGE LOAD") != std::string::npos);
    CHECK(run.gcode.find("; Cooling\n") != std::string::npos);
    CHECK(run.gcode.find("; Cooling park\n") != std::string::npos);
    CHECK(run.gcode.find("M591") == std::string::npos);

    // A configured 1 s unload/cooling delay must be emitted inside the
    // TOOLCHANGE section. The final planner flush emits G4 S0 and is not enough.
    const std::string unload_section = section_between(run.gcode,
                                                       "; CP TOOLCHANGE UNLOAD\n",
                                                       "; CP PRIMING END\n");
    REQUIRE_FALSE(unload_section.empty());
    CHECK(unload_section.find("; Cooling\n") != std::string::npos);
    CHECK(unload_section.find("; Cooling park\n") != std::string::npos);
    CHECK(has_positive_wait(unload_section, 1.f));
}

TEST_CASE("MK4 MMU priming brackets unloads with monitoring and cooling commands",
          "[WipeTower][WipeTowerPrimePublic]")
{
    const PrimeRun run = run_prime(prime_dynamic(3, true, true, true), {0, 1, 2});
    require_prime_contract(run, {0, 1, 2});
    CHECK(count_token(run.gcode, "M591 S0") == 2);
    CHECK(count_token(run.gcode, "M591 R") == 3);

    // Each unload must disable monitoring before the next monitoring restore.
    // This pairs the commands by stage instead of accepting aggregate counts.
    std::size_t monitor_cursor = 0;
    for (int unload_index = 0; unload_index < 2; ++unload_index) {
        const std::size_t disable = run.gcode.find("M591 S0", monitor_cursor);
        REQUIRE(disable != std::string::npos);
        const std::size_t restore = run.gcode.find("M591 R", disable);
        REQUIRE(restore != std::string::npos);
        CHECK(disable < restore);
        monitor_cursor = restore + std::string("M591 R").size();
    }
    const std::string unload_section = section_between(run.gcode,
                                                       "; CP TOOLCHANGE UNLOAD\n",
                                                       "; CP PRIMING END\n");
    REQUIRE_FALSE(unload_section.empty());
    CHECK(has_positive_wait(unload_section, 1.5f));
    CHECK(run.gcode.find("M907 E750") != std::string::npos);
    CHECK(run.gcode.find("M907 E550") != std::string::npos);
}
} // namespace wipe_tower_prime_public_contracts


namespace toolordering_active_gap_contracts {

namespace {

struct ToolOrderingGapEvidence {
    std::vector<unsigned int> first_layer_extruders;
    std::vector<unsigned int> all_extruders;
    size_t object_layer_count = 0;
    size_t tower_layer_count = 0;
    size_t dedicated_tower_layer_count = 0;
};

static DynamicPrintConfig tool_ordering_gap_config(bool dedicated_wipe_filament, bool soluble_second_filament)
{
    return multifilament_config(3, {
        { "enable_prime_tower",                 true },
        { "wipe_tower_filament",                dedicated_wipe_filament ? 3 : 0 },
        { "wipe_tower_type",                    "type2" },
        { "wipe_tower_wall_type",               "rectangle" },
        { "wipe_tower_x",                       50.0 },
        { "wipe_tower_y",                       50.0 },
        { "prime_tower_width",                  35.0 },
        { "prime_volume",                       20.0 },
        { "purge_in_prime_tower",               false },
        { "single_extruder_multi_material",     false },
        { "printable_area",                     "0x0,200x0,200x200,0x200" },
        { "layer_height",                       0.2 },
        { "initial_layer_print_height",         0.2 },
        { "wall_loops",                         1 },
        { "sparse_infill_density",              0 },
        { "top_shell_layers",                   0 },
        { "bottom_shell_layers",                0 },
        { "skirt_loops",                        0 },
        { "brim_width",                         0.0 },
        { "raft_layers",                        0 },
        { "spiral_mode",                        false },
        { "belt_printer",                       false },
        { "timelapse_type",                     0 },
        { "enable_wrapping_detection",          false },
        { "wipe_tower_no_sparse_layers",        false },
        { "wipe_tower_sparse_layers_combination", false },
        { "filament_soluble",                   soluble_second_filament ? "0,1,0" : "0,0,0" },
        { "filament_is_support",                "0,0,0" },
        { "use_relative_e_distances",           true },
        { "layer_change_gcode",                 "G92 E0\n" },
    });
}

static ToolOrderingGapEvidence run_tool_ordering_gap_case(bool dedicated_wipe_filament, bool soluble_second_filament, bool finalize_partitions)
{
    DynamicPrintConfig config = tool_ordering_gap_config(dedicated_wipe_filament, soluble_second_filament);
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{
        {},
        { { "outer_wall_filament_id", 2 }, { "inner_wall_filament_id", 2 },
          { "sparse_infill_filament_id", 2 }, { "internal_solid_filament_id", 2 },
          { "top_surface_filament_id", 2 }, { "bottom_surface_filament_id", 2 } }
    };

    TriangleMesh second = cube(8.0);
    second.translate(12.0, 0.0, 0.0);
    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{ cube(8.0), std::move(second) }, print, model, config, &overrides, false);
    // Keep the explicit second apply: the first apply may normalize a prime tower before
    // per-object material assignments are reflected in the print's used-filament set.
    print.apply(model, config);
    REQUIRE(print.objects().size() == 2);
    REQUIRE(print.objects()[0] != nullptr);
    REQUIRE(print.objects()[1] != nullptr);
    REQUIRE(print.config().filament_diameter.values.size() == 3);
    REQUIRE(print.has_wipe_tower());
    const StringObjectException validation = print.validate();
    INFO("Print validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());
    print.process();
    REQUIRE_FALSE(print.objects()[0]->layers().empty());
    REQUIRE_FALSE(print.objects()[1]->layers().empty());

    // Passing first_extruder explicitly selects the public overload that performs the
    // soluble-first-layer preference; the optional sort then executes the public
    // partition/insertion route for the dedicated tower filament.
    ToolOrdering ordering(print, 0);
    if (finalize_partitions)
        ordering.sort_and_build_data(print, 0);
    REQUIRE_FALSE(ordering.empty());

    ToolOrderingGapEvidence evidence;
    evidence.first_layer_extruders = ordering.front().extruders;
    evidence.all_extruders = ordering.all_extruders();
    for (const LayerTools &layer_tools : ordering) {
        if (layer_tools.has_object)
            ++evidence.object_layer_count;
        if (layer_tools.has_wipe_tower && layer_tools.wipe_tower_partitions > 0) {
            ++evidence.tower_layer_count;
            if (layer_tools.has_extruder(2))
                ++evidence.dedicated_tower_layer_count;
        }
    }
    return evidence;
}

} // namespace

TEST_CASE("A configured dedicated filament joins active wipe-tower layers",
          "[WipeTower][ToolOrdering][ToolOrderingGap]")
{
    const auto dedicated = run_tool_ordering_gap_case(true, false, true);
    const auto ordinary = run_tool_ordering_gap_case(false, false, true);

    REQUIRE(dedicated.object_layer_count > 0);
    REQUIRE(ordinary.object_layer_count > 0);
    REQUIRE(dedicated.tower_layer_count > 0);
    REQUIRE(ordinary.tower_layer_count > 0);
    CHECK(dedicated.dedicated_tower_layer_count > 0);
    CHECK(ordinary.dedicated_tower_layer_count == 0);
    CHECK(std::find(dedicated.all_extruders.begin(), dedicated.all_extruders.end(), 0) != dedicated.all_extruders.end());
    CHECK(std::find(dedicated.all_extruders.begin(), dedicated.all_extruders.end(), 1) != dedicated.all_extruders.end());
    CHECK(std::find(dedicated.all_extruders.begin(), dedicated.all_extruders.end(), 2) != dedicated.all_extruders.end());
    CHECK(std::find(ordinary.all_extruders.begin(), ordinary.all_extruders.end(), 2) == ordinary.all_extruders.end());
}

TEST_CASE("A soluble filament is preferred at the start of explicit first-layer ordering",
          "[WipeTower][ToolOrdering][ToolOrderingGap]")
{
    const auto ordinary = run_tool_ordering_gap_case(false, false, false);
    const auto soluble = run_tool_ordering_gap_case(false, true, false);

    REQUIRE(ordinary.first_layer_extruders.size() == 2);
    REQUIRE(soluble.first_layer_extruders.size() == 2);
    CHECK(ordinary.first_layer_extruders.front() == 0);
    CHECK(soluble.first_layer_extruders.front() == 1);
    CHECK(ordinary.first_layer_extruders[1] == 1);
    CHECK(soluble.first_layer_extruders[1] == 0);
}

} // namespace toolordering_active_gap_contracts

namespace multimaterial_wipe_variance_contracts {

TEST_CASE("SEMM suppresses tower temperature waits while retaining purge geometry",
          "[WipeTower][SEMMBehavior]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    const auto run = [&](bool semm) {
        return run_tower(tower_dynamic({
            {"single_extruder_multi_material", semm},
            {"single_extruder_multi_material_priming", false},
            {"wait_for_temp_on_wipe_tower", true},
            {"enable_tower_interface_features", false},
            {"enable_tower_interface_cooldown_during_tower", false},
            {"nozzle_temperature_initial_layer", "210,220"},
            {"nozzle_temperature", "200,210"},
        }), plan);
    };

    const DirectRun multi_tool = run(false);
    const DirectRun semm      = run(true);
    require_finite(multi_tool);
    require_finite(semm);

    struct TemperatureTrace {
        int m109_s220 = 0;
        int m104_s220 = 0;
        int tagged_m109_s220 = 0;
    };
    const auto trace_temperature = [](const std::string &gcode) {
        TemperatureTrace result;
        GCodeReader reader;
        reader.parse_buffer(gcode, [&result](GCodeReader &, const GCodeReader::GCodeLine &line) {
            if (!line.cmd_is("M109") && !line.cmd_is("M104"))
                return;
            float temperature = 0.f;
            if (!line.has_value('S', temperature) || !std::isfinite(temperature) ||
                std::abs(temperature - 220.f) > 1e-4f)
                return;
            if (line.cmd_is("M109")) {
                ++result.m109_s220;
                if (line.raw().find(WipeTower2::wait_for_temp_tag()) != std::string::npos)
                    ++result.tagged_m109_s220;
            } else {
                ++result.m104_s220;
            }
        });
        return result;
    };

    const TemperatureTrace multi_trace = trace_temperature(multi_tool.gcode);
    const TemperatureTrace semm_trace  = trace_temperature(semm.gcode);

    // The first 0 -> 1 plan transition requests the explicit 220 C target.  In
    // ordinary multi-tool mode it is a tagged blocking wait; SEMM uses its own
    // nonblocking temperature path for the same target instead.
    CHECK(multi_trace.m109_s220 == 1);
    CHECK(multi_trace.tagged_m109_s220 == multi_trace.m109_s220);
    CHECK(multi_trace.m104_s220 == 0);
    CHECK(semm_trace.m109_s220 == 0);
    CHECK(semm_trace.tagged_m109_s220 == 0);
    CHECK(semm_trace.m104_s220 == 1);
    CHECK(multi_tool.extrusion_length > 0.);
    CHECK(semm.extrusion_length > 0.);
    CHECK(std::isfinite(multi_tool.extrusion_length));
    CHECK(std::isfinite(semm.extrusion_length));
}

} // namespace multimaterial_wipe_variance_contracts


namespace multimaterial_wipe_variance_contracts {

TEST_CASE("Ramming enable settings gate the configured unload material",
          "[WipeTower][RammingEnableControls]")
{
    const bool semm = GENERATE(false, true);
    CAPTURE(semm);
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}};
    const auto config_for = [semm](bool enabled) {
        return tower_dynamic({
            {"single_extruder_multi_material", semm},
            {"single_extruder_multi_material_priming", false},
            {"enable_filament_ramming", semm && enabled},
            {"filament_multitool_ramming", !semm && enabled ? "1,1" : "0,0"},
            {"filament_ramming_parameters", "100 100 30 30 30 30"},
            {"filament_multitool_ramming_volume", "12,12"},
            {"filament_multitool_ramming_flow", "6,6"},
            {"filament_diameter", "1.75,1.75"},
            {"filament_cooling_moves", "0,0"},
            {"filament_toolchange_delay", "0,0"},
            {"cooling_tube_length", 0},
            {"cooling_tube_retraction", 0},
            {"parking_pos_retraction", 0},
            {"extra_loading_move", 0},
            {"high_current_on_filament_swap", false},
            {"printer_notes", ""},
            {"gcode_flavor", "marlin"},
            {"wait_for_temp_on_wipe_tower", false},
            {"enable_tower_interface_features", false},
            {"enable_tower_interface_cooldown_during_tower", false},
        });
    };
    const DirectRun disabled = run_tower(config_for(false), plan);
    const DirectRun enabled = run_tower(config_for(true), plan);
    require_finite(disabled);
    require_finite(enabled);
    const auto unload_material = [](const DirectRun &run) {
        const size_t begin = run.gcode.find("; CP TOOLCHANGE UNLOAD\n");
        REQUIRE(begin != std::string::npos);
        const size_t end = run.gcode.find("[change_filament_gcode]\n", begin);
        REQUIRE(end != std::string::npos);
        REQUIRE(end > begin);
        // A disabled unload may have no motion when cooling and parking are zero.
        const std::string motion = unload_motion(run);
        double positive_e = 0.;
        GCodeReader reader;
        reader.parse_buffer(motion, [&positive_e](GCodeReader &, const GCodeReader::GCodeLine &line) {
            // WipeTower2 emits relative E values. Cooling and parking distances
            // are zero here, so positive E in the unload stage is rammed material.
            if (line.cmd_is("G1") && line.has_e()) {
                REQUIRE(std::isfinite(line.e()));
                if (line.e() > 0.f)
                    positive_e += line.e();
            }
        });
        return positive_e;
    };
    const double diameter = 1.75;
    const double filament_area = std::acos(-1.0) * diameter * diameter / 4.;
    // SEMM has four quarter-second segments at 30 mm^3/s; multi-tool
    // ramming uses the configured 12 mm^3 volume at 6 mm^3/s.
    const double volume = semm ? 4. * 0.25 * 30. : 12.;
    CHECK_THAT(unload_material(disabled), WithinAbs(0., 1e-7));
    CHECK_THAT(unload_material(enabled), WithinAbs(volume / filament_area, 0.01));
}

TEST_CASE("Filament swap current is opt-in and restored without changing purge geometry",
          "[WipeTower][FilamentSwapCurrentControls]")
{
    const std::string flavor = GENERATE(std::string("marlin"), std::string("reprapfirmware"),
                                       std::string("klipper"));
    CAPTURE(flavor);
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 60.f}, {0.4f, 0.2f, 1, 0, 60.f}};
    const auto config_for = [&flavor](bool high_current) {
        return tower_dynamic({
            {"single_extruder_multi_material", true},
            {"single_extruder_multi_material_priming", false},
            {"enable_filament_ramming", true},
            {"filament_ramming_parameters", "100 100 30 30 30 30"},
            {"filament_cooling_moves", "0,0"},
            {"filament_toolchange_delay", "0,0"},
            {"cooling_tube_length", 0},
            {"cooling_tube_retraction", 0},
            {"parking_pos_retraction", 0},
            {"extra_loading_move", 0},
            {"high_current_on_filament_swap", high_current},
            {"printer_notes", ""},
            {"gcode_flavor", flavor},
            {"wait_for_temp_on_wipe_tower", false},
            {"enable_tower_interface_features", false},
            {"enable_tower_interface_cooldown_during_tower", false},
        });
    };
    const DirectRun disabled = run_tower(config_for(false), plan);
    const DirectRun enabled = run_tower(config_for(true), plan);
    require_finite(disabled);
    require_finite(enabled);
    const auto current_commands = [](const DirectRun &run) {
        std::vector<std::pair<std::string, float>> commands;
        GCodeReader reader;
        reader.parse_buffer(run.gcode, [&commands](GCodeReader &, const GCodeReader::GCodeLine &line) {
            if (line.cmd_is("M906") || line.cmd_is("M907")) {
                REQUIRE(line.has_e());
                REQUIRE(std::isfinite(line.e()));
                commands.emplace_back(std::string(line.cmd()), line.e());
            }
        });
        return commands;
    };
    CHECK(current_commands(disabled).empty());
    const auto commands = current_commands(enabled);
    if (flavor == "klipper") {
        CHECK(commands.empty());
    } else {
        REQUIRE(commands.size() >= 2);
        REQUIRE(commands.size() % 2 == 0);
        const std::string expected_command = flavor == "reprapfirmware" ? "M906" : "M907";
        for (size_t i = 0; i < commands.size(); i += 2) {
            CAPTURE(i);
            CHECK(commands[i].first == expected_command);
            CHECK(commands[i + 1].first == expected_command);
            CHECK_THAT(commands[i].second, WithinAbs(750.f, 1e-5f));
            CHECK_THAT(commands[i + 1].second, WithinAbs(550.f, 1e-5f));
        }
    }
    CHECK_THAT(enabled.extrusion_length, WithinAbs(disabled.extrusion_length, 1e-6));
    CHECK_THAT(enabled.elapsed, WithinAbs(disabled.elapsed, 1e-6));
    CHECK_THAT(enabled.depth, WithinAbs(disabled.depth, 1e-6f));
}

} // namespace multimaterial_wipe_variance_contracts

namespace multimaterial_wipe_variance_contracts {

TEST_CASE("WipeTower2 rib fillet changes the emitted wall path without changing its plan",
          "[WipeTower][MultimaterialWipe][WipeTowerFilletWall]")
{
    const auto plan = std::vector<std::tuple<float, float, unsigned int, unsigned int, float>>{
        {0.2f, 0.2f, 0, 1, 120.f},
        {0.4f, 0.2f, 1, 0, 120.f},
    };
    const DirectRun sharp = run_tower(tower_dynamic({
        {"prime_tower_width", 32},
        {"wipe_tower_wall_type", "rib"},
        {"wipe_tower_rib_width", 6},
        {"wipe_tower_extra_rib_length", 8},
        {"filament_minimal_purge_on_wipe_tower", "120,120"},
        {"enable_filament_ramming", false},
        {"wipe_tower_fillet_wall", false},
    }), plan);
    const DirectRun rounded = run_tower(tower_dynamic({
        {"prime_tower_width", 32},
        {"wipe_tower_wall_type", "rib"},
        {"wipe_tower_rib_width", 6},
        {"wipe_tower_extra_rib_length", 8},
        {"filament_minimal_purge_on_wipe_tower", "120,120"},
        {"enable_filament_ramming", false},
        {"wipe_tower_fillet_wall", true},
    }), plan);

    require_finite(sharp);
    require_finite(rounded);
    CHECK_THAT(rounded.width, WithinAbs(sharp.width, 1e-5f));
    CHECK_THAT(rounded.depth, WithinAbs(sharp.depth, 1e-5f));
    CHECK_THAT(rounded.rib_width, WithinAbs(sharp.rib_width, 1e-5f));
    CHECK_THAT(rounded.rib_length, WithinAbs(sharp.rib_length, 1e-5f));
    CHECK(rounded.box.size().x() > 0.f);
    CHECK(rounded.box.size().y() > 0.f);
    CHECK(sharp.box.size().x() > 0.f);
    CHECK(sharp.box.size().y() > 0.f);

    struct EmittedGeometry {
        std::size_t positive_segments = 0;
        std::size_t non_collinear_turns = 0;
        double length = 0.;
    };
    const auto emitted_geometry = [](const DirectRun &run) {
        EmittedGeometry result;
        for (const auto &layer : run.layers) {
            for (const auto &change : layer) {
                const auto &moves = change.extrusions;
                for (std::size_t i = 1; i < moves.size(); ++i) {
                    if (!(moves[i].width > 0.f))
                        continue;
                    const Vec2f delta = moves[i].pos - moves[i - 1].pos;
                    CHECK(delta.norm() > 0.f);
                    result.length += double(delta.norm());
                    ++result.positive_segments;
                    if (i >= 2 && moves[i - 1].width > 0.f && moves[i - 2].width > 0.f) {
                        const Vec2f incoming = moves[i - 1].pos - moves[i - 2].pos;
                        const Vec2f outgoing = moves[i].pos - moves[i - 1].pos;
                        if (std::abs(double(cross2(incoming, outgoing))) > 1e-4)
                            ++result.non_collinear_turns;
                    }
                }
            }
        }
        return result;
    };

    const EmittedGeometry sharp_geometry = emitted_geometry(sharp);
    const EmittedGeometry rounded_geometry = emitted_geometry(rounded);
    REQUIRE(sharp_geometry.positive_segments > 0);
    REQUIRE(rounded_geometry.positive_segments > 0);
    CHECK(rounded_geometry.positive_segments > sharp_geometry.positive_segments);
    CHECK(rounded_geometry.non_collinear_turns > sharp_geometry.non_collinear_turns);
    CHECK(rounded_geometry.length > 0.);
    CHECK(sharp_geometry.length > 0.);
    CHECK(std::abs(rounded_geometry.length - sharp_geometry.length) > 1e-3);
}

} // namespace multimaterial_wipe_variance_contracts
namespace wiping_assignment_contracts {

using namespace Slic3r;
using namespace Slic3r::Test;

namespace {

DynamicPrintConfig wiping_fixture_config(bool flush_into_objects, bool flush_into_infill)
{
    return multifilament_config(2, {
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", false},
        {"enable_prime_tower", false},
        {"flush_into_objects", flush_into_objects},
        {"flush_into_infill", flush_into_infill},
        {"flush_into_support", false},
        {"filament_soluble", "0,0"},
        {"filament_is_support", "0,0"},
        {"filament_minimal_purge_on_wipe_tower", "0,0"},
        {"outer_wall_filament_id", 1},
        {"inner_wall_filament_id", 1},
        {"sparse_infill_filament_id", 2},
        {"internal_solid_filament_id", 2},
        {"top_surface_filament_id", 2},
        {"bottom_surface_filament_id", 2},
        {"wall_loops", 1},
        {"top_shell_layers", 0},
        {"bottom_shell_layers", 0},
        {"sparse_infill_density", "20%"},
        {"is_infill_first", false},
        {"prime_volume", 80},
        {"prime_tower_width", 35},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_type", "type2"},
        {"skirt_loops", 0},
        {"brim_type", "no_brim"},
        {"raft_layers", 0},
        {"layer_change_gcode", "G92 E0\n"},
        {"enable_arc_fitting", false},
    });
}

struct AssignmentEvidence
{
    float requested = 0.f;
    float remaining = 0.f;
    float eligible_volume = 0.f;
    float assigned_volume = 0.f;
    size_t infill_candidates = 0;
    size_t perimeter_candidates = 0;
    size_t infill_copies = 0;
    size_t perimeter_copies = 0;
};

AssignmentEvidence run_large_budget_case(bool flush_into_objects, bool flush_into_infill)
{
    const DynamicPrintConfig config = wiping_fixture_config(flush_into_objects, flush_into_infill);
    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{make_cube(10., 10., 1.2)}, print, model, config, nullptr, true, 2);
    REQUIRE_FALSE(print.objects().empty());
    print.process();
    REQUIRE(print.objects().front()->layer_count() > 0);

    const PrintObject *object = print.objects().front();
    const Layer *layer = object->get_layer(0);
    REQUIRE(layer != nullptr);
    const size_t copies = object->instances().size();
    REQUIRE(copies == 2);

    LayerTools tools(layer->print_z);
    tools.extruders = {0, 1};
    WipingExtrusions &wiping = tools.wiping_extrusions();
    AssignmentEvidence evidence;

    for (const LayerRegion *layer_region : layer->regions()) {
        const PrintRegion &region = layer_region->region();
        for (const ExtrusionEntity *entity : layer_region->fills.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection == nullptr)
                continue;
            const bool candidate = wiping.is_overriddable_and_mark(*collection, print.config(), *object, region);
            if (candidate) {
                evidence.eligible_volume += float(collection->total_volume()) * float(copies);
                ++evidence.infill_candidates;
            }
        }
        for (const ExtrusionEntity *entity : layer_region->perimeters.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection == nullptr)
                continue;
            const bool candidate = wiping.is_overriddable_and_mark(*collection, print.config(), *object, region);
            if (candidate) {
                evidence.eligible_volume += float(collection->total_volume()) * float(copies);
                ++evidence.perimeter_candidates;
            }
        }
    }

    evidence.requested = evidence.eligible_volume + 25.f;
    evidence.remaining = wiping.mark_wiping_extrusions(print, 0, 1, evidence.requested);

    auto collect_overrides = [&](const ExtrusionEntityCollection &collection, bool infill, const PrintRegion &region) {
        const auto *overrides = wiping.get_extruder_overrides(&collection, object,
                                                               int(tools.extruder(collection, region)), copies);
        if (overrides == nullptr)
            return;
        for (size_t copy = 0; copy < copies; ++copy) {
            if ((*overrides)[copy] != 1)
                continue;
            evidence.assigned_volume += float(collection.total_volume());
            if (infill)
                ++evidence.infill_copies;
            else
                ++evidence.perimeter_copies;
        }
    };

    for (const LayerRegion *layer_region : layer->regions()) {
        const PrintRegion &region = layer_region->region();
        for (const ExtrusionEntity *entity : layer_region->fills.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection != nullptr)
                collect_overrides(*collection, true, region);
        }
        for (const ExtrusionEntity *entity : layer_region->perimeters.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection != nullptr)
                collect_overrides(*collection, false, region);
        }
    }
    return evidence;
}

DynamicPrintConfig absent_original_fixture_config()
{
    return multifilament_config(4, {
        {"single_extruder_multi_material", true},
        {"purge_in_prime_tower", false},
        {"enable_prime_tower", false},
        {"flush_into_objects", false},
        {"flush_into_infill", true},
        {"flush_into_support", false},
        {"filament_soluble", "0,0,0,0"},
        {"filament_is_support", "0,0,0,0"},
        {"filament_minimal_purge_on_wipe_tower", "0,0,0,0"},
        {"outer_wall_filament_id", 3},
        {"inner_wall_filament_id", 3},
        {"sparse_infill_filament_id", 4},
        {"internal_solid_filament_id", 4},
        {"top_surface_filament_id", 4},
        {"bottom_surface_filament_id", 4},
        {"wall_loops", 1},
        {"top_shell_layers", 0},
        {"bottom_shell_layers", 0},
        {"sparse_infill_density", "20%"},
        {"is_infill_first", false},
        {"prime_volume", 80},
        {"prime_tower_width", 35},
        {"wipe_tower_x", 20},
        {"wipe_tower_y", 20},
        {"wipe_tower_type", "type2"},
        {"skirt_loops", 0},
        {"brim_type", "no_brim"},
        {"raft_layers", 0},
        {"layer_change_gcode", "G92 E0\n"},
        {"enable_arc_fitting", false},
    });
}

} // namespace

TEST_CASE("WipingExtrusions conserves a large purge budget across object copies",
          "[WipeTower][WipingExtrusions][WipingAssignmentBudget]")
{
    const AssignmentEvidence infill_only = run_large_budget_case(false, true);
    const AssignmentEvidence objects = run_large_budget_case(true, false);
    const AssignmentEvidence disabled = run_large_budget_case(false, false);

    REQUIRE(infill_only.infill_candidates > 0);
    REQUIRE(infill_only.perimeter_candidates == 0);
    CHECK(infill_only.infill_copies == infill_only.infill_candidates * 2);
    CHECK(infill_only.perimeter_copies == 0);
    CHECK_THAT(infill_only.assigned_volume + infill_only.remaining,
               Catch::Matchers::WithinAbs(infill_only.requested, 1e-3));

    REQUIRE(objects.infill_candidates > 0);
    REQUIRE(objects.perimeter_candidates > 0);
    CHECK(objects.infill_copies == objects.infill_candidates * 2);
    CHECK(objects.perimeter_copies == objects.perimeter_candidates * 2);
    CHECK_THAT(objects.assigned_volume + objects.remaining,
               Catch::Matchers::WithinAbs(objects.requested, 1e-3));

    CHECK(disabled.infill_candidates == 0);
    CHECK(disabled.perimeter_candidates == 0);
    CHECK(disabled.infill_copies == 0);
    CHECK(disabled.perimeter_copies == 0);
    CHECK_THAT(disabled.remaining, Catch::Matchers::WithinAbs(disabled.requested, 1e-3));
}

TEST_CASE("Unclaimed sparse infill with an absent source filament receives the last printable override",
          "[WipeTower][WipingExtrusions][WipingAssignmentFallback]")
{
    const DynamicPrintConfig config = absent_original_fixture_config();
    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{make_cube(10., 10., 1.2)}, print, model, config, nullptr, true, 2);
    REQUIRE_FALSE(print.objects().empty());
    print.process();
    REQUIRE(print.objects().front()->layer_count() > 0);

    const PrintObject *object = print.objects().front();
    const Layer *layer = object->get_layer(0);
    REQUIRE(layer != nullptr);
    REQUIRE(object->instances().size() == 2);

    LayerTools tools(layer->print_z);
    tools.extruders = {0, 1, 2};
    WipingExtrusions &wiping = tools.wiping_extrusions();
    size_t eligible_fills = 0;
    size_t overridden_copies = 0;

    for (const LayerRegion *layer_region : layer->regions()) {
        const PrintRegion &region = layer_region->region();
        CHECK_FALSE(region.config().is_infill_first);
        CHECK(tools.wall_extruder_id(region) == 2);
        CHECK(tools.sparse_infill_filament_id(region) == 3);
        CHECK_FALSE(tools.has_extruder(3));
        CHECK_FALSE(tools.is_extruder_order(2, 2));
        for (const ExtrusionEntity *entity : layer_region->fills.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection == nullptr || collection->role() != erInternalInfill)
                continue;
            if (wiping.is_overriddable_and_mark(*collection, print.config(), *object, region))
                ++eligible_fills;
        }
    }

    REQUIRE(eligible_fills > 0);
    wiping.ensure_perimeters_infills_order(print);

    for (const LayerRegion *layer_region : layer->regions()) {
        const PrintRegion &region = layer_region->region();
        for (const ExtrusionEntity *entity : layer_region->fills.entities) {
            const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(entity);
            if (collection == nullptr || collection->role() != erInternalInfill)
                continue;
            const auto *overrides = wiping.get_extruder_overrides(collection, object, 3, object->instances().size());
            CHECK(overrides != nullptr);
            if (overrides == nullptr)
                continue;
            for (size_t copy = 0; copy < object->instances().size(); ++copy) {
                CHECK((*overrides)[copy] == 2);
                if ((*overrides)[copy] == 2)
                    ++overridden_copies;
            }
        }
    }
    CHECK(overridden_copies == eligible_fills * object->instances().size());
}

} // namespace wiping_assignment_contracts

namespace wipe_settings_next_contracts {

namespace {

struct WrappingPipelineRun {
    bool has_tower = false;
    float depth = 0.f;
    bool invalid_motion = false;
    std::string tower_gcode;
    std::size_t positive_extrusions = 0;
    float min_y = std::numeric_limits<float>::infinity();
    float max_y = -std::numeric_limits<float>::infinity();
};

WrappingPipelineRun run_wrapping_pipeline(bool enabled)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    config.set_deserialize_strict({
        // The wrapping detection wall is generated by the Type1 implementation.
        {"wipe_tower_type", "type1"},
        {"enable_wrapping_detection", enabled},
        {"wrapping_detection_layers", 2},
        {"wrapping_exclude_area", "180x180,190x180,190x190,180x190"},
        {"wipe_tower_x", 50},
        {"wipe_tower_y", 50},
        {"printable_area", "0x0,200x0,200x200,0x200"},
        {"use_relative_e_distances", true},
        {"layer_change_gcode", "G92 E0\n"},
        {"wipe_tower_rotation_angle", 0},
        {"gcode_comments", true},
    });

    Print print;
    Model model;
    init_print({make_cube(6., 6., 2.)}, print, model, config);
    const auto validation = print.validate();
    INFO("wrapping=" << enabled << " validation: " << validation.string << " [" << validation.opt_key << "]");
    REQUIRE(validation.string.empty());

    WrappingPipelineRun result;
    result.has_tower = print.has_wipe_tower();
    const std::string output = gcode(print);
    result.tower_gcode = wipe_tower_regions(output);
    if (result.has_tower)
        result.depth = print.wipe_tower_data().depth;

    const std::string start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string end_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    GCodeReader reader;
    reader.apply_config(config);
    bool in_tower = false;
    reader.parse_buffer(output, [&result, &in_tower, &start_tag, &end_tag](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        if (raw.find(start_tag) != std::string::npos)
            in_tower = true;
        if (in_tower && line.extruding(self)) {
            const double x0 = self.x();
            const double y0 = self.y();
            const double x1 = line.new_X(self);
            const double y1 = line.new_Y(self);
            const double dx = line.dist_X(self);
            const double dy = line.dist_Y(self);
            const double de = line.dist_E(self);
            if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1) ||
                !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(de)) {
                result.invalid_motion = true;
            } else if (std::hypot(dx, dy) > EPSILON) {
                ++result.positive_extrusions;
                result.min_y = std::min(result.min_y, float(std::min(y0, y1)));
                result.max_y = std::max(result.max_y, float(std::max(y0, y1)));
            }
        }
        if (raw.find(end_tag) != std::string::npos)
            in_tower = false;
    });
    return result;
}

static std::optional<ExtrusionRole> output_role(std::string_view raw)
{
    if (!wipe_tower_pipeline_contracts::is_any_role_line(raw))
        return std::nullopt;
    const std::size_t colon = raw.find(':');
    if (colon == std::string_view::npos)
        return std::nullopt;
    std::string_view role = raw.substr(colon + 1);
    while (!role.empty() && role.front() == ' ')
        role.remove_prefix(1);
    while (!role.empty() && (role.back() == ' ' || role.back() == '\r'))
        role.remove_suffix(1);
    return ExtrusionEntity::string_to_role(role);
}

static bool is_object_role(ExtrusionRole role)
{
    switch (role) {
    case erPerimeter:
    case erExternalPerimeter:
    case erOverhangPerimeter:
    case erInternalInfill:
    case erSolidInfill:
    case erTopSolidInfill:
    case erBottomSurface:
    case erIroning:
    case erBridgeInfill:
    case erInternalBridgeInfill:
    case erGapFill:
        return true;
    default:
        return false;
    }
}

struct PrimingPipelineRun {
    std::string gcode;
    std::size_t priming_positive_extrusions = 0;
    std::size_t object_positive_extrusions = 0;
    double object_xy_path = 0.;
    double object_filament = 0.;
    bool invalid_motion = false;
};

PrimingPipelineRun run_semm_priming(bool enabled)
{
    const DynamicPrintConfig config = multifilament_config(2, {
        {"nozzle_diameter",                        "0.4,0.4"},
        {"printer_extruder_id",                    "1,2"},
        {"printer_extruder_variant",               "Direct Drive Standard,Direct Drive Standard"},
        {"extruder_printable_height",              "0,0"},
        {"single_extruder_multi_material",         false},
        {"single_extruder_multi_material_priming", enabled},
        {"wipe_tower_type",                        "type2"},
        {"enable_prime_tower",                     true},
        {"purge_in_prime_tower",                   false},
        {"prime_tower_width",                      35},
        {"wipe_tower_x",                           50},
        {"wipe_tower_y",                           50},
        {"preheat_time",                           0},
        {"nozzle_temperature_initial_layer",       "215,215"},
        {"nozzle_temperature",                     "240,240"},
        {"wait_for_temp_on_wipe_tower",            true},
        {"skirt_loops",                            0},
        {"brim_type",                              "no_brim"},
        {"raft_layers",                            0},
        {"layer_change_gcode",                     "G92 E0\n"},
        {"use_relative_e_distances",               true},
        {"gcode_comments",                          true},
    });
    PrimingPipelineRun result;
    result.gcode = slice_with_object_overrides(
        {make_cube(6., 6., 2.), make_cube(6., 6., 2.)}, config,
        {{{"extruder", 1}}, {{"extruder", 2}}});

    bool in_priming = false;
    bool in_tower = false;
    ExtrusionRole active_role = erNone;
    const std::string tower_start = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string tower_end = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    GCodeReader reader;
    reader.apply_config(config);
    reader.parse_buffer(result.gcode, [&result, &in_priming, &in_tower, &active_role, &tower_start, &tower_end](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        const std::string_view raw_view(raw);
        if (const auto role = output_role(raw_view))
            active_role = *role;
        if (raw.find("; CP PRIMING START") != std::string::npos)
            in_priming = true;
        if (raw.find(tower_start) != std::string::npos)
            in_tower = true;
        if (line.extruding(self)) {
            const double x0 = self.x();
            const double y0 = self.y();
            const double x1 = line.new_X(self);
            const double y1 = line.new_Y(self);
            const double dx = line.dist_X(self);
            const double dy = line.dist_Y(self);
            const double de = line.dist_E(self);
            if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1) ||
                !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(de)) {
                result.invalid_motion = true;
            } else if (std::hypot(dx, dy) > EPSILON) {
                const bool tower_line = in_tower || active_role == erWipeTower;
                if (in_priming)
                    ++result.priming_positive_extrusions;
                else if (!tower_line && is_object_role(active_role)) {
                    ++result.object_positive_extrusions;
                    result.object_xy_path += std::hypot(dx, dy);
                    result.object_filament += de;
                }
            }
        }
        if (raw.find("; CP PRIMING END") != std::string::npos)
            in_priming = false;
        if (raw.find(tower_end) != std::string::npos)
            in_tower = false;
    });
    return result;
}

} // namespace

TEST_CASE("Wrapping detection creates a one-filament tower and emits its wall", "[WipeTower][WipeTowerSettings][WipeTowerWrappingSettings]")
{
    const WrappingPipelineRun disabled = run_wrapping_pipeline(false);
    const WrappingPipelineRun enabled = run_wrapping_pipeline(true);

    CHECK_FALSE(disabled.has_tower);
    CHECK(disabled.tower_gcode.empty());
    CHECK(disabled.positive_extrusions == 0);
    CHECK_FALSE(disabled.invalid_motion);

    REQUIRE(enabled.has_tower);
    CHECK(enabled.depth > 0.f);
    REQUIRE_FALSE(enabled.tower_gcode.empty());
    CHECK(enabled.positive_extrusions > 0);
    CHECK_FALSE(enabled.invalid_motion);
    // Wrapping reserves a 10 mm deep detection wall;
    // the getter is checked separately so this geometry oracle is not derived only from it.
    constexpr float expected_wrapping_depth = 10.f;
    CHECK_THAT(WipeTower::get_wrapping_detection_depth(), Catch::Matchers::WithinAbs(expected_wrapping_depth, 1e-6));
    CHECK(enabled.max_y - enabled.min_y >= expected_wrapping_depth - 0.1f);
}

TEST_CASE("SEMM priming setting gates Type2 priming output without changing object deposition", "[WipeTower][WipeTowerSettings][WipeTowerSEMMPriming]")
{
    const PrimingPipelineRun disabled = run_semm_priming(false);
    const PrimingPipelineRun enabled = run_semm_priming(true);

    REQUIRE_FALSE(disabled.gcode.empty());
    REQUIRE_FALSE(enabled.gcode.empty());
    CHECK(disabled.gcode.find("; CP PRIMING START") == std::string::npos);
    CHECK(disabled.gcode.find("; CP PRIMING END") == std::string::npos);
    CHECK(disabled.priming_positive_extrusions == 0);
    CHECK_FALSE(disabled.invalid_motion);
    REQUIRE(disabled.object_positive_extrusions > 0);

    REQUIRE(enabled.gcode.find("; CP PRIMING START") != std::string::npos);
    REQUIRE(enabled.gcode.find("; CP PRIMING END") != std::string::npos);
    CHECK(enabled.priming_positive_extrusions > 0);
    CHECK_FALSE(enabled.invalid_motion);
    REQUIRE(enabled.object_positive_extrusions > 0);
    CHECK(enabled.object_positive_extrusions == disabled.object_positive_extrusions);
    CHECK_THAT(enabled.object_xy_path, Catch::Matchers::WithinRel(disabled.object_xy_path, 1e-6));
    CHECK_THAT(enabled.object_filament, Catch::Matchers::WithinRel(disabled.object_filament, 1e-6));
}

} // namespace wipe_settings_next_contracts


namespace wiping_export_contracts {
namespace {

struct CopyDeposition {
    double wall_length = 0.;
    double infill_length = 0.;
    double filament = 0.;
};

struct WipingExport {
    std::array<CopyDeposition, 4> copies;
    size_t overridden_layers = 0;
};

WipingExport export_wiping_copies(bool objects, bool infill)
{
    DynamicPrintConfig config = multifilament_config(2, {
        {"single_extruder_multi_material", true},
        {"single_extruder_multi_material_priming", false},
        {"purge_in_prime_tower", true}, {"enable_prime_tower", true},
        {"wipe_tower_type", "type2"}, {"wipe_tower_x", 100.}, {"wipe_tower_y", 100.},
        {"prime_tower_width", 20.}, {"prime_volume", 20.},
        {"flush_volumes_matrix", "0,80,80,0"}, {"flush_multiplier", 1.},
        {"filament_minimal_purge_on_wipe_tower", "0,0"},
        {"filament_soluble", "0,0"}, {"filament_is_support", "0,0"},
        {"filament_flow_ratio", "1,1"}, {"retraction_length", 0.},
        {"flush_into_objects", false}, {"flush_into_infill", false}, {"flush_into_support", false},
        {"outer_wall_filament_id", 1}, {"inner_wall_filament_id", 1},
        {"sparse_infill_filament_id", 2}, {"internal_solid_filament_id", 2},
        {"top_surface_filament_id", 2}, {"bottom_surface_filament_id", 2},
        {"layer_height", 0.2}, {"initial_layer_print_height", 0.2},
        {"wall_loops", 1}, {"top_shell_layers", 0}, {"bottom_shell_layers", 0},
        {"sparse_infill_density", "30%"}, {"sparse_infill_pattern", "rectilinear"},
        {"is_infill_first", false}, {"wall_generator", "classic"},
        {"seam_position", "back"}, {"seam_gap", "0%"},
        {"enable_support", false}, {"skirt_loops", 0}, {"brim_type", "no_brim"},
        {"enable_arc_fitting", false}, {"spiral_mode", false},
        {"gcode_flavor", "marlin"}, {"use_relative_e_distances", true},
        {"change_filament_gcode", "T[next_extruder]\n"},
        {"machine_start_gcode", "G90\nM83\nG92 E0\n"},
        {"layer_change_gcode", "G92 E0\n"},
    });
    // The second object retains both assigned filaments. It prevents the
    // dedicated wiping object from eliminating a tool as a don't-care color.
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {{"flush_into_objects", objects}, {"flush_into_infill", infill}},
        {{"flush_into_objects", false}, {"flush_into_infill", false}},
    };
    Print print;
    Model model;
    init_print(std::vector<TriangleMesh>{make_cube(8., 8., 0.8), make_cube(6., 6., 0.8)},
               print, model, config, &overrides, false, 2);
    std::array<BoundingBoxf3, 4> boxes;
    REQUIRE(model.objects.size() == 2);
    for (size_t object = 0; object < 2; ++object) {
        REQUIRE(model.objects[object]->instances.size() == 2);
        for (size_t copy = 0; copy < 2; ++copy) {
            model.objects[object]->instances[copy]->set_offset(Vec3d(20. + 25. * copy, 20. + 25. * object, 0.));
            boxes[object * 2 + copy] = model.objects[object]->instance_bounding_box(copy);
        }
    }
    print.apply(model, config);
    const auto validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    const std::string output = gcode(print);
    WipingExport result;
    for (const LayerTools &layer : print.wipe_tower_data().tool_ordering) {
        // This public accessor lacks a const overload; the observed predicate
        // does not modify the tool plan or create overrides.
        if (const_cast<LayerTools &>(layer).wiping_extrusions().is_anything_overridden())
            ++result.overridden_layers;
    }

    GCodeReader reader;
    reader.apply_config(config);
    std::string role;
    int current_tool = -1;
    reader.parse_buffer(output, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string &raw = line.raw();
        if (line.cmd() == "T0") current_tool = 0;
        if (line.cmd() == "T1") current_tool = 1;
        for (const std::string &prefix : {std::string(";TYPE:"), std::string("; FEATURE:")}) {
            if (raw.compare(0, prefix.size(), prefix) == 0) {
                role = raw.substr(prefix.size());
                const size_t first = role.find_first_not_of(" \t");
                role = first == std::string::npos ? std::string() : role.substr(first);
                const size_t last = role.find_last_not_of(" \t\r");
                if (last != std::string::npos)
                    role.resize(last + 1);
            }
        }
        if (!line.cmd_is("G1") || !line.extruding(self) || line.dist_XY(self) <= 0.)
            return;
        REQUIRE(std::isfinite(line.new_X(self)));
        REQUIRE(std::isfinite(line.new_Y(self)));
        REQUIRE(std::isfinite(line.dist_E(self)));
        size_t matched = 0;
        for (size_t i = 0; i < boxes.size(); ++i) {
            const auto inside = [&](double x, double y) {
                return x >= boxes[i].min.x() - 0.02 && x <= boxes[i].max.x() + 0.02 &&
                       y >= boxes[i].min.y() - 0.02 && y <= boxes[i].max.y() + 0.02;
            };
            if (!inside(self.x(), self.y()) || !inside(line.new_X(self), line.new_Y(self)))
                continue;
            ++matched;
            REQUIRE(current_tool >= 0);
            REQUIRE(current_tool <= 1);
            CHECK(line.new_Z(self) >= 0.2 - 1e-4);
            CHECK(line.new_Z(self) <= 0.8 + 1e-4);
            INFO("copy=" << i << " role=" << role << " line=" << raw);
            if (role == "Outer wall" || role == "Inner wall") {
                if (i >= 2) CHECK(current_tool == 0);
                result.copies[i].wall_length += line.dist_XY(self);
            }
            else {
                REQUIRE(role == "Sparse infill");
                if (i >= 2) CHECK(current_tool == 1);
                result.copies[i].infill_length += line.dist_XY(self);
            }
            result.copies[i].filament += line.dist_E(self);
        }
        CHECK(matched <= 1);
        // Every object-role deposition must belong to one of the four copies;
        // tower deposition is physically separate at (100,100).
        if (role == "Outer wall" || role == "Inner wall" || role == "Sparse infill")
            CHECK(matched == 1);
    });
    return result;
}

} // namespace

TEST_CASE("Object and infill purging preserve every exported copy's deposited material",
          "[WipeTower][WipingExportCopies]")
{
    const bool into_objects = GENERATE(false, true);
    CAPTURE(into_objects);
    const WipingExport baseline = export_wiping_copies(false, false);
    const WipingExport wiping = export_wiping_copies(into_objects, !into_objects);
    CHECK(baseline.overridden_layers == 0);
    REQUIRE(wiping.overridden_layers > 0);
    for (size_t copy = 0; copy < baseline.copies.size(); ++copy) {
        CAPTURE(copy);
        const CopyDeposition &before = baseline.copies[copy];
        const CopyDeposition &after = wiping.copies[copy];
        REQUIRE(before.wall_length > 0.);
        REQUIRE(before.infill_length > 0.);
        REQUIRE(before.filament > 0.);
        CHECK_THAT(after.wall_length, Catch::Matchers::WithinAbs(before.wall_length, 0.1));
        CHECK_THAT(after.infill_length, Catch::Matchers::WithinAbs(before.infill_length, 0.1));
        CHECK_THAT(after.filament, Catch::Matchers::WithinAbs(before.filament, 0.02));
    }
}

} // namespace wiping_export_contracts
namespace prime_tower_boolean_family_contracts {

namespace {

struct TowerXYMove {
    double x0 = 0.;
    double y0 = 0.;
    double x1 = 0.;
    double y1 = 0.;
    bool extruding = false;
};

struct ExportMotion {
    std::size_t tool_commands = 0;
    std::size_t tool_changes = 0;
    std::size_t tool_changes_over_tower = 0;
    std::size_t tower_extrusion_moves = 0;
    std::size_t tower_travel_moves = 0;
    std::size_t model_extrusion_moves = 0;
    std::size_t model_feature_extrusion_moves = 0;
    std::size_t support_extrusion_moves = 0;
    std::size_t toolchange_block_starts = 0;
    std::size_t toolchange_block_ends = 0;
    std::size_t malformed_toolchange_blocks = 0;
    double model_feature_e_length = 0.;
    double model_feature_xy_path = 0.;
    double tower_e_length = 0.;
    std::set<int> support_tools;
    std::vector<std::pair<double, double>> tool_change_positions;
    std::vector<std::vector<TowerXYMove>> tower_regions;
};

struct TowerToolchangeSpan {
    float print_z = 0.f;
    int initial_tool = -1;
    int new_tool = -1;
    float y_span = 0.f;
};

struct PublicPrintRun {
    std::string gcode;
    std::vector<TowerToolchangeSpan> tower_toolchange_spans;
};

DynamicPrintConfig two_head_tower_config(const char *type = "type1")
{
    return multifilament_config(2, {
        {"nozzle_diameter", "0.4,0.4"},
        {"printer_extruder_id", "1,2"},
        {"printer_extruder_variant", "Direct Drive Standard,Direct Drive Standard"},
        {"extruder_printable_height", "250,250"},
        {"single_extruder_multi_material", false},
        {"single_extruder_multi_material_priming", false},
        {"enable_prime_tower", true},
        {"prime_tower_width", 35},
        {"wipe_tower_x", 50},
        {"wipe_tower_y", 50},
        {"wipe_tower_type", type},
        {"prime_volume", 80},
        {"filament_multitool_ramming", "0,0"},
        {"enable_filament_ramming", false},
        {"flush_into_objects", false},
        {"flush_into_infill", false},
        {"flush_into_support", false},
        {"skirt_loops", 0},
        {"brim_type", "no_brim"},
        {"raft_layers", 0},
        {"layer_height", 0.2},
        {"initial_layer_print_height", 0.2},
        {"use_relative_e_distances", true},
        {"layer_change_gcode", "G92 E0\n"},
        {"gcode_comments", true},
        {"enable_arc_fitting", false},
        {"gcode_flavor", "marlin"},
    });
}

DynamicPrintConfig role_tower_config()
{
    DynamicPrintConfig config = two_head_tower_config("type1");
    config.set_deserialize_strict({
        // No brim loops: the measured XY envelope is the actual outer-wall boundary.
        {"prime_tower_brim_width", 0},
        // Keep the wall sides axis-aligned so boundary extrusion/travel measures the intended gap.
        {"wipe_tower_wall_type", "rectangle"},
        {"wipe_tower_rotation_angle", 0},
        {"sparse_infill_filament_id", 1},
        {"internal_solid_filament_id", 1},
        {"top_surface_filament_id", 1},
        {"bottom_surface_filament_id", 1},
        {"outer_wall_filament_id", 2},
        {"inner_wall_filament_id", 2},
    });
    return config;
}

PublicPrintRun run_public_print(const DynamicPrintConfig &config,
                                std::vector<TriangleMesh> meshes,
                                const std::vector<std::vector<ConfigBase::SetDeserializeItem>> &overrides = {},
                                bool arrange = true)
{
    Print print;
    Model model;
    init_print(std::move(meshes), print, model, config, &overrides, arrange);
    // Some logical-filament role assignments are not all counted by the first
    // apply; reapply once the Print regions are present, as the existing
    // slice_with_prime_tower helper does.
    print.apply(model, config);

    PublicPrintRun result;
    result.gcode = gcode(print);
    if (!print.has_wipe_tower())
        return result;

    for (const auto &layer : print.wipe_tower_data().tool_changes) {
        for (const WipeTower::ToolChangeResult &change : layer) {
            if (change.combined_away)
                continue;
            float min_y = std::numeric_limits<float>::infinity();
            float max_y = -std::numeric_limits<float>::infinity();
            for (std::size_t i = 1; i < change.extrusions.size(); ++i) {
                if (!(change.extrusions[i].width > 0.f))
                    continue;
                min_y = std::min({min_y, change.extrusions[i - 1].pos.y(), change.extrusions[i].pos.y()});
                max_y = std::max({max_y, change.extrusions[i - 1].pos.y(), change.extrusions[i].pos.y()});
            }
            if (std::isfinite(double(min_y)) && std::isfinite(double(max_y)) && max_y > min_y)
                result.tower_toolchange_spans.push_back({change.print_z, change.initial_tool, change.new_tool, max_y - min_y});
        }
    }
    return result;
}

ExportMotion inspect_export(const std::string &gcode, const DynamicPrintConfig &config)
{
    ExportMotion result;
    const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start, false);
    const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End, false);
    bool in_tower = false;
    bool in_toolchange_block = false;
    bool active_role_is_support = false;
    bool active_role_is_model = false;
    std::string active_role;
    int current_tool = -1;
    double tower_min_x = std::numeric_limits<double>::infinity();
    double tower_min_y = std::numeric_limits<double>::infinity();
    double tower_max_x = -std::numeric_limits<double>::infinity();
    double tower_max_y = -std::numeric_limits<double>::infinity();
    std::vector<TowerXYMove> region_moves;
    auto finish_tower_region = [&]() {
        if (in_tower) {
            result.tower_regions.push_back(std::move(region_moves));
            region_moves.clear();
        }
    };
    GCodeReader reader;
    reader.apply_config(config);
    reader.parse_buffer(gcode, [&result, &in_tower, &in_toolchange_block, &active_role_is_support,
                                &active_role_is_model, &active_role, &current_tool,
                                &tower_min_x, &tower_min_y, &tower_max_x, &tower_max_y,
                                &region_moves, &finish_tower_region, &start_tag, &end_tag](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string raw = line.raw();
        const std::string_view raw_view(raw);
        const std::string_view command = line.cmd();
        if (raw_view.find("; CP TOOLCHANGE START") != std::string_view::npos) {
            if (in_toolchange_block)
                ++result.malformed_toolchange_blocks;
            ++result.toolchange_block_starts;
            in_toolchange_block = true;
            active_role.clear();
            active_role_is_support = false;
            active_role_is_model = false;
        }
        if (raw_view.find(start_tag) != std::string_view::npos) {
            finish_tower_region();
            in_tower = true;
        }
        if (command.size() >= 2 && command.front() == 'T' && std::isdigit(static_cast<unsigned char>(command[1]))) {
            ++result.tool_commands;
            const int next_tool = std::stoi(std::string(command.substr(1)));
            if (current_tool >= 0 && next_tool != current_tool) {
                ++result.tool_changes;
                // The forced-travel setting changes the physical position at Tx. Checking that
                // position avoids attributing unrelated earlier travel/comments to this change.
                result.tool_change_positions.emplace_back(self.x(), self.y());
            }
            // Role comments can precede a tool change; never carry their role onto the new tool.
            active_role.clear();
            active_role_is_support = false;
            active_role_is_model = false;
            current_tool = next_tool;
        }
        if (raw_view.rfind(";TYPE:", 0) == 0) {
            active_role = raw.substr(6);
            std::string lowered_role = active_role;
            std::transform(lowered_role.begin(), lowered_role.end(), lowered_role.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            active_role_is_support = lowered_role.find("support") != std::string::npos;
            active_role_is_model = !active_role.empty() && !active_role_is_support &&
                lowered_role.find("prime tower") == std::string::npos &&
                lowered_role.find("wipe tower") == std::string::npos &&
                lowered_role.find("cooling") == std::string::npos &&
                lowered_role.find("custom") == std::string::npos &&
                lowered_role.find("skirt") == std::string::npos &&
                lowered_role.find("brim") == std::string::npos;
        } else if (raw_view.rfind("; FEATURE:", 0) == 0) {
            active_role = raw.substr(10);
            std::string lowered_role = active_role;
            std::transform(lowered_role.begin(), lowered_role.end(), lowered_role.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            active_role_is_support = lowered_role.find("support") != std::string::npos;
            active_role_is_model = !active_role.empty() && !active_role_is_support &&
                lowered_role.find("prime tower") == std::string::npos &&
                lowered_role.find("wipe tower") == std::string::npos &&
                lowered_role.find("cooling") == std::string::npos &&
                lowered_role.find("custom") == std::string::npos &&
                lowered_role.find("skirt") == std::string::npos &&
                lowered_role.find("brim") == std::string::npos;
        }

        const bool extruding = line.extruding(self);
        if (in_tower && line.cmd_is("G1") && (line.has_x() || line.has_y())) {
            const double x0 = self.x();
            const double y0 = self.y();
            const double x1 = line.new_X(self);
            const double y1 = line.new_Y(self);
            if (std::isfinite(x0) && std::isfinite(y0) && std::isfinite(x1) && std::isfinite(y1))
                region_moves.push_back({x0, y0, x1, y1, extruding});
            if (extruding) {
                ++result.tower_extrusion_moves;
                const double e_length = line.dist_E(self);
                if (std::isfinite(e_length) && e_length > 0.)
                    result.tower_e_length += e_length;
                if (std::isfinite(x0) && std::isfinite(y0) && std::isfinite(x1) && std::isfinite(y1)) {
                    tower_min_x = std::min({tower_min_x, x0, x1});
                    tower_min_y = std::min({tower_min_y, y0, y1});
                    tower_max_x = std::max({tower_max_x, x0, x1});
                    tower_max_y = std::max({tower_max_y, y0, y1});
                }
            } else {
                ++result.tower_travel_moves;
            }
        } else if (line.cmd_is("G1") && (line.has_x() || line.has_y()) && extruding) {
            ++result.model_extrusion_moves;
            const double x0 = self.x();
            const double y0 = self.y();
            const double x1 = line.new_X(self);
            const double y1 = line.new_Y(self);
            const double e_length = line.dist_E(self);
            const double xy_path = std::hypot(x1 - x0, y1 - y0);
            if (!in_toolchange_block && active_role_is_model &&
                std::isfinite(e_length) && e_length > 0. && std::isfinite(xy_path) && xy_path > 0.) {
                ++result.model_feature_extrusion_moves;
                result.model_feature_e_length += e_length;
                result.model_feature_xy_path += xy_path;
            }
            const std::string_view comment = line.comment();
            std::string lowered_comment(comment);
            std::transform(lowered_comment.begin(), lowered_comment.end(), lowered_comment.begin(), [](unsigned char ch) {
                return static_cast<char>(std::tolower(ch));
            });
            if (active_role_is_support || lowered_comment.find("support") != std::string::npos) {
                ++result.support_extrusion_moves;
                result.support_tools.insert(current_tool);
            }
        }
        if (raw_view.find(end_tag) != std::string_view::npos) {
            finish_tower_region();
            in_tower = false;
        }
        if (raw_view.find("; CP TOOLCHANGE END") != std::string_view::npos) {
            if (!in_toolchange_block)
                ++result.malformed_toolchange_blocks;
            ++result.toolchange_block_ends;
            in_toolchange_block = false;
            active_role.clear();
            active_role_is_support = false;
            active_role_is_model = false;
        }
    });
    if (in_tower)
        finish_tower_region();
    if (in_toolchange_block)
        ++result.malformed_toolchange_blocks;

    // Count actual tool changes whose Tx position is in the emitted tower's XY envelope.
    // The margin includes a corner entry point while excluding the separated model objects.
    const double tower_margin = 1.0;
    if (std::isfinite(tower_min_x) && std::isfinite(tower_min_y) &&
        std::isfinite(tower_max_x) && std::isfinite(tower_max_y)) {
        for (const auto &[x, y] : result.tool_change_positions)
            if (std::isfinite(x) && std::isfinite(y) &&
                x >= tower_min_x - tower_margin && x <= tower_max_x + tower_margin &&
                y >= tower_min_y - tower_margin && y <= tower_max_y + tower_margin)
                ++result.tool_changes_over_tower;

    }
    return result;
}

struct GapWallCoverage {
    std::size_t region_index = 0;
    double y_min = 0.;
    double y_max = 0.;
    double perimeter = 0.;
    double closed_edge_coverage = 0.;
    double open_edge_coverage = 0.;
    double closest_open_boundary_travel_arc = std::numeric_limits<double>::infinity();
    bool has_expected_open_boundary_travel = false;
};

struct GapWallComparison {
    std::vector<GapWallCoverage> complete_closed_wall_regions;
    bool has_expected_open_boundary_travel = false;
};

using WallInterval = std::pair<double, double>;

void append_clipped_interval(std::vector<WallInterval> &intervals, double a, double b,
                             double minimum, double maximum)
{
    const double low = std::max(minimum, std::min(a, b));
    const double high = std::min(maximum, std::max(a, b));
    if (high > low)
        intervals.emplace_back(low, high);
}

double unique_interval_length(std::vector<WallInterval> intervals, double tolerance)
{
    if (intervals.empty())
        return 0.;
    std::sort(intervals.begin(), intervals.end());
    double length = 0.;
    double low = intervals.front().first;
    double high = intervals.front().second;
    for (std::size_t i = 1; i < intervals.size(); ++i) {
        if (intervals[i].first <= high + tolerance) {
            high = std::max(high, intervals[i].second);
        } else {
            length += high - low;
            low = intervals[i].first;
            high = intervals[i].second;
        }
    }
    return length + high - low;
}

double unique_rectangle_edge_coverage(const std::vector<TowerXYMove> &moves,
                                      double x_min, double x_max, double y_min, double y_max,
                                      double tolerance)
{
    // bottom, top, left, right; merging intervals prevents retraced or repeated paths
    // from counting as extra wall coverage.
    std::array<std::vector<WallInterval>, 4> edges;
    for (const TowerXYMove &move : moves) {
        if (!move.extruding)
            continue;
        if (std::abs(move.y1 - move.y0) <= tolerance) {
            const double y = (move.y0 + move.y1) * 0.5;
            if (std::abs(y - y_min) <= tolerance)
                append_clipped_interval(edges[0], move.x0, move.x1, x_min, x_max);
            if (std::abs(y - y_max) <= tolerance)
                append_clipped_interval(edges[1], move.x0, move.x1, x_min, x_max);
        }
        if (std::abs(move.x1 - move.x0) <= tolerance) {
            const double x = (move.x0 + move.x1) * 0.5;
            if (std::abs(x - x_min) <= tolerance)
                append_clipped_interval(edges[2], move.y0, move.y1, y_min, y_max);
            if (std::abs(x - x_max) <= tolerance)
                append_clipped_interval(edges[3], move.y0, move.y1, y_min, y_max);
        }
    }
    double covered = 0.;
    for (const auto &edge : edges)
        covered += unique_interval_length(edge, tolerance);
    return covered;
}

std::optional<double> rectangle_perimeter_position(double x, double y,
                                                   double x_min, double x_max,
                                                   double y_min, double y_max,
                                                   double tolerance)
{
    const double width = x_max - x_min;
    const double height = y_max - y_min;
    const double perimeter = 2. * (width + height);
    double position = 0.;
    if (std::abs(y - y_min) <= tolerance && x >= x_min - tolerance && x <= x_max + tolerance)
        position = x - x_min;
    else if (std::abs(x - x_max) <= tolerance && y >= y_min - tolerance && y <= y_max + tolerance)
        position = width + y - y_min;
    else if (std::abs(y - y_max) <= tolerance && x >= x_min - tolerance && x <= x_max + tolerance)
        position = width + height + x_max - x;
    else if (std::abs(x - x_min) <= tolerance && y >= y_min - tolerance && y <= y_max + tolerance)
        position = 2. * width + height + y_max - y;
    else
        return std::nullopt;

    position = std::fmod(position, perimeter);
    if (position < 0.)
        position += perimeter;
    return position;
}

GapWallComparison compare_gap_wall_regions(const ExportMotion &closed, const ExportMotion &open,
                                           double wall_x, double wall_width, double expected_gap)
{
    constexpr double tolerance = 0.025;
    GapWallComparison comparison;
    const double wall_right = wall_x + wall_width;
    const std::size_t paired_region_count = std::min(closed.tower_regions.size(), open.tower_regions.size());

    for (std::size_t region_index = 0; region_index < paired_region_count; ++region_index) {
        std::vector<double> full_span_y;
        for (const TowerXYMove &move : closed.tower_regions[region_index]) {
            const double move_left = std::min(move.x0, move.x1);
            const double move_right = std::max(move.x0, move.x1);
            if (move.extruding && std::abs(move.y1 - move.y0) <= tolerance &&
                std::abs((move_right - move_left) - wall_width) <= tolerance &&
                std::abs(move_left - wall_x) <= tolerance && std::abs(move_right - wall_right) <= tolerance)
                full_span_y.push_back((move.y0 + move.y1) * 0.5);
        }
        std::sort(full_span_y.begin(), full_span_y.end());
        std::vector<double> unique_span_y;
        for (double y : full_span_y)
            if (unique_span_y.empty() || std::abs(y - unique_span_y.back()) > tolerance)
                unique_span_y.push_back(y);
        if (unique_span_y.size() != 2 || unique_span_y[1] <= unique_span_y[0] + tolerance)
            continue;

        GapWallCoverage row;
        row.region_index = region_index;
        row.y_min = unique_span_y.front();
        row.y_max = unique_span_y.back();
        row.perimeter = 2. * (wall_width + row.y_max - row.y_min);
        row.closed_edge_coverage = unique_rectangle_edge_coverage(
            closed.tower_regions[region_index], wall_x, wall_right, row.y_min, row.y_max, tolerance);
        row.open_edge_coverage = unique_rectangle_edge_coverage(
            open.tower_regions[region_index], wall_x, wall_right, row.y_min, row.y_max, tolerance);

        for (const TowerXYMove &move : open.tower_regions[region_index]) {
            if (move.extruding || std::hypot(move.x1 - move.x0, move.y1 - move.y0) <= tolerance)
                continue;
            const auto start = rectangle_perimeter_position(move.x0, move.y0, wall_x, wall_right,
                                                            row.y_min, row.y_max, tolerance);
            const auto end = rectangle_perimeter_position(move.x1, move.y1, wall_x, wall_right,
                                                          row.y_min, row.y_max, tolerance);
            if (!start || !end)
                continue;
            const double direct_arc = std::abs(*start - *end);
            const double shortest_arc = std::min(direct_arc, row.perimeter - direct_arc);
            row.closest_open_boundary_travel_arc = std::min(row.closest_open_boundary_travel_arc, shortest_arc);
            if (std::abs(shortest_arc - expected_gap) <= tolerance) {
                row.has_expected_open_boundary_travel = true;
                comparison.has_expected_open_boundary_travel = true;
            }
        }
        comparison.complete_closed_wall_regions.push_back(row);
    }
    return comparison;
}

TriangleMesh support_capital_fixture()
{
    TriangleMesh model = make_cube(40., 40., 1.);
    TriangleMesh stem = make_cube(8., 8., 3.);
    stem.translate(Vec3f(16.f, 16.f, 0.f));
    TriangleMesh cap = make_cube(40., 40., 1.);
    cap.translate(Vec3f(0.f, 0.f, 3.f));
    model.merge(stem);
    model.merge(cap);
    return model;
}

} // namespace

TEST_CASE("Prime tower master switch gates public two-tool tower output",
          "[WipeTower][PrimeTowerBooleanPipeline][EnablePrimeTower][SettingsVariance]")
{
    const std::vector<TriangleMesh> meshes{make_cube(10., 10., 2.), [] {
        TriangleMesh mesh = make_cube(10., 10., 2.);
        mesh.translate(Vec3f(30.f, 0.f, 0.f));
        return mesh;
    }()};
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides{
        {{"extruder", 1}}, {{"extruder", 2}}
    };
    DynamicPrintConfig off_config = two_head_tower_config("type1");
    off_config.set_deserialize_strict({{"enable_prime_tower", false}});
    const DynamicPrintConfig on_config = two_head_tower_config("type1");

    const PublicPrintRun off = run_public_print(off_config, meshes, overrides, false);
    const PublicPrintRun on = run_public_print(on_config, meshes, overrides, false);
    const ExportMotion off_motion = inspect_export(off.gcode, off_config);
    const ExportMotion on_motion = inspect_export(on.gcode, on_config);

    CHECK(wipe_tower_regions(off.gcode).empty());
    REQUIRE_FALSE(wipe_tower_regions(on.gcode).empty());
    CHECK(off_motion.model_extrusion_moves > 0);
    CHECK(on_motion.model_extrusion_moves > 0);
    CHECK(on_motion.tower_extrusion_moves > 0);
    CHECK(on_motion.tool_commands > 0);
}

TEST_CASE("Type1 framework preserves a large first purge depth in public later layers",
          "[WipeTower][PrimeTowerBooleanPipeline][PrimeTowerFramework][SettingsVariance]")
{
    auto framework_run = [](bool framework) {
        DynamicPrintConfig config = two_head_tower_config("type1");
        config.set_deserialize_strict({
            {"prime_tower_enable_framework", framework},
            // Exclude the brim chamfer: it deliberately shrinks on later layers.
            {"prime_tower_brim_width", 0},
            {"wipe_tower_wall_type", "rectangle"},
            {"prime_tower_skip_points", false},
            {"prime_tower_flat_ironing", false},
            {"prime_tower_infill_gap", 150},
            {"wipe_tower_extra_flow", 100},
            {"wipe_tower_extra_spacing", 100},
            {"filament_adhesiveness_category", "0,0"},
            {"toolchange_ordering", "cyclic"},
            {"toolchange_cyclic_order", "1,2"},
            {"toolchange_cyclic_first_layer", true},
            // The first 0 -> 1 change is large; later 1 -> 0 changes need much less purge.
            {"flush_volumes_matrix", "0,160,20,0"},
            {"filament_prime_volume", "20,160"},
        });
        TriangleMesh tall = make_cube(20., 20., 0.6);
        TriangleMesh first_layer_only = make_cube(10., 10., 0.2);
        first_layer_only.translate(Vec3f(30.f, 0.f, 0.f));
        return run_public_print(config, {std::move(tall), std::move(first_layer_only)},
                                {{{"extruder", 1}}, {{"extruder", 2}}}, false);
    };
    const PublicPrintRun disabled = framework_run(false);
    const PublicPrintRun enabled = framework_run(true);
    auto first_large_change = [](const PublicPrintRun &run) {
        return std::find_if(run.tower_toolchange_spans.begin(), run.tower_toolchange_spans.end(),
                            [](const TowerToolchangeSpan &span) {
                                return span.initial_tool == 0 && span.new_tool == 1;
                            });
    };
    const auto disabled_first = first_large_change(disabled);
    const auto enabled_first = first_large_change(enabled);
    REQUIRE(disabled_first != disabled.tower_toolchange_spans.end());
    REQUIRE(enabled_first != enabled.tower_toolchange_spans.end());
    auto later_small_change = [](const PublicPrintRun &run, const TowerToolchangeSpan &first) {
        return std::find_if(run.tower_toolchange_spans.begin(), run.tower_toolchange_spans.end(),
                            [&first](const TowerToolchangeSpan &span) {
                                return span.initial_tool == 1 && span.new_tool == 0 && span.print_z > first.print_z;
                            });
    };
    const auto disabled_later = later_small_change(disabled, *disabled_first);
    const auto enabled_later = later_small_change(enabled, *enabled_first);
    REQUIRE(disabled_later != disabled.tower_toolchange_spans.end());
    REQUIRE(enabled_later != enabled.tower_toolchange_spans.end());
    CAPTURE(enabled_first->y_span, disabled_first->y_span, enabled_later->y_span, disabled_later->y_span);
    CHECK_THAT(enabled_later->print_z, Catch::Matchers::WithinAbs(disabled_later->print_z, 1e-5f));
    CHECK(enabled_later->y_span > disabled_later->y_span + 0.5f);
    CHECK_THAT(enabled_later->y_span, Catch::Matchers::WithinAbs(enabled_first->y_span, 0.5f));
}

TEST_CASE("Type1 tower gap and ironing flags change emitted public tower motion",
          "[WipeTower][PrimeTowerBooleanPipeline][PrimeTowerFlatIroning][WipeTowerGapWall][SettingsVariance]")
{
    DynamicPrintConfig closed_config = role_tower_config();
    closed_config.set_deserialize_strict({{"prime_tower_skip_points", false}, {"prime_tower_flat_ironing", false}});
    DynamicPrintConfig open_config = role_tower_config();
    open_config.set_deserialize_strict({{"prime_tower_skip_points", true}, {"prime_tower_flat_ironing", false}});
    DynamicPrintConfig ironing_config = role_tower_config();
    ironing_config.set_deserialize_strict({
        {"prime_tower_skip_points", true},
        {"prime_tower_flat_ironing", true},
        {"filament_tower_ironing_area", "16,16"},
    });
    const auto export_role_config = [](const DynamicPrintConfig &config) {
        return run_public_print(config, {make_cube(10., 10., 2.)});
    };
    const PublicPrintRun closed = export_role_config(closed_config);
    const PublicPrintRun open = export_role_config(open_config);
    const PublicPrintRun ironing = export_role_config(ironing_config);
    const ExportMotion closed_motion = inspect_export(closed.gcode, closed_config);
    const ExportMotion open_motion = inspect_export(open.gcode, open_config);
    const ExportMotion ironing_motion = inspect_export(ironing.gcode, ironing_config);

    REQUIRE(closed_motion.tower_extrusion_moves > 0);
    REQUIRE(open_motion.tower_extrusion_moves > 0);
    // generate_support_wall_new removes 2 * (2.5 * perimeter width) at each skip point.
    // With this fixture's 0.4 mm nozzle, perimeter width is 1.25 * 0.4 = 0.5 mm.
    constexpr double expected_missing_wall_segment = 5. * 1.25 * 0.4;
    constexpr double wall_tolerance = 0.025;
    REQUIRE_THAT(closed_config.opt_float("wipe_tower_rotation_angle"), Catch::Matchers::WithinAbs(0., 1e-6));
    const GapWallComparison gap_wall = compare_gap_wall_regions(
        closed_motion, open_motion, closed_config.opt_float("wipe_tower_x", 0),
        closed_config.opt_float("prime_tower_width"), expected_missing_wall_segment);
    REQUIRE(closed_motion.tower_regions.size() == open_motion.tower_regions.size());
    // The 2 mm fixture emits one full wall on each 0.2 mm layer.
    const auto expected_wall_layers = static_cast<std::size_t>(std::lround(2. / closed_config.opt_float("layer_height")));
    REQUIRE(gap_wall.complete_closed_wall_regions.size() == expected_wall_layers);
    for (const GapWallCoverage &region : gap_wall.complete_closed_wall_regions) {
        CAPTURE(region.region_index, region.y_min, region.y_max, region.perimeter,
                region.closed_edge_coverage, region.open_edge_coverage,
                region.closest_open_boundary_travel_arc, expected_missing_wall_segment);
        CHECK_THAT(region.closed_edge_coverage, Catch::Matchers::WithinAbs(region.perimeter, wall_tolerance));
        CHECK_THAT(region.open_edge_coverage,
                   Catch::Matchers::WithinAbs(region.perimeter - expected_missing_wall_segment, wall_tolerance));
    }
    CHECK(gap_wall.has_expected_open_boundary_travel);
    CHECK(open_motion.tool_commands == closed_motion.tool_commands);
    CHECK(ironing_motion.tower_travel_moves > open_motion.tower_travel_moves);
    CHECK(ironing_motion.tower_extrusion_moves == open_motion.tower_extrusion_moves);
}

TEST_CASE("Zero tower ironing area removes the public ironing travel",
          "[WipeTower][PrimeTowerFlatIroning][SettingsBoundary][WipeTowerTransitionBoundaries]")
{
    const auto run = [](const char *ironing_area, bool flat_ironing_enabled) {
        DynamicPrintConfig config = role_tower_config();
        config.set_deserialize_strict({
            {"prime_tower_skip_points", true},
            {"prime_tower_flat_ironing", flat_ironing_enabled},
            {"filament_tower_ironing_area", ironing_area},
        });
        const PublicPrintRun exported = run_public_print(config, {make_cube(10., 10., 2.)});
        return inspect_export(exported.gcode, config);
    };

    const ExportMotion zero = run("0,0", true);
    const ExportMotion positive = run("16,16", true);
    const ExportMotion disabled = run("16,16", false);
    REQUIRE(zero.tower_extrusion_moves > 0);
    REQUIRE(positive.tower_extrusion_moves > 0);
    REQUIRE(disabled.tower_extrusion_moves > 0);
    const auto tower_travel_path = [](const ExportMotion &motion) {
        double path = 0.;
        for (const std::vector<TowerXYMove> &region : motion.tower_regions)
            for (const TowerXYMove &move : region)
                if (!move.extruding)
                    path += std::hypot(move.x1 - move.x0, move.y1 - move.y0);
        return path;
    };
    CHECK(positive.tower_travel_moves > zero.tower_travel_moves);
    CHECK(tower_travel_path(positive) > tower_travel_path(zero));
    CHECK(zero.tower_travel_moves >= disabled.tower_travel_moves);
    CHECK_THAT(tower_travel_path(zero), Catch::Matchers::WithinAbs(tower_travel_path(disabled), 1e-3));
    CHECK(positive.tower_extrusion_moves == disabled.tower_extrusion_moves);
    CHECK(zero.tower_extrusion_moves == disabled.tower_extrusion_moves);
    CHECK(positive.model_extrusion_moves == disabled.model_extrusion_moves);
    CHECK(zero.model_extrusion_moves == disabled.model_extrusion_moves);
}

TEST_CASE("Flushing into support routes emitted paths and reduces tower filament",
          "[WipeTower][PrimeTowerBooleanPipeline][FlushIntoSupport][SettingsVariance]")
{
    auto support_run = [](bool semm, bool flush_into_support) {
        // The multihead rows are an intentional inactive control: Type2 does
        // not call mark_wiping_extrusions while SEMM is disabled. The active
        // rows reuse the public multifilament_config fixture used by other
        // SEMM pipeline tests (two logical filaments, one physical nozzle).
        DynamicPrintConfig config = semm
            ? multifilament_config(2, {
                {"single_extruder_multi_material", true},
                {"single_extruder_multi_material_priming", false},
                {"purge_in_prime_tower", true},
                {"enable_prime_tower", true},
                {"wipe_tower_type", "type2"},
                {"prime_tower_width", 35},
                {"wipe_tower_x", 50},
                {"wipe_tower_y", 50},
            })
            : two_head_tower_config("type2");
        config.set_deserialize_strict({
            {"single_extruder_multi_material", semm},
            {"single_extruder_multi_material_priming", false},
            {"purge_in_prime_tower", true},
            {"enable_prime_tower", true},
            {"wipe_tower_type", "type2"},
            {"skirt_loops", 0},
            {"brim_type", "no_brim"},
            {"raft_layers", 0},
            {"layer_height", 0.2},
            {"initial_layer_print_height", 0.2},
            {"enable_arc_fitting", false},
            {"enable_support", true},
            {"support_on_build_plate_only", false},
            {"support_filament", 0},
            {"support_interface_filament", 0},
            {"flush_into_support", flush_into_support},
            {"flush_into_objects", false},
            {"flush_into_infill", false},
            {"filament_soluble", "0,0"},
            {"filament_is_support", "0,0"},
            {"flush_volumes_matrix", "0,160,20,0"},
            {"flush_multiplier", 1.0},
            {"filament_minimal_purge_on_wipe_tower", "20,20"},
            {"change_filament_gcode", "T[next_extruder]\n"},
            {"toolchange_ordering", "cyclic"},
            {"toolchange_cyclic_order", "1,2"},
            {"toolchange_cyclic_first_layer", true},
            {"prime_volume", 80},
            {"use_relative_e_distances", true},
            {"layer_change_gcode", "G92 E0\n"},
            {"gcode_comments", true},
            {"gcode_flavor", "marlin"},
        });
        TriangleMesh support = support_capital_fixture();
        TriangleMesh second = make_cube(10., 10., 4.);
        second.translate(Vec3f(60.f, 0.f, 0.f));
        const PublicPrintRun run = run_public_print(
            config, {std::move(support), std::move(second)},
            {{{"extruder", 1}}, {{"extruder", 2}}}, false);
        return inspect_export(run.gcode, config);
    };

    const ExportMotion multihead_off = support_run(false, false);
    const ExportMotion multihead_on = support_run(false, true);
    REQUIRE(multihead_off.support_extrusion_moves > 0);
    REQUIRE(multihead_on.support_extrusion_moves > 0);
    REQUIRE(multihead_off.tower_extrusion_moves > 0);
    REQUIRE(multihead_off.tower_e_length > 0.);
    CHECK(multihead_off.support_tools == std::set<int>{0});
    CHECK(multihead_on.support_tools == multihead_off.support_tools);
    CHECK_THAT(multihead_on.tower_e_length, Catch::Matchers::WithinAbs(multihead_off.tower_e_length, 1e-5));

    const ExportMotion semm_off = support_run(true, false);
    const ExportMotion semm_on = support_run(true, true);
    REQUIRE(semm_off.support_extrusion_moves > 0);
    REQUIRE(semm_on.support_extrusion_moves > 0);
    REQUIRE(semm_off.tower_extrusion_moves > 0);
    REQUIRE(semm_off.tower_e_length > 0.);
    CHECK(semm_off.support_tools == std::set<int>{0});
    CHECK(semm_on.support_tools.count(1) > semm_off.support_tools.count(1));
    CHECK(semm_off.tower_e_length > semm_on.tower_e_length + 0.25);
}

TEST_CASE("Type2 tool-change-on-tower forces travel before public multihead tool changes",
          "[WipeTower][PrimeTowerBooleanPipeline][SettingsVariance]")
{
    auto run = [](bool force_travel) {
        DynamicPrintConfig config = two_head_tower_config("type2");
        config.set_deserialize_strict({{"tool_change_on_wipe_tower", force_travel}});
        TriangleMesh first = make_cube(20., 20., 2.);
        TriangleMesh second = make_cube(20., 20., 2.);
        second.translate(Vec3f(50.f, 0.f, 0.f));
        const PublicPrintRun result = run_public_print(
            config, {std::move(first), std::move(second)},
            {{{"extruder", 1}}, {{"extruder", 2}}}, false);
        return inspect_export(result.gcode, config);
    };
    const ExportMotion off = run(false);
    const ExportMotion on = run(true);
    REQUIRE(off.tool_changes > 0);
    REQUIRE(on.tool_changes == off.tool_changes);
    CHECK(on.tool_changes_over_tower > off.tool_changes_over_tower);
    CHECK(on.tool_changes_over_tower > 0);
}

} // namespace prime_tower_boolean_family_contracts

namespace prime_tower_boolean_family_contracts {
using namespace Slic3r;
using namespace Slic3r::Test;
using namespace multimaterial_wipe_variance_contracts;
using namespace wipe_tower_prime_public_contracts;
using Catch::Matchers::WithinAbs;

TEST_CASE("Public SEMM export propagates filament speed boundaries into tower G-code",
          "[WipeTower][MultimaterialWipe][SettingsBoundary][WipeTowerFilamentSpeedBoundaries]")
{
    const auto export_with_speeds = [](const bool boundary, const double stamping_speed_override) {
        const std::string stamping_speed = std::to_string(
            stamping_speed_override >= 0. ? stamping_speed_override : (boundary ? 1. : 20.));
        DynamicPrintConfig config = prime_dynamic(2, true, false, false);
        config.set_deserialize_strict({
            {"wipe_tower_type", "type2"},
            {"wipe_tower_x", 50},
            {"wipe_tower_y", 50},
            {"prime_tower_width", 35},
            {"single_extruder_multi_material", true},
            {"single_extruder_multi_material_priming", false},
            {"enable_filament_ramming", true},
            {"filament_cooling_moves", "2,2"},
            {"filament_cooling_initial_speed", boundary ? "1,1" : "2,2"},
            {"filament_cooling_final_speed", boundary ? "1,1" : "6,6"},
            {"filament_stamping_distance", "10,10"},
            {"filament_stamping_loading_speed", stamping_speed + "," + stamping_speed},
            {"filament_loading_speed", boundary ? "0,0" : "12,12"},
            {"filament_loading_speed_start", boundary ? "0,0" : "12,12"},
            {"filament_unloading_speed", boundary ? "0,0" : "35,35"},
            {"filament_unloading_speed_start", boundary ? "0,0" : "55,55"},
            {"cooling_tube_length", 4},
            {"cooling_tube_retraction", 20},
            {"parking_pos_retraction", 4},
            {"extra_loading_move", 8},
            {"filament_toolchange_delay", "1,1"},
            {"change_filament_gcode", "T[next_extruder]\n"},
            {"toolchange_ordering", "cyclic"},
            {"toolchange_cyclic_order", "1,2"},
            {"toolchange_cyclic_first_layer", true},
            {"use_relative_e_distances", true},
            {"layer_change_gcode", "G92 E0\n"},
            {"gcode_comments", true},
        });

        TriangleMesh first = make_cube(10., 10., 2.);
        TriangleMesh second = make_cube(10., 10., 2.);
        second.translate(Vec3f(60.f, 0.f, 0.f));
        const PublicPrintRun result = run_public_print(
            config, {std::move(first), std::move(second)},
            {{{"extruder", 1}}, {{"extruder", 2}}}, false);
        return std::make_pair(config, result);
    };

    auto [boundary_config, boundary_export] = export_with_speeds(true, -1.);
    auto [positive_config, positive_export] = export_with_speeds(false, -1.);
    auto [stamp_boundary_config, stamp_boundary_export] = export_with_speeds(false, 1.);
    REQUIRE_FALSE(boundary_export.gcode.empty());
    REQUIRE_FALSE(positive_export.gcode.empty());
    REQUIRE_FALSE(stamp_boundary_export.gcode.empty());

    const ExportMotion boundary_metrics = inspect_export(boundary_export.gcode, boundary_config);
    const ExportMotion positive_metrics = inspect_export(positive_export.gcode, positive_config);
    const ExportMotion stamp_boundary_metrics = inspect_export(stamp_boundary_export.gcode, stamp_boundary_config);
    REQUIRE(boundary_metrics.tool_changes > 0);
    REQUIRE(positive_metrics.tool_changes > 0);
    REQUIRE(boundary_metrics.tower_extrusion_moves > 0);
    REQUIRE(positive_metrics.tower_extrusion_moves > 0);
    CHECK(boundary_metrics.model_extrusion_moves == positive_metrics.model_extrusion_moves);
    CHECK(boundary_metrics.tower_extrusion_moves == positive_metrics.tower_extrusion_moves);
    CHECK_THAT(boundary_metrics.tower_e_length, WithinAbs(positive_metrics.tower_e_length, 0.02));
    CHECK(stamp_boundary_metrics.model_extrusion_moves == positive_metrics.model_extrusion_moves);
    CHECK(stamp_boundary_metrics.tower_extrusion_moves == positive_metrics.tower_extrusion_moves);
    CHECK_THAT(stamp_boundary_metrics.tower_e_length, WithinAbs(positive_metrics.tower_e_length, 0.02));

    DirectRun boundary_run;
    boundary_run.gcode = boundary_export.gcode;
    DirectRun positive_run;
    positive_run.gcode = positive_export.gcode;
    DirectRun stamp_boundary_run;
    stamp_boundary_run.gcode = stamp_boundary_export.gcode;

    const CoolingMotionEvidence boundary_cooling = cooling_motion_evidence(boundary_run, boundary_config);
    const CoolingMotionEvidence positive_cooling = cooling_motion_evidence(positive_run, positive_config);
    require_endpoint_cooling_rates(boundary_cooling, 1., 1.);
    require_endpoint_cooling_rates(positive_cooling, 2., 6.);

    const FilamentSpeedSection boundary_loading = filament_speed_section(
        boundary_run, boundary_config, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    const FilamentSpeedSection positive_loading = filament_speed_section(
        positive_run, positive_config, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    REQUIRE(boundary_loading.e_only.size() >= 1);
    REQUIRE(boundary_loading.xy_extrusions.size() >= 2);
    REQUIRE(positive_loading.e_only.size() >= 1);
    REQUIRE(positive_loading.xy_extrusions.size() >= 2);
    REQUIRE(std::isfinite(boundary_loading.incoming_feed_mm_min));
    REQUIRE(boundary_loading.incoming_feed_mm_min > 0.);
    CHECK_FALSE(boundary_loading.e_only.front().explicit_feed);
    CHECK_THAT(boundary_loading.e_only.front().feed_mm_min,
               WithinAbs(boundary_loading.incoming_feed_mm_min, 0.5));
    for (const FilamentSpeedMove &move : boundary_loading.xy_extrusions) {
        CHECK_FALSE(move.explicit_feed);
        CHECK_THAT(move.feed_mm_min, WithinAbs(boundary_loading.incoming_feed_mm_min, 0.5));
    }
    CHECK_THAT(positive_loading.e_only.front().rate_mm_s, WithinAbs(12., 0.01));
    CHECK(has_rate(positive_loading.xy_extrusions, 12.));
    CHECK(has_rate(positive_loading.xy_extrusions, 1.2));

    const FilamentSpeedSection boundary_unloading = filament_speed_section(
        boundary_run, boundary_config, " CP TOOLCHANGE UNLOAD");
    const FilamentSpeedSection positive_unloading = filament_speed_section(
        positive_run, positive_config, " CP TOOLCHANGE UNLOAD");
    REQUIRE(boundary_unloading.e_only.size() >= 4);
    REQUIRE(positive_unloading.e_only.size() >= 4);
    REQUIRE(boundary_unloading.e_only.front().previous_feed_mm_min > 0.);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK_FALSE(boundary_unloading.e_only[i].explicit_feed);
        CHECK_THAT(boundary_unloading.e_only[i].feed_mm_min,
                   WithinAbs(boundary_unloading.e_only.front().previous_feed_mm_min, 0.5));
    }
    const std::array<double, 4> positive_unload_rates{{55., 35., 17.5, 10.5}};
    for (std::size_t i = 0; i < positive_unload_rates.size(); ++i)
        CHECK_THAT(positive_unloading.e_only[i].rate_mm_s, WithinAbs(positive_unload_rates[i], 0.01));

    const FilamentSpeedSection boundary_stamp = filament_speed_section(
        stamp_boundary_run, stamp_boundary_config, " Cooling", " Cooling park");
    const FilamentSpeedSection positive_stamp = filament_speed_section(
        positive_run, positive_config, " Cooling", " Cooling park");
    CHECK(count_rate(boundary_stamp.xy_extrusions, 1.) == 2);
    CHECK(count_rate(boundary_stamp.xy_extrusions, 2.) == 1);
    CHECK(count_rate(boundary_stamp.xy_extrusions, 6.) == 1);
    CHECK(count_rate(positive_stamp.xy_extrusions, 20.) == 2);
    CHECK(count_rate(positive_stamp.xy_extrusions, 2.) == 1);
    CHECK(count_rate(positive_stamp.xy_extrusions, 6.) == 1);
}


using namespace Slic3r;
using namespace Slic3r::Test;
using namespace multimaterial_wipe_variance_contracts;
using namespace wipe_tower_prime_public_contracts;
using Catch::Matchers::WithinAbs;

namespace {

struct SemmDistanceExport {
    DynamicPrintConfig config;
    PublicPrintRun print;
};

SemmDistanceExport public_semm_distance_export(const double cooling_tube_length,
                                               const double cooling_tube_retraction,
                                               const double parking_pos_retraction,
                                               const double extra_loading_move)
{
    DynamicPrintConfig config = prime_dynamic(2, true, false, false);
    config.set_deserialize_strict({
        {"wipe_tower_type", "type2"},
        {"wipe_tower_x", 50},
        {"wipe_tower_y", 50},
        {"prime_tower_width", 35},
        {"single_extruder_multi_material", true},
        {"single_extruder_multi_material_priming", false},
        {"enable_filament_ramming", true},
        {"filament_cooling_moves", "2,2"},
        {"filament_cooling_initial_speed", "2,2"},
        {"filament_cooling_final_speed", "6,6"},
        {"filament_stamping_distance", "0,0"},
        {"filament_stamping_loading_speed", "20,20"},
        {"filament_loading_speed", "12,12"},
        {"filament_loading_speed_start", "12,12"},
        {"filament_unloading_speed", "35,35"},
        {"filament_unloading_speed_start", "55,55"},
        {"filament_toolchange_delay", "1,1"},
        {"cooling_tube_length", cooling_tube_length},
        {"cooling_tube_retraction", cooling_tube_retraction},
        {"parking_pos_retraction", parking_pos_retraction},
        {"extra_loading_move", extra_loading_move},
        {"change_filament_gcode", "T[next_extruder]\n"},
        {"toolchange_ordering", "cyclic"},
        {"toolchange_cyclic_order", "1,2"},
        {"toolchange_cyclic_first_layer", true},
        {"use_relative_e_distances", true},
        {"layer_change_gcode", "G92 E0\n"},
        {"gcode_comments", true},
    });

    TriangleMesh first = make_cube(10., 10., 2.);
    TriangleMesh second = make_cube(10., 10., 2.);
    second.translate(Vec3f(60.f, 0.f, 0.f));
    PublicPrintRun print = run_public_print(
        config, {std::move(first), std::move(second)},
        {{{"extruder", 1}}, {{"extruder", 2}}}, false);
    return {std::move(config), std::move(print)};
}

DirectRun direct_export(const SemmDistanceExport &exported)
{
    DirectRun run;
    run.gcode = exported.print.gcode;
    return run;
}

FilamentSpeedSection exported_motion(const SemmDistanceExport &exported,
                                    const std::string_view begin,
                                    const std::string_view end)
{
    return filament_speed_section(direct_export(exported), exported.config, begin, end);
}

CoolingMotionEvidence exported_cooling(const SemmDistanceExport &exported)
{
    return cooling_motion_evidence(direct_export(exported), exported.config);
}

double signed_e_distance(const FilamentSpeedSection &section)
{
    double total = 0.;
    for (const FilamentSpeedMove &move : section.e_only)
        total += move.e_mm;
    for (const FilamentSpeedMove &move : section.xy_extrusions)
        total += move.e_mm;
    return total;
}

double pre_cooling_retraction_distance(const FilamentSpeedSection &section)
{
    double total = 0.;
    for (const FilamentSpeedMove &move : section.e_only)
        total -= move.e_mm;
    return total;
}

double net_unload_retraction_distance(const FilamentSpeedSection &unload,
                                      const FilamentSpeedSection &park)
{
    return -(signed_e_distance(unload) + signed_e_distance(park));
}

void require_public_model_and_wipe_geometry(const SemmDistanceExport &reference,
                                            const SemmDistanceExport &observed)
{
    REQUIRE_FALSE(reference.print.gcode.empty());
    REQUIRE_FALSE(observed.print.gcode.empty());
    const ExportMotion reference_motion = inspect_export(reference.print.gcode, reference.config);
    const ExportMotion observed_motion = inspect_export(observed.print.gcode, observed.config);
    REQUIRE(reference_motion.tool_changes > 0);
    REQUIRE(observed_motion.tool_changes > 0);
    REQUIRE(reference_motion.model_extrusion_moves > 0);
    REQUIRE(observed_motion.model_extrusion_moves > 0);
    REQUIRE(reference_motion.model_feature_extrusion_moves > 0);
    REQUIRE(observed_motion.model_feature_extrusion_moves > 0);
    REQUIRE(reference_motion.model_feature_e_length > 0.);
    REQUIRE(observed_motion.model_feature_e_length > 0.);
    REQUIRE(reference_motion.model_feature_xy_path > 0.);
    REQUIRE(observed_motion.model_feature_xy_path > 0.);
    REQUIRE(reference_motion.toolchange_block_starts > 0);
    REQUIRE(observed_motion.toolchange_block_starts > 0);
    CHECK(reference_motion.toolchange_block_starts == reference_motion.toolchange_block_ends);
    CHECK(observed_motion.toolchange_block_starts == observed_motion.toolchange_block_ends);
    CHECK(reference_motion.malformed_toolchange_blocks == 0);
    CHECK(observed_motion.malformed_toolchange_blocks == 0);
    CHECK(reference_motion.toolchange_block_starts == observed_motion.toolchange_block_starts);
    CHECK_THAT(reference_motion.model_feature_e_length, WithinAbs(observed_motion.model_feature_e_length, 0.02));
    CHECK_THAT(reference_motion.model_feature_xy_path, WithinAbs(observed_motion.model_feature_xy_path, 0.02));
    REQUIRE(reference_motion.tower_extrusion_moves > 0);
    REQUIRE(observed_motion.tower_extrusion_moves > 0);

    REQUIRE_FALSE(reference.print.tower_toolchange_spans.empty());
    REQUIRE(reference.print.tower_toolchange_spans.size() == observed.print.tower_toolchange_spans.size());
    for (std::size_t i = 0; i < reference.print.tower_toolchange_spans.size(); ++i) {
        CAPTURE(i);
        const TowerToolchangeSpan &before = reference.print.tower_toolchange_spans[i];
        const TowerToolchangeSpan &after = observed.print.tower_toolchange_spans[i];
        CHECK_THAT(before.print_z, WithinAbs(after.print_z, 1e-5f));
        CHECK(before.initial_tool == after.initial_tool);
        CHECK(before.new_tool == after.new_tool);
        CHECK_THAT(before.y_span, WithinAbs(after.y_span, 1e-4f));
    }
}

void require_load_distance_phases(const FilamentSpeedSection &section, const double total_distance)
{
    REQUIRE(total_distance > 0.);
    REQUIRE(section.e_only.size() == 1);
    REQUIRE(section.xy_extrusions.size() == 2);
    const std::array<double, 3> phases{{section.e_only[0].e_mm,
                                        section.xy_extrusions[0].e_mm,
                                        section.xy_extrusions[1].e_mm}};
    CHECK(phases[0] > 0.);
    CHECK(phases[1] > 0.);
    CHECK(phases[2] > 0.);
    CHECK_THAT(phases[0], WithinAbs(0.2 * total_distance, 0.02));
    CHECK_THAT(phases[1], WithinAbs(0.7 * total_distance, 0.02));
    CHECK_THAT(phases[2], WithinAbs(0.1 * total_distance, 0.02));
    CHECK_THAT(phases[0] + phases[1] + phases[2], WithinAbs(total_distance, 0.02));
}

} // namespace

TEST_CASE("Public SEMM cooling tube length bounds cooling strokes and unload distance",
          "[WipeTower][SettingsBoundary][WipeTowerFilamentDistanceBoundaries]")
{
    const SemmDistanceExport zero = public_semm_distance_export(0., 15., 100., 8.);
    const SemmDistanceExport positive = public_semm_distance_export(40., 15., 100., 8.);
    require_public_model_and_wipe_geometry(positive, zero);

    const CoolingMotionEvidence zero_cooling = exported_cooling(zero);
    const CoolingMotionEvidence positive_cooling = exported_cooling(positive);
    require_balanced_cooling_path(zero_cooling, 0);
    require_positive_effective_cooling_feeds(zero_cooling);
    require_balanced_cooling_path(positive_cooling, 2);
    require_positive_effective_cooling_feeds(positive_cooling);
    CHECK(cooling_motion(direct_export(zero)).empty());
    CHECK_FALSE(cooling_motion(direct_export(positive)).empty());
    CHECK_THAT(positive_cooling.absolute_e, WithinAbs(160., 0.02));
    require_endpoint_cooling_rates(positive_cooling, 2., 6.);

    const FilamentSpeedSection zero_unload = exported_motion(zero, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection positive_unload = exported_motion(positive, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection zero_park = exported_motion(zero, " Cooling park", " Ramming end");
    const FilamentSpeedSection positive_park = exported_motion(positive, " Cooling park", " Ramming end");
    CHECK_THAT(pre_cooling_retraction_distance(zero_unload), WithinAbs(15., 0.02));
    CHECK_THAT(pre_cooling_retraction_distance(positive_unload), WithinAbs(35., 0.02));
    CHECK_THAT(net_unload_retraction_distance(zero_unload, zero_park), WithinAbs(100., 0.02));
    CHECK_THAT(net_unload_retraction_distance(positive_unload, positive_park), WithinAbs(100., 0.02));
}

TEST_CASE("Public SEMM cooling tube retraction and park correction conserve the stop distance",
          "[WipeTower][SettingsBoundary][WipeTowerFilamentDistanceBoundaries]")
{
    const SemmDistanceExport zero = public_semm_distance_export(40., 0., 100., 8.);
    const SemmDistanceExport positive = public_semm_distance_export(40., 30., 100., 8.);
    require_public_model_and_wipe_geometry(zero, positive);

    const FilamentSpeedSection zero_unload = exported_motion(zero, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection positive_unload = exported_motion(positive, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection zero_park = exported_motion(zero, " Cooling park", " Ramming end");
    const FilamentSpeedSection positive_park = exported_motion(positive, " Cooling park", " Ramming end");
    CHECK_THAT(pre_cooling_retraction_distance(zero_unload), WithinAbs(20., 0.02));
    CHECK_THAT(pre_cooling_retraction_distance(positive_unload), WithinAbs(50., 0.02));
    CHECK_THAT(-signed_e_distance(zero_park), WithinAbs(80., 0.02));
    CHECK_THAT(-signed_e_distance(positive_park), WithinAbs(50., 0.02));
    CHECK_THAT(net_unload_retraction_distance(zero_unload, zero_park), WithinAbs(100., 0.02));
    CHECK_THAT(net_unload_retraction_distance(positive_unload, positive_park), WithinAbs(100., 0.02));

    const CoolingMotionEvidence zero_cooling = exported_cooling(zero);
    const CoolingMotionEvidence positive_cooling = exported_cooling(positive);
    require_balanced_cooling_path(zero_cooling, 2);
    require_balanced_cooling_path(positive_cooling, 2);
    CHECK_THAT(zero_cooling.absolute_e, WithinAbs(160., 0.02));
    CHECK_THAT(positive_cooling.absolute_e, WithinAbs(160., 0.02));
    CHECK_THAT(zero_cooling.xy_path, WithinAbs(positive_cooling.xy_path, 1e-3));
    require_endpoint_cooling_rates(zero_cooling, 2., 6.);
    require_endpoint_cooling_rates(positive_cooling, 2., 6.);
}

TEST_CASE("Public SEMM parking distance controls unloading stop and loading travel",
          "[WipeTower][SettingsBoundary][WipeTowerFilamentDistanceBoundaries]")
{
    const SemmDistanceExport zero = public_semm_distance_export(40., 0., 0., 8.);
    const SemmDistanceExport positive = public_semm_distance_export(40., 0., 40., 8.);
    require_public_model_and_wipe_geometry(zero, positive);

    const FilamentSpeedSection zero_unload = exported_motion(zero, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection positive_unload = exported_motion(positive, " Retract(unload)", " Cooling park");
    const FilamentSpeedSection zero_park = exported_motion(zero, " Cooling park", " Ramming end");
    const FilamentSpeedSection positive_park = exported_motion(positive, " Cooling park", " Ramming end");
    CHECK_THAT(pre_cooling_retraction_distance(zero_unload), WithinAbs(20., 0.02));
    CHECK_THAT(pre_cooling_retraction_distance(positive_unload), WithinAbs(20., 0.02));
    CHECK_THAT(net_unload_retraction_distance(zero_unload, zero_park), WithinAbs(0., 0.02));
    CHECK_THAT(net_unload_retraction_distance(positive_unload, positive_park), WithinAbs(40., 0.02));

    const FilamentSpeedSection zero_load = exported_motion(zero, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    const FilamentSpeedSection positive_load = exported_motion(positive, " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
    require_load_distance_phases(zero_load, 8.);
    require_load_distance_phases(positive_load, 48.);
}

TEST_CASE("Public SEMM extra loading distance preserves its signed 20/70/10 partition",
          "[WipeTower][SettingsBoundary][WipeTowerFilamentDistanceBoundaries]")
{
    constexpr std::array<double, 3> extra_distances{{-5., 0., 5.}};
    constexpr std::array<const char *, 3> names{{"negative", "zero", "positive"}};
    std::vector<SemmDistanceExport> runs;
    runs.reserve(extra_distances.size());
    for (std::size_t i = 0; i < extra_distances.size(); ++i) {
        CAPTURE(names[i], extra_distances[i]);
        runs.push_back(public_semm_distance_export(40., 0., 40., extra_distances[i]));
        REQUIRE_FALSE(runs.back().print.gcode.empty());
        CHECK(runs.back().print.tower_toolchange_spans.size() > 0);
    }
    require_public_model_and_wipe_geometry(runs[1], runs[0]);
    require_public_model_and_wipe_geometry(runs[1], runs[2]);

    constexpr std::array<double, 3> expected_load_distances{{35., 40., 45.}};
    for (std::size_t i = 0; i < runs.size(); ++i) {
        CAPTURE(names[i], extra_distances[i], expected_load_distances[i]);
        const FilamentSpeedSection load = exported_motion(
            runs[i], " CP TOOLCHANGE LOAD", " CP TOOLCHANGE WIPE");
        require_load_distance_phases(load, expected_load_distances[i]);
        const FilamentSpeedSection unload = exported_motion(
            runs[i], " Retract(unload)", " Cooling park");
        const FilamentSpeedSection park = exported_motion(
            runs[i], " Cooling park", " Ramming end");
        CHECK_THAT(net_unload_retraction_distance(unload, park), WithinAbs(40., 0.02));
    }
}

} // namespace prime_tower_boolean_family_contracts
// Two nozzles over a 200 mm bed, nozzle 1 reaching x up to `left_max` and nozzle 2 x from `right_min`,
// with a 20 mm cube at the bed's left and, when `filaments` is 2, a prime tower at (30, 150).
static StringObjectException validate_on_two_nozzle_areas(double left_max, double right_min, unsigned int filaments)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle", filaments);
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        { "nozzle_diameter",           "0.4,0.4" },
        { "printer_extruder_id",       "1,2" },
        { "printer_extruder_variant",  "Direct Drive Standard,Direct Drive Standard" },
        { "printable_area",            "0x0,200x0,200x200,0x200" },
        { "extruder_printable_height", "0,0" },
        { "filament_map_mode",         "Manual" },
        { "filament_map",              filaments == 2 ? "1,2" : "1" },
        { "wipe_tower_x",              "30" },
        { "wipe_tower_y",              "150" },
        { "layer_change_gcode",        "G92 E0\n" } }); // validate() relative-E reset
    size_flush_to_nozzles(config);
    config.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups{
        { { 0., 0. }, { left_max, 0. }, { left_max, 200. }, { 0., 200. } },
        { { right_min, 0. }, { 200., 0. }, { 200., 200. }, { right_min, 200. } } });

    TriangleMesh mesh = cube(20);
    mesh.translate(20.f, 20.f, 0.f);
    Print print;
    Model model;
    init_print({ std::move(mesh) }, print, model, config, nullptr, false);
    print.apply(model, config);
    REQUIRE(print.has_wipe_tower() == (filaments == 2));
    return print.validate();
}

// Two cubes on two nozzles, one per filament, so every layer changes nozzle on a Type2 tower:
// the estimate validation sees, and the tower generation then prints.
static std::pair<float, float> two_nozzle_type2_tower_depths(double filament_change_length, const char *wall_type = "rectangle",
                                                             std::initializer_list<ConfigBase::SetDeserializeItem> extra = {})
{
    DynamicPrintConfig config = tower_estimate_config(wall_type);
    config.set_num_extruders(2);
    const std::string length = std::to_string(filament_change_length);
    config.set_deserialize_strict({
        { "wipe_tower_type",           "type2" },
        { "nozzle_diameter",           "0.4,0.4" },
        { "printer_extruder_id",       "1,2" },
        { "printer_extruder_variant",  "Direct Drive Standard,Direct Drive Standard" },
        { "extruder_printable_height", "0,0" },
        { "filament_map_mode",         "Manual" },
        { "filament_map",              "1,2" },
        { "filament_change_length",    length + "," + length },
        { "wipe_tower_x",              "120" },
        { "wipe_tower_y",              "120" } });
    config.set_deserialize_strict(extra);
    size_flush_to_nozzles(config);
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    TriangleMesh second = cube(20);
    second.translate(30.f, 0.f, 0.f);
    Print print;
    Model model;
    init_print({ cube(20), std::move(second) }, print, model, config, &overrides, false);
    print.apply(model, config);
    const float estimated = print.wipe_tower_data(2).depth;
    print.process();
    return { estimated, print.wipe_tower_data().depth };
}

TEST_CASE("A two-nozzle Type2 tower is sized without the filament change length", "[WipeTower]")
{
    // Only the Type1 planner rams the filament change length. The Type2 tower prints the same
    // with or without it, and the estimate placement and validation use must follow.
    const auto [estimated, printed]                 = two_nozzle_type2_tower_depths(0.);
    const auto [estimated_long, printed_long]       = two_nozzle_type2_tower_depths(100.);
    CHECK_THAT(printed_long, Catch::Matchers::WithinAbs(printed, 1e-4));
    CHECK_THAT(estimated_long, Catch::Matchers::WithinAbs(estimated, 1e-4));
    CHECK(estimated + 1e-4 >= printed);
}

TEST_CASE("A two-nozzle Type2 tower is estimated with each filament's minimal purge", "[WipeTower]")
{
    // The planner purges at least the filament's minimal purge at every change, so a prime volume
    // below it must not shrink the estimate under the tower that is printed.
    const char *wall_type = GENERATE("rectangle", "rib");
    CAPTURE(wall_type);
    const auto [estimated, printed] = two_nozzle_type2_tower_depths(0., wall_type, {
        { "prime_volume",                          "10" },
        { "filament_minimal_purge_on_wipe_tower",  "60,60" } });
    CHECK(estimated + 1e-4 >= printed);
}

TEST_CASE("A prime tower is rejected when the extruders share no printable area", "[WipeTower]")
{
    SECTION("areas that overlap under the tower accept it") {
        CHECK_THAT(validate_on_two_nozzle_areas(150., 10., 2).string, Catch::Matchers::Equals(std::string()));
    }
    SECTION("a tower outside the shared area is told so") {
        CHECK_THAT(validate_on_two_nozzle_areas(150., 120., 2).string, Catch::Matchers::ContainsSubstring("partially outside"));
    }
    SECTION("areas that only touch leave the tower nowhere to go") {
        const std::string error = validate_on_two_nozzle_areas(100., 100., 2).string;
        CHECK_THAT(error, Catch::Matchers::ContainsSubstring("share no common area"));
        CHECK_THAT(error, !Catch::Matchers::ContainsSubstring("partially outside"));
    }
    SECTION("one filament inside its nozzle's area needs no tower and is accepted") {
        CHECK_THAT(validate_on_two_nozzle_areas(100., 100., 1).string, Catch::Matchers::Equals(std::string()));
    }
}

TEST_CASE("Only a cone wall gives the tower a stabilization cone", "[WipeTower]")
{
    // The cone angle stays in the config for every wall type, but only a cone wall prints the
    // cone. A 120 mm object makes the tower tall enough that a 30 degree cone would reach the
    // thin plate in front of the tower, which the real rectangle or rib tower stays clear of.
    const std::string wall_type = GENERATE("rectangle", "rib", "cone");
    DynamicPrintConfig config = tower_estimate_config(wall_type.c_str());
    config.set_deserialize_strict({ { "wipe_tower_type",       "type2" },
                                    { "wipe_tower_cone_angle", "30" },
                                    { "wipe_tower_x",          "30" },
                                    { "wipe_tower_y",          "80" },
                                    { "layer_height",          "0.3" } });

    TriangleMesh tall = make_cube(20., 20., 120.);
    tall.translate(150.f, 150.f, 0.f);
    TriangleMesh plate = make_cube(30., 32., 2.);
    plate.translate(40.f, 30.f, 0.f);
    const double plate_max_y = 30. + 32.;

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(plate) }, print, model, config, nullptr, false);
    print.apply(model, config);
    print.process();
    REQUIRE(print.has_wipe_tower());

    const BoundingBox footprint(print.first_layer_wipe_tower_corners());
    INFO("wall type " << wall_type << ", tower depth " << print.wipe_tower_data().depth << ", footprint min y "
                      << unscaled(footprint.min.y()));
    if (wall_type == "cone") {
        CHECK(unscaled(footprint.min.y()) < plate_max_y);
        CHECK(print.get_conflict_result().has_value());
    } else {
        CHECK(unscaled(footprint.min.y()) > plate_max_y);
        CHECK_FALSE(print.get_conflict_result().has_value());
    }
}

TEST_CASE("The conflict check finds a Type 2 tower over an object on every plate", "[WipeTower][Regression]")
{
    const double plate_offset = GENERATE(0., 300.);
    CAPTURE(plate_offset);
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type2" } });
    // The cube stands on the tower, which is at (50, 50) on the plate.
    TriangleMesh cube = make_cube(20., 20., 10.);
    cube.translate(float(plate_offset) + 55.f, float(plate_offset) + 55.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(cube) }, print, model, config, nullptr, false);
    print.apply(model, config);
    print.set_plate_origin(Vec3d(plate_offset, plate_offset, 0.));
    print.process();
    REQUIRE(print.has_wipe_tower());
    CHECK(print.get_conflict_result().has_value());
}

TEST_CASE("Without sparse layers the filament change starts at the tallest printed layer", "[WipeTower]")
{
    // Filament 2 on top surfaces only, so the layers between the short cube's top and the tall
    // cube's top have no toolchange and the tower skips them: at the tall cube's top it is still
    // about 2 mm high. A custom change_filament_gcode may travel anywhere, and so may the firmware
    // Tn of a switch to another physical extruder, so neither may start that low.
    const std::string tower_type   = GENERATE("type1", "type2");
    const bool        two_nozzles  = GENERATE(false, true);
    const bool        custom_macro = GENERATE(true, false);
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",     2     },
        { "enable_prime_tower",          true  },
        { "wipe_tower_type",             tower_type },
        { "wipe_tower_no_sparse_layers", true  },
        { "wipe_tower_x",                30    },
        { "wipe_tower_y",                30    },
        { "layer_height",                0.2   },
        { "change_filament_gcode",       custom_macro ? "; TOOLCHANGE_MARK\n" : "" },
        { "gcode_comments",              true  },
        { "timelapse_type",              "0"   },
        { "enable_wrapping_detection",   false },
        { "raft_layers",                 "0"   } });
    if (two_nozzles) {
        config.set_num_extruders(2);
        config.set_deserialize_strict({
            { "single_extruder_multi_material", false },
            { "nozzle_diameter",                "0.4,0.4" },
            { "printer_extruder_id",            "1,2" },
            { "printer_extruder_variant",       "Direct Drive Standard,Direct Drive Standard" },
            { "extruder_printable_height",      "0,0" },
            { "filament_map_mode",              "Manual" },
            { "filament_map",                   "1,2" } });
        size_flush_to_nozzles(config);
    }

    const double short_height = 2., tall_height = 10.;
    TriangleMesh tall = make_cube(10., 10., tall_height);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., short_height);
    low.translate(150.f, 120.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, nullptr, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // Z where each change_filament_gcode or Tn starts, next to the highest Z of the objects
    // extruded before it; and the Z of each tower extrusion once the objects pass the short cube.
    std::vector<std::pair<double, double>> changes;
    std::vector<std::pair<double, double>> tower_extrusions;
    double object_z = 0.;
    bool   in_tower = false;
    size_t lifts    = 0;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        // Track the extrusion role using the tag format emitted for the printer.
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (line.extruding(self) && (line.has_x() || line.has_y())) { // not an unretract
            if (!in_tower)
                object_z = std::max(object_z, double(self.z()));
            // Above the tall cube is the final unload, printed over the finished parts on purpose.
            else if (object_z > short_height + EPSILON && self.z() <= tall_height + EPSILON)
                tower_extrusions.emplace_back(self.z(), object_z);
        } else if (raw.find("; TOOLCHANGE_MARK") != std::string_view::npos
                   || (raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9'))
            changes.emplace_back(self.z(), object_z);
        if (raw.find("Restore layer Z before toolchange") != std::string_view::npos)
            ++lifts;
    });
    INFO(tower_type << (two_nozzles ? ", two nozzles" : ", one nozzle") << (custom_macro ? ", custom macro" : ", empty macro"));

    if (!custom_macro && !two_nozzles) {
        // Nothing travels during the change, so the toolhead stays down at the tower.
        CHECK(lifts == 0);
    } else {
        size_t above_short = 0;
        for (const auto &[change_z, printed_z] : changes) {
            if (printed_z <= short_height + EPSILON)
                continue;
            ++above_short;
            INFO("toolchange at Z " << change_z << ", printed up to Z " << printed_z);
            CHECK(change_z >= printed_z - EPSILON);
        }
        // The tall cube's top surface needs at least one change above the short cube.
        CHECK(above_short > 0);
    }

    // Every lift has to come back down: the tower keeps printing at its compacted height.
    REQUIRE_FALSE(tower_extrusions.empty());
    for (const auto &[tower_z, printed_z] : tower_extrusions) {
        INFO("tower extrusion at Z " << tower_z << ", printed up to Z " << printed_z);
        CHECK(tower_z < printed_z - EPSILON);
    }
}

// Two cubes at 0.2 mm layers with precise Z height on: the 20 mm cube stays on the 0.2 mm grid, and
// precise Z height spreads the other's gap to `short_height` over its last five layers, moving them
// off the grid. Slices and exports the plate; the emitter throws if it loses step with the tower.
static std::string slice_precise_z_pair(DynamicPrintConfig config, const char *tower_type, double short_height, Print &print,
                                        const std::vector<std::vector<ConfigBase::SetDeserializeItem>> *overrides = nullptr)
{
    // The default position puts the 50 mm tower plus its 3 mm brim past the 200 mm test bed.
    config.set_deserialize_strict({ { "precise_z_height", "1" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });
    Model model;
    init_print({ cube(20), make_cube(20, 20, short_height) }, print, model, config, overrides);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    std::string out;
    REQUIRE_NOTHROW(out = gcode(print));
    CHECK_FALSE(out.empty());
    return out;
}

// Z of every extruding move under the tower's feature tag.
static std::vector<double> tower_extrusion_z(const std::string &gcode)
{
    std::vector<double> zs;
    bool                in_tower = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self) && (line.has_x() || line.has_y()))
            zs.emplace_back(self.z());
    });
    return zs;
}

static size_t count_joined_layers(const Print &print)
{
    size_t joined = 0;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        joined += lt.joins_wipe_tower_layer_below() ? 1 : 0;
    return joined;
}

TEST_CASE("A layer less than the minimum layer height above another prints its tool changes on the tower layer below", "[WipeTower]")
{
    // Both filaments print on every layer of both cubes, so every off-grid layer changes tools. At
    // 10.004 mm the last five layers grow by 0.0008 mm each and sit 0.0008 to 0.004 mm above the 20 mm
    // cube's; at 10.15 mm they shrink by 0.01 mm each, leaving the 20 mm cube's layers 0.01 to 0.05 mm
    // above them. All of that is under the 0.07 mm minimum layer height. A purge sized for a 0.0008 mm
    // layer is 100 / (0.0008 * 50) = 2500 mm deep, for a 0.05 mm one 40 mm; on a 0.19 mm layer it is
    // about 10.5 mm, and a joined layer holds two.
    const char  *tower_type   = GENERATE("type1", "type2");
    const double short_height = GENERATE(10.004, 10.15);
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "min_layer_height", "0.07" } });

    Print print;
    const std::string out = slice_precise_z_pair(config, tower_type, short_height, print);

    CHECK(count_joined_layers(print) > 0);
    std::vector<double> tower_layer_z;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        if (lt.joins_wipe_tower_layer_below())
            CHECK(lt.print_z - lt.wipe_tower_print_z < 0.07);
        else if (lt.has_wipe_tower)
            tower_layer_z.emplace_back(lt.print_z);
    CHECK(print.wipe_tower_data().depth < 30.f);

    // A joined layer's purges go down to the tower layer they join, so the tower is only ever
    // extruded at its own layers' z, never up to 0.05 mm above one (G-code Z has 3 decimals).
    const std::vector<double> zs = tower_extrusion_z(out);
    REQUIRE_FALSE(zs.empty());
    size_t off_layer = 0;
    for (double z : zs)
        if (std::none_of(tower_layer_z.begin(), tower_layer_z.end(), [z](double t) { return std::abs(z - t) < 0.002; }))
            ++off_layer;
    CHECK(off_layer == 0);

    // The nozzle goes below the object layer only over the tower: descending anywhere else drags it
    // through the layer just printed.
    BoundingBox tower_box(print.first_layer_wipe_tower_corners());
    tower_box.offset(scaled(5.));
    size_t descents = 0, off_tower = 0;
    double layer_z  = 0.;
    GCodeReader parser;
    parser.parse_buffer(out, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (line.has_z() && ! line.has_x() && ! line.has_y() && line.z() < layer_z - 1e-3) {
            ++descents;
            if (! tower_box.contains(Point(scaled(self.x()), scaled(self.y())))) {
                INFO("descent to Z " << line.z() << " at X " << self.x() << " Y " << self.y() << ", layer Z " << layer_z);
                ++off_tower;
            }
        }
    });
    CHECK(descents > 0);
    CHECK(off_tower == 0);
}

TEST_CASE("Layers sliced at the printer's minimum layer height keep their own tower layers", "[WipeTower]")
{
    // 0.08 mm layers summed in floating point sit 0.0799999 mm apart now and then, just under the
    // 0.08 mm minimum. Those are whole layers, not off-grid ones: none may join the layer below.
    const char *tower_type = GENERATE("type1", "type2");
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "layer_height", "0.08" }, { "min_layer_height", "0.08" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });

    Print print;
    Model model;
    init_print({ cube(20) }, print, model, config);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    REQUIRE_NOTHROW(gcode(print));
    CHECK(count_joined_layers(print) == 0);
}

TEST_CASE("A joined layer that keeps its filament leaves finishing the tower layer to the one that changed", "[WipeTower]")
{
    // The 20 mm cube prints both filaments on every layer, the short one only `filament`. Whenever the
    // 20 mm cube's layer ends on that filament, the off-grid layer joined to it changes nothing, and the
    // tower layer's results are all taken by the time it would finish the layer.
    const char *tower_type = GENERATE("type1", "type2");
    const int   filament   = GENERATE(1, 2);
    // An unset feature filament reads as filament 1, so the short cube names its filament for each.
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {},
        { { "extruder", filament }, { "outer_wall_filament_id", filament }, { "inner_wall_filament_id", filament },
          { "sparse_infill_filament_id", filament }, { "internal_solid_filament_id", filament },
          { "top_surface_filament_id", filament }, { "bottom_surface_filament_id", filament } } };
    const DynamicPrintConfig config = tower_estimate_config("rectangle");

    Print print;
    slice_precise_z_pair(config, tower_type, 10.004, print, &overrides);

    // At least one joined layer must change no tools, or this does not test the case.
    size_t       keeps_filament = 0;
    unsigned int last           = (unsigned int) -1;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools()) {
        if (lt.joins_wipe_tower_layer_below() && lt.extruders.size() == 1 && lt.extruders.front() == last)
            ++keeps_filament;
        if (! lt.extruders.empty())
            last = lt.extruders.back();
    }
    CHECK(keeps_filament > 0);
}

TEST_CASE("Smooth timelapse prints each tower layer's wall once when a layer joins it", "[WipeTower]")
{
    // Smooth timelapse prints a tower on every layer even with one filament, and the Type 1 tower opens
    // each of its layers with the timelapse wall. A layer joined to the one below must not print it again.
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    config.set_deserialize_strict({ { "timelapse_type", "1" } });

    Print print;
    slice_precise_z_pair(config, "type1", 10.004, print);
    CHECK(count_joined_layers(print) > 0);
}

TEST_CASE("The travel to the Type 1 tower keeps the axis the filament change G-code does not move", "[WipeTower][Regression]")
{
    // The change G-code moves Y only, as some printers' does, so afterwards the head is still at the X
    // it had before. Both cubes sit behind the tower, within its width, so the head is always above the
    // tower then, and the travel to the wipe start on the tower's left or right side has to go round a
    // corner of the box kept clear around the tower.
    const std::string  change_gcode = "G1 Y190 F18000";
    const double       change_y     = 190.;
    DynamicPrintConfig config       = multifilament_config(2, {
        { "enable_prime_tower",        true    },
        { "wipe_tower_type",           "type1" },
        { "wipe_tower_wall_type",      "rectangle" },
        { "prime_tower_width",         40      },
        { "prime_tower_brim_width",    3       },
        { "prime_volume",              45      },
        { "prime_tower_skip_points",   true    },
        { "wipe_tower_x",              80      },
        { "wipe_tower_y",              60      },
        { "layer_height",              0.2     },
        { "change_filament_gcode",     change_gcode + "\n" },
        { "enable_arc_fitting",        false   },
        { "timelapse_type",            "0"     },
        { "enable_wrapping_detection", false   },
        { "raft_layers",               "0"     } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> filaments = { { { "extruder", "1" } }, { { "extruder", "2" } } };

    TriangleMesh near_cube = make_cube(10., 10., 1.);
    near_cube.translate(87.f, 105.f, 0.f);
    TriangleMesh far_cube = make_cube(10., 10., 1.);
    far_cube.translate(87.f, 125.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(near_cube), std::move(far_cube) }, print, model, config, &filaments, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // For each filament change on the tower: where the head is after the change G-code, and the
    // travel moves from there to the tower's first extrusion.
    struct Change
    {
        Vec2d              head;
        std::vector<Vec2d> route;
    };
    std::vector<Change> changes;
    Vec2d               position = Vec2d::Zero();
    bool                in_route = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw == change_gcode) {
            position.y() = change_y;
            changes.push_back({ position, {} });
            in_route = true;
        } else if (raw.rfind("; CP_TOOLCHANGE", 0) == 0) {
            in_route = false;
        } else if (raw.rfind(";LAYER_CHANGE", 0) == 0 || raw.rfind(";TYPE:", 0) == 0) {
            // Not a change on the tower: the first filament is loaded before anything is printed.
            if (in_route)
                changes.pop_back();
            in_route = false;
        } else if ((line.cmd_is("G0") || line.cmd_is("G1")) && (line.has_x() || line.has_y())) {
            if (line.has_x())
                position.x() = line.x();
            if (line.has_y())
                position.y() = line.y();
            if (in_route)
                changes.back().route.push_back(position);
        }
    });
    REQUIRE(changes.size() > 1);

    for (const Change &change : changes) {
        CAPTURE(change.head.x(), change.route.size());
        REQUIRE(change.route.size() >= 2);
        // The route ends with a move along X into the tower. That move starts on the side of the box.
        size_t on_side = change.route.size() - 1;
        while (on_side > 0 && std::abs(change.route[on_side - 1].y() - change.route.back().y()) < EPSILON)
            --on_side;
        const Vec2d &first   = change.route.front();
        const Vec2d &on_box  = change.route[on_side];
        CAPTURE(first.x(), first.y(), on_box.x(), on_box.y());
        // From above the tower the side of the box is out of sight, so the route goes round a corner.
        REQUIRE(on_side >= 2);
        // Its first move heads straight for that point on the side, and stops where it meets the box.
        // The route starts from the last position tracked for the head, which can be a few millimetres
        // from the head when the tower printed its wall first. That moves the first point by under 1 mm;
        // a start taken from anywhere else moves it by far more.
        const Vec2d  to_side = on_box - change.head;
        const double off_line = std::abs(cross2(to_side, Vec2d(first - change.head))) / to_side.norm();
        CHECK(off_line < 1.);
    }
}

// wipe_tower_toolchange_config on a Type 2 tower that the head travels to for every change, with
// change_filament_gcode marking the change and the travel there commented: a toolchanger or a
// single extruder MMU, ramming or not.
static DynamicPrintConfig tower_arrival_config(bool semm, bool ramming)
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({
        { "wipe_tower_type",                "type2" },
        { "single_extruder_multi_material", semm },
        { "enable_filament_ramming",        semm && ramming },
        { "filament_multitool_ramming",     !semm && ramming ? "1,1" : "0,0" },
        { "tool_change_on_wipe_tower",      true },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true } });
    return config;
}

// For each filament change, the E-only moves from the head's arrival at the tower to the change, with
// G10 and G11 as one millimetre of retraction and priming.
static std::vector<std::vector<double>> e_moves_from_tower_arrival_to_change(const std::string &gcode)
{
    std::vector<std::vector<double>> changes;
    std::vector<double>              moves;
    bool                             arrived = false;
    GCodeReader                      parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.find("Travel to a Wipe Tower") != std::string_view::npos) {
            arrived = true;
            moves.clear();
        } else if (!arrived)
            return;
        else if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0) {
            changes.emplace_back(std::move(moves));
            moves.clear();
            arrived = false;
        } else if (raw.rfind(";LAYER_CHANGE", 0) == 0)
            arrived = false; // the tower layer was finished without a change
        else if (line.cmd_is("G10"))
            moves.emplace_back(-1.);
        else if (line.cmd_is("G11"))
            moves.emplace_back(1.);
        else if ((line.cmd_is("G0") || line.cmd_is("G1")) && line.has_e() && !line.has_x() && !line.has_y())
            moves.emplace_back(line.dist_E(self));
    });
    return changes;
}

static bool primes(const std::vector<double> &moves)
{
    return std::any_of(moves.begin(), moves.end(), [](double e) { return e > 0.; });
}

// The first G-code line where a filament is primed past where it was retracted from, retracted
// past `max_retraction`, or extruded while retracted; empty if there is none. With
// `filament_per_tool` each tool keeps its filament's retraction over a change. G10 and G11 move it
// by one millimetre, the length the writer counts for a firmware retraction.
static std::string first_unbalanced_retraction(const std::string &gcode, double max_retraction, bool filament_per_tool)
{
    std::string         unbalanced;
    std::vector<double> retracted(10, 0.);
    size_t              tool = 0;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (filament_per_tool && raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9') {
            tool = size_t(raw[1] - '0');
            return;
        }
        double e = 0.;
        if (line.cmd_is("G10"))
            e = -1.;
        else if (line.cmd_is("G11"))
            e = 1.;
        else if ((line.cmd_is("G0") || line.cmd_is("G1")) && line.has_e())
            e = line.dist_E(self);
        else
            return;
        const bool extrudes       = e > 0. && (line.has_x() || line.has_y());
        double    &tool_retracted = retracted[tool];
        if (!extrudes)
            tool_retracted -= e;
        if (unbalanced.empty() && (tool_retracted < -1e-3 || tool_retracted > max_retraction + 1e-3 || (extrudes && tool_retracted > 1e-3)))
            unbalanced = std::string(raw);
    });
    return unbalanced;
}

// Without ramming the outgoing filament prints nothing on the tower before the change retracts
// it again, so priming it on arrival would only put a blob on the tower.
TEST_CASE("A Type 2 tower change that does not ram leaves the filament retracted from the arrival to the change", "[WipeTower][Regression]")
{
    const bool               semm     = GENERATE(false, true);
    const bool               firmware = GENERATE(false, true);
    DynamicPrintConfig       config   = tower_arrival_config(semm, false);
    config.set_deserialize_strict({ { "use_firmware_retraction", firmware } });
    INFO((semm ? "single extruder MMU" : "toolchanger") << (firmware ? ", firmware retraction" : ""));
    const std::string gcode   = slice_with_prime_tower(config);
    const auto        changes = e_moves_from_tower_arrival_to_change(gcode);
    REQUIRE(changes.size() > 10);
    CHECK(std::none_of(changes.begin(), changes.end(), primes));
    // The change still retracts by the toolchange length, and the filament is primed before it prints.
    CHECK(first_unbalanced_retraction(gcode, firmware ? 1. : 10., !semm) == "");
}

TEST_CASE("A Type 2 tower change that rams primes the filament on arrival before ramming", "[WipeTower][Regression]")
{
    const bool semm = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger"));
    const auto changes = e_moves_from_tower_arrival_to_change(slice_with_prime_tower(tower_arrival_config(semm, true)));
    REQUIRE(changes.size() > 10);
    CHECK(std::all_of(changes.begin(), changes.end(), [](const std::vector<double> &moves) { return !moves.empty() && moves.front() > 0.; }));
}

// The tall cube's top surfaces change filament above the short cube while the tower, without sparse
// layers, is still about 2 mm high: the head goes down to the tower for the change and back up after.
TEST_CASE("Without sparse layers the head goes down to the tower retracted and prints the object at its layer", "[WipeTower][Regression]")
{
    const bool         ramming = GENERATE(false, true);
    DynamicPrintConfig config  = multifilament_config(2, {
        { "top_surface_filament_id",        2     },
        { "enable_prime_tower",             true  },
        { "wipe_tower_type",                "type2" },
        { "wipe_tower_no_sparse_layers",    true  },
        { "wipe_tower_x",                   30    },
        { "wipe_tower_y",                   30    },
        { "layer_height",                   0.2   },
        { "single_extruder_multi_material", false },
        { "filament_multitool_ramming",     ramming ? "1,1" : "0,0" },
        { "tool_change_on_wipe_tower",      true  },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true  },
        { "timelapse_type",                 "0"   },
        { "enable_wrapping_detection",      false },
        { "raft_layers",                    "0"   } });
    const double short_height = 2., tall_height = 10.;
    TriangleMesh tall = make_cube(10., 10., tall_height);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., short_height);
    low.translate(150.f, 120.f, 0.f);
    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, nullptr, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);
    INFO((ramming ? "ramming" : "no ramming"));

    const auto changes = e_moves_from_tower_arrival_to_change(gcode);
    REQUIRE_FALSE(changes.empty());
    if (ramming)
        CHECK(std::all_of(changes.begin(), changes.end(), [](const std::vector<double> &moves) { return !moves.empty() && moves.front() > 0.; }));
    else
        CHECK(std::none_of(changes.begin(), changes.end(), primes));

    // From the arrival at the tower to the change, every move down is made with the tool retracted.
    // Each tower extrusion above the short cube stays below the printed object, and the object
    // prints at the Z of its layer.
    double              layer_z = 0., object_z = 0.;
    std::vector<double> retracted(2, 0.);
    size_t              tool = 0;
    bool                in_tower = false, approaching = false;
    size_t descents = 0, primed_descents = 0, off_layer_extrusions = 0;
    std::vector<std::pair<double, double>> tower_extrusions;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (raw.find("Travel to a Wipe Tower") != std::string_view::npos) {
            approaching = true;
        } else if (raw == "T0" || raw == "T1" || raw.rfind("T0 ", 0) == 0 || raw.rfind("T1 ", 0) == 0)
            tool = size_t(raw[1] - '0');
        else if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0)
            approaching = false;
        if (!line.cmd_is("G0") && !line.cmd_is("G1"))
            return;
        if (approaching && line.dist_Z(self) < -EPSILON) {
            ++descents;
            if (retracted[tool] < EPSILON)
                ++primed_descents;
        }
        const double e = line.dist_E(self);
        if (e > 0. && (line.has_x() || line.has_y())) {
            if (!in_tower) {
                approaching = false;
                object_z    = std::max(object_z, double(self.z()));
                if (std::abs(self.z() - layer_z) > EPSILON)
                    ++off_layer_extrusions;
            } else {
                // Above the tall cube is the final unload, printed over the finished parts on purpose.
                if (object_z > short_height + EPSILON && self.z() <= tall_height + EPSILON)
                    tower_extrusions.emplace_back(self.z(), object_z);
            }
        } else
            retracted[tool] -= e;
    });
    CHECK(descents > 0);
    CHECK(primed_descents == 0);
    CHECK(off_layer_extrusions == 0);
    REQUIRE_FALSE(tower_extrusions.empty());
    for (const auto &[tower_z, printed_z] : tower_extrusions) {
        INFO("tower extrusion at Z " << tower_z << ", printed up to Z " << printed_z);
        CHECK(tower_z < printed_z - EPSILON);
    }
}

// Three filaments, so every layer changes the tool twice. The layer finish follows the first change and
// starts above the box of the second, on the side its purge starts from: across the tower from where
// the first purge ended, as on a user's toolchanger print.
static DynamicPrintConfig two_changes_per_layer_config(bool semm)
{
    return multifilament_config(3, {
        { "sparse_infill_filament_id",      1        },
        { "internal_solid_filament_id",     1        },
        { "top_surface_filament_id",        1        },
        { "bottom_surface_filament_id",     1        },
        { "inner_wall_filament_id",         2        },
        { "outer_wall_filament_id",         3        },
        { "enable_prime_tower",             true     },
        { "wipe_tower_type",                "type2"  },
        { "wipe_tower_x",                   50       },
        { "wipe_tower_y",                   50       },
        { "layer_height",                   0.3      },
        { "gcode_flavor",                   "marlin" },
        { "single_extruder_multi_material", semm     },
        { "enable_filament_ramming",        semm     },
        { "change_filament_gcode",          toolchange_mark },
        { "gcode_comments",                 true     } });
}

// The G-code of `meshes` sliced under `config`, and the footprint of the tower with 1 mm around it.
static std::pair<std::string, BoundingBox> slice_with_tower_footprint(std::vector<TriangleMesh> &&meshes, const DynamicPrintConfig &config,
                                                                      bool arrange = true)
{
    Print print;
    Model model;
    init_print(std::move(meshes), print, model, config, nullptr, arrange);
    print.apply(model, config); // see slice_with_prime_tower
    std::string out = gcode(print);
    BoundingBox footprint(print.first_layer_wipe_tower_corners());
    footprint.offset(scaled(1.));
    return { std::move(out), footprint };
}

// WipeTower2's travel from a tool change to the layer finish, or from the layer finish to a tool
// change: a travel over the tower, without the comment of a G-code generator travel, followed by
// the header of the next tower block before any other move in XY. The moves without XY around it
// are 'r' a retraction, 'u' an unretraction, 'l' a lift and 'd' a move down; those after it are
// taken up to the next move in XY or the change G-code (toolchange_mark), whichever comes first.
struct TowerCrossing
{
    double      length          = 0.;
    std::string before;               // since the previous move in XY
    std::string after;                // up to the next move in XY
    double      retracted       = 0.; // by the moves before it
    double      unretracted     = 0.; // by the moves after it
    double      lift            = 0.; // Z of the travel above the previous move in XY
    double      return_z        = 0.; // Z of the next move in XY above the previous move in XY
    double      layer_z         = 0.; // Z of the object layer
    double      tower_z         = 0.; // Z of the previous move in XY
    double      feedrate_after  = 0.; // F in effect at the next move in XY
    bool        resets_feedrate = false;
    bool        change_follows  = false;
};

static std::vector<TowerCrossing> tower_crossings(const std::string &gcode, const BoundingBox &footprint)
{
    std::vector<TowerCrossing> crossings;
    TowerCrossing              pending;
    bool                       is_pending = false, confirmed = false, in_tower = false;
    std::string                events;
    double                     retracted = 0., layer_z = 0., xy_z = 0.;
    const auto on_tower = [&footprint](double x, double y) { return footprint.contains(Point(scaled(x), scaled(y))); };
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0) {
            layer_z = std::stod(std::string(raw.substr(3)));
            return;
        }
        if (raw.rfind(";TYPE:", 0) == 0) {
            in_tower   = raw.find("Prime tower") != std::string_view::npos;
            confirmed  = is_pending && in_tower;
            is_pending = confirmed;
            return;
        }
        if (raw.find("; CP TOOLCHANGE START") != std::string_view::npos) {
            pending.change_follows = true;
            return;
        }
        if (raw.rfind("; TOOLCHANGE_MARK", 0) == 0) {
            if (is_pending && confirmed)
                crossings.push_back(pending);
            is_pending = confirmed = false;
            return;
        }
        char event = 0;
        double e = 0.;
        if (line.cmd_is("G10")) {
            event = 'r';
            e     = -1.;
        } else if (line.cmd_is("G11")) {
            event = 'u';
            e     = 1.;
        } else if (!line.cmd_is("G0") && !line.cmd_is("G1") && !line.cmd_is("G2") && !line.cmd_is("G3"))
            return;
        else if (line.dist_X(self) != 0.f || line.dist_Y(self) != 0.f) {
            if (is_pending && confirmed) {
                pending.return_z       = self.z() - pending.tower_z;
                pending.feedrate_after = self.f();
                crossings.push_back(pending);
            }
            is_pending = confirmed = false;
            const Vec2d from(double(self.x()), double(self.y()));
            const Vec2d to(double(line.has_x() ? line.x() : self.x()), double(line.has_y() ? line.y() : self.y()));
            if (in_tower && !line.has_e() && raw.find(';') == std::string_view::npos && on_tower(from.x(), from.y()) && on_tower(to.x(), to.y())) {
                pending            = TowerCrossing();
                pending.length     = (to - from).norm();
                pending.before     = events;
                pending.retracted  = retracted;
                pending.lift       = self.z() - xy_z;
                pending.layer_z    = layer_z;
                pending.tower_z    = xy_z;
                is_pending         = true;
            }
            events.clear();
            retracted = 0.;
            xy_z      = self.z();
            return;
        } else if (line.has_e()) {
            e     = line.dist_E(self);
            event = e < 0. ? 'r' : 'u';
        } else if (line.dist_Z(self) != 0.f)
            event = line.dist_Z(self) > 0.f ? 'l' : 'd';
        else if (line.has_f() && is_pending)
            pending.resets_feedrate = true;
        if (event == 0)
            return;
        events += event;
        if (e < 0.)
            retracted -= e;
        if (is_pending) {
            pending.after += event;
            if (e > 0.)
                pending.unretracted += e;
        }
    });
    return crossings;
}

// Crossings shorter than the 2 mm retraction_minimum_travel are travels the filament keeps primed for.
static constexpr double crossing_min_travel = 2.;

static bool retracts_for(const TowerCrossing &crossing) { return crossing.length > crossing_min_travel + 0.01; }

TEST_CASE("A Type 2 tower retracts and lifts for its travel from the tool change to the layer finish", "[WipeTower][Regression]")
{
    const bool semm     = GENERATE(false, true);
    const bool firmware = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger") << (firmware ? ", firmware retraction" : ""));
    DynamicPrintConfig config = two_changes_per_layer_config(semm);
    if (firmware)
        // Firmware retraction retracts for a travel even with a retraction length of 0.
        config.set_deserialize_strict({ { "use_firmware_retraction", true }, { "retraction_length", "0" } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK_FALSE(crossing.change_follows);
        if (crossing.length > crossing_min_travel - 0.01 && !retracts_for(crossing))
            continue; // on the threshold
        if (!retracts_for(crossing)) {
            CHECK(crossing.before.empty());
            CHECK(crossing.after.empty());
            continue;
        }
        // Retract, lift, cross, lower, unretract, and the tower carries on at its own feedrate and Z.
        CHECK(crossing.before == "rl");
        CHECK(crossing.after == "du");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0.4, 1e-3));
        CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
        CHECK_THAT(crossing.unretracted, Catch::Matchers::WithinAbs(crossing.retracted, 1e-4));
        CHECK_THAT(crossing.feedrate_after, Catch::Matchers::WithinAbs(7200., 1e-3));
    }
}

TEST_CASE("A Type 2 tower retracts and lifts for its travel from the layer finish to a tool change", "[WipeTower][Regression]")
{
    const auto [semm, ramming] = GENERATE(table<bool, bool>({ { false, false }, { false, true }, { true, true } }));
    INFO((semm ? "single extruder MMU" : "toolchanger") << (ramming ? ", ramming" : ""));
    // Filament 2 counts as soluble on the tower, so a layer that changes to it finishes the tower first.
    DynamicPrintConfig config = tower_arrival_config(semm, ramming);
    config.set_deserialize_strict({ { "wipe_tower_filament", 1 } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    size_t                           checked   = 0;
    for (const TowerCrossing &crossing : crossings) {
        if (!crossing.change_follows || !retracts_for(crossing))
            continue;
        ++checked;
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before == "rl");
        REQUIRE_FALSE(crossing.after.empty());
        CHECK(crossing.after.front() == 'd');
        if (ramming) {
            // The ram starts primed, at the tower Z.
            CHECK(crossing.after == "du");
            CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
        } else
            // The change retracts the filament further: priming it in between would leave a blob.
            CHECK(crossing.after.find('u') == std::string::npos);
    }
    CHECK(checked > 5);
    if (!semm && !ramming)
        // The change retracts only what the crossing left, and the next tool change of that tool primes all of it.
        CHECK(first_unbalanced_retraction(out, 10., true) == "");
}

TEST_CASE("A Type 2 tower crosses itself primed when the filament does not retract for the travel", "[WipeTower][Regression]")
{
    const auto [key, value] = GENERATE(table<std::string, std::string>({ { "retraction_length", "0" },
                                                                         { "retraction_minimum_travel", "1000" } }));
    INFO(key << " " << value);
    DynamicPrintConfig config = two_changes_per_layer_config(false);
    config.set_deserialize_strict({ { key, value } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before.empty());
        CHECK(crossing.after.empty());
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0., 1e-3));
        CHECK_FALSE(crossing.resets_feedrate);
    }
}

TEST_CASE("A Type 2 tower retracts without a lift for its crossing travel when Z hop is off", "[WipeTower][Regression]")
{
    DynamicPrintConfig config = two_changes_per_layer_config(false);
    config.set_deserialize_strict({ { "z_hop", "0" } });
    const auto [out, footprint]                 = slice_with_tower_footprint({ cube(10) }, config);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    REQUIRE(std::count_if(crossings.begin(), crossings.end(), retracts_for) > 10);
    for (const TowerCrossing &crossing : crossings) {
        if (!retracts_for(crossing))
            continue;
        INFO("crossing of " << crossing.length << " mm, before: " << crossing.before << ", after: " << crossing.after);
        CHECK(crossing.before == "r");
        CHECK(crossing.after == "u");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0., 1e-3));
    }
}

TEST_CASE("Without sparse layers a Type 2 tower lifts for its crossing travel from the tower's own Z", "[WipeTower][Regression]")
{
    // As in "Without sparse layers the filament change starts at the tallest printed layer": at the
    // tall cube's top the tower is still about 2 mm high.
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",        2       },
        { "enable_prime_tower",             true    },
        { "wipe_tower_type",                "type2" },
        { "wipe_tower_no_sparse_layers",    true    },
        { "wipe_tower_x",                   30      },
        { "wipe_tower_y",                   30      },
        { "layer_height",                   0.2     },
        { "single_extruder_multi_material", false   },
        { "filament_multitool_ramming",     "1,1"   },
        { "prime_tower_skip_points",        false   },
        { "gcode_comments",                 true    },
        { "timelapse_type",                 "0"     },
        { "enable_wrapping_detection",      false   },
        { "raft_layers",                    "0"     } });
    TriangleMesh tall = make_cube(10., 10., 10.);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., 2.);
    low.translate(150.f, 120.f, 0.f);
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(std::move(tall));
    meshes.emplace_back(std::move(low));
    const auto [out, footprint]                 = slice_with_tower_footprint(std::move(meshes), config, false);
    const std::vector<TowerCrossing> crossings = tower_crossings(out, footprint);
    size_t                           below     = 0;
    for (const TowerCrossing &crossing : crossings) {
        if (!retracts_for(crossing))
            continue;
        INFO("crossing of " << crossing.length << " mm at tower Z " << crossing.tower_z << ", layer Z " << crossing.layer_z);
        if (crossing.tower_z < crossing.layer_z - 0.1)
            ++below;
        CHECK(crossing.before == "rl");
        CHECK(crossing.after == "du");
        CHECK_THAT(crossing.lift, Catch::Matchers::WithinAbs(0.4, 1e-3));
        CHECK_THAT(crossing.return_z, Catch::Matchers::WithinAbs(0., 1e-3));
    }
    CHECK(below > 0);
}

// X, Y, Z and E of every extruding move.
static std::vector<std::array<double, 4>> extruding_moves(const std::string &gcode)
{
    std::vector<std::array<double, 4>> moves;
    GCodeReader                        parser;
    parser.parse_buffer(gcode, [&moves](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.extruding(self) && (line.has_x() || line.has_y()))
            moves.push_back({ line.has_x() ? line.x() : self.x(), line.has_y() ? line.y() : self.y(), self.z(), line.dist_E(self) });
    });
    return moves;
}

TEST_CASE("Retracting for the Type 2 tower's crossing travel leaves every extrusion as it was", "[WipeTower][Regression]")
{
    // Without a retraction length nothing retracts for the crossing, which leaves the G-code as it was
    // before the crossing retracted, apart from the retractions of the other travels.
    const bool semm = GENERATE(false, true);
    INFO((semm ? "single extruder MMU" : "toolchanger"));
    const DynamicPrintConfig config = two_changes_per_layer_config(semm);
    DynamicPrintConfig       no_retraction = config;
    no_retraction.set_deserialize_strict({ { "retraction_length", "0" } });
    const std::vector<std::array<double, 4>> retracting = extruding_moves(slice_with_tower_footprint({ cube(10) }, config).first);
    const std::vector<std::array<double, 4>> primed     = extruding_moves(slice_with_tower_footprint({ cube(10) }, no_retraction).first);
    REQUIRE_FALSE(retracting.empty());
    REQUIRE(retracting.size() == primed.size());
    for (size_t i = 0; i < retracting.size(); ++i) {
        CAPTURE(i);
        for (size_t axis = 0; axis < 3; ++axis)
            CHECK_THAT(retracting[i][axis], Catch::Matchers::WithinAbs(primed[i][axis], 1e-3));
        CHECK_THAT(retracting[i][3], Catch::Matchers::WithinAbs(primed[i][3], 1e-4));
    }
}

TEST_CASE("A Type 1 toolchange with no change G-code travels to the tower before it extrudes", "[WipeTower][Regression]")
{
    // Neither change_filament_gcode nor a nozzle change moves the head, so the toolchange itself has
    // to travel from the part to the tower. Without that travel the tower's first wipe line extrudes
    // all the way from the part.
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",        true        },
        { "wipe_tower_type",           "type1"     },
        { "wipe_tower_wall_type",      "rectangle" },
        { "prime_tower_width",         40          },
        { "prime_volume",              45          },
        { "wipe_tower_x",              120         },
        { "wipe_tower_y",              60          },
        { "layer_height",              0.2         },
        { "change_filament_gcode",     ""          },
        { "skirt_loops",               0           },
        { "enable_arc_fitting",        false       },
        { "timelapse_type",            "0"         },
        { "enable_wrapping_detection", false       },
        { "raft_layers",               "0"         } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> filaments = { { { "extruder", "1" } }, { { "extruder", "2" } } };

    // Both cubes are left of x = 60, the tower right of x = 120. No skirt, which would join them.
    TriangleMesh cube_1 = make_cube(10., 10., 2.);
    cube_1.translate(20.f, 60.f, 0.f);
    TriangleMesh cube_2 = make_cube(10., 10., 2.);
    cube_2.translate(40.f, 60.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(cube_1), std::move(cube_2) }, print, model, config, &filaments, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    size_t      tower_extrusions = 0;
    size_t      crossings        = 0;
    std::string first_crossing;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (!line.extruding(self) || !(line.has_x() || line.has_y()))
            return;
        const double from_x = self.x();
        const double to_x   = line.has_x() ? line.x() : from_x;
        if (to_x > 100.)
            ++tower_extrusions;
        if ((from_x < 60.) != (to_x < 60.) && crossings++ == 0)
            first_crossing = std::string(line.raw());
    });
    REQUIRE(tower_extrusions > 0);
    INFO("first extrusion between the parts and the tower: " << first_crossing);
    CHECK(crossings == 0);
}

TEST_CASE("A Type 1 switch to another extruder with no change G-code travels back to the tower", "[WipeTower][Regression]")
{
    // A tool changer's firmware Tn docks the old head and leaves the new one beside the tower. With no
    // change G-code the slicer must travel back to the tower before it unretracts and wipes, or the
    // first wipe line extrudes a string from wherever Tn left the head.
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        { "wipe_tower_type",           "type1" },
        { "change_filament_gcode",     "" },
        { "nozzle_diameter",           "0.4,0.4" },
        { "printer_extruder_id",       "1,2" },
        { "printer_extruder_variant",  "Direct Drive Standard,Direct Drive Standard" },
        { "extruder_printable_height", "0,0" },
        { "filament_map_mode",         "Manual" },
        { "filament_map",              "1,2" },
        { "wipe_tower_x",              "120" },
        { "wipe_tower_y",              "120" } });
    size_flush_to_nozzles(config);
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    TriangleMesh second = cube(20);
    second.translate(30.f, 0.f, 0.f);
    Print print;
    Model model;
    init_print({ cube(20), std::move(second) }, print, model, config, &overrides, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    size_t      toolchanges      = 0;
    size_t      wipes_from_dock  = 0;
    bool        after_toolchange = false;
    std::string first_bad;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.size() >= 2 && raw[0] == 'T' && std::isdigit(static_cast<unsigned char>(raw[1]))) {
            ++toolchanges;
            after_toolchange = true;
            return;
        }
        if (!after_toolchange || !(line.has_x() || line.has_y()))
            return;
        after_toolchange = false;
        if (line.extruding(self) && wipes_from_dock++ == 0)
            first_bad = std::string(raw);
    });
    REQUIRE(toolchanges > 0);
    INFO("first extruding move straight after a toolchange: " << first_bad);
    CHECK(wipes_from_dock == 0);
}
