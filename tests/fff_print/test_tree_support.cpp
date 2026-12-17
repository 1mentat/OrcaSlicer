#include <catch2/catch_all.hpp>

#include <algorithm>
#include <initializer_list>
#include <utility>
#include <vector>
#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include <cstddef>
#include "libslic3r/libslic3r.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/generators/catch_generators.hpp>
#include "libslic3r/Layer.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include "test_helpers.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cctype>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <sstream>
#include <utility>
#include <vector>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/Slicing.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Support/TreeModelVolumes.hpp"
#include "libslic3r/Support/TreeSupportCommon.hpp"
#include "admesh/stl.h"

using namespace Slic3r::Test;
using namespace Slic3r;

namespace {

// The upper plate overhangs both the lower plate and open air, so branches land on the model and on
// the bed in the same slice.
TriangleMesh two_tier_mesh()
{
    TriangleMesh lower  = make_cube(30, 30, 3);
    TriangleMesh column = make_cube(8, 8, 15);
    TriangleMesh upper  = make_cube(50, 50, 3);
    // Each part overlaps the one below rather than resting on it; a coplanar join slices ambiguously.
    column.translate(11.f, 11.f, 2.f);
    upper.translate(-10.f, -10.f, 16.f);
    TriangleMesh mesh = lower;
    mesh.merge(column);
    mesh.merge(upper);
    return mesh;
}

// A slab on a column overhangs it on one side. One layer higher, two wings leave the slab's other
// two sides, so both wings are new overhangs on the same layer, next to the slab's overhang.
TriangleMesh slab_with_two_wings_mesh()
{
    TriangleMesh column = make_cube(10, 10, 5.1);
    TriangleMesh slab   = make_cube(14, 10, 5);
    TriangleMesh front  = make_cube(4, 6.1, 4.8);
    TriangleMesh back   = make_cube(4, 6.1, 4.8);
    // Each part overlaps the one it joins rather than resting on it; a coplanar join slices ambiguously.
    slab.translate(0.f, 0.f, 5.f);
    front.translate(10.f, -6.f, 5.2f);
    back.translate(10.f, 9.9f, 5.2f);
    TriangleMesh mesh = column;
    mesh.merge(slab);
    mesh.merge(front);
    mesh.merge(back);
    return mesh;
}

TriangleMesh scaled(TestMesh id, float scale)
{
    TriangleMesh mesh = Slic3r::Test::mesh(id);
    mesh.scale(scale);
    return mesh;
}

// `extra` is applied last, so a caller can add or override any key.
void slice_with_tree_support(const TriangleMesh &mesh, Slic3r::Print &print, const char *style,
                             int threshold_angle = 30, int build_plate_only = 0, int raft_layers = 0,
                             std::initializer_list<Slic3r::ConfigBase::SetDeserializeItem> extra = {})
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "enable_support",              1 },
        { "support_type",                "tree(auto)" },
        { "support_style",               style },
        { "support_on_build_plate_only", build_plate_only },
        { "support_threshold_angle",     threshold_angle },
        { "raft_layers",                 raft_layers },
        { "layer_height",                0.2 },
    });
    config.set_deserialize_strict(extra);
    Slic3r::Test::init_and_process_print({ mesh }, print, config);
}

Points support_points(const Slic3r::Print &print)
{
    Points points;
    for (const SupportLayer *layer : print.objects().front()->support_layers())
        layer->support_fills.collect_points(points);
    return points;
}

size_t support_point_count(const TriangleMesh &mesh, const char *style, int threshold_angle = 30,
                           int build_plate_only = 0)
{
    Slic3r::Print print;
    slice_with_tree_support(mesh, print, style, threshold_angle, build_plate_only);
    return support_points(print).size();
}

// Index of the first differing point, or the common length when they match. An index keeps a
// failure readable; comparing the vectors themselves dumps thousands of points.
size_t first_difference(const Points &a, const Points &b)
{
    const size_t common = std::min(a.size(), b.size());
    for (size_t i = 0; i < common; ++i)
        if (a[i] != b[i])
            return i;
    return common;
}

// Slice `mesh` twice and require an identical support point sequence. Point counts and total
// length are order insensitive, so the sequence is what a reordering shows up in.
void sliced_twice_matches(const TriangleMesh &mesh, int build_plate_only, const char *style = "tree_slim",
                          std::initializer_list<Slic3r::ConfigBase::SetDeserializeItem> extra = {})
{
    Slic3r::Print first_print, second_print;
    slice_with_tree_support(mesh, first_print, style, 30, build_plate_only, 0, extra);
    slice_with_tree_support(mesh, second_print, style, 30, build_plate_only, 0, extra);
    const Points first  = support_points(first_print);
    const Points second = support_points(second_print);
    REQUIRE(first.size() > 1000); // without support the comparison below passes vacuously
    REQUIRE(second.size() == first.size());
    REQUIRE(first_difference(first, second) == first.size());
}

} // namespace

TEST_CASE("Tree support is generated for an overhang and not for a plain cube", "[TreeSupport]")
{
    REQUIRE(support_point_count(scaled(TestMesh::overhang, 2.f), "tree_slim") > 1000);
    REQUIRE(support_point_count(Slic3r::Test::cube(20), "tree_slim") == 0);
}

TEST_CASE("Restricting tree support to the build plate changes what is generated", "[TreeSupport]")
{
    const TriangleMesh mesh = two_tier_mesh();
    const size_t anywhere    = support_point_count(mesh, "tree_slim", 30, 0);
    const size_t plate_only  = support_point_count(mesh, "tree_slim", 30, 1);
    REQUIRE(anywhere > 1000);
    REQUIRE(plate_only > 1000);
    // The upper plate overhangs the lower one, so some branches would land on the model.
    REQUIRE(plate_only != anywhere);
}

TEST_CASE("Tree support layers rise monotonically within the layer height limits", "[TreeSupport]")
{
    Slic3r::Print print;
    slice_with_tree_support(scaled(TestMesh::overhang, 2.f), print, "tree_slim");
    const double nozzle = print.config().nozzle_diameter.values.front();

    size_t checked = 0;
    double previous = 0;
    bool   previous_was_adjacent = false;
    for (const SupportLayer *layer : print.objects().front()->support_layers()) {
        if (layer->print_z <= 0 || layer->height <= 0) {
            // Layers with no nodes are left at zero. Skipping one leaves a hole, so the next pair
            // spans more than one layer and its gap says nothing about the layer height limit.
            previous_was_adjacent = false;
            continue;
        }
        if (previous > 0) {
            CAPTURE(previous, layer->print_z);
            REQUIRE(layer->print_z > previous);
            if (previous_was_adjacent)
                REQUIRE(layer->print_z - previous <= nozzle + EPSILON);
        }
        previous = layer->print_z;
        previous_was_adjacent = true;
        ++checked;
    }
    REQUIRE(checked > 10);
}

TEST_CASE("A raft is still generated under tree support", "[TreeSupport]")
{
    // The mesh supports itself, so a layer count alone passes with no raft at all.
    Slic3r::Print rafted, unrafted;
    slice_with_tree_support(scaled(TestMesh::overhang, 2.f), rafted, "tree_slim", 30, 0, 3);
    slice_with_tree_support(scaled(TestMesh::overhang, 2.f), unrafted, "tree_slim", 30, 0, 0);
    const PrintObject *rafted_object   = rafted.objects().front();
    const PrintObject *unrafted_object = unrafted.objects().front();
    REQUIRE(rafted_object->support_layers().size() > unrafted_object->support_layers().size());
    // The raft goes under the object.
    REQUIRE(rafted_object->layers().front()->print_z > unrafted_object->layers().front()->print_z);
}

// A plate on a column overhangs a slab that covers the whole bed, so support could only land on the slab.
TEST_CASE("Tree support on the build plate only leaves out branches that land on the first layer of the model", "[TreeSupport][Regression]")
{
    const double slab_height = GENERATE(0.2, 0.6);
    CAPTURE(slab_height);
    TriangleMesh mesh   = make_cube(80, 80, slab_height);
    TriangleMesh column = make_cube(6, 6, 5.1 - slab_height);
    TriangleMesh plate  = make_cube(30, 30, 1);
    // Each part overlaps the one below rather than resting on it; a coplanar join slices ambiguously.
    column.translate(37.f, 37.f, float(slab_height) - 0.05f);
    plate.translate(25.f, 25.f, 5.f);
    mesh.merge(column);
    mesh.merge(plate);

    Slic3r::Print print;
    slice_with_tree_support(mesh, print, "tree_slim", 30, 1);
    CHECK(support_points(print).empty());
}

TEST_CASE("Organic tree support prints every layer under a low overhang", "[TreeSupport][Regression]")
{
    // Single interface tips hold the 0.5 mm overhang, a continuous interface holds the 2 mm one.
    const double overhang = GENERATE(0.5, 2.0);
    CAPTURE(overhang);
    const double plate_size = 10. + 2. * overhang;
    TriangleMesh mesh  = make_cube(10, 10, 1);
    TriangleMesh plate = make_cube(plate_size, plate_size, 2);
    plate.translate(float(-overhang), float(-overhang), 0.8f);
    mesh.merge(plate);

    Slic3r::Print print;
    slice_with_tree_support(mesh, print, "organic", 30, 0, 0, {
        { "initial_layer_print_height",           0.2 },
        { "support_top_z_distance",               0.2 },
        { "support_remove_small_overhang",        0 },
        { "support_interface_top_layers",         2 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_tip_diameter",            2.0 },
    });

    // The plate is 0.8 mm above the bed and the gap under it takes one layer of 0.2 mm, so three are left.
    const auto &layers = print.objects().front()->support_layers();
    REQUIRE(layers.size() == 3);
    for (const SupportLayer *layer : layers) {
        CAPTURE(layer->print_z);
        CHECK_FALSE(layer->support_fills.empty());
    }
}

TEST_CASE("A one layer raft under tree support is one first layer below the object", "[TreeSupport][Regression]")
{
    Slic3r::Print print;
    slice_with_tree_support(make_cube(20, 20, 5), print, "tree_hybrid", 30, 0, 1);
    const PrintObject &object = *print.objects().front();
    const Layer       &first  = *object.layers().front();
    const auto        &layers = object.support_layers();
    REQUIRE_FALSE(layers.empty());
    CHECK_THAT(layers.front()->print_z, Catch::Matchers::WithinAbs(print.config().initial_layer_print_height.value, EPSILON));
    CHECK_FALSE(layers.front()->support_fills.entities.empty());
    // The raft and the gap above it end where the object's first layer starts.
    for (const SupportLayer *layer : layers)
        if (layer->print_z < first.print_z + EPSILON)
            CHECK(layer->print_z < first.print_z - first.height + EPSILON);
}

// Slim, Strong and Hybrid size their raft by the first layer expansion instead of the raft expansion.
TEST_CASE("The first layer expansion widens every layer of a tree support raft once", "[TreeSupport][Regression]")
{
    // With 4 raft layers, the first two are raft base layers. A one layer raft is an interface layer only.
    const int raft_layers = GENERATE(1, 4);
    CAPTURE(raft_layers);
    auto raft_widths = [raft_layers](double expansion) {
        Slic3r::Print print;
        slice_with_tree_support(make_cube(20, 20, 5), print, "tree_hybrid", 30, 0, raft_layers, { { "raft_first_layer_expansion", expansion } });
        const auto &layers = print.objects().front()->support_layers();
        REQUIRE(layers.size() > 1);
        // Along its fill lines, which end at the raft's edge. Across them, sparse lines stop short of it.
        auto width = [&layers](size_t idx) {
            Points points;
            layers[idx]->support_fills.collect_points(points);
            const Point size = BoundingBox(points).size();
            return unscaled(std::max(size.x(), size.y()));
        };
        return std::make_pair(width(0), raft_layers > 1 ? width(1) : 0.);
    };
    const auto [first_narrow, second_narrow] = raft_widths(2.);
    const auto [first_wide, second_wide]     = raft_widths(6.);
    // 4 mm more on each side.
    CHECK_THAT(first_wide - first_narrow, Catch::Matchers::WithinAbs(8., 0.5));
    if (raft_layers > 1)
        CHECK_THAT(second_wide - second_narrow, Catch::Matchers::WithinAbs(8., 0.5));
}

// drop_nodes() decides the node merges and spawns the next layer's nodes in parallel. Every one of
// those decisions has to be applied in a fixed order, or the same model gives different branches on
// each slice.
TEST_CASE("Tree support toolpaths do not depend on thread scheduling", "[TreeSupport][Regression]")
{
    // Scaled up so that a layer holds enough nodes for the parallel range to be split. At stock
    // size it stays in one chunk and the order never varies.
    SECTION("overhang")            { sliced_twice_matches(scaled(TestMesh::overhang, 2.f), 0); }
    SECTION("bridge with hole")    { sliced_twice_matches(scaled(TestMesh::bridge_with_hole, 3.f), 0); }
    // Dropping every branch that cannot reach the bed leaves the survivors dense enough that the
    // neighbour merge fires in bulk.
    SECTION("on the build plate")  { sliced_twice_matches(scaled(TestMesh::overhang, 4.f), 1); }
    // Branches resting on the model are what put nodes in a part group other than 0, which is the
    // only way to reach the prune in the second pass. tree_hybrid additionally builds polygon
    // nodes, so it is the only style that exercises the overhang merge.
    SECTION("resting on the model") { sliced_twice_matches(two_tier_mesh(), 0); }
    SECTION("hybrid on the model")  { sliced_twice_matches(two_tier_mesh(), 0, "tree_hybrid"); }
}

// Prim breaks equal-distance ties by heap address. A 1 mm branch diameter puts neighbours close
// enough to tie, and an explicit line width pins max_move_dist, so the moved tie winner reaches
// the support toolpaths.
TEST_CASE("Tree support toolpaths do not depend on the MST tie order", "[TreeSupport][Regression]")
{
    sliced_twice_matches(two_tier_mesh(), 0, "tree_hybrid", {
        { "tree_support_branch_diameter", 1.0 },
        { "tree_support_branch_distance", 5.0 },
        { "tree_support_branch_angle",    40 },
        { "support_line_width",           0.4 },
    });
}

namespace {

// Preserve the dense XY node field without repeating the same geometry over extra layers.
TriangleMesh scaled_z(TestMesh id, float xy_scale, float z_scale)
{
    TriangleMesh mesh = Slic3r::Test::mesh(id);
    mesh.scale(Vec3f(xy_scale, xy_scale, z_scale));
    return mesh;
}

namespace tree_support_critical_regions_contracts {

struct CriticalRegionEvidence {
    size_t total_points = 0;
    size_t ordinary_overhang_segments = 0;
    size_t cantilever_segments = 0;
};

// The 1 mm shelf overhang is below TreeSupport's 3 mm cantilever threshold.  The separate
// 28 mm cap is carried by a 6 mm stem, leaving an 11 mm side overhang and a source-defined
// cantilever.  Both regions live in one ModelObject so the public object output can be compared
// without relying on private TreeSupport state.
static TriangleMesh critical_regions_fixture()
{
    TriangleMesh result = make_cube(20.0, 20.0, 4.0);

    TriangleMesh ordinary_shelf = make_cube(22.0, 20.0, 0.8);
    ordinary_shelf.translate(-1.0, 0.0, 3.6); // overlaps the base by 0.4 mm
    result.merge(ordinary_shelf);

    TriangleMesh stem = make_cube(6.0, 6.0, 8.0);
    stem.translate(41.0, 7.0, 0.0); // centered under the cap: x=41..47
    result.merge(stem);

    TriangleMesh cantilever_cap = make_cube(28.0, 28.0, 0.8);
    cantilever_cap.translate(30.0, -4.0, 7.6); // overlaps the stem by 0.4 mm
    result.merge(cantilever_cap);
    return result;
}

static bool segment_intersects_xy_window(const Point3 &a, const Point3 &b, const Point &center_offset,
                                          double min_x, double max_x, double min_y, double max_y)
{
    const double ax = unscale<double>(a.x() + center_offset.x());
    const double ay = unscale<double>(a.y() + center_offset.y());
    const double bx = unscale<double>(b.x() + center_offset.x());
    const double by = unscale<double>(b.y() + center_offset.y());
    const double dx = bx - ax;
    const double dy = by - ay;
    double t_min = 0.0;
    double t_max = 1.0;
    const auto clip = [&t_min, &t_max](double p, double q) {
        if (std::abs(p) <= 1e-12)
            return q >= 0.0;
        const double r = q / p;
        if (p < 0.0) {
            if (r > t_max) return false;
            if (r > t_min) t_min = r;
        } else {
            if (r < t_min) return false;
            if (r < t_max) t_max = r;
        }
        return true;
    };
    return clip(-dx, ax - min_x) && clip(dx, max_x - ax) &&
           clip(-dy, ay - min_y) && clip(dy, max_y - ay);
}

static size_t support_segments_in_window(const Print &print, const Point &center_offset,
                                         double min_x, double max_x, double min_y, double max_y)
{
    size_t count = 0;
    for (const SupportLayer *layer : print.objects().front()->support_layers()) {
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            for (size_t i = 1; i < path.polyline.points.size(); ++i) {
                if (segment_intersects_xy_window(path.polyline.points[i - 1], path.polyline.points[i], center_offset,
                                                 min_x, max_x, min_y, max_y)) {
                    ++count;
                    break;
                }
            }
        });
    }
    return count;
}

static CriticalRegionEvidence observe(bool critical_only)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    // The ordinary shelf extends left of X=0. Keep both regions and their support
    // branches inside the bed so boundary clipping cannot erase the shelf witness.
    config.set_deserialize_strict({
        { "printable_area",               "-100x-100,200x-100,200x200,-100x200" },
        { "enable_support",                1 },
        { "support_type",                  "tree(auto)" },
        { "support_style",                 "tree_slim" },
        { "support_on_build_plate_only",   0 },
        { "support_critical_regions_only", critical_only },
        { "support_remove_small_overhang", 0 },
        { "support_threshold_angle",       30 },
        { "support_top_z_distance",        0.2 },
        { "support_interface_top_layers",  0 },
        { "support_interface_bottom_layers", 0 },
        { "max_bridge_length",              0.0 },
        { "bridge_no_support",              0 },
        { "thick_bridges",                  0 },
        { "tree_support_branch_distance",  5.0 },
        { "tree_support_branch_diameter",  2.0 },
        { "tree_support_branch_angle",     40.0 },
        { "support_line_width",            0.4 },
        { "line_width",                    0.42 },
        { "outer_wall_line_width",         0.42 },
        { "inner_wall_line_width",         0.42 },
        { "wall_generator",                "classic" },
        { "nozzle_diameter",               "0.4" },
        { "layer_height",                  0.2 },
        { "initial_layer_print_height",    0.2 },
        { "raft_layers",                   0 },
        { "brim_width",                    0.0 },
        { "skirt_loops",                   0 },
        { "use_relative_e_distances",      true },
        { "before_layer_change_gcode",     "G92 E0\n" },
    });

    Print print;
    Model model;
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(critical_regions_fixture());
    init_print(std::move(meshes), print, model, config, nullptr, false);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.process();
    REQUIRE(!print.objects().empty());
    const PrintObject &object = *print.objects().front();
    const Points points = support_points(print);
    CriticalRegionEvidence result;
    result.total_points = points.size();
    const Point &center_offset = object.center_offset();
    // The shelf's exposed one-millimetre band is x in (-1,0).  The cap's outer band
    // x in (30,40.5) is disjoint from that shelf and is the independent 11 mm cantilever
    // witness. Segment intersection also catches a path whose vertices straddle a window.
    result.ordinary_overhang_segments = support_segments_in_window(print, center_offset, -1.1, -0.1, 2.0, 18.0);
    result.cantilever_segments = support_segments_in_window(print, center_offset, 30.0, 40.5, -3.0, 23.0);
    REQUIRE(result.total_points > 0);
    return result;
}

} // namespace tree_support_critical_regions_contracts

TEST_CASE("Critical tree support keeps cantilevers and removes ordinary overhangs",
          "[TreeSupport][SupportCriticalRegionsOnly]")
{
    using namespace tree_support_critical_regions_contracts;
    const CriticalRegionEvidence all_regions = observe(false);
    const CriticalRegionEvidence critical_only = observe(true);

    // Both regions must be reachable in the unfiltered public support output.
    REQUIRE(all_regions.ordinary_overhang_segments > 0);
    REQUIRE(all_regions.cantilever_segments > 0);
    REQUIRE(critical_only.total_points > 0);
    REQUIRE(critical_only.cantilever_segments > 0);
    // support_critical_regions_only clears ordinary overhangs but retains source-classified
    // cantilevers.  The windows are disjoint and derived from the fixture dimensions.
    REQUIRE(critical_only.ordinary_overhang_segments == 0);
}

} // namespace

namespace tree_support_interactions_contracts {

struct TreeSupportInteractionEvidence {
    size_t nonempty_layers = 0;
    size_t path_count = 0;
    size_t closed_nonfirst_loop_count = 0;
    size_t first_layer_path_count = 0;
    double first_layer_area_mm2 = 0.0;
    double first_layer_length_mm = 0.0;
    double total_length_mm = 0.0;
    bool finite = true;
};

static bool is_closed_loop(const ExtrusionLoop &loop)
{
    if (loop.paths.empty())
        return false;
    for (const ExtrusionPath &path : loop.paths)
        if (path.polyline.points.size() < 2)
            return false;
    for (size_t i = 1; i < loop.paths.size(); ++i)
        if (loop.paths[i - 1].last_point3() != loop.paths[i].first_point3())
            return false;
    return loop.paths.back().last_point3() == loop.paths.front().first_point3();
}

static size_t closed_loop_count(const ExtrusionEntity &entity)
{
    if (const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(&entity)) {
        size_t count = 0;
        for (const ExtrusionEntity *child : collection->entities)
            if (child != nullptr)
                count += closed_loop_count(*child);
        return count;
    }
    if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(&entity)) {
        if (is_closed_loop(*loop))
            return 1;
    }
    return 0;
}

static double support_area_mm2(const ExPolygons &polygons)
{
    double area = 0.0;
    for (const ExPolygon &polygon : polygons)
        area += std::abs(polygon.area());
    return unscale<double>(unscale<double>(area));
}

static TreeSupportInteractionEvidence observe_tree_support(const TriangleMesh &mesh, bool auto_brim, int wall_count,
                                                           double tree_brim_width_mm = 16.0)
{
    Print print;
    slice_with_tree_support(mesh, print, "tree_slim", 30, 0, 0, {
        { "printable_area",                "-100x-100,200x-100,200x200,-100x200" },
        { "initial_layer_print_height",    0.2 },
        { "tree_support_auto_brim",        auto_brim },
        { "tree_support_brim_width",       tree_brim_width_mm },
        { "tree_support_wall_count",       wall_count },
        { "support_base_pattern",          "rectilinear" },
        { "support_critical_regions_only",  false },
        { "support_remove_small_overhang",  0 },
        { "support_interface_top_layers",  0 },
        { "support_interface_bottom_layers", 0 },
        { "support_threshold_angle",        30 },
        { "support_line_width",              0.4 },
        { "line_width",                      0.4 },
        { "nozzle_diameter",                 "0.4" },
        { "raft_layers",                     0 },
    });
    REQUIRE(print.objects().size() == 1);

    TreeSupportInteractionEvidence result;
    const PrintObject &object = *print.objects().front();
    for (const SupportLayer *layer : object.support_layers()) {
        size_t layer_path_count = 0;
        double layer_length_mm = 0.0;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            ++layer_path_count;
            const double length_mm = unscale<double>(path.length());
            result.finite = result.finite && std::isfinite(length_mm) && length_mm > 0.0;
            layer_length_mm += length_mm;
        });
        if (layer_path_count == 0)
            continue;

        ++result.nonempty_layers;
        result.path_count += layer_path_count;
        result.total_length_mm += layer_length_mm;
        if (result.first_layer_path_count == 0) {
            result.first_layer_path_count = layer_path_count;
            result.first_layer_area_mm2 = support_area_mm2(layer->base_areas);
            result.first_layer_length_mm = layer_length_mm;
        } else {
            for (const ExtrusionEntity *entity : layer->support_fills.entities)
                if (entity != nullptr)
                    result.closed_nonfirst_loop_count += closed_loop_count(*entity);
        }
    }
    result.finite = result.finite && std::isfinite(result.first_layer_area_mm2) &&
        std::isfinite(result.first_layer_length_mm) && std::isfinite(result.total_length_mm);
    return result;
}

static TriangleMesh interaction_fixture()
{
    return scaled_z(TestMesh::overhang, 1.0f, 0.5f);
}

} // namespace tree_support_interactions_contracts

TEST_CASE("Tree support auto brim and wall loops change public support geometry",
          "[TreeSupport][TreeSupportInteractions]")
{
    using namespace tree_support_interactions_contracts;
    const TriangleMesh mesh = interaction_fixture();
    const TreeSupportInteractionEvidence auto_brim = observe_tree_support(mesh, true, 0);
    const TreeSupportInteractionEvidence explicit_brim = observe_tree_support(mesh, false, 0);
    const TreeSupportInteractionEvidence one_wall = observe_tree_support(mesh, true, 1);
    const TreeSupportInteractionEvidence two_walls = observe_tree_support(mesh, true, 2);

    for (const TreeSupportInteractionEvidence &evidence : { auto_brim, explicit_brim, one_wall, two_walls }) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.nonempty_layers > 0);
        REQUIRE(evidence.first_layer_path_count > 0);
        REQUIRE(evidence.first_layer_area_mm2 > 0.0);
        REQUIRE(evidence.first_layer_length_mm > 0.0);
        REQUIRE(evidence.path_count > 0);
        REQUIRE(evidence.total_length_mm > 0.0);
    }

    // Auto-brim is bounded by MAX_BRANCH_RADIUS_FIRST_LAYER (12 mm), while the explicit
    // 16 mm setting is applied directly by draw_circles() on the first support layer.
    REQUIRE(explicit_brim.first_layer_area_mm2 > auto_brim.first_layer_area_mm2 * 1.01);
    // wall_count=2 reaches the second _make_loops() offset and therefore emits more support
    // loops than the explicit one-wall mode on this same public fixture. The zero/auto row is
    // retained as a finite positive control; zero explicitly permits infill-only output.
    REQUIRE(one_wall.closed_nonfirst_loop_count > 0);
    REQUIRE(two_walls.closed_nonfirst_loop_count > one_wall.closed_nonfirst_loop_count);
}

namespace belt_tree_landing_contracts {

struct GCodeEvidence {
    size_t support_e_lines = 0;
    size_t support_extrusion_moves = 0;
    size_t support_z_moves = 0;
    size_t positive_z_travels = 0;
    size_t support_e_only_moves = 0;
    size_t quantized_stationary_moves = 0;
    size_t invalid_support_moves = 0;
    double positive_e_mm = 0.0;
    double spatial_distance_mm = 0.0;
    bool finite = true;
};

struct Evidence {
    size_t point_count = 0;
    size_t nonempty_layers = 0;
    size_t zero_material_paths = 0;
    double total_path_mm = 0.0;
    double total_extrusion_mm3 = 0.0;
    double lowest_print_z = std::numeric_limits<double>::max();
    double lowest_plane_gap_mm = std::numeric_limits<double>::max();
    double lowest_nominal_plane_gap_mm = std::numeric_limits<double>::max();
    bool finite = true;
    size_t invalid_paths = 0;
    double first_bad_length_mm = 0.0;
    double first_bad_volume_mm3 = 0.0;
    double first_bad_mm3_per_mm = 0.0;
    double first_bad_width = 0.0;
    double first_bad_height = 0.0;
    double first_bad_print_z = 0.0;
    size_t first_bad_point_count = 0;
    int first_bad_role = 0;
    bool first_bad_force_no_extrusion = false;
    GCodeEvidence gcode;
};

static std::string_view trim_gcode_comment(std::string_view comment)
{
    while (!comment.empty() && std::isspace(static_cast<unsigned char>(comment.front())))
        comment.remove_prefix(1);
    while (!comment.empty() && std::isspace(static_cast<unsigned char>(comment.back())))
        comment.remove_suffix(1);
    return comment;
}

static GCodeEvidence parse_support_gcode(const std::string &gcode, const DynamicPrintConfig &config)
{
    GCodeEvidence result;
    GCodeReader reader;
    reader.apply_config(config);
    std::string active_role;
    reader.parse_buffer(gcode, [&result, &active_role](GCodeReader &state, const GCodeReader::GCodeLine &line) {
        const std::string_view comment = trim_gcode_comment(line.comment());
        if (comment.rfind("TYPE:", 0) == 0)
            active_role.assign(comment.substr(5));

        const bool support_role = active_role == "Support" || active_role == "Support interface" ||
                                  active_role == "Support transition";
        const bool motion = line.cmd_is("G0") || line.cmd_is("G1") || line.cmd_is("G2") || line.cmd_is("G3");
        if (motion && line.dist_Z(state) > EPSILON &&
            (!line.has_e() || line.dist_E(state) <= 0.0))
            ++result.positive_z_travels;
        if (!support_role || !motion || !line.has_e())
            return;

        ++result.support_e_lines;
        const double de = line.dist_E(state);
        const double dx = line.dist_X(state);
        const double dy = line.dist_Y(state);
        const double dz = line.dist_Z(state);
        const double distance = std::hypot(std::hypot(dx, dy), dz);
        const bool finite = std::isfinite(de) && std::isfinite(dx) && std::isfinite(dy) &&
                            std::isfinite(dz) && std::isfinite(distance);
        const bool has_spatial_axis = line.has_x() || line.has_y() || line.has_z();
        result.finite = result.finite && finite;
        if (!finite) {
            ++result.invalid_support_moves;
            return;
        }
        if (de <= 0.0)
            return;
        // E-only unretraction can occur while TYPE:Support remains active. Tiny source
        // segments can also round to identical XYZ coordinates at export precision.
        // Record both separately; neither witnesses spatial support deposition.
        if (!has_spatial_axis) {
            ++result.support_e_only_moves;
            return;
        }
        if (distance <= EPSILON) {
            ++result.quantized_stationary_moves;
            return;
        }

        ++result.support_extrusion_moves;
        result.positive_e_mm += de;
        result.spatial_distance_mm += distance;
        if (std::abs(dz) > EPSILON)
            ++result.support_z_moves;
    });
    return result;
}

static TriangleMesh belt_tree_fixture()
{
    // The same leading-overhang geometry as the existing belt regression, with an explicit
    // transformed fin so support contacts remain in the belt slicing frame.
    TriangleMesh body = make_cube(20.0, 20.0, 20.0);
    TriangleMesh leading = make_cube(20.0, 20.0, 2.0);
    Transform3d shear = Transform3d::Identity();
    shear.matrix() << 1., 0., 0.,   0.,
                      0., 1., 0., -20.,
                      0., -1., 1., 38.,
                      0., 0., 0.,   1.;
    leading.transform(shear);
    body.merge(leading);
    return body;
}

static DynamicPrintConfig belt_tree_config(int wall_count, double floor_offset)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "printable_area",                 "-100x-100,300x-100,300x300,-100x300" },
        { "belt_printer",                   1 },
        { "belt_printer_infinite_y",        1 },
        { "belt_slice_rotation",            "x" },
        { "belt_slice_rotation_angle",      45 },
        { "belt_frame_tilt_decouple",        false },
        { "gcode_remap_x",                  "rev_x" },
        { "gcode_remap_y",                  "pos_z" },
        { "gcode_remap_z",                  "pos_y" },
        { "belt_support_floor_offset",     floor_offset },
        { "nozzle_diameter",               "1.0" },
        { "layer_height",                   0.8 },
        { "initial_layer_print_height",     0.8 },
        { "resolution",                     0.01 },
        { "enable_arc_fitting",             false },
        { "seam_gap",                       0.0 },
        { "min_layer_height",              "0.1" },
        { "max_layer_height",              "0.8" },
        { "initial_layer_line_width",       1.0 },
        { "line_width",                     1.0 },
        { "outer_wall_line_width",          1.0 },
        { "inner_wall_line_width",          1.0 },
        { "sparse_infill_line_width",       1.0 },
        { "internal_solid_infill_line_width", 1.0 },
        { "top_surface_line_width",         1.0 },
        { "skin_infill_line_width",         1.0 },
        { "skeleton_infill_line_width",     1.0 },
        { "bridge_line_width",              1.0 },
        { "skirt_loops",                    0 },
        { "brim_type",                      "no_brim" },
        { "brim_width",                     0.0 },
        { "raft_layers",                    0 },
        { "z_hop",                          0 },
        { "enable_support",                 1 },
        { "support_type",                   "tree(auto)" },
        { "support_style",                  "tree_slim" },
        { "support_on_build_plate_only",    0 },
        { "independent_support_layer_height", false },
        { "support_threshold_angle",        30 },
        { "support_top_z_distance",         0.2 },
        { "support_interface_top_layers",   0 },
        { "support_interface_bottom_layers",0 },
        { "support_base_pattern",            "rectilinear" },
        { "support_line_width",              1.5 },
        { "tree_support_branch_distance",   1.0 },
        { "tree_support_branch_diameter",   1.0 },
        { "tree_support_branch_angle",      60.0 },
        { "tree_support_wall_count",        wall_count },
        { "tree_support_auto_brim",         false },
        { "tree_support_brim_width",        0.0 },
        { "max_bridge_length",              0.0 },
        { "bridge_no_support",              0 },
        { "thick_bridges",                  0 },
        { "machine_start_gcode",            "T[initial_tool]\n" },
        { "layer_change_gcode",             "G92 E0\n" },
        { "use_relative_e_distances",       true },
    });
    return config;
}

static Evidence observe(int wall_count, double floor_offset)
{
    Print print;
    Model model;
    const DynamicPrintConfig config = belt_tree_config(wall_count, floor_offset);
    init_print({ belt_tree_fixture() }, print, model, config);
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front()->instances.size() == 1);
    model.objects.front()->instances.front()->set_offset(Vec3d(100., 100., 0.));
    print.apply(model, config);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.set_status_silent();
    print.process();

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    const auto &slicing = object.slicing_parameters();
    REQUIRE(std::abs(slicing.belt_floor_shear_factor) > EPSILON);
    REQUIRE(slicing.belt_floor_from_axis == 1);
    Evidence result;
    for (const SupportLayer *layer : object.support_layers()) {
        bool layer_has_physical_path = false;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            const double length_mm = unscale<double>(path.length());
            const double volume_mm3 = path.mm3_per_mm * length_mm;
            const bool finite_values = std::isfinite(length_mm) && std::isfinite(volume_mm3) &&
                std::isfinite(path.mm3_per_mm) && std::isfinite(double(path.width)) &&
                std::isfinite(double(path.height));
            const bool flow_metadata_valid = finite_values && path.mm3_per_mm > 0.0 &&
                path.width > 0.0f && path.height > 0.0f && path.polyline.is_valid();
            const bool nonnegative_length = finite_values && length_mm >= 0.0;
            const bool physical_path = flow_metadata_valid && nonnegative_length &&
                length_mm > 0.0 && volume_mm3 > 0.0;

            // Record invalid metadata before classifying a zero-material path. This keeps
            // negative/nonfinite regressions visible instead of silently filtering them.
            if (!flow_metadata_valid || !nonnegative_length) {
                if (result.invalid_paths == 0) {
                    result.first_bad_length_mm = length_mm;
                    result.first_bad_volume_mm3 = volume_mm3;
                    result.first_bad_mm3_per_mm = path.mm3_per_mm;
                    result.first_bad_width = path.width;
                    result.first_bad_height = path.height;
                    result.first_bad_print_z = layer->print_z;
                    result.first_bad_point_count = path.polyline.points.size();
                    result.first_bad_role = static_cast<int>(path.role());
                    result.first_bad_force_no_extrusion = path.is_force_no_extrusion();
                }
                ++result.invalid_paths;
                result.finite = false;
                return;
            }

            if (!physical_path) {
                ++result.zero_material_paths;
                return;
            }

            result.finite = result.finite && finite_values;
            if (!layer_has_physical_path) {
                layer_has_physical_path = true;
                ++result.nonempty_layers;
                result.lowest_print_z = std::min(result.lowest_print_z, double(layer->print_z));
            }
            result.total_path_mm += length_mm;
            result.total_extrusion_mm3 += volume_mm3;
            result.point_count += path.polyline.points.size();
            for (const Point3 &point : path.polyline.points) {
                const Point xy = point.to_point();
                // For the explicit X/45 degree belt, the source plane equation is
                // shear*Y + z_shift + configured floor offset. This remains an
                // independent test-owned calculation.
                const double axis_position = unscale<double>(xy.y());
                const double nominal_plane_z = slicing.belt_floor_shear_factor * axis_position +
                    slicing.belt_floor_z_shift;
                const double nominal_gap = double(layer->print_z) - nominal_plane_z;
                const double gap = nominal_gap - floor_offset;
                result.finite = result.finite && std::isfinite(gap) && std::isfinite(nominal_gap);
                result.lowest_plane_gap_mm = std::min(result.lowest_plane_gap_mm, gap);
                result.lowest_nominal_plane_gap_mm = std::min(result.lowest_nominal_plane_gap_mm, nominal_gap);
            }
        });
    }

    // Exported support moves are the physical contract. Measure full XYZ distance;
    // the canonical belt transform keeps machine Z fixed during each planar layer.
    result.gcode = parse_support_gcode(Slic3r::Test::gcode(print), config);
    result.finite = result.finite && result.gcode.finite;
    return result;
}

} // namespace belt_tree_landing_contracts

TEST_CASE("Belt tree support floor offset shifts public support landing",
          "[TreeSupport][Belt][BeltTreeLanding]")
{
    using namespace belt_tree_landing_contracts;
    const Evidence one_wall = observe(1, 0.0);
    const Evidence two_walls = observe(2, 0.0);
    const Evidence lower_floor = observe(2, -5.0);
    const Evidence raised_floor = observe(2, 5.0);

    size_t row = 0;
    for (const Evidence &evidence : { one_wall, two_walls, lower_floor, raised_floor }) {
        INFO("row=" << row << " invalid_paths=" << evidence.invalid_paths
             << " zero_material_paths=" << evidence.zero_material_paths
             << " first_bad_length_mm=" << evidence.first_bad_length_mm
             << " first_bad_volume_mm3=" << evidence.first_bad_volume_mm3
             << " mm3_per_mm=" << evidence.first_bad_mm3_per_mm
             << " width=" << evidence.first_bad_width << " height=" << evidence.first_bad_height
             << " print_z=" << evidence.first_bad_print_z
             << " point_count=" << evidence.first_bad_point_count << " role=" << evidence.first_bad_role
             << " support_extrusion_moves=" << evidence.gcode.support_extrusion_moves
             << " support_z_moves=" << evidence.gcode.support_z_moves
             << " positive_z_travels=" << evidence.gcode.positive_z_travels
             << " support_e_only_moves=" << evidence.gcode.support_e_only_moves
             << " quantized_stationary_moves=" << evidence.gcode.quantized_stationary_moves
             << " support_e_lines=" << evidence.gcode.support_e_lines
             << " invalid_support_moves=" << evidence.gcode.invalid_support_moves
             << " positive_e_mm=" << evidence.gcode.positive_e_mm
             << " spatial_distance_mm=" << evidence.gcode.spatial_distance_mm);
        REQUIRE(evidence.finite);
        REQUIRE(evidence.nonempty_layers > 0);
        REQUIRE(evidence.point_count > 2);
        REQUIRE(evidence.total_path_mm > 0.0);
        REQUIRE(evidence.total_extrusion_mm3 > 0.0);
        REQUIRE(std::isfinite(evidence.lowest_print_z));
        REQUIRE(std::isfinite(evidence.lowest_plane_gap_mm));
        REQUIRE(evidence.lowest_plane_gap_mm > -0.8);
        CHECK(evidence.lowest_plane_gap_mm < 0.8 + EPSILON);
        REQUIRE(evidence.gcode.finite);
        REQUIRE(evidence.gcode.support_extrusion_moves > 0);
        // Inverse X/45 rotation, Y/Z swap, then the 45-degree machine shear
        // give machine Z = sqrt(2) * slicing Z. It is constant within each
        // support layer; advancing the belt occurs between layers (z_hop=0).
        CHECK(evidence.gcode.support_z_moves == 0);
        REQUIRE(evidence.gcode.positive_z_travels > 0);
        REQUIRE(evidence.gcode.invalid_support_moves == 0);
        REQUIRE(std::isfinite(evidence.gcode.positive_e_mm));
        REQUIRE(std::isfinite(evidence.gcode.spatial_distance_mm));
        REQUIRE(evidence.gcode.positive_e_mm > 0.0);
        REQUIRE(evidence.gcode.spatial_distance_mm > EPSILON);
        ++row;
    }
    // Wall count changes the emitted support geometry.
    CHECK(std::abs(two_walls.total_path_mm - one_wall.total_path_mm) > 0.05);
    // Compare landing against a fixed plane: branch endpoints may move along the
    // sloped floor, so their raw slicing Z need not change monotonically. Each
    // landing has at most one 0.8 mm layer of discretization, hence 1.6 mm for
    // the difference between two rows. The reference excludes the row's offset.
    CAPTURE(two_walls.lowest_nominal_plane_gap_mm, lower_floor.lowest_nominal_plane_gap_mm,
            raised_floor.lowest_nominal_plane_gap_mm);
    CHECK_THAT(lower_floor.lowest_nominal_plane_gap_mm,
               Catch::Matchers::WithinAbs(two_walls.lowest_nominal_plane_gap_mm - 5.0, 1.6 + EPSILON));
    CHECK_THAT(raised_floor.lowest_nominal_plane_gap_mm,
               Catch::Matchers::WithinAbs(two_walls.lowest_nominal_plane_gap_mm + 5.0, 1.6 + EPSILON));
}

namespace organic_tree_density_contracts {

struct OrganicDensityEvidence {
    size_t nonempty_layers = 0;
    size_t path_count = 0;
    double total_length_mm = 0.0;
    double highest_layer_print_z = -std::numeric_limits<double>::infinity();
    double highest_layer_coverage_area_mm2 = 0.0;
    bool finite = true;
};

// Keep the broad, flat cap and narrow vertical stem small enough for a focused test while
// leaving enough layers for organic branch propagation. The highest support layer is the same
// model layer for every row because geometry and all support-height settings are held constant.
static TriangleMesh cap_overhang_fixture()
{
    TriangleMesh model = make_cube(24.0, 24.0, 1.0);
    TriangleMesh stem  = make_cube(6.0, 6.0, 6.0);
    stem.translate(9.0, 9.0, 0.5);
    TriangleMesh cap   = make_cube(24.0, 24.0, 0.8);
    cap.translate(0.0, 0.0, 5.8);
    model.merge(stem);
    model.merge(cap);
    return model;
}

static double coverage_area_mm2(const Polygons &covered)
{
    const ExPolygons merged = union_ex(covered);
    double scaled_area = 0.0;
    for (const ExPolygon &polygon : merged)
        scaled_area += std::abs(polygon.area());
    return unscale<double>(unscale<double>(scaled_area));
}

static OrganicDensityEvidence observe(const char *top_rate, double branch_distance)
{
    Print print;
    slice_with_tree_support(cap_overhang_fixture(), print, "organic", 30, 0, 0, {
        { "printable_area",                    "-100x-100,200x-100,200x200,-100x200" },
        { "initial_layer_print_height",        0.2 },
        { "skirt_loops",                       0 },
        { "brim_type",                         "no_brim" },
        { "brim_width",                        0.0 },
        { "tree_support_auto_brim",            false },
        { "tree_support_brim_width",           0.0 },
        { "tree_support_top_rate",             top_rate },
        { "tree_support_branch_distance_organic", branch_distance },
        { "tree_support_branch_diameter_angle", 5.0 },
        { "tree_support_tip_diameter",          0.8 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_wall_count",            1 },
        { "support_base_pattern",               "hollow" },
        { "support_interface_top_layers",       0 },
        { "support_interface_bottom_layers",    0 },
        { "support_on_build_plate_only",        0 },
        { "support_threshold_angle",            30 },
        { "support_top_z_distance",             0.2 },
        { "support_line_width",                 0.4 },
        { "line_width",                         0.4 },
        { "nozzle_diameter",                    "0.4" },
        { "enable_arc_fitting",                false },
        { "resolution",                         0.01 },
        { "raft_layers",                        0 },
    });

    OrganicDensityEvidence result;
    for (const SupportLayer *layer : print.objects().front()->support_layers()) {
        if (layer == nullptr || !std::isfinite(double(layer->print_z))) {
            result.finite = false;
            continue;
        }

        size_t layer_paths = 0;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            const double length_mm = unscale<double>(path.length());
            ++layer_paths;
            ++result.path_count;
            result.total_length_mm += length_mm;
            if (!std::isfinite(length_mm) || length_mm <= 0.0)
                result.finite = false;
        });
        if (layer_paths == 0)
            continue;
        ++result.nonempty_layers;

        result.highest_layer_print_z = std::max(result.highest_layer_print_z, double(layer->print_z));
    }

    // Offset only the top layer's paths; lower layers do not contribute to this oracle.
    Polygons highest_coverage;
    for (const SupportLayer *layer : print.objects().front()->support_layers())
        if (layer != nullptr && std::abs(layer->print_z - result.highest_layer_print_z) <= EPSILON)
            layer->support_fills.polygons_covered_by_width(highest_coverage, float(SCALED_EPSILON));
    result.highest_layer_coverage_area_mm2 = coverage_area_mm2(highest_coverage);
    result.finite = result.finite && std::isfinite(result.total_length_mm);
    result.finite = result.finite && std::isfinite(result.highest_layer_print_z);
    result.finite = result.finite && std::isfinite(result.highest_layer_coverage_area_mm2);
    return result;
}

} // namespace organic_tree_density_contracts

TEST_CASE("Organic tree top rate changes physical highest-layer support coverage",
          "[TreeSupport][OrganicTreeDensity]")
{
    using namespace organic_tree_density_contracts;
    const OrganicDensityEvidence sparse = observe("5%", 1.0);
    const OrganicDensityEvidence dense  = observe("35%", 1.0);

    for (const OrganicDensityEvidence &evidence : { sparse, dense }) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.nonempty_layers > 0);
        REQUIRE(evidence.path_count > 0);
        REQUIRE(evidence.total_length_mm > 0.0);
        REQUIRE(std::isfinite(evidence.highest_layer_print_z));
        REQUIRE(evidence.highest_layer_print_z > 0.0);
        REQUIRE(evidence.highest_layer_coverage_area_mm2 > 0.0);
    }
    CHECK_THAT(dense.highest_layer_print_z,
               Catch::Matchers::WithinAbs(sparse.highest_layer_print_z, EPSILON));
    // TreeSupport3D derives a shorter initial connect length from the higher top-rate value.
    // Unioned path-width coverage measures physical support footprint, independent of path
    // tessellation or ordering.
    REQUIRE(dense.highest_layer_coverage_area_mm2 > sparse.highest_layer_coverage_area_mm2 + 0.01);
}

TEST_CASE("Organic tree branch distance changes physical highest-layer support coverage",
          "[TreeSupport][OrganicTreeDensity]")
{
    using namespace organic_tree_density_contracts;
    const OrganicDensityEvidence close = observe("30%", 1.0);
    const OrganicDensityEvidence far   = observe("30%", 10.0);

    for (const OrganicDensityEvidence &evidence : { close, far }) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.nonempty_layers > 0);
        REQUIRE(evidence.path_count > 0);
        REQUIRE(evidence.total_length_mm > 0.0);
        REQUIRE(std::isfinite(evidence.highest_layer_print_z));
        REQUIRE(evidence.highest_layer_print_z > 0.0);
        REQUIRE(evidence.highest_layer_coverage_area_mm2 > 0.0);
    }
    CHECK_THAT(close.highest_layer_print_z,
               Catch::Matchers::WithinAbs(far.highest_layer_print_z, EPSILON));
    // The non-roof organic path uses branch_distance_organic for line spacing, so the close
    // setting must retain a larger physical footprint on the same cap.
    REQUIRE(close.highest_layer_coverage_area_mm2 > far.highest_layer_coverage_area_mm2 + 0.01);
}


namespace tree_support_thick_bridge_contracts {

struct Evidence {
    size_t support_points = 0;
    size_t positive_paths = 0;
    size_t bridge_segments = 0;
    size_t bridge_surface_count = 0;
    double bridge_support_area_mm2 = 0.0;
    double total_length_mm = 0.0;
    bool finite = true;
};

static double expolygons_area_mm2(const ExPolygons &polygons)
{
    double scaled_area = 0.0;
    for (const ExPolygon &polygon : polygons)
        scaled_area += std::abs(polygon.area());
    return unscale<double>(unscale<double>(scaled_area));
}

// The 20 mm roof is supported only at its two four-millimetre end pillars.  Its
// x=4..16 middle window is an analytic, horizontally unsupported bridge region.
static TriangleMesh thick_bridge_fixture()
{
    TriangleMesh result = make_cube(4.0, 8.0, 4.0);
    TriangleMesh right_pillar = make_cube(4.0, 8.0, 4.0);
    right_pillar.translate(16.0, 0.0, 0.0);
    result.merge(right_pillar);

    // Overlap the pillars by one layer to avoid a coplanar mesh join.
    TriangleMesh roof = make_cube(20.0, 8.0, 0.6);
    roof.translate(0.0, 0.0, 3.8);
    result.merge(roof);
    return result;
}

static Evidence observe(bool thick_bridges)
{
    Print print;
    slice_with_tree_support(thick_bridge_fixture(), print, "tree_slim", 30, 0, 0, {
        { "printable_area",                "-100x-100,200x-100,200x200,-100x200" },
        { "support_top_z_distance",        0.2 },
        { "support_interface_top_layers",  0 },
        { "support_interface_bottom_layers", 0 },
        { "support_remove_small_overhang", 0 },
        { "support_critical_regions_only", false },
        { "support_on_build_plate_only",   0 },
        { "bridge_no_support",              0 },
        { "max_bridge_length",              0.0 },
        // A round bridge is about 0.447 mm thick at this flow, extending below
        // the 0.4 mm layer-plus-gap boundary so trimming has a positive margin.
        { "bridge_flow",                    1.25 },
        { "thick_bridges",                  thick_bridges },
        { "support_line_width",             0.4 },
        { "line_width",                     0.4 },
        { "outer_wall_line_width",          0.4 },
        { "inner_wall_line_width",          0.4 },
        { "nozzle_diameter",                "0.4" },
        { "brim_type",                      "no_brim" },
        { "brim_width",                     0.0 },
        { "skirt_loops",                    0 },
        { "raft_layers",                    0 },
        { "enable_arc_fitting",             false },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    Evidence result;
    result.support_points = support_points(print).size();
    const Point &center_offset = object.center_offset();
    result.bridge_segments = tree_support_critical_regions_contracts::support_segments_in_window(
        print, center_offset, 4.5, 15.5, 0.5, 7.5);
    const ExPolygon bridge_window({ Point::new_scale(4.5, 0.5) - center_offset,
                                    Point::new_scale(15.5, 0.5) - center_offset,
                                    Point::new_scale(15.5, 7.5) - center_offset,
                                    Point::new_scale(4.5, 7.5) - center_offset });
    // The fixture's roof middle must be represented as a public bottom-bridge
    // surface before the support trimming oracle is meaningful.
    for (const Layer *layer : object.layers())
        for (const LayerRegion *region : layer->regions())
            for (const Surface &surface : region->fill_surfaces.surfaces)
                if (surface.surface_type == stBottomBridge &&
                    expolygons_area_mm2(intersection_ex(ExPolygons{ surface.expolygon }, bridge_window)) > 0.0)
                    ++result.bridge_surface_count;
    for (const SupportLayer *layer : object.support_layers()) {
        if (layer == nullptr)
            result.finite = false;
        else {
            // Legacy tree support exposes its footprint through extrusion paths.
            Polygons bridge_covered;
            layer->support_fills.polygons_covered_by_width(bridge_covered, float(SCALED_EPSILON));
            result.bridge_support_area_mm2 +=
                expolygons_area_mm2(intersection_ex(union_ex(bridge_covered), bridge_window));
            for_each_extrusion_path(layer->support_fills, [&result](const ExtrusionPath &path) {
                const double length_mm = unscale<double>(path.length());
                result.finite = result.finite && std::isfinite(length_mm);
                if (std::isfinite(length_mm) && length_mm > 0.0) {
                    ++result.positive_paths;
                    result.total_length_mm += length_mm;
                }
            });
        }
    }
    result.finite = result.finite && std::isfinite(result.total_length_mm);
    return result;
}

} // namespace tree_support_thick_bridge_contracts

TEST_CASE("Tree support thick bridges change trimming under a positive gap",
          "[TreeSupport][ThickBridges][SupportSettingsVariance]")
{
    using namespace tree_support_thick_bridge_contracts;
    const Evidence regular = observe(false);
    const Evidence thick   = observe(true);
    INFO("bridge support area: regular=" << regular.bridge_support_area_mm2
         << " thick=" << thick.bridge_support_area_mm2
         << "; intersecting segments: regular=" << regular.bridge_segments
         << " thick=" << thick.bridge_segments);

    for (const Evidence &evidence : {regular, thick}) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.support_points > 0);
        REQUIRE(evidence.positive_paths > 0);
        REQUIRE(evidence.total_length_mm > 0.0);
        REQUIRE(evidence.bridge_surface_count > 0);
        REQUIRE(std::isfinite(evidence.bridge_support_area_mm2));
        REQUIRE(evidence.bridge_support_area_mm2 >= 0.0);
    }
    REQUIRE(regular.bridge_segments > 0);
    REQUIRE(regular.bridge_support_area_mm2 > 0.0);
    // The analytic x=4..16 roof middle is stBottomBridge.  With a positive
    // top gap, TreeSupport adds that surface to the trimming polygons when
    // thick_bridges is enabled, so the public extruded support area in the
    // bridge window must decrease. Path count alone cannot observe this.
    REQUIRE(thick.bridge_support_area_mm2 + 0.01 < regular.bridge_support_area_mm2);
}

namespace tree_support_raft_contact_contracts {

struct RaftContactEvidence {
    double contact_z = std::numeric_limits<double>::infinity();
    double footprint_area_mm2 = 0.0;
    double footprint_width_mm = 0.0;
    double footprint_height_mm = 0.0;
    bool finite = true;
};

static RaftContactEvidence observe(double raft_expansion)
{
    Print print;
    // Isolate the raft contact: overhanging caps also contribute tree bases to
    // support_islands, which can mask the expanded contact's outer bounds.
    slice_with_tree_support(make_cube(24.0, 24.0, 2.0), print, "organic", 30, 0, 3, {
        { "printable_area",                  "-100x-100,200x-100,200x200,-100x200" },
        { "support_on_build_plate_only",     1 },
        { "support_top_z_distance",          0.2 },
        { "support_interface_top_layers",    0 },
        { "support_interface_bottom_layers", 0 },
        { "support_remove_small_overhang",   0 },
        { "tree_support_auto_brim",          false },
        { "tree_support_brim_width",         0.0 },
        { "raft_expansion",                  raft_expansion },
        { "support_line_width",              0.4 },
        { "line_width",                      0.4 },
        { "nozzle_diameter",                 "0.4" },
        { "skirt_loops",                     0 },
        { "brim_width",                      0.0 },
        { "enable_arc_fitting",              false },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    RaftContactEvidence result;
    std::vector<ExPolygons> footprints;
    const double expected_contact_z = double(object.slicing_parameters().raft_contact_top_z);
    for (const SupportLayer *layer : object.support_layers()) {
        if (layer == nullptr || layer->support_islands.empty())
            continue;
        if (std::abs(double(layer->print_z) - expected_contact_z) > EPSILON)
            continue;
        footprints.push_back(layer->support_islands);
    }

    REQUIRE(std::isfinite(expected_contact_z));
    result.contact_z = expected_contact_z;
    REQUIRE(!footprints.empty());
    ExPolygons all_covered;
    for (const ExPolygons &footprint : footprints)
        all_covered.insert(all_covered.end(), footprint.begin(), footprint.end());
    const ExPolygons merged = union_ex(all_covered);
    REQUIRE(!merged.empty());
    double scaled_area = 0.0;
    for (const ExPolygon &polygon : merged)
        scaled_area += std::abs(polygon.area());
    const BoundingBox bbox = get_extents(merged);
    REQUIRE(bbox.defined);
    result.footprint_area_mm2 = unscale<double>(unscale<double>(scaled_area));
    result.footprint_width_mm = unscale<double>(bbox.max.x() - bbox.min.x());
    result.footprint_height_mm = unscale<double>(bbox.max.y() - bbox.min.y());
    result.finite = std::isfinite(result.footprint_area_mm2) &&
                    std::isfinite(result.footprint_width_mm) &&
                    std::isfinite(result.footprint_height_mm);
    return result;
}

} // namespace tree_support_raft_contact_contracts

TEST_CASE("Organic tree raft expansion changes the public contact footprint",
          "[TreeSupport][TreeSupport3D][TreeSupportRaftContact]")
{
    using namespace tree_support_raft_contact_contracts;
    const RaftContactEvidence unexpanded = observe(0.0);
    const RaftContactEvidence expanded   = observe(3.0);

    for (const RaftContactEvidence &evidence : {unexpanded, expanded}) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.footprint_area_mm2 > 0.0);
        REQUIRE(evidence.footprint_width_mm > 0.0);
        REQUIRE(evidence.footprint_height_mm > 0.0);
    }
    CHECK_THAT(expanded.contact_z, Catch::Matchers::WithinAbs(unexpanded.contact_z, EPSILON));
    // Expanding each side of the square contact by 3 mm adds 6 mm to both
    // dimensions; any common raft inflation cancels in the paired difference.
    REQUIRE_THAT(expanded.footprint_width_mm - unexpanded.footprint_width_mm,
                 Catch::Matchers::WithinAbs(6.0, 0.05));
    REQUIRE_THAT(expanded.footprint_height_mm - unexpanded.footprint_height_mm,
                 Catch::Matchers::WithinAbs(6.0, 0.05));
    REQUIRE(expanded.footprint_area_mm2 > unexpanded.footprint_area_mm2 * 1.15);
}

namespace tree_support_independent_layer_height_contracts {

struct LayerHeightEvidence {
    std::size_t active_layers = 0;
    std::size_t positive_layers = 0;
    std::size_t non_nominal_layers = 0;
    double max_height_delta = 0.0;
    bool finite = true;
};

static TriangleMesh compact_two_tier_mesh()
{
    TriangleMesh mesh = two_tier_mesh();
    mesh.scale(Vec3f(1.f, 1.f, 0.25f));
    return mesh;
}

static LayerHeightEvidence observe(bool independent)
{
    Print print;
    slice_with_tree_support(compact_two_tier_mesh(), print, "tree_slim", 30, 1, 0, {
        { "support_top_z_distance",          0.3 },
        { "initial_layer_print_height",       0.2 },
        { "independent_support_layer_height", independent },
        { "min_layer_height",                0.1 },
        { "max_layer_height",                0.35 },
        { "support_remove_small_overhang",   0 },
        { "support_interface_top_layers",    0 },
        { "support_interface_bottom_layers", 0 },
        { "tree_support_auto_brim",          false },
        { "tree_support_brim_width",         0.0 },
        { "support_line_width",              0.4 },
        { "line_width",                      0.4 },
        { "outer_wall_line_width",           0.4 },
        { "inner_wall_line_width",           0.4 },
        { "nozzle_diameter",                 "0.4" },
        { "skirt_loops",                     0 },
        { "brim_width",                      0.0 },
        { "enable_arc_fitting",              false },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    LayerHeightEvidence result;
    double previous_z = -std::numeric_limits<double>::infinity();
    for (const SupportLayer *layer : object.support_layers()) {
        REQUIRE(layer != nullptr);
        const double height = static_cast<double>(layer->height);
        const double print_z = static_cast<double>(layer->print_z);
        result.finite = result.finite && std::isfinite(height) && std::isfinite(print_z);
        if (height <= EPSILON || print_z <= EPSILON)
            continue;
        ++result.positive_layers;
        REQUIRE(print_z > previous_z);
        previous_z = print_z;
        REQUIRE(height >= 0.1 - 1e-5);
        REQUIRE(height <= 0.35 + 1e-5);
        result.max_height_delta = std::max(result.max_height_delta, std::abs(height - 0.2));
        if (std::abs(height - 0.2) > 0.02)
            ++result.non_nominal_layers;
        if (layer->has_extrusions())
            ++result.active_layers;
    }
    REQUIRE(result.positive_layers > 0);
    REQUIRE(result.active_layers > 0);
    REQUIRE(result.finite);
    return result;
}

} // namespace tree_support_independent_layer_height_contracts

TEST_CASE("Tree support independent layer height preserves a non-grid support interval",
          "[TreeSupport][TreeSupportLayerHeight][SupportSettingsVariance]")
{
    using namespace tree_support_independent_layer_height_contracts;
    const LayerHeightEvidence independent = observe(true);
    const LayerHeightEvidence synchronized = observe(false);

    REQUIRE(independent.finite);
    REQUIRE(synchronized.finite);
    REQUIRE(independent.active_layers > 0);
    REQUIRE(synchronized.active_layers > 0);
    // The compact two-tier fixture is the existing two-tier geometry scaled only in Z by 0.25: its
    // upper roof starts at z=4.0, so the 0.3 mm contact interval is separated from the build plate
    // without spending the original 16 mm of object height. The independent planner may split that
    // interval at its requested top gap, while the synchronized planner retains the pinned 0.2 mm grid.
    REQUIRE(independent.non_nominal_layers > 0);
    REQUIRE(independent.max_height_delta > 0.05);
    CHECK(synchronized.non_nominal_layers == 0);
    CHECK(synchronized.max_height_delta <= 0.02);
}


namespace tree_support_organic_profile_contracts {

struct SupportSlice {
    double print_z_mm = 0.0;
    ExPolygons islands;
};

struct ProfileEvidence {
    std::vector<SupportSlice> slices;
    size_t physical_extrusion_paths = 0;
    double highest_support_z = -std::numeric_limits<double>::infinity();
    double top_contact_area_mm2 = 0.0;
    double largest_lower_branch_area_mm2 = 0.0;
    size_t active_layers = 0;
};

static double support_area_mm2(const ExPolygons &islands)
{
    double scaled_area = 0.0;
    for (const ExPolygon &island : islands)
        scaled_area += std::abs(island.area());
    return unscale<double>(unscale<double>(scaled_area));
}

static constexpr double lower_region_ceiling_mm = 5.8 - 0.2 - 1.0;

// Read public support geometry on the existing cap-overhang fixture. Organic rows
// use support_islands unchanged; classic rows use base_areas plus physical extrusion
// footprints because classic TreeSupport does not populate support_islands.
// The branch comparison stays at least 1 mm below the cap's 5.8 mm bottom minus the
// configured 0.2 mm contact gap, outside the region shaped by the tip diameter.
struct ProfileOptions {
    const char *style = "organic";
    double organic_branch_diameter_mm = 2.0;
    double tip_diameter_mm = 0.8;
    double organic_branch_angle = 40.0;
    double preferred_angle = 25.0;
    double diameter_angle = 5.0;
    double classic_branch_angle = 40.0;
    double classic_branch_diameter_mm = 5.0;
    double classic_branch_distance_mm = 5.0;
    bool support_enabled = true;
    double support_line_width_mm = 0.4;
    double layer_height_mm = 0.2;
    double initial_layer_print_height_mm = 0.2;
};

static ExPolygons profile_geometry(const SupportLayer &layer, const ProfileOptions &options)
{
    if (std::string_view(options.style) == "organic")
        return layer.support_islands;

    // Classic TreeSupport keeps public branch polygons in base_areas and emits
    // roof/interface material as support_fills. roof_areas is protected, so
    // combine public base areas with the actual extrusion-width footprints.
    const Polygons physical_footprints = layer.support_fills.polygons_covered_by_width();
    return union_ex(layer.base_areas, physical_footprints);
}

static DynamicPrintConfig config_for(const ProfileOptions &options)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "enable_support",                  options.support_enabled },
        { "support_type",                    "tree(auto)" },
        { "support_style",                   options.style },
        { "use_relative_e_distances",         true },
        { "before_layer_change_gcode",       "" },
        { "layer_change_gcode",              "G92 E0\n" },
        { "support_on_build_plate_only",     0 },
        { "support_top_z_distance",          0.2 },
        { "layer_height",                   options.layer_height_mm },
        { "initial_layer_print_height",     options.initial_layer_print_height_mm },
        { "support_line_width",              options.support_line_width_mm },
        { "line_width",                      0.4 },
        { "nozzle_diameter",                 "0.4" },
        { "brim_type",                       "no_brim" },
        { "brim_width",                      0.0 },
        { "tree_support_brim_width",         0.0 },
        { "tree_support_auto_brim",          false },
        { "tree_support_top_rate",           "10%" },
        { "tree_support_branch_distance",     options.classic_branch_distance_mm },
        { "tree_support_branch_distance_organic", 5.0 },
        { "tree_support_branch_angle",        options.classic_branch_angle },
        { "tree_support_branch_angle_organic", options.organic_branch_angle },
        { "tree_support_angle_slow",          options.preferred_angle },
        { "tree_support_branch_diameter",     options.classic_branch_diameter_mm },
        { "tree_support_branch_diameter_organic", options.organic_branch_diameter_mm },
        { "tree_support_branch_diameter_angle", options.diameter_angle },
        { "tree_support_tip_diameter",       options.tip_diameter_mm },
        { "tree_support_wall_count",         1 },
        { "support_base_pattern",            "hollow" },
        { "support_interface_top_layers",    0 },
        { "support_interface_bottom_layers", 0 },
        { "support_threshold_angle",         30 },
        { "skirt_loops",                     0 },
        { "enable_arc_fitting",              false },
        { "resolution",                      0.01 },
        { "raft_layers",                     0 },
    });
    return config;
}

static void init_cap_overhang_print(Print &print, Model &model, const DynamicPrintConfig &config)
{
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(organic_tree_density_contracts::cap_overhang_fixture());
    init_print(std::move(meshes), print, model, config, nullptr, false);
}

static ProfileEvidence observe(const ProfileOptions &options)
{
    const DynamicPrintConfig config = config_for(options);
    Print print;
    Model model;
    init_cap_overhang_print(print, model, config);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.process();

    REQUIRE(print.objects().size() == 1);
    ProfileEvidence result;
    const auto layers = print.objects().front()->support_layers();
    for (const SupportLayer *layer : layers) {
        REQUIRE(layer != nullptr);
        ExPolygons geometry = profile_geometry(*layer, options);
        for_each_extrusion_path(layer->support_fills, [&result](const ExtrusionPath &path) {
            if (path.length() > 0 && path.mm3_per_mm > 0.0)
                ++result.physical_extrusion_paths;
        });
        if (geometry.empty())
            continue;
        const double z = static_cast<double>(layer->print_z);
        result.slices.push_back({z, std::move(geometry)});
        result.highest_support_z = std::max(result.highest_support_z, z);
        ++result.active_layers;
        if (z > 0.0 && z < lower_region_ceiling_mm)
            result.largest_lower_branch_area_mm2 = std::max(
                result.largest_lower_branch_area_mm2, support_area_mm2(result.slices.back().islands));
    }
    std::stable_sort(result.slices.begin(), result.slices.end(), [](const SupportSlice &lhs, const SupportSlice &rhs) {
        return lhs.print_z_mm < rhs.print_z_mm;
    });
    if (options.support_enabled) {
        INFO("style=" << options.style
             << " support_enabled=" << options.support_enabled
             << " organic_branch_angle=" << options.organic_branch_angle
             << " preferred_angle=" << options.preferred_angle
             << " classic_branch_angle=" << options.classic_branch_angle
             << " classic_branch_diameter_mm=" << options.classic_branch_diameter_mm
             << " classic_branch_distance_mm=" << options.classic_branch_distance_mm
             << " organic_branch_diameter_mm=" << options.organic_branch_diameter_mm
             << " tip_diameter_mm=" << options.tip_diameter_mm
             << " diameter_angle=" << options.diameter_angle
             << " geometry_slices=" << result.slices.size()
             << " physical_extrusion_paths=" << result.physical_extrusion_paths);
        REQUIRE(result.active_layers > 0);
        REQUIRE(result.physical_extrusion_paths > 0);
        REQUIRE_FALSE(result.slices.empty());
        result.top_contact_area_mm2 = support_area_mm2(result.slices.back().islands);
    }
    return result;
}

static ProfileEvidence observe(double branch_diameter_mm, double tip_diameter_mm)
{
    ProfileOptions options;
    options.organic_branch_diameter_mm = branch_diameter_mm;
    options.tip_diameter_mm = tip_diameter_mm;
    return observe(options);
}

static double sliced_geometry_difference_mm2(const ProfileEvidence &lhs, const ProfileEvidence &rhs,
                                             double ceiling_mm = std::numeric_limits<double>::infinity())
{
    double total_difference_mm2 = 0.0;
    size_t left = 0, right = 0;
    while (left < lhs.slices.size() || right < rhs.slices.size()) {
        if (right == rhs.slices.size() ||
            (left < lhs.slices.size() && lhs.slices[left].print_z_mm < rhs.slices[right].print_z_mm - EPSILON)) {
            const SupportSlice &slice = lhs.slices[left++];
            if (slice.print_z_mm < ceiling_mm)
                total_difference_mm2 += support_area_mm2(slice.islands);
        } else if (left == lhs.slices.size() ||
                   rhs.slices[right].print_z_mm < lhs.slices[left].print_z_mm - EPSILON) {
            const SupportSlice &slice = rhs.slices[right++];
            if (slice.print_z_mm < ceiling_mm)
                total_difference_mm2 += support_area_mm2(slice.islands);
        } else {
            const SupportSlice &a = lhs.slices[left++];
            const SupportSlice &b = rhs.slices[right++];
            if (a.print_z_mm < ceiling_mm)
                total_difference_mm2 += support_area_mm2(xor_ex(a.islands, b.islands));
        }
    }
    return total_difference_mm2;
}

} // namespace tree_support_organic_profile_contracts

TEST_CASE("Organic branch diameter changes lower public support geometry",
          "[TreeSupport][TreeSupportOrganicProfileSettings][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    const ProfileEvidence narrow = observe(1.0, 0.8);
    const ProfileEvidence wide   = observe(4.0, 0.8);
    const ProfileEvidence registered_maximum = observe(10.0, 0.8);

    REQUIRE(narrow.active_layers > 0);
    REQUIRE(narrow.physical_extrusion_paths > 0);
    REQUIRE(narrow.top_contact_area_mm2 > 0.0);
    REQUIRE(narrow.largest_lower_branch_area_mm2 > 0.0);
    REQUIRE(wide.active_layers > 0);
    REQUIRE(wide.physical_extrusion_paths > 0);
    REQUIRE(wide.top_contact_area_mm2 > 0.0);
    REQUIRE(wide.largest_lower_branch_area_mm2 > 0.0);
    REQUIRE(registered_maximum.active_layers > 0);
    REQUIRE(registered_maximum.physical_extrusion_paths > 0);
    REQUIRE(registered_maximum.top_contact_area_mm2 > 0.0);
    REQUIRE(registered_maximum.largest_lower_branch_area_mm2 > 0.0);
    CHECK_THAT(narrow.highest_support_z, Catch::Matchers::WithinAbs(wide.highest_support_z, EPSILON));
    CHECK_THAT(registered_maximum.highest_support_z, Catch::Matchers::WithinAbs(wide.highest_support_z, EPSILON));
    // Keep the 1/4 mm representative contrast and extend it to the registered 10 mm
    // maximum. Branch merging can make total area non-monotone, so compare slices.
    REQUIRE(sliced_geometry_difference_mm2(wide, narrow, lower_region_ceiling_mm) > 0.01);
    REQUIRE(sliced_geometry_difference_mm2(registered_maximum, wide, lower_region_ceiling_mm) > 0.01);
}

TEST_CASE("Organic tip diameter changes valid public support contact geometry",
          "[TreeSupport][TreeSupportOrganicProfileSettings][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    const ProfileEvidence narrow_control = observe(2.0, 0.4);
    const ProfileEvidence wide_control = observe(2.0, 1.6);
    REQUIRE(narrow_control.active_layers > 0);
    REQUIRE(narrow_control.physical_extrusion_paths > 0);
    REQUIRE(narrow_control.top_contact_area_mm2 > 0.0);
    REQUIRE(wide_control.active_layers > 0);
    REQUIRE(wide_control.physical_extrusion_paths > 0);
    REQUIRE(wide_control.top_contact_area_mm2 > 0.0);
    CHECK_THAT(wide_control.highest_support_z,
               Catch::Matchers::WithinAbs(narrow_control.highest_support_z, EPSILON));
    REQUIRE(sliced_geometry_difference_mm2(wide_control, narrow_control) > 0.01);
    REQUIRE(wide_control.top_contact_area_mm2 > narrow_control.top_contact_area_mm2 + 0.01);

    ProfileOptions minimum_tip_options;
    minimum_tip_options.organic_branch_diameter_mm = 10.0;
    minimum_tip_options.tip_diameter_mm = 0.1;
    minimum_tip_options.support_line_width_mm = 0.1;
    minimum_tip_options.layer_height_mm = 0.09;
    minimum_tip_options.initial_layer_print_height_mm = 0.05;
    const ProfileEvidence narrow_tip = observe(minimum_tip_options);

    ProfileOptions maximum_supported_tip_options = minimum_tip_options;
    maximum_supported_tip_options.tip_diameter_mm = 10.0;
    const ProfileEvidence maximum_supported_tip = observe(maximum_supported_tip_options);

    REQUIRE(narrow_tip.active_layers > 0);
    REQUIRE(narrow_tip.physical_extrusion_paths > 0);
    REQUIRE(narrow_tip.top_contact_area_mm2 > 0.0);
    REQUIRE(maximum_supported_tip.active_layers > 0);
    REQUIRE(maximum_supported_tip.physical_extrusion_paths > 0);
    REQUIRE(maximum_supported_tip.top_contact_area_mm2 > 0.0);
    CHECK_THAT(maximum_supported_tip.highest_support_z,
               Catch::Matchers::WithinAbs(narrow_tip.highest_support_z, EPSILON));
    // Preserve the 0.4/1.6 mm representative contrast above. At the declared
    // 0.1 mm minimum, set support width to 0.1 mm and layer heights below it so
    // Print::validate accepts a real pipeline row. At the largest valid pair
    // (10 mm tip inside a 10 mm branch), public contact/slice geometry responds.
    REQUIRE(sliced_geometry_difference_mm2(maximum_supported_tip, narrow_tip) > 0.01);
    REQUIRE(maximum_supported_tip.top_contact_area_mm2 > narrow_tip.top_contact_area_mm2 + 0.01);

    ProfileOptions declared_maximum_tip_options = minimum_tip_options;
    declared_maximum_tip_options.tip_diameter_mm = 100.0;
    const DynamicPrintConfig declared_maximum_config = config_for(declared_maximum_tip_options);
    Print invalid_pair;
    Model invalid_model;
    init_cap_overhang_print(invalid_pair, invalid_model, declared_maximum_config);
    const StringObjectException validation = invalid_pair.validate();
    INFO(validation.string);
    REQUIRE_FALSE(validation.string.empty());
    CHECK(validation.opt_key == "tree_support_branch_diameter_organic");
}


TEST_CASE("Organic branch angles change public support geometry",
          "[TreeSupport][OrganicTreeAngles][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    ProfileOptions low_max_angle;
    low_max_angle.organic_branch_angle = 10.0;
    low_max_angle.preferred_angle = 10.0;
    ProfileOptions high_max_angle;
    high_max_angle.organic_branch_angle = 60.0;
    high_max_angle.preferred_angle = 10.0;
    ProfileOptions high_preferred_angle = high_max_angle;
    high_preferred_angle.preferred_angle = 85.0;

    const ProfileEvidence low_max = observe(low_max_angle);
    const ProfileEvidence high_max = observe(high_max_angle);
    const ProfileEvidence high_preferred = observe(high_preferred_angle);
    for (const ProfileEvidence *evidence : { &low_max, &high_max, &high_preferred }) {
        REQUIRE(evidence->active_layers > 0);
        REQUIRE(evidence->physical_extrusion_paths > 0);
        REQUIRE(evidence->top_contact_area_mm2 > 0.0);
        REQUIRE(evidence->largest_lower_branch_area_mm2 > 0.0);
    }
    CHECK_THAT(high_max.highest_support_z, Catch::Matchers::WithinAbs(low_max.highest_support_z, EPSILON));
    CHECK_THAT(high_preferred.highest_support_z, Catch::Matchers::WithinAbs(high_max.highest_support_z, EPSILON));
    REQUIRE(sliced_geometry_difference_mm2(high_max, low_max) > 0.01);
    // The registered 85 degree preferred angle is capped by the 60 degree organic maximum.
    // The 10 degree minimum and capped high value should still produce different lower support slices.
    REQUIRE(sliced_geometry_difference_mm2(high_preferred, high_max) > 0.01);
}

TEST_CASE("Zero organic branch angle passes public print validation",
          "[TreeSupport][OrganicTreeAngles][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    ProfileOptions zero_angle_options;
    zero_angle_options.organic_branch_angle = 0.0;
    zero_angle_options.preferred_angle = 10.0;
    DynamicPrintConfig config = config_for(zero_angle_options);
    config.set_deserialize_strict({
        { "printable_area", "-100x-100,200x-100,200x200,-100x200" },
    });

    Print print;
    Model model;
    init_cap_overhang_print(print, model, config);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    REQUIRE(print.objects().size() == 1);
    CHECK_THAT(print.objects().front()->config().tree_support_branch_angle_organic,
               Catch::Matchers::WithinAbs(0.0, EPSILON));

    // Validation-only: TreeSupportCommon.hpp:104 resolves this registered value to 0;
    // line 105 then supplies std::clamp with lower 0 and upper -EPSILON, violating lo <= hi.
    // This source-proven precondition issue has no runtime symptom claimed by this test.
}

TEST_CASE("Organic branch diameter angle changes lower public support geometry",
          "[TreeSupport][OrganicTreeAngles][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    ProfileOptions uniform_options;
    uniform_options.diameter_angle = 0.0;
    ProfileOptions tapered_options;
    tapered_options.diameter_angle = 15.0;
    const ProfileEvidence uniform = observe(uniform_options);
    const ProfileEvidence tapered = observe(tapered_options);

    for (const ProfileEvidence *evidence : { &uniform, &tapered }) {
        REQUIRE(evidence->active_layers > 0);
        REQUIRE(evidence->physical_extrusion_paths > 0);
        REQUIRE(evidence->largest_lower_branch_area_mm2 > 0.0);
    }
    CHECK_THAT(tapered.highest_support_z, Catch::Matchers::WithinAbs(uniform.highest_support_z, EPSILON));
    REQUIRE(sliced_geometry_difference_mm2(tapered, uniform, lower_region_ceiling_mm) > 0.01);
}

TEST_CASE("Tree branch settings change public support geometry",
          "[TreeSupport][TreeSupportBranchSettings][SupportSettingsVariance]")
{
    using namespace tree_support_organic_profile_contracts;
    ProfileOptions vertical_options;
    vertical_options.style = "tree_slim";
    vertical_options.classic_branch_angle = 0.0;
    ProfileOptions angled_options = vertical_options;
    angled_options.classic_branch_angle = 60.0;
    ProfileOptions thin_options;
    thin_options.style = "tree_slim";
    thin_options.classic_branch_diameter_mm = 1.0;
    ProfileOptions thick_options = thin_options;
    thick_options.classic_branch_diameter_mm = 10.0;
    ProfileOptions close_options;
    close_options.style = "tree_slim";
    close_options.classic_branch_distance_mm = 1.0;
    ProfileOptions spaced_options = close_options;
    spaced_options.classic_branch_distance_mm = 10.0;
    ProfileOptions disabled_options;
    disabled_options.style = "tree_slim";
    disabled_options.support_enabled = false;

    const ProfileEvidence vertical = observe(vertical_options);
    const ProfileEvidence angled = observe(angled_options);
    const ProfileEvidence thin = observe(thin_options);
    const ProfileEvidence thick = observe(thick_options);
    const ProfileEvidence close = observe(close_options);
    const ProfileEvidence spaced = observe(spaced_options);
    const ProfileEvidence disabled = observe(disabled_options);

    REQUIRE(disabled.slices.empty());
    REQUIRE(disabled.physical_extrusion_paths == 0);
    for (const ProfileEvidence *evidence : { &vertical, &angled, &thin, &thick, &close, &spaced }) {
        REQUIRE(evidence->active_layers > 0);
        REQUIRE(evidence->physical_extrusion_paths > 0);
        REQUIRE(evidence->largest_lower_branch_area_mm2 > 0.0);
    }
    CHECK_THAT(angled.highest_support_z, Catch::Matchers::WithinAbs(vertical.highest_support_z, EPSILON));
    CHECK_THAT(thick.highest_support_z, Catch::Matchers::WithinAbs(thin.highest_support_z, EPSILON));
    CHECK_THAT(spaced.highest_support_z, Catch::Matchers::WithinAbs(close.highest_support_z, EPSILON));
    REQUIRE(sliced_geometry_difference_mm2(angled, vertical) > 0.01);
    REQUIRE(sliced_geometry_difference_mm2(thick, thin, lower_region_ceiling_mm) > 0.01);
    REQUIRE(sliced_geometry_difference_mm2(spaced, close) > 0.01);
}

TEST_CASE("Tree support brim width changes the first support footprint",
          "[TreeSupport][TreeSupportInteractions][SupportSettingsVariance]")
{
    using namespace tree_support_interactions_contracts;
    const TriangleMesh mesh = interaction_fixture();
    const TreeSupportInteractionEvidence no_brim = observe_tree_support(mesh, false, 1, 0.0);
    const TreeSupportInteractionEvidence wide_brim = observe_tree_support(mesh, false, 1, 16.0);

    INFO("style=tree_slim auto_brim=false wall_count=1 no_brim_width_mm=0 wide_brim_width_mm=16"
         << " no_brim_paths=" << no_brim.path_count
         << " wide_brim_paths=" << wide_brim.path_count
         << " no_brim_first_layer_area_mm2=" << no_brim.first_layer_area_mm2
         << " wide_brim_first_layer_area_mm2=" << wide_brim.first_layer_area_mm2);
    for (const TreeSupportInteractionEvidence *evidence : { &no_brim, &wide_brim }) {
        REQUIRE(evidence->finite);
        REQUIRE(evidence->nonempty_layers > 0);
        REQUIRE(evidence->first_layer_path_count > 0);
        REQUIRE(evidence->first_layer_area_mm2 > 0.0);
        REQUIRE(evidence->first_layer_length_mm > 0.0);
        REQUIRE(evidence->path_count > 0);
        REQUIRE(evidence->total_length_mm > 0.0);
    }
    REQUIRE(wide_brim.first_layer_area_mm2 > no_brim.first_layer_area_mm2 * 1.01);
}

namespace tree_support_vertical_enforcer_contracts {

struct Evidence {
    size_t local_paths = 0;
    size_t support_paths_near_target_z = 0;
    double expected_x_mm = 0.0;
    double expected_y_mm = 0.0;
    double expected_z_mm = 0.0;
};

static Evidence observe(bool paint_vertical_facet, const char *support_style = "tree_slim")
{
    Model model = Slic3r::Test::model("tree-vertical-enforcer", make_cube(20.0, 20.0, 20.0));
    REQUIRE(model.objects.size() == 1);
    ModelObject *model_object = model.objects.front();
    REQUIRE(model_object->volumes.size() == 1);
    REQUIRE(model_object->instances.size() == 1);
    ModelVolume *volume = model_object->volumes.front();

    const indexed_triangle_set &mesh = volume->mesh().its;
    const BoundingBoxf3 mesh_bounds = volume->mesh().bounding_box();
    const Transform3d model_trafo = model_object->instances.front()->get_matrix() * volume->get_matrix();
    int selected_facet = -1;
    Vec3d expected_point = Vec3d::Zero();
    for (size_t facet = 0; facet < mesh.indices.size(); ++facet) {
        const stl_triangle_vertex_indices &tri = mesh.indices[facet];
        const Vec3f &a = mesh.vertices[tri(0)];
        const Vec3f &b = mesh.vertices[tri(1)];
        const Vec3f &c = mesh.vertices[tri(2)];
        const Vec3f normal = (b - a).cross(c - a);
        const bool on_left_face = std::abs(a.x() - mesh_bounds.min.x()) < 1e-5f &&
                                  std::abs(b.x() - mesh_bounds.min.x()) < 1e-5f &&
                                  std::abs(c.x() - mesh_bounds.min.x()) < 1e-5f;
        if (!on_left_face || std::abs(normal.x()) < 1e-5f ||
            std::abs(normal.y()) > 1e-5f || std::abs(normal.z()) > 1e-5f)
            continue;

        const Vec3d centroid = ((a + b + c) / 3.f).cast<double>();
        const Vec3d world = model_trafo * centroid;
        if (world.z() < 5.0 || world.z() > 9.0)
            continue;
        selected_facet = int(facet);
        expected_point = world;
        break;
    }
    REQUIRE(selected_facet >= 0);
    if (paint_vertical_facet) {
        TriangleSelector selector(volume->mesh());
        selector.set_facet(selected_facet, EnforcerBlockerType::ENFORCER);
        REQUIRE(volume->supported_facets.set(selector));
    }

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "printable_area",               "-100x-100,200x-100,200x200,-100x200" },
        { "enable_support",                1 },
        { "support_type",                  "tree(auto)" },
        { "support_style",                 support_style },
        { "support_on_build_plate_only",   0 },
        { "support_threshold_angle",       30 },
        { "support_remove_small_overhang", 0 },
        { "support_top_z_distance",        0.2 },
        { "support_interface_top_layers",  0 },
        { "support_interface_bottom_layers", 0 },
        { "tree_support_branch_distance",  5.0 },
        { "tree_support_branch_diameter",  2.0 },
        { "tree_support_branch_angle",     40.0 },
        { "tree_support_branch_angle_organic", 40.0 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_branch_distance_organic", 5.0 },
        { "tree_support_tip_diameter",     0.8 },
        { "support_line_width",            0.4 },
        { "line_width",                    0.4 },
        { "nozzle_diameter",               "0.4" },
        { "initial_layer_print_height",    0.2 },
        { "layer_height",                  0.2 },
        { "use_relative_e_distances",        true },
        { "layer_change_gcode",              "G92 E0\n" },
        { "raft_layers",                   0 },
        { "brim_type",                     "no_brim" },
        { "brim_width",                    0.0 },
        { "skirt_loops",                   0 },
    });

    Print print;
    model_object->ensure_on_bed();
    print.auto_assign_extruders(model_object);
    print.apply(model, config);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.set_status_silent();
    print.process();

    REQUIRE(print.objects().size() == 1);
    const PrintObject &print_object = *print.objects().front();
    Evidence result;
    result.expected_x_mm = expected_point.x();
    result.expected_y_mm = expected_point.y();
    result.expected_z_mm = expected_point.z();
    const Point &center_offset = print_object.center_offset();
    for (const SupportLayer *layer : print_object.support_layers()) {
        if (std::abs(double(layer->print_z) - result.expected_z_mm) > 1.0)
            continue;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            ++result.support_paths_near_target_z;
            for (size_t idx = 1; idx < path.polyline.points.size(); ++idx) {
                const Point3 &a = path.polyline.points[idx - 1];
                const Point3 &b = path.polyline.points[idx];
                const double segment_z = double(layer->print_z) + unscale<double>(a.z());
                if (std::abs(segment_z - result.expected_z_mm) <= 1.0 &&
                    tree_support_critical_regions_contracts::segment_intersects_xy_window(
                        a, b, center_offset,
                        result.expected_x_mm - 2.0, result.expected_x_mm + 2.0,
                        result.expected_y_mm - 2.0, result.expected_y_mm + 2.0)) {
                    ++result.local_paths;
                    break;
                }
            }
        });
    }
    return result;
}

} // namespace tree_support_vertical_enforcer_contracts

TEST_CASE("Painted vertical enforcers create support at the selected facet",
          "[TreeSupport][TreeSupportPaintedEnforcer]")
{
    using namespace tree_support_vertical_enforcer_contracts;
    const Evidence plain = observe(false);
    const Evidence painted = observe(true);

    REQUIRE(plain.local_paths == 0);
    REQUIRE(painted.support_paths_near_target_z > 0);
    REQUIRE(painted.local_paths > 0);
    CHECK_THAT(painted.expected_x_mm, Catch::Matchers::WithinAbs(0.0, 1e-4));
    CHECK(painted.expected_z_mm > 5.0);
    CHECK(painted.expected_z_mm < 9.0);
}

TEST_CASE("Organic painted vertical enforcers create support at the selected facet",
          "[TreeSupport][TreeSupport3D][TreeSupportPaintedEnforcer]")
{
    using namespace tree_support_vertical_enforcer_contracts;
    const Evidence plain = observe(false, "organic");
    const Evidence painted = observe(true, "organic");

    REQUIRE(plain.local_paths == 0);
    REQUIRE(painted.support_paths_near_target_z > 0);
    REQUIRE(painted.local_paths > 0);
    CHECK_THAT(painted.expected_x_mm, Catch::Matchers::WithinAbs(0.0, 1e-4));
    CHECK(painted.expected_z_mm > 5.0);
    CHECK(painted.expected_z_mm < 9.0);
}

namespace tree_support_bottom_interface_contracts {

struct ContactRow {
    double bottom_z_mm = 0.0;
    size_t base_role_paths = 0;
    size_t interface_role_paths = 0;
    double longest_interface_segment_mm = 0.0;
    double interface_angle_radians = 0.0;
    bool has_interface_angle = false;
};

struct Evidence {
    size_t contact_interface_rows = 0;
    size_t alternating_direction_pairs = 0;
    size_t last_base_interface_paths = 0;
    std::vector<ContactRow> rows;
};

static Evidence observe()
{
    DynamicPrintConfig config = Slic3r::Test::multifilament_config(3, {
        { "printable_area",                 "-100x-100,200x-100,200x200,-100x200" },
        { "enable_support",                 1 },
        { "support_type",                   "tree(auto)" },
        { "support_style",                  "tree_slim" },
        { "support_on_build_plate_only",    0 },
        { "independent_support_layer_height", false },
        { "support_threshold_angle",        30 },
        { "support_remove_small_overhang",  0 },
        { "support_top_z_distance",         0.2 },
        { "support_bottom_z_distance",      0.2 },
        { "support_interface_top_layers",   0 },
        { "support_interface_bottom_layers", 4 },
        { "support_bottom_interface_spacing", 0.0 },
        { "support_interface_pattern",      "rectilinear_interlaced" },
        { "support_base_pattern",           "default" },
        { "support_filament",               1 },
        { "support_interface_filament",     2 },
        { "tree_support_branch_distance",   5.0 },
        { "tree_support_branch_diameter",   2.0 },
        { "tree_support_branch_angle",      40.0 },
        { "support_line_width",             0.4 },
        { "line_width",                     0.4 },
        { "initial_layer_print_height",     0.2 },
        { "layer_height",                   0.2 },
        { "use_relative_e_distances",         true },
        { "layer_change_gcode",               "G92 E0\n" },
        { "raft_layers",                    0 },
        { "brim_type",                      "no_brim" },
        { "brim_width",                     0.0 },
        { "skirt_loops",                    0 },
    });

    Print print;
    Model model;
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(two_tier_mesh());
    init_print(std::move(meshes), print, model, config, nullptr, false);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.set_status_silent();
    print.process();

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    const Point &center_offset = object.center_offset();
    Evidence result;
    for (const SupportLayer *layer : object.support_layers()) {
        ContactRow row;
        row.bottom_z_mm = double(layer->bottom_z());
        if (row.bottom_z_mm < 3.15 || row.bottom_z_mm >= 4.0)
            continue;

        double angle_x = 0.0;
        double angle_y = 0.0;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            bool touches_lower_plate = false;
            for (size_t idx = 1; idx < path.polyline.points.size(); ++idx) {
                const Point3 &a = path.polyline.points[idx - 1];
                const Point3 &b = path.polyline.points[idx];
                if (!tree_support_critical_regions_contracts::segment_intersects_xy_window(
                        a, b, center_offset, 1.0, 29.0, 1.0, 29.0))
                    continue;
                const double dx = unscale<double>(b.x() - a.x());
                const double dy = unscale<double>(b.y() - a.y());
                const double length = std::hypot(dx, dy);
                if (length < 0.5)
                    continue;
                touches_lower_plate = true;
                if (path.role() != erSupportMaterialInterface)
                    continue;
                const double angle = std::atan2(dy, dx);
                angle_x += length * std::cos(2.0 * angle);
                angle_y += length * std::sin(2.0 * angle);
                row.longest_interface_segment_mm = std::max(row.longest_interface_segment_mm, length);
            }
            if (!touches_lower_plate)
                return;
            if (path.role() == erSupportMaterial)
                ++row.base_role_paths;
            else if (path.role() == erSupportMaterialInterface)
                ++row.interface_role_paths;
        });
        if (row.interface_role_paths > 0) {
            row.has_interface_angle = row.longest_interface_segment_mm > 0.0;
            row.interface_angle_radians = 0.5 * std::atan2(angle_y, angle_x);
            if (row.interface_angle_radians < 0.0)
                row.interface_angle_radians += PI;
            ++result.contact_interface_rows;
        }
        if (row.bottom_z_mm >= 3.75 && row.bottom_z_mm < 4.0)
            result.last_base_interface_paths += row.base_role_paths;
        result.rows.push_back(row);
    }

    std::vector<double> interface_angles;
    for (const ContactRow &row : result.rows)
        if (row.interface_role_paths > 0 && row.has_interface_angle)
            interface_angles.push_back(row.interface_angle_radians);
    for (size_t idx = 1; idx < interface_angles.size(); ++idx) {
        double delta = std::fmod(std::abs(interface_angles[idx] - interface_angles[idx - 1]), double(PI));
        delta = std::min(delta, double(PI) - delta);
        if (delta > double(PI) / 3.0)
            ++result.alternating_direction_pairs;
    }
    return result;
}

} // namespace tree_support_bottom_interface_contracts

TEST_CASE("Tree support floor contacts keep base-interface roles and interlace direction",
          "[TreeSupport][TreeSupportBottomInterface]")
{
    using namespace tree_support_bottom_interface_contracts;
    const Evidence evidence = observe();

    std::ostringstream contact_rows;
    for (const ContactRow &row : evidence.rows)
        contact_rows << " z=" << row.bottom_z_mm << "(base=" << row.base_role_paths
                     << ",interface=" << row.interface_role_paths << ")";
    INFO("contact-interface rows=" << evidence.contact_interface_rows
         << ", last-band base-role paths=" << evidence.last_base_interface_paths
         << ", alternating direction pairs=" << evidence.alternating_direction_pairs
         << "; observed contact rows:" << contact_rows.str());
    REQUIRE(evidence.contact_interface_rows >= 2);
    REQUIRE(evidence.last_base_interface_paths > 0);
    REQUIRE(evidence.alternating_direction_pairs > 0);
}

namespace tree_support_zero_gap_roof_contracts {

struct RoofEvidence {
    bool finite = true;
    bool zero_gap_resolved = false;
    size_t support_paths = 0;
    size_t interface_paths = 0;
    size_t interface_layers = 0;
    size_t invalid_paths = 0;
    double resolved_gap_mm = std::numeric_limits<double>::quiet_NaN();
    double total_support_length_mm = 0.0;
    double total_support_volume_mm3 = 0.0;
    double top_support_z_mm = -std::numeric_limits<double>::infinity();
    double top_interface_z_mm = -std::numeric_limits<double>::infinity();
    double top_overhang_coverage_mm2 = 0.0;
};

static ExPolygon cap_overhang_window(const Point &center_offset)
{
    // cap_overhang_fixture() has a 24x24 cap at XY [0,24]^2 and a 6x6 stem at
    // [9,15]^2. The ring is the independently known underside that overhangs air.
    Polygon outer{ Point::new_scale(0., 0.) - center_offset,
                   Point::new_scale(24., 0.) - center_offset,
                   Point::new_scale(24., 24.) - center_offset,
                   Point::new_scale(0., 24.) - center_offset };
    Polygon stem{ Point::new_scale(9., 9.) - center_offset,
                  Point::new_scale(9., 15.) - center_offset,
                  Point::new_scale(15., 15.) - center_offset,
                  Point::new_scale(15., 9.) - center_offset };
    return ExPolygon(std::move(outer), std::move(stem));
}

static double area_mm2(const ExPolygons &polygons)
{
    double scaled_area = 0.0;
    for (const ExPolygon &polygon : polygons)
        scaled_area += std::abs(polygon.area());
    return unscale<double>(unscale<double>(scaled_area));
}

static TriangleMesh subminimum_roof_fixture()
{
    TriangleMesh model = make_cube(2.0, 2.0, 1.0);
    TriangleMesh stem = make_cube(2.0, 2.0, 6.0);
    stem.translate(0.0, 0.0, 0.5);
    TriangleMesh cap = make_cube(2.4, 2.0, 0.8);
    cap.translate(0.0, 0.0, 5.8);
    model.merge(stem);
    model.merge(cap);
    return model;
}

static ExPolygon subminimum_roof_window(const Point &center_offset)
{
    // The cap extends 0.4 mm beyond the 2x2 stem along one 2 mm side: 0.8 mm^2 total.
    Polygon outer{ Point::new_scale(2.0, 0.0) - center_offset,
                   Point::new_scale(2.4, 0.0) - center_offset,
                   Point::new_scale(2.4, 2.0) - center_offset,
                   Point::new_scale(2.0, 2.0) - center_offset };
    return ExPolygon(std::move(outer));
}

static RoofEvidence observe(double top_gap_mm, bool subminimum_roof = false)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "printable_area",                    "-100x-100,200x-100,200x200,-100x200" },
        { "enable_support",                    1 },
        { "support_type",                      "tree(auto)" },
        { "support_style",                     "organic" },
        { "support_on_build_plate_only",       0 },
        { "support_threshold_angle",           30 },
        { "support_remove_small_overhang",     0 },
        { "support_top_z_distance",            top_gap_mm },
        { "support_interface_top_layers",      3 },
        { "support_interface_bottom_layers",   0 },
        { "support_interface_spacing",         0.4 },
        { "independent_support_layer_height",  false },
        { "layer_height",                      0.2 },
        { "initial_layer_print_height",        0.2 },
        { "support_line_width",                0.4 },
        { "line_width",                        0.4 },
        { "nozzle_diameter",                   "0.4" },
        { "tree_support_top_rate",             "30%" },
        { "tree_support_branch_distance_organic", 1.0 },
        { "tree_support_branch_angle_organic",  40.0 },
        { "tree_support_branch_diameter_angle", 5.0 },
        { "tree_support_tip_diameter",          0.8 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_wall_count",           1 },
        { "support_base_pattern",              "hollow" },
        { "tree_support_auto_brim",            false },
        { "tree_support_brim_width",           0.0 },
        { "brim_type",                         "no_brim" },
        { "brim_width",                        0.0 },
        { "skirt_loops",                       0 },
        { "raft_layers",                       0 },
        { "enable_arc_fitting",                false },
        { "resolution",                        0.01 },
        { "use_relative_e_distances",          true },
        { "layer_change_gcode",                "G92 E0\n" },
    });
    if (subminimum_roof)
        config.set_deserialize_strict({
            { "support_object_xy_distance", 0.0 },
        });

    Print print;
    Model model;
    std::vector<TriangleMesh> meshes;
    meshes.emplace_back(subminimum_roof ? subminimum_roof_fixture() :
                        organic_tree_density_contracts::cap_overhang_fixture());
    init_print(std::move(meshes), print, model, config, nullptr, false);
    const StringObjectException validation = print.validate();
    INFO(validation.string);
    REQUIRE(validation.string.empty());
    print.process();
    REQUIRE(print.objects().size() == 1);

    const PrintObject &object = *print.objects().front();
    RoofEvidence result;
    result.zero_gap_resolved = object.slicing_parameters().zero_gap_interface_top;
    result.resolved_gap_mm = static_cast<double>(object.slicing_parameters().gap_support_object);
    const ExPolygon overhang = subminimum_roof ? subminimum_roof_window(object.center_offset()) :
                               cap_overhang_window(object.center_offset());
    Polygons top_interface_coverage;

    for (const SupportLayer *layer : object.support_layers()) {
        if (layer == nullptr) {
            result.finite = false;
            continue;
        }
        const double layer_z = static_cast<double>(layer->print_z);
        result.finite = result.finite && std::isfinite(layer_z);
        bool layer_has_interface = false;
        Polygons layer_interface_coverage;
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            const double length_mm = unscale<double>(path.length());
            const double flow_mm3_per_mm = path.mm3_per_mm;
            const double width_mm = static_cast<double>(path.width);
            const double height_mm = static_cast<double>(path.height);
            const double volume_mm3 = length_mm * flow_mm3_per_mm;
            const bool valid_physical_path = std::isfinite(length_mm) && length_mm > 0.0 &&
                std::isfinite(flow_mm3_per_mm) && flow_mm3_per_mm > 0.0 &&
                std::isfinite(width_mm) && width_mm > 0.0 &&
                std::isfinite(height_mm) && height_mm > 0.0 &&
                std::isfinite(volume_mm3) && volume_mm3 > 0.0;
            if (!valid_physical_path) {
                ++result.invalid_paths;
                result.finite = false;
                return;
            }

            ++result.support_paths;
            result.total_support_length_mm += length_mm;
            result.total_support_volume_mm3 += volume_mm3;
            result.top_support_z_mm = std::max(result.top_support_z_mm, layer_z);
            if (path.role() != erSupportMaterialInterface)
                return;

            ++result.interface_paths;
            layer_has_interface = true;
            path.polygons_covered_by_width(layer_interface_coverage, float(SCALED_EPSILON));
        });
        if (!layer_has_interface)
            continue;

        ++result.interface_layers;
        if (layer_z > result.top_interface_z_mm + EPSILON) {
            result.top_interface_z_mm = layer_z;
            top_interface_coverage.clear();
        }
        if (std::abs(layer_z - result.top_interface_z_mm) <= EPSILON)
            append(top_interface_coverage, layer_interface_coverage);
    }

    if (!top_interface_coverage.empty()) {
        const ExPolygons clipped = intersection_ex(union_ex(top_interface_coverage), ExPolygons{overhang});
        result.top_overhang_coverage_mm2 = area_mm2(clipped);
    }
    result.finite = result.finite && std::isfinite(result.total_support_length_mm);
    result.finite = result.finite && std::isfinite(result.total_support_volume_mm3);
    if (result.support_paths > 0)
        result.finite = result.finite && std::isfinite(result.top_support_z_mm);
    if (result.interface_paths > 0)
        result.finite = result.finite && std::isfinite(result.top_interface_z_mm);
    result.finite = result.finite && std::isfinite(result.top_overhang_coverage_mm2);
    return result;
}

} // namespace tree_support_zero_gap_roof_contracts

TEST_CASE("Zero-gap organic support roof reaches the cap underside",
          "[TreeSupport][TreeSupportRoofContact]")
{
    using namespace tree_support_zero_gap_roof_contracts;
    constexpr double cap_underside_z_mm = 5.8;
    constexpr double layer_height_mm = 0.2;
    const RoofEvidence zero_gap = observe(0.0);
    const RoofEvidence positive_gap = observe(layer_height_mm);

    for (const RoofEvidence &evidence : {zero_gap, positive_gap}) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.invalid_paths == 0);
        REQUIRE(evidence.support_paths > 0);
        REQUIRE(evidence.interface_paths > 0);
        REQUIRE(evidence.interface_layers > 0);
        REQUIRE(evidence.total_support_length_mm > 0.0);
        REQUIRE(evidence.total_support_volume_mm3 > 0.0);
        REQUIRE(evidence.top_overhang_coverage_mm2 > 0.01);
    }

    CHECK(zero_gap.zero_gap_resolved);
    CHECK_FALSE(positive_gap.zero_gap_resolved);
    CHECK_THAT(zero_gap.resolved_gap_mm, Catch::Matchers::WithinAbs(0.0, 1e-6));
    CHECK_THAT(positive_gap.resolved_gap_mm, Catch::Matchers::WithinAbs(layer_height_mm, 1e-6));
    // The fixture cap starts at z=5.8; with 0.2 mm layers the positive-gap control
    // sits one full layer lower. The coverage assertion uses only the analytically
    // known cap ring outside the 6x6 stem, not path count or stored polygon ordering.
    CHECK_THAT(zero_gap.top_interface_z_mm,
               Catch::Matchers::WithinAbs(cap_underside_z_mm, 0.03));
    CHECK_THAT(positive_gap.top_interface_z_mm,
               Catch::Matchers::WithinAbs(cap_underside_z_mm - layer_height_mm, 0.03));
    CHECK_THAT(zero_gap.top_interface_z_mm - positive_gap.top_interface_z_mm,
               Catch::Matchers::WithinAbs(layer_height_mm, 0.03));
}

TEST_CASE("Zero-gap tree tips carry a subminimum roof through the contact interface",
          "[TreeSupport][TreeSupportRoofContact]")
{
    using namespace tree_support_zero_gap_roof_contracts;
    constexpr double cap_underside_z_mm = 5.8;
    constexpr double layer_height_mm = 0.2;
    const ExPolygon exposed_strip = subminimum_roof_window(Point::new_scale(0.0, 0.0));
    CHECK_THAT(area_mm2(ExPolygons{exposed_strip}), Catch::Matchers::WithinAbs(0.8, 1e-3));

    // The 0.8 mm^2 strip and 0.8 mm tip (about 0.50 mm^2) both fall below the 1 mm^2 roof threshold.
    // The next-layer roof check leaves dtt_roof at zero. Zero gap alone enables force_tip_to_roof
    // and passes all three roof-tip layers to add_points_along_lines; the positive-gap row gets regular tips.
    const RoofEvidence zero_gap = observe(0.0, true);
    const RoofEvidence positive_gap = observe(layer_height_mm, true);

    for (const RoofEvidence &evidence : {zero_gap, positive_gap}) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.invalid_paths == 0);
        REQUIRE(evidence.support_paths > 0);
        REQUIRE(evidence.total_support_length_mm > 0.0);
        REQUIRE(evidence.total_support_volume_mm3 > 0.0);
    }

    REQUIRE(zero_gap.interface_paths > 0);
    REQUIRE(zero_gap.interface_layers > 0);
    REQUIRE(zero_gap.top_overhang_coverage_mm2 > 0.001);
    CHECK(positive_gap.interface_paths == 0);
    CHECK(positive_gap.interface_layers == 0);

    CHECK(zero_gap.zero_gap_resolved);
    CHECK_FALSE(positive_gap.zero_gap_resolved);
    CHECK_THAT(zero_gap.resolved_gap_mm, Catch::Matchers::WithinAbs(0.0, 1e-6));
    CHECK_THAT(positive_gap.resolved_gap_mm, Catch::Matchers::WithinAbs(layer_height_mm, 1e-6));
    CHECK_THAT(zero_gap.top_interface_z_mm,
               Catch::Matchers::WithinAbs(cap_underside_z_mm, 0.03));
    CHECK_THAT(positive_gap.top_support_z_mm,
               Catch::Matchers::WithinAbs(cap_underside_z_mm - layer_height_mm, 0.03));
}

namespace tree_support_raft_overhang_contracts {

// Reuse the published cap/stem dimensions while letting the stem itself form the
// first-layer footprint. This makes the raft expansion annulus analytically known.
static TriangleMesh raft_cap_overhang_fixture()
{
    TriangleMesh model = make_cube(6.0, 6.0, 6.0);
    model.translate(9.0, 9.0, 0.0);
    TriangleMesh cap = make_cube(24.0, 24.0, 0.8);
    cap.translate(0.0, 0.0, 5.8);
    model.merge(cap);
    return model;
}

static ExPolygon raft_expansion_witness(const Point &center_offset)
{
    Polygon outer{ Point::new_scale(6.5, 6.5) - center_offset,
                   Point::new_scale(17.5, 6.5) - center_offset,
                   Point::new_scale(17.5, 17.5) - center_offset,
                   Point::new_scale(6.5, 17.5) - center_offset };
    Polygon stem{ Point::new_scale(9.0, 9.0) - center_offset,
                  Point::new_scale(9.0, 15.0) - center_offset,
                  Point::new_scale(15.0, 15.0) - center_offset,
                  Point::new_scale(15.0, 9.0) - center_offset };
    // This ring lies outside the unexpanded 6x6 stem and inside its 3mm expansion.
    return ExPolygon(std::move(outer), std::move(stem));
}

struct RaftOverhangEvidence {
    double raft_contact_top_z = std::numeric_limits<double>::quiet_NaN();
    double raft_contact_witness_area_mm2 = 0.0;
    double cap_overhang_support_area_mm2 = 0.0;
    size_t raft_contact_interface_paths = 0;
    size_t physical_support_paths = 0;
    double total_support_length_mm = 0.0;
    double total_support_volume_mm3 = 0.0;
    bool finite = true;
};

static RaftOverhangEvidence observe(double raft_expansion)
{
    constexpr double cap_bottom_z_mm = 5.8;
    constexpr double top_gap_mm = 0.2;
    Print print;
    slice_with_tree_support(raft_cap_overhang_fixture(), print, "organic", 30, 0, 3, {
        { "printable_area",                    "-100x-100,200x-100,200x200,-100x200" },
        { "layer_height",                       0.2 },
        { "initial_layer_print_height",         0.2 },
        { "support_top_z_distance",             top_gap_mm },
        { "support_interface_top_layers",       3 },
        { "support_interface_spacing",          0.4 },
        { "independent_support_layer_height",   false },
        { "support_interface_bottom_layers",   0 },
        { "support_remove_small_overhang",      0 },
        { "tree_support_auto_brim",             false },
        { "tree_support_brim_width",            0.0 },
        { "tree_support_top_rate",              "30%" },
        { "tree_support_branch_distance_organic", 1.0 },
        { "tree_support_branch_angle_organic",  40.0 },
        { "tree_support_branch_diameter_angle", 5.0 },
        { "tree_support_tip_diameter",          0.8 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_wall_count",            1 },
        { "support_base_pattern",               "hollow" },
        { "support_line_width",                 0.4 },
        { "line_width",                         0.4 },
        { "nozzle_diameter",                    "0.4" },
        { "raft_expansion",                     raft_expansion },
        { "skirt_loops",                        0 },
        { "brim_type",                          "no_brim" },
        { "brim_width",                         0.0 },
        { "enable_arc_fitting",                false },
        { "resolution",                         0.01 },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    RaftOverhangEvidence result;
    result.raft_contact_top_z = double(object.slicing_parameters().raft_contact_top_z);
    const double cap_support_z = double(object.slicing_parameters().object_print_z_min) +
                                 cap_bottom_z_mm - top_gap_mm;
    const ExPolygon cap_overhang = tree_support_zero_gap_roof_contracts::cap_overhang_window(object.center_offset());
    const ExPolygon raft_witness = raft_expansion_witness(object.center_offset());
    Polygons raft_interface_paths;
    Polygons cap_support_paths;

    REQUIRE(std::isfinite(result.raft_contact_top_z));
    REQUIRE(std::isfinite(cap_support_z));
    for (const SupportLayer *layer : object.support_layers()) {
        if (layer == nullptr) {
            result.finite = false;
            continue;
        }
        const double layer_z = double(layer->print_z);
        result.finite = result.finite && std::isfinite(layer_z);
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            const double length_mm = unscale<double>(path.length());
            const double flow_mm3_per_mm = path.mm3_per_mm;
            const double width_mm = double(path.width);
            const double height_mm = double(path.height);
            const double volume_mm3 = length_mm * flow_mm3_per_mm;
            const bool valid_path = std::isfinite(length_mm) && length_mm > 0.0 &&
                std::isfinite(flow_mm3_per_mm) && flow_mm3_per_mm > 0.0 &&
                std::isfinite(width_mm) && width_mm > 0.0 &&
                std::isfinite(height_mm) && height_mm > 0.0 &&
                std::isfinite(volume_mm3) && volume_mm3 > 0.0;
            if (!valid_path) {
                result.finite = false;
                return;
            }
            ++result.physical_support_paths;
            result.total_support_length_mm += length_mm;
            result.total_support_volume_mm3 += volume_mm3;
            if (std::abs(layer_z - result.raft_contact_top_z) <= EPSILON &&
                path.role() == erSupportMaterialInterface) {
                ++result.raft_contact_interface_paths;
                path.polygons_covered_by_width(raft_interface_paths, float(SCALED_EPSILON));
            }
            if (std::abs(layer_z - cap_support_z) <= 0.03)
                path.polygons_covered_by_width(cap_support_paths, float(SCALED_EPSILON));
        });
    }

    const ExPolygons contact_coverage = union_ex(raft_interface_paths);
    const ExPolygons witness_coverage = intersection_ex(contact_coverage, ExPolygons{raft_witness});
    result.raft_contact_witness_area_mm2 = tree_support_zero_gap_roof_contracts::area_mm2(witness_coverage);
    const ExPolygons supported_cap_ring = intersection_ex(union_ex(cap_support_paths), ExPolygons{cap_overhang});
    result.cap_overhang_support_area_mm2 = tree_support_zero_gap_roof_contracts::area_mm2(supported_cap_ring);
    result.finite = result.finite && std::isfinite(result.raft_contact_witness_area_mm2) &&
        std::isfinite(result.cap_overhang_support_area_mm2) &&
        std::isfinite(result.total_support_length_mm) && std::isfinite(result.total_support_volume_mm3);
    return result;
}

} // namespace tree_support_raft_overhang_contracts

TEST_CASE("Organic raft expansion preserves support under a cap overhang",
          "[TreeSupport][TreeSupport3D][TreeSupportRaftContact]")
{
    using namespace tree_support_raft_overhang_contracts;
    const RaftOverhangEvidence unexpanded = observe(0.0);
    const RaftOverhangEvidence expanded   = observe(3.0);

    for (const RaftOverhangEvidence &evidence : {unexpanded, expanded}) {
        REQUIRE(evidence.finite);
        REQUIRE(evidence.physical_support_paths > 0);
        REQUIRE(evidence.total_support_length_mm > 0.0);
        REQUIRE(evidence.total_support_volume_mm3 > 0.0);
        REQUIRE(evidence.raft_contact_interface_paths > 0);
        REQUIRE(evidence.cap_overhang_support_area_mm2 > 0.0);
    }
    CHECK_THAT(expanded.raft_contact_top_z,
               Catch::Matchers::WithinAbs(unexpanded.raft_contact_top_z, EPSILON));
    // The analytic witness is outside the unexpanded stem and inside its 3mm
    // raft expansion. Only raft-contact interface extrusion is measured here;
    // cap-generated tree bases cannot inflate this local witness.
    REQUIRE(expanded.raft_contact_witness_area_mm2 > unexpanded.raft_contact_witness_area_mm2 + 20.0);
}

TEST_CASE("Tree collision radius lookup returns the closest cached lower bound",
          "[TreeSupport][TreeModelVolumes]")
{
    Print print;
    slice_with_tree_support(Slic3r::Test::cube(20.0), print, "organic", 30, 0, 0, {
        { "support_interface_top_layers", 0 },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.layer_count() > 3);

    const std::vector<Vec2d> bed = { { 0., 0. }, { 200., 0. }, { 200., 200. }, { 0., 200. } };
    const BuildVolume build_volume{ bed, print.config().printable_height.value, {}, {} };
    TreeSupport3D::TreeModelVolumes volumes{
        object, build_volume, Slic3r::scaled<coord_t>(1.), Slic3r::scaled<coord_t>(0.5), 0, {}};

    const TreeSupport3D::LayerIndex layer_idx = 3;
    const coord_t small_request = Slic3r::scaled<coord_t>(0.5);
    const coord_t large_request = Slic3r::scaled<coord_t>(5.0);
    const coord_t small_radius = volumes.ceilRadius(small_request, false);
    const coord_t large_radius = volumes.ceilRadius(large_request, false);
    REQUIRE(small_radius > 1);
    REQUIRE(large_radius > small_radius + 2);

    // A fresh volume has no collision-radius cache entry for this layer.
    CHECK_FALSE(volumes.get_collision_lower_bound_area(layer_idx, large_radius).has_value());

    // These calls insert only their snapped radius, leaving a deliberate gap for the
    // lower-bound lookup to resolve.
    const Polygons &small_collision = volumes.getCollision(small_request, layer_idx, false);
    const Polygons &large_collision = volumes.getCollision(large_request, layer_idx, false);
    REQUIRE_FALSE(small_collision.empty());
    REQUIRE_FALSE(large_collision.empty());
    REQUIRE(&small_collision != &large_collision);

    CHECK_FALSE(volumes.get_collision_lower_bound_area(layer_idx, small_radius - 1).has_value());

    const auto exact_small = volumes.get_collision_lower_bound_area(layer_idx, small_radius);
    REQUIRE(exact_small.has_value());
    CHECK(exact_small->first == small_radius);
    CHECK(&exact_small->second.get() == &small_collision);

    const coord_t between_radii = small_radius + (large_radius - small_radius) / 2;
    const auto between = volumes.get_collision_lower_bound_area(layer_idx, between_radii);
    REQUIRE(between.has_value());
    CHECK(between->first == small_radius);
    CHECK(&between->second.get() == &small_collision);

    const auto exact_large = volumes.get_collision_lower_bound_area(layer_idx, large_radius);
    REQUIRE(exact_large.has_value());
    CHECK(exact_large->first == large_radius);
    CHECK(&exact_large->second.get() == &large_collision);

    const auto above_large = volumes.get_collision_lower_bound_area(layer_idx, large_radius + 1);
    REQUIRE(above_large.has_value());
    CHECK(above_large->first == large_radius);
    CHECK(&above_large->second.get() == &large_collision);
}

namespace tree_support_raft_stack_settings_contracts {

struct PublicSupportLayerEvidence {
    double bottom_z = 0.0;
    double print_z = 0.0;
    double height = 0.0;
    std::size_t positive_support_path_count = 0;
    double positive_support_path_length_mm = 0.0;
};

struct RaftStackEvidence {
    std::size_t layers_below_first_object = 0;
    double first_object_print_z = std::numeric_limits<double>::quiet_NaN();
    double first_object_height = std::numeric_limits<double>::quiet_NaN();
    double highest_below_object_print_z = -std::numeric_limits<double>::infinity();
    std::size_t first_support_path_count = 0;
    double first_support_path_length_mm = 0.0;
    double object_bottom_z = std::numeric_limits<double>::quiet_NaN();
    std::vector<PublicSupportLayerEvidence> support_layer_geometry;
    double first_support_print_z = std::numeric_limits<double>::quiet_NaN();
    double first_support_footprint_area_mm2 = 0.0;
    double first_support_footprint_width_mm = 0.0;
    double first_support_footprint_height_mm = 0.0;
    bool finite = true;
};

// Preserve the published density fixture's former raft_first_layer_expansion default.
static RaftStackEvidence observe(int raft_layers, double first_layer_density,
                                 double raft_contact_distance = 0.0,
                                 double support_top_z_distance = 0.2,
                                 double first_layer_expansion = 2.0,
                                 bool collect_first_layer_footprint = false)
{
    Print print;
    slice_with_tree_support(tree_support_raft_overhang_contracts::raft_cap_overhang_fixture(),
                            print, "organic", 30, 1, raft_layers, {
        { "printable_area",                    "-100x-100,200x-100,200x200,-100x200" },
        { "layer_height",                       0.2 },
        { "initial_layer_print_height",         0.2 },
        { "support_top_z_distance",             support_top_z_distance },
        { "support_interface_top_layers",       3 },
        { "support_interface_bottom_layers",    0 },
        { "support_remove_small_overhang",      false },
        { "support_on_build_plate_only",        true },
        { "independent_support_layer_height",   false },
        { "raft_contact_distance",              raft_contact_distance },
        { "raft_expansion",                     0.0 },
        { "raft_first_layer_expansion",         first_layer_expansion },
        { "raft_first_layer_density",           first_layer_density },
        { "tree_support_auto_brim",             false },
        { "tree_support_brim_width",            0.0 },
        { "tree_support_top_rate",               "30%" },
        { "tree_support_branch_distance_organic", 1.0 },
        { "tree_support_branch_angle_organic",   40.0 },
        { "tree_support_branch_diameter_angle",  5.0 },
        { "tree_support_tip_diameter",           0.8 },
        { "tree_support_branch_diameter_organic", 2.0 },
        { "tree_support_wall_count",              1 },
        { "support_base_pattern",                 "hollow" },
        { "support_line_width",                   0.4 },
        { "line_width",                           0.4 },
        { "nozzle_diameter",                      "0.4" },
        { "skirt_loops",                          0 },
        { "brim_type",                            "no_brim" },
        { "brim_width",                           0.0 },
        { "enable_arc_fitting",                   false },
        { "resolution",                           0.01 },
    });

    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    REQUIRE_FALSE(object.layers().empty());
    const Layer &first_object_layer = *object.layers().front();

    RaftStackEvidence result;
    result.object_bottom_z = double(first_object_layer.print_z - first_object_layer.height);
    result.first_object_print_z = double(first_object_layer.print_z);
    result.first_object_height = double(first_object_layer.height);
    REQUIRE(std::isfinite(result.first_object_print_z));
    REQUIRE(std::isfinite(result.first_object_height));

    const SupportLayer *first_support_layer = nullptr;
    const SupportLayer *first_physical_support_layer = nullptr;
    for (const SupportLayer *layer : object.support_layers()) {
        if (layer == nullptr) {
            result.finite = false;
            continue;
        }
        const double layer_z = double(layer->print_z);
        result.finite = result.finite && std::isfinite(layer_z);
        PublicSupportLayerEvidence public_layer;
        public_layer.bottom_z = double(layer->bottom_z());
        public_layer.print_z = layer_z;
        public_layer.height = double(layer->height);
        for_each_extrusion_path(layer->support_fills, [&](const ExtrusionPath &path) {
            const double path_length_mm = unscale<double>(path.length());
            if (std::isfinite(path_length_mm) && path_length_mm > 0.0) {
                ++public_layer.positive_support_path_count;
                public_layer.positive_support_path_length_mm += path_length_mm;
            }
        });
        result.support_layer_geometry.emplace_back(std::move(public_layer));
        // With raft contact distance pinned to zero, physical raft layers sit below
        // the first object layer. Count those public layers without using the internal
        // base/interface split formula.
        if (layer_z < result.first_object_print_z - EPSILON) {
            ++result.layers_below_first_object;
            result.highest_below_object_print_z =
                std::max(result.highest_below_object_print_z, layer_z);
        }
        if (first_support_layer == nullptr || layer_z < double(first_support_layer->print_z))
            first_support_layer = layer;
        // Use the first layer with positive support deposition, not the later layer where support_islands are assigned.
        if (collect_first_layer_footprint && public_layer.positive_support_path_count > 0 &&
            (first_physical_support_layer == nullptr ||
             layer->print_z < first_physical_support_layer->print_z))
            first_physical_support_layer = layer;
    }
    std::sort(result.support_layer_geometry.begin(), result.support_layer_geometry.end(),
              [](const PublicSupportLayerEvidence &lhs, const PublicSupportLayerEvidence &rhs) {
                  return lhs.print_z < rhs.print_z;
              });

    if (first_support_layer != nullptr) {
        for_each_extrusion_path(first_support_layer->support_fills, [&](const ExtrusionPath &path) {
            if (path.role() != erSupportMaterial && path.role() != erSupportMaterialInterface)
                return;
            const double length_mm = unscale<double>(path.length());
            result.finite = result.finite && std::isfinite(length_mm) && length_mm > 0.0;
            if (std::isfinite(length_mm) && length_mm > 0.0) {
                ++result.first_support_path_count;
                result.first_support_path_length_mm += length_mm;
            }
        });
    }
    result.finite = result.finite && std::isfinite(result.first_support_path_length_mm) &&
                    std::isfinite(result.object_bottom_z);
    if (collect_first_layer_footprint) {
        REQUIRE(first_physical_support_layer != nullptr);
        result.first_support_print_z = double(first_physical_support_layer->print_z);
        const Polygons physical_footprints =
            first_physical_support_layer->support_fills.polygons_covered_by_width();
        const ExPolygons merged = union_ex(physical_footprints);
        REQUIRE_FALSE(merged.empty());
        double scaled_area = 0.0;
        for (const ExPolygon &polygon : merged)
            scaled_area += std::abs(polygon.area());
        const BoundingBox footprint_bbox = get_extents(merged);
        REQUIRE(footprint_bbox.defined);
        result.first_support_footprint_area_mm2 = unscale<double>(unscale<double>(scaled_area));
        result.first_support_footprint_width_mm = unscale<double>(footprint_bbox.max.x() - footprint_bbox.min.x());
        result.first_support_footprint_height_mm = unscale<double>(footprint_bbox.max.y() - footprint_bbox.min.y());
        result.finite = result.finite && std::isfinite(result.first_support_print_z) &&
                        std::isfinite(result.first_support_footprint_area_mm2) &&
                        std::isfinite(result.first_support_footprint_width_mm) &&
                        std::isfinite(result.first_support_footprint_height_mm);
    }
    return result;
}

static std::string describe_public_support_layers(const RaftStackEvidence &evidence)
{
    std::ostringstream summary;
    for (std::size_t i = 0; i < evidence.support_layer_geometry.size(); ++i) {
        const PublicSupportLayerEvidence &layer = evidence.support_layer_geometry[i];
        summary << "row " << i << ": bottom=" << layer.bottom_z
                << " print=" << layer.print_z << " height=" << layer.height
                << " positive_paths=" << layer.positive_support_path_count
                << " positive_path_length_mm=" << layer.positive_support_path_length_mm << "; ";
    }
    return summary.str();
}

struct PhysicalRaftGapEvidence {
    double gap_mm = std::numeric_limits<double>::quiet_NaN();
};

static PhysicalRaftGapEvidence identify_four_layer_raft(const RaftStackEvidence &evidence)
{
    PhysicalRaftGapEvidence result;
    std::vector<const PublicSupportLayerEvidence *> deposited_layers;
    for (const PublicSupportLayerEvidence &layer : evidence.support_layer_geometry)
        if (layer.positive_support_path_count > 0 && layer.positive_support_path_length_mm > 0.0)
            deposited_layers.push_back(&layer);

    INFO("Public support rows: " << describe_public_support_layers(evidence));
    REQUIRE(deposited_layers.size() >= 4);
    // The first four deposited support rows are the configured raft stack. Later
    // deposited rows can be branches that span the physical raft/object clearance.
    double previous_raft_top = deposited_layers.front()->bottom_z;
    CHECK_THAT(previous_raft_top, Catch::Matchers::WithinAbs(0.0, EPSILON));
    for (std::size_t i = 0; i < 4; ++i) {
        const PublicSupportLayerEvidence &layer = *deposited_layers[i];
        REQUIRE(std::abs(layer.bottom_z - previous_raft_top) <= EPSILON);
        REQUIRE(layer.print_z > previous_raft_top + EPSILON);
        REQUIRE_THAT(layer.print_z - layer.bottom_z,
                    Catch::Matchers::WithinAbs(layer.height, EPSILON));
        REQUIRE(layer.print_z <= evidence.object_bottom_z + EPSILON);
        previous_raft_top = layer.print_z;
    }
    result.gap_mm = evidence.object_bottom_z - previous_raft_top;
    return result;
}

} // namespace tree_support_raft_stack_settings_contracts

TEST_CASE("Raft layer endpoints and first-layer density reach public support geometry",
          "[TreeSupport][SupportSettingsVariance][TreeSupportRaftStackSettings]")
{
    using namespace tree_support_raft_stack_settings_contracts;
    // Density also affects a no-raft first support flange (SupportCommon.cpp), so
    // observe that path rather than treating the density option as inert at raft 0.
    const RaftStackEvidence no_raft_sparse = observe(0, 10.0);
    const RaftStackEvidence no_raft_solid  = observe(0, 100.0);
    // Four layers are the minimum configuration that includes first, repeated base,
    // interface, and contact raft layers.
    const RaftStackEvidence four_raft_sparse = observe(4, 10.0);
    const RaftStackEvidence four_raft_solid  = observe(4, 100.0);
    const RaftStackEvidence max_raft         = observe(100, 90.0);

    for (const RaftStackEvidence *evidence :
         { &no_raft_sparse, &no_raft_solid, &four_raft_sparse, &four_raft_solid, &max_raft }) {
        REQUIRE(evidence->finite);
        REQUIRE(evidence->first_support_path_count > 0);
        REQUIRE(evidence->first_support_path_length_mm > 0.0);
    }

    CHECK(no_raft_sparse.layers_below_first_object == 0);
    CHECK(no_raft_solid.layers_below_first_object == 0);
    CHECK(four_raft_sparse.layers_below_first_object == 4);
    CHECK(four_raft_solid.layers_below_first_object == 4);
    CHECK(max_raft.layers_below_first_object == 100);

    for (const RaftStackEvidence *evidence : { &four_raft_sparse, &four_raft_solid, &max_raft }) {
        CHECK_THAT(evidence->highest_below_object_print_z,
                   Catch::Matchers::WithinAbs(
                       evidence->first_object_print_z - evidence->first_object_height, EPSILON));
    }

    CHECK(no_raft_solid.first_support_path_length_mm >
          no_raft_sparse.first_support_path_length_mm * 1.5);
    CHECK(four_raft_solid.first_support_path_length_mm >
          four_raft_sparse.first_support_path_length_mm * 1.5);
}


TEST_CASE("Raft contact distance sets object clearance above the raft",
          "[TreeSupport][SupportSettingsVariance][TreeSupportRaftContactDistance]")
{
    using namespace tree_support_raft_stack_settings_contracts;
    // A no-raft object has no raft surface to separate from, even with a positive configured distance.
    const RaftStackEvidence no_raft_positive = observe(0, 90.0, 0.4, 0.2, 0.0);
    const RaftStackEvidence raft_zero = observe(4, 90.0, 0.0, 0.2, 0.0);
    const RaftStackEvidence raft_positive = observe(4, 90.0, 0.4, 0.2, 0.0);
    // The registered tooltip says Support Top Z Distance = 0 forces raft contact.
    const RaftStackEvidence raft_top_zero = observe(4, 90.0, 0.4, 0.0, 0.0);

    for (const RaftStackEvidence *evidence :
         { &no_raft_positive, &raft_zero, &raft_positive, &raft_top_zero })
        REQUIRE(evidence->finite);

    CHECK_THAT(no_raft_positive.object_bottom_z, Catch::Matchers::WithinAbs(0.0, EPSILON));
    const PhysicalRaftGapEvidence raft_zero_gap = identify_four_layer_raft(raft_zero);
    INFO("Zero-gap raft public rows: " << describe_public_support_layers(raft_zero));
    CHECK_THAT(raft_zero_gap.gap_mm, Catch::Matchers::WithinAbs(0.0, EPSILON));
    const PhysicalRaftGapEvidence raft_positive_gap = identify_four_layer_raft(raft_positive);
    INFO("Positive-gap raft public rows: " << describe_public_support_layers(raft_positive));
    CHECK_THAT(raft_positive_gap.gap_mm, Catch::Matchers::WithinAbs(0.4, EPSILON));
    const PhysicalRaftGapEvidence raft_top_zero_gap = identify_four_layer_raft(raft_top_zero);
    INFO("Zero-top-gap public rows: " << describe_public_support_layers(raft_top_zero));
    CHECK_THAT(raft_top_zero_gap.gap_mm, Catch::Matchers::WithinAbs(0.0, EPSILON));
}

TEST_CASE("Raft first-layer expansion grows the physical support footprint",
          "[TreeSupport][SupportSettingsVariance][TreeSupportRaftFirstLayerExpansion]")
{
    using namespace tree_support_raft_stack_settings_contracts;
    const RaftStackEvidence no_raft_zero = observe(0, 90.0, 0.0, 0.2, 0.0, true);
    const RaftStackEvidence no_raft_expanded = observe(0, 90.0, 0.0, 0.2, 1.0, true);
    const RaftStackEvidence raft_zero = observe(4, 90.0, 0.0, 0.2, 0.0, true);
    const RaftStackEvidence raft_expanded = observe(4, 90.0, 0.0, 0.2, 1.0, true);

    for (const RaftStackEvidence *evidence :
         { &no_raft_zero, &no_raft_expanded, &raft_zero, &raft_expanded }) {
        REQUIRE(evidence->finite);
        REQUIRE(evidence->first_support_path_count > 0);
        REQUIRE(evidence->first_support_footprint_area_mm2 > 0.0);
        REQUIRE(evidence->first_support_footprint_width_mm > 0.0);
        REQUIRE(evidence->first_support_footprint_height_mm > 0.0);
    }

    for (const RaftStackEvidence *evidence :
         { &no_raft_zero, &no_raft_expanded, &raft_zero, &raft_expanded })
        CHECK_THAT(evidence->first_support_print_z, Catch::Matchers::WithinAbs(0.2, EPSILON));
    CHECK(no_raft_expanded.first_support_footprint_area_mm2 >
          no_raft_zero.first_support_footprint_area_mm2 + 0.1);
    CHECK(raft_expanded.first_support_footprint_area_mm2 >
          raft_zero.first_support_footprint_area_mm2 + 0.1);
    CHECK(no_raft_expanded.first_support_footprint_width_mm >
          no_raft_zero.first_support_footprint_width_mm + 0.2);
    CHECK(no_raft_expanded.first_support_footprint_height_mm >
          no_raft_zero.first_support_footprint_height_mm + 0.2);
    CHECK(raft_expanded.first_support_footprint_width_mm >
          raft_zero.first_support_footprint_width_mm + 0.2);
    CHECK(raft_expanded.first_support_footprint_height_mm >
          raft_zero.first_support_footprint_height_mm + 0.2);
}

// Branches landing on the lower plate get the bottom gap and then every bottom interface layer asked for. The contact
// search stops at the gap and interface height below each layer, so it must still reach the plate from the highest
// interface layer, and the layers above must not get an interface.
TEST_CASE("Tree support resting on the model gets every bottom interface layer above the gap", "[TreeSupport]")
{
    const int    interface_layers = 2;
    const double lower_top = 3., upper_bottom = 16.; // two_tier_mesh()
    Slic3r::Print print;
    slice_with_tree_support(two_tier_mesh(), print, "tree_slim", 30, 0, 0, {
        { "support_interface_top_layers",    interface_layers },
        { "support_interface_bottom_layers", interface_layers },
        { "support_bottom_z_distance",       0.2 },
    });

    int above_plate = 0, between_plates = 0;
    for (const SupportLayer *layer : print.objects().front()->support_layers()) {
        bool has_interface = false;
        for (const ExtrusionEntity *entity : layer->support_fills.flatten().entities)
            has_interface |= entity->role() == erSupportMaterialInterface;
        if (! has_interface)
            continue;
        if (layer->print_z > lower_top && layer->print_z < lower_top + 1.5)
            ++above_plate;
        else if (layer->print_z < upper_bottom - 1.5)
            ++between_plates;
    }
    CHECK(above_plate == interface_layers);
    CHECK(between_plates == 0);
}

// Each node under an overhang adds the whole overhang to its roof list, so the top interface is a solid sheet rather
// than the branch circles alone. Counting interface layers would not notice the sheet missing.
TEST_CASE("Tree support top interface covers the whole overhang", "[TreeSupport]")
{
    const double upper_bottom = 16.; // two_tier_mesh()
    Slic3r::Print print;
    slice_with_tree_support(two_tier_mesh(), print, "tree_slim", 30, 0, 0, {
        // The test print is centred on the origin, and tree support drops nodes off the bed.
        { "printable_area",               "-100x-100,100x-100,100x100,-100x100" },
        { "support_interface_top_layers", 2 },
        { "support_interface_spacing",    0 },
    });
    const PrintObject &object = *print.objects().front();

    // The underside of the upper plate, less the column and a margin for the xy distance kept around it.
    ExPolygons underside, column;
    for (const Layer *layer : object.layers())
        if (layer->print_z < upper_bottom)
            column = layer->lslices;
        else if (underside.empty())
            underside = layer->lslices;
    const ExPolygons overhang = diff_ex(underside, offset_ex(column, scaled<float>(2.)));
    REQUIRE(area(overhang) > 0);

    const SupportLayer *top_interface = nullptr;
    for (const SupportLayer *layer : object.support_layers())
        if (layer->print_z < upper_bottom)
            for (const ExtrusionEntity *entity : layer->support_fills.flatten().entities)
                if (entity->role() == erSupportMaterialInterface)
                    top_interface = layer;
    REQUIRE(top_interface != nullptr);

    Polygons covered;
    for (const ExtrusionEntity *entity : top_interface->support_fills.flatten().entities)
        if (entity->role() == erSupportMaterialInterface)
            entity->polygons_covered_by_width(covered, scaled<float>(0.05));
    const double uncovered = area(diff_ex(overhang, covered)) / area(overhang);
    INFO("uncovered fraction " << uncovered);
    CHECK(uncovered < 0.02);
}

// Both wings join the cluster of the slab's overhang on the same layer, and each must still get its own support.
TEST_CASE("Tree support reaches every overhang that joins a cluster on the same layer", "[TreeSupport][Regression]")
{
    const char *style = GENERATE("tree_hybrid", "organic");
    CAPTURE(style);
    Slic3r::Print print;
    slice_with_tree_support(slab_with_two_wings_mesh(), print, style, 30, 0, 0, {
        // The test print is centred on the origin, and tree support drops nodes off the bed.
        { "printable_area",             "-100x-100,100x-100,100x100,-100x100" },
        { "initial_layer_print_height", 0.2 },
        // Overhangs join a cluster within one line width, and the default of 0 never joins them.
        { "line_width",                 0.45 },
    });
    const PrintObject *object = print.objects().front();

    // The slab is 10 mm deep and centred between the wings, which reach 6 mm past it on each side.
    const BoundingBox top        = get_extents(object->layers().back()->lslices);
    const coord_t     wing_depth = (top.size().y() - scaled<coord_t>(10.)) / 2;
    REQUIRE(wing_depth > scaled<coord_t>(5.));
    // Points more than 1 mm past the slab's edge are under a wing, not under the slab's own overhang.
    const coord_t front_limit = top.min.y() + wing_depth - scaled<coord_t>(1.);
    const coord_t back_limit  = top.max.y() - wing_depth + scaled<coord_t>(1.);

    // The wings start at 5.2 mm, so their contact is in the support layers just below.
    size_t under_front = 0;
    size_t under_back  = 0;
    for (const SupportLayer *layer : object->support_layers()) {
        if (layer->print_z < 4. || layer->print_z > 5.2 + EPSILON)
            continue;
        Points points;
        layer->support_fills.collect_points(points);
        for (const Point &pt : points) {
            if (pt.y() < front_limit)
                ++under_front;
            else if (pt.y() > back_limit)
                ++under_back;
        }
    }
    // The wings mirror each other, so each gets a similar amount. Branches spreading from the slab
    // put a little under a wing even when the wing itself has no contact.
    CAPTURE(under_front, under_back);
    REQUIRE(under_back > 0);
    REQUIRE(2 * under_front > under_back);
    REQUIRE(2 * under_back > under_front);
}

// A cube tipped onto an edge has a steep underside, which overhangs each layer below by a narrow strip only.
TEST_CASE("Organic support reaches a steep underside when the XY distance is at most half the outer wall", "[TreeSupport][Regression]")
{
    // Half of the 0.42 mm outer wall is 0.21 mm: 0.2 is below it, 0.3 above it.
    const double xy_distance = GENERATE(0.2, 0.3);
    CAPTURE(xy_distance);
    TriangleMesh mesh = make_cube(20, 20, 20);
    mesh.rotate_y(float(35. * PI / 180.));
    Slic3r::Print print;
    slice_with_tree_support(mesh, print, "organic", 60, 0, 0, {
        // The test print is centred on the origin, and tree support drops nodes off the bed.
        { "printable_area",             "-100x-100,100x-100,100x100,-100x100" },
        { "outer_wall_line_width",      0.42 },
        { "support_object_xy_distance", xy_distance },
    });
    CHECK(support_points(print).size() > 1000);
}

// Hybrid tree support grows its first layer by raft_first_layer_expansion after the support was clipped to
// the bed, so the grown footprint must be clipped again.
TEST_CASE("Hybrid tree support first layer expansion stays on the bed", "[TreeSupport][Regression]")
{
    const double bed_max_x = 56.;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "printable_area",             "0x0,56x0,56x100,0x100" },
        { "enable_support",             1 },
        { "support_type",               "tree(auto)" },
        { "support_style",              "tree_hybrid" },
        { "raft_layers",                0 },
        { "raft_first_layer_expansion", 5 },
        { "layer_height",               0.2 },
        { "initial_layer_print_height", 0.2 },
    });
    // A block with a ledge that overhangs to 2 mm from the bed's right edge, closer than the expansion.
    TriangleMesh block = make_cube(20, 40, 8);
    TriangleMesh ledge = make_cube(9.1, 40, 1.9);
    block.translate(25.f, 30.f, 0.f);
    // The ledge overlaps the block rather than touching it; a coplanar join slices ambiguously.
    ledge.translate(44.9f, 30.f, 6.f);
    block.merge(ledge);

    Slic3r::Print print;
    Slic3r::Model model;
    Slic3r::Test::init_print(std::vector<TriangleMesh>{ std::move(block) }, print, model, config, nullptr, false);
    print.process();

    const PrintObject *object = print.objects().front();
    REQUIRE(!object->support_layers().empty());
    Points first_layer;
    object->support_layers().front()->support_fills.collect_points(first_layer);
    REQUIRE(!first_layer.empty());
    const Point shift = object->instances().front().shift;
    double max_x = 0.;
    for (const Point &pt : first_layer)
        max_x = std::max(max_x, unscale<double>(pt.x() + shift.x()));
    // Without the expansion the support stops near the ledge's edge at 54 mm, so this shows the expansion ran.
    REQUIRE(max_x > 55.);
    CHECK(max_x <= bed_max_x);
}
