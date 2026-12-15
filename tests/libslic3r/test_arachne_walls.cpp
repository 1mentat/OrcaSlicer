#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "libslic3r/BoundingBox.hpp"
#include <initializer_list>
#include <limits>
// Test file for Arachne wall generation
// 
// Tests for duplicate/coinciding wall segment detection in Arachne output.
// 
// This test reproduces an issue where Arachne generates duplicate extrusion
// segments at certain min_bead_width settings. The test uses a polygon with
// an outer rectangle (0,0)-(20,20) and an inner cutout (0.5,0.5)-(19.5,19.5).
//
// With precise_outer_wall enabled and min_bead_width at 50% (0.20mm), Arachne
// generates two separate closed contours that share a coinciding edge at y=19.75.
// At 60% (0.24mm), Arachne handles this differently and avoids the duplicate.
//
// Parameters are based on "0.28mm Extra Draft @BBL X1C" profile with:
// - 0.4mm nozzle, 0.28mm layer height
// - outer_wall_line_width: 0.42mm, inner_wall_line_width: 0.45mm
// - wall_loops: 2, precise_outer_wall: enabled

#include <catch2/catch_all.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_message.hpp>
#include "libslic3r/Arachne/WallToolPaths.hpp"
#include "libslic3r/Arachne/SkeletalTrapezoidation.hpp"
#include "libslic3r/Arachne/utils/ExtrusionLine.hpp"
#include "libslic3r/Arachne/BeadingStrategy/BeadingStrategyFactory.hpp"
#include "libslic3r/Arachne/BeadingStrategy/BeadingStrategy.hpp"
#include "libslic3r/Flow.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Geometry/Voronoi.hpp"
#include "libslic3r/Arachne/utils/PolygonsSegmentIndex.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include "libslic3r/libslic3r.h"
#include <vector>
#include <utility>
#include <math.h>
#include "libslic3r/Arachne/utils/ExtrusionJunction.hpp"
#include "libslic3r/PerimeterGenerator.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Layer.hpp"

using namespace Slic3r;
using namespace Slic3r::Arachne;

namespace {

// Represents a segment with direction-independent comparison
struct Segment {
    Point from;
    Point to;
    size_t inset_idx;
    
    // Normalize segment so that the "smaller" point comes first
    // This allows direction-independent comparison
    Segment normalized() const {
        if (from < to || (from.x() == to.x() && from.y() < to.y())) {
            return *this;
        }
        return {to, from, inset_idx};
    }
    
    bool operator<(const Segment& other) const {
        auto a = normalized();
        auto b = other.normalized();
        if (a.inset_idx != b.inset_idx) return a.inset_idx < b.inset_idx;
        if (a.from != b.from) return a.from < b.from;
        return a.to < b.to;
    }
    
    bool operator==(const Segment& other) const {
        auto a = normalized();
        auto b = other.normalized();
        return a.inset_idx == b.inset_idx && a.from == b.from && a.to == b.to;
    }
};

// Check if two points are approximately equal within tolerance
bool points_approx_equal(const Point& a, const Point& b, coord_t tolerance) {
    return std::abs(a.x() - b.x()) <= tolerance && std::abs(a.y() - b.y()) <= tolerance;
}

// Check if two segments are approximately equal (direction-independent)
bool segments_approx_equal(const Segment& a, const Segment& b, coord_t tolerance) {
    if (a.inset_idx != b.inset_idx) return false;
    
    // Check both directions
    bool same_dir = points_approx_equal(a.from, b.from, tolerance) && 
                    points_approx_equal(a.to, b.to, tolerance);
    bool reverse_dir = points_approx_equal(a.from, b.to, tolerance) && 
                       points_approx_equal(a.to, b.from, tolerance);
    return same_dir || reverse_dir;
}

// Extract all segments from toolpaths (all inset indices)
std::vector<Segment> extract_all_segments(const std::vector<VariableWidthLines>& toolpaths) {
    std::vector<Segment> segments;
    
    for (const auto& inset : toolpaths) {
        for (const auto& line : inset) {
            if (line.junctions.size() < 2) continue;
            
            for (size_t i = 0; i + 1 < line.junctions.size(); ++i) {
                segments.push_back({
                    line.junctions[i].p,
                    line.junctions[i + 1].p,
                    line.inset_idx
                });
            }
        }
    }
    
    return segments;
}

// Find duplicate segments within tolerance
std::vector<std::pair<Segment, Segment>> find_duplicate_segments(
    const std::vector<Segment>& segments, 
    coord_t tolerance) 
{
    std::vector<std::pair<Segment, Segment>> duplicates;
    
    for (size_t i = 0; i < segments.size(); ++i) {
        for (size_t j = i + 1; j < segments.size(); ++j) {
            if (segments_approx_equal(segments[i], segments[j], tolerance)) {
                duplicates.emplace_back(segments[i], segments[j]);
            }
        }
    }
    
    return duplicates;
}

// Create params matching "0.28mm Extra Draft @BBL X1C" profile
WallToolPathsParams make_bbl_x1c_028_params(int min_bead_width_percent) {
    constexpr double nozzle_diameter = 0.4;
    
    WallToolPathsParams params;
    params.min_bead_width = float(min_bead_width_percent / 100.0 * nozzle_diameter);
    params.min_feature_size = float(0.25 * nozzle_diameter);
    params.wall_transition_filter_deviation = float(0.25 * nozzle_diameter);
    params.wall_transition_length = float(1.0 * nozzle_diameter);
    params.wall_transition_angle = 10.0f;
    params.wall_distribution_count = 1;
    params.min_length_factor = 0.5f;
    params.is_top_or_bottom_layer = false;
    return params;
}

// Run Arachne wall generation test with specified min_bead_width percentage
// Returns the number of duplicate segments found
size_t run_arachne_test(int min_bead_width_percent) {
    constexpr double layer_height = 0.28;
    constexpr double ext_perimeter_width_mm = 0.42;
    constexpr double perimeter_width_mm = 0.45;
    
    // Spacing calculation: width - height * (1 - PI/4)
    constexpr double spacing_factor = 1.0 - 0.25 * M_PI;
    double ext_perimeter_spacing_mm = ext_perimeter_width_mm - layer_height * spacing_factor;
    double perimeter_spacing_mm = perimeter_width_mm - layer_height * spacing_factor;
    
    coord_t ext_perimeter_width = scaled<coord_t>(ext_perimeter_width_mm);
    coord_t ext_perimeter_spacing = scaled<coord_t>(ext_perimeter_spacing_mm);
    coord_t perimeter_spacing = scaled<coord_t>(perimeter_spacing_mm);
    
    coord_t bead_width_0 = ext_perimeter_spacing;
    coord_t bead_width_x = perimeter_spacing;
    size_t  inset_count  = 2;
    
    // precise_outer_wall enabled
    float precise_offset = -float(ext_perimeter_width - ext_perimeter_spacing);
    coord_t wall_0_inset = -coord_t(ext_perimeter_width / 2 - ext_perimeter_spacing / 2);
    
    auto params = make_bbl_x1c_028_params(min_bead_width_percent);
    
    // Test polygon: outer rectangle with inner cutout creating 0.5mm frame
    Polygon outer_raw;
    outer_raw.points.emplace_back(Point::new_scale(0.0, 0.0));
    outer_raw.points.emplace_back(Point::new_scale(20.0, 0.0));
    outer_raw.points.emplace_back(Point::new_scale(20.0, 20.0));
    outer_raw.points.emplace_back(Point::new_scale(0.0, 20.0));
    
    Polygon inner_raw;
    inner_raw.points.emplace_back(Point::new_scale(0.5, 0.5));
    inner_raw.points.emplace_back(Point::new_scale(0.5, 19.5));
    inner_raw.points.emplace_back(Point::new_scale(19.5, 19.5));
    inner_raw.points.emplace_back(Point::new_scale(19.5, 0.5));
    
    ExPolygon input_expolygon;
    input_expolygon.contour = outer_raw;
    input_expolygon.holes.push_back(inner_raw);
    
    ExPolygons offset_result = offset_ex(input_expolygon, precise_offset);
    Polygons outline;
    for (const auto& expoly : offset_result) {
        outline.push_back(expoly.contour);
        for (const auto& hole : expoly.holes) {
            outline.push_back(hole);
        }
    }
    
    WallToolPaths wallToolPaths(outline, bead_width_0, bead_width_x, 
                                 inset_count, wall_0_inset, 
                                 layer_height, params);
    auto toolpaths = wallToolPaths.getToolPaths();
    
    auto all_segments = extract_all_segments(toolpaths);
    auto duplicates = find_duplicate_segments(all_segments, scaled<coord_t>(0.1));
    
    return duplicates.size();
}

} // anonymous namespace

TEST_CASE("Arachne wall generation - 50% min_bead_width", "[Arachne]") {
    size_t duplicates = run_arachne_test(50);
    REQUIRE(duplicates == 0);
}

TEST_CASE("Arachne wall generation - 60% min_bead_width", "[Arachne]") {
    size_t duplicates = run_arachne_test(60);
    REQUIRE(duplicates == 0);
}

// Regression test for #14376 ("Fuzzy skin artifacting" — a surface bulge at a fixed height).
//
// PR #14031 changed WideningBeadingStrategy::compute() to take the thin-wall single-bead
// branch whenever thickness < getTransitionThickness(1). That branch emits a single bead at
// the full wall thickness and ignores the requested bead_count. When the skeletal graph asks
// for 2 beads at a thickness inside the 1<->2 transition band (between the inner wall width and
// getTransitionThickness(1)), the request was collapsed into one over-wide bead — an
// over-extruded line that shows up as a bulge on curved surfaces at a deterministic height.
//
// Profile mirrors the reporter's project ("0.20mm Standard @BBL X1C", 0.4mm nozzle):
//   outer 0.42mm / inner 0.45mm, min_bead_width 85% (0.34mm), 2 walls (max_bead_count 4).
// For these numbers wall_split_middle_threshold = 2*0.34/0.42 - 1 = 0.619, so
// getTransitionThickness(1) = (1 + 0.619) * 0.42 = 0.68mm. A 0.5mm-thick wall therefore sits
// in the transition band: alpha produced 2 beads here, beta collapses it to 1 fat bead.
TEST_CASE("Arachne widening keeps two beads in transition band (#14376)", "[Arachne]") {

    // Widths in mm; the scaled coord_t values and the thresholds below are both derived from
    // these so a width change cannot silently desync the transition-band math.
    const double outer_mm = 0.42, inner_mm = 0.45, min_bead_mm = 0.34; // min_bead = 85% of 0.4mm nozzle

    const coord_t outer_width = scaled<coord_t>(outer_mm);
    const coord_t inner_width = scaled<coord_t>(inner_mm);
    const coord_t min_bead_width = scaled<coord_t>(min_bead_mm);
    const coord_t min_feature_size = scaled<coord_t>(0.10); // 25% of 0.4mm nozzle
    const coord_t transition_length = scaled<coord_t>(0.40);
    const coord_t max_bead_count = 4; // 2 * wall_loops

    // Same derivation as WallToolPaths.cpp.
    const double split_middle_threshold = std::clamp(2.0 * min_bead_mm / outer_mm - 1.0, 0.01, 0.99);
    const double add_middle_threshold = std::clamp(min_bead_mm / inner_mm, 0.01, 0.99);

    auto strategy = BeadingStrategyFactory::makeStrategy(
        outer_width, inner_width, transition_length,
        /*transitioning_angle*/ float(M_PI / 4.0), /*print_thin_walls*/ true,
        min_bead_width, min_feature_size,
        split_middle_threshold, add_middle_threshold,
        max_bead_count, /*outer_wall_offset*/ 0, /*inward_distributed_center_wall_count*/ 1);

    // A wall thickness inside the 1<->2 bead transition band (inner_width < t < transition).
    const coord_t thickness = scaled<coord_t>(0.50);
    REQUIRE(thickness > inner_width);
    REQUIRE(thickness < strategy->getTransitionThickness(1));

    // When the graph requests 2 beads, the strategy must produce 2 beads — not collapse them
    // into a single full-thickness (bulge) bead.
    const BeadingStrategy::Beading beading = strategy->compute(thickness, 2);
    REQUIRE(beading.bead_widths.size() == 2);

    // And neither bead may be over-wide: a single collapsed bead would be ~0.5mm (the full
    // thickness), well above the configured wall widths.
    for (const coord_t w : beading.bead_widths)
        CHECK(w <= inner_width);
}

namespace {
// Exposes the protected static interpolate() for a focused unit test.
struct InterpolateProbe : SkeletalTrapezoidation {
    using SkeletalTrapezoidation::interpolate;
};
} // anonymous namespace

// interpolate() indexes the merged beading with an index derived from `left`. The merged beading
// follows the thicker of left/right, so when the thicker side has fewer insets the index runs past
// its end.
TEST_CASE("Beading interpolation tolerates a thicker side with fewer insets", "[Arachne][Regression]") {
    using Beading = BeadingStrategy::Beading;

    // Thicker side (right) has fewer insets, so the merged beading holds only 2 toolpath locations.
    const coord_t w = scaled<coord_t>(0.42);
    Beading left;
    left.total_thickness = scaled<coord_t>(1.0);
    left.bead_widths = { w, w, w, w };
    left.toolpath_locations = { scaled<coord_t>(0.1), scaled<coord_t>(0.3), scaled<coord_t>(0.5), scaled<coord_t>(0.7) };
    left.left_over = 0;

    Beading right;
    right.total_thickness = scaled<coord_t>(2.0);
    right.bead_widths = { w, w };
    right.toolpath_locations = { scaled<coord_t>(0.1), scaled<coord_t>(0.3) };
    right.left_over = 0;

    // Just past left's location [2] (0.5), so the derived index is 2, past the end of the 2-inset merged beading.
    const coord_t switching_radius = scaled<coord_t>(0.6);

    Beading result;
    REQUIRE_NOTHROW(result = InterpolateProbe::interpolate(left, 0.5, right, switching_radius));

    // With the guard the adjustment is skipped, so the result is the plain interpolation.
    const Beading expected = InterpolateProbe::interpolate(left, 0.5, right);
    REQUIRE(result.toolpath_locations.size() == expected.toolpath_locations.size());
    REQUIRE(result.bead_widths.size() == expected.bead_widths.size());
    for (size_t i = 0; i < expected.toolpath_locations.size(); ++i) {
        CHECK(result.toolpath_locations[i] == expected.toolpath_locations[i]);
        CHECK(result.bead_widths[i] == expected.bead_widths[i]);
    }
}

namespace arachne_wall_transition_contracts {

struct ConfiguredWall {
    PrintConfig       print;
    PrintObjectConfig object;
};

ConfiguredWall wall_config(double transition_length_percent,
                           double filter_deviation_percent,
                           double transition_angle,
                           int    distribution_count,
                           double maximum_resolution_mm,
                           double maximum_deviation_mm,
                           double min_feature_size_percent = 25.,
                           double min_bead_width_percent = 50.,
                           double initial_layer_min_bead_width_percent = 85.,
                           double min_length_factor = 0.5)
{
    ConfiguredWall config;
    config.print.nozzle_diameter.values = {0.4};
    config.object.layer_height.value = 0.2;
    config.object.min_feature_size.value = min_feature_size_percent;
    config.object.min_bead_width.value = min_bead_width_percent;
    config.object.initial_layer_min_bead_width.value = initial_layer_min_bead_width_percent;
    config.object.min_length_factor.value = min_length_factor;
    config.object.wall_transition_length.value = transition_length_percent;
    config.object.wall_transition_filter_deviation.value = filter_deviation_percent;
    config.object.wall_transition_angle.value = transition_angle;
    config.object.wall_distribution_count.value = distribution_count;
    config.object.wall_maximum_resolution.value = maximum_resolution_mm;
    config.object.wall_maximum_deviation.value = maximum_deviation_mm;
    return config;
}

WallToolPathsParams params_for(const ConfiguredWall &config, int layer_id = 1)
{
    return make_paths_params(layer_id, config.object, config.print);
}

Polygon plus_outline()
{
    constexpr double fixture_scale = 0.3;
    Polygon outline;
    outline.points.emplace_back(Point::new_scale(0., 0.));
    outline.points.emplace_back(Point::new_scale(24. * fixture_scale, 0.));
    outline.points.emplace_back(Point::new_scale(24. * fixture_scale, 8. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(16. * fixture_scale, 8. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(16. * fixture_scale, 16. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(24. * fixture_scale, 16. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(24. * fixture_scale, 24. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(0., 24. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(0., 16. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(8. * fixture_scale, 16. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(8. * fixture_scale, 8. * fixture_scale));
    outline.points.emplace_back(Point::new_scale(0., 8. * fixture_scale));
    return outline;
}

Polygon round_outline(double radius_mm = 12.)
{
    Polygon outline;
    constexpr int points = 256;
    for (int i = 0; i < points; ++i) {
        const double angle = 2. * M_PI * double(i) / double(points);
        outline.points.emplace_back(Point::new_scale(radius_mm + radius_mm * std::cos(angle),
                                                       radius_mm + radius_mm * std::sin(angle)));
    }
    return outline;
}

Polygon shallow_bump_outline(bool bumped)
{
    Polygon outline;
    outline.points.emplace_back(Point::new_scale(0., 0.));
    outline.points.emplace_back(Point::new_scale(20., 0.));
    outline.points.emplace_back(Point::new_scale(20., 10.));
    if (bumped) {
        outline.points.emplace_back(Point::new_scale(10.1, 10.));
        outline.points.emplace_back(Point::new_scale(10., 10.02));
        outline.points.emplace_back(Point::new_scale(9.9, 10.));
    }
    outline.points.emplace_back(Point::new_scale(0., 10.));
    return outline;
}

Polygon transition_wedge_outline()
{
    Polygon wedge;
    wedge.points.emplace_back(Point::new_scale(0., 0.));
    wedge.points.emplace_back(Point::new_scale(20., -5.359));
    wedge.points.emplace_back(Point::new_scale(20., 5.359));
    return wedge;
}

Polygon thin_taper_outline()
{
    // The total cross-section thickness grows by 0.2 mm per millimeter of x.
    Polygon taper;
    taper.points.emplace_back(Point::new_scale(0., 0.));
    taper.points.emplace_back(Point::new_scale(30., -3.));
    taper.points.emplace_back(Point::new_scale(30., 3.));
    return taper;
}

struct WallSummary {
    size_t lines = 0;
    size_t junctions = 0;
    size_t open_odd_lines = 0;
    double witness_length_mm = 0.;
    double witness_width_area_mm2 = 0.;
    double length_mm = 0.;
    double width_area_mm2 = 0.;
    double width_squared_length_mm3 = 0.;
    double minimum_width_mm = 1e9;
    double maximum_width_mm = 0.;
    double maximum_y_mm = -std::numeric_limits<double>::infinity();
    double width_span_mm = 0.;
    bool finite = true;
    bool inside_fixture = true;
};

WallSummary summarize(const std::vector<VariableWidthLines> &toolpaths,
                      const BoundingBox &fixture_bounds,
                      const BoundingBox *witness_bounds = nullptr)
{
    const double fixture_min_x = unscaled<double>(fixture_bounds.min.x()) - 0.05;
    const double fixture_max_x = unscaled<double>(fixture_bounds.max.x()) + 0.05;
    const double fixture_min_y = unscaled<double>(fixture_bounds.min.y()) - 0.05;
    const double fixture_max_y = unscaled<double>(fixture_bounds.max.y()) + 0.05;
    WallSummary summary;
    for (const VariableWidthLines &inset : toolpaths) {
        for (const ExtrusionLine &line : inset) {
            if (line.empty())
                continue;
            ++summary.lines;
            summary.junctions += line.junctions.size();
            if (line.is_odd && !line.is_closed)
                ++summary.open_odd_lines;
            for (const ExtrusionJunction &junction : line.junctions) {
                const double x = unscaled<double>(junction.p.x());
                const double y = unscaled<double>(junction.p.y());
                const double w = unscaled<double>(junction.w);
                summary.minimum_width_mm = std::min(summary.minimum_width_mm, w);
                summary.maximum_width_mm = std::max(summary.maximum_width_mm, w);
                summary.maximum_y_mm = std::max(summary.maximum_y_mm, y);
                summary.finite &= std::isfinite(x) && std::isfinite(y) && std::isfinite(w);
                summary.inside_fixture &= x >= fixture_min_x && x <= fixture_max_x &&
                                           y >= fixture_min_y && y <= fixture_max_y;
            }
            for (size_t i = 1; i < line.junctions.size(); ++i) {
                const ExtrusionJunction &previous = line.junctions[i - 1];
                const ExtrusionJunction &current = line.junctions[i];
                const double segment_dx = unscaled<double>(current.p.x() - previous.p.x());
                const double segment_dy = unscaled<double>(current.p.y() - previous.p.y());
                const double segment_mm = std::hypot(segment_dx, segment_dy);
                const double mean_width_mm = 0.5 * (unscaled<double>(line.junctions[i].w) +
                                                     unscaled<double>(line.junctions[i - 1].w));
                summary.length_mm += segment_mm;
                summary.width_area_mm2 += segment_mm * mean_width_mm;
                if (witness_bounds != nullptr && segment_mm > 0.) {
                    // Clip each emitted centerline segment to the analytic witness box. This
                    // observes the interval between junctions, so a long straight taper is
                    // still witnessed when Arachne emits only its endpoints.
                    const double x0 = unscaled<double>(previous.p.x());
                    const double y0 = unscaled<double>(previous.p.y());
                    const double xmin = unscaled<double>(witness_bounds->min.x());
                    const double ymin = unscaled<double>(witness_bounds->min.y());
                    const double xmax = unscaled<double>(witness_bounds->max.x());
                    const double ymax = unscaled<double>(witness_bounds->max.y());
                    double t_enter = 0.;
                    double t_exit = 1.;
                    const double p[4] = {-segment_dx, segment_dx, -segment_dy, segment_dy};
                    const double q[4] = {x0 - xmin, xmax - x0, y0 - ymin, ymax - y0};
                    bool intersects = true;
                    for (size_t edge = 0; edge < 4; ++edge) {
                        if (p[edge] == 0.) {
                            if (q[edge] < 0.)
                                intersects = false;
                        } else {
                            const double t = q[edge] / p[edge];
                            if (p[edge] < 0.)
                                t_enter = std::max(t_enter, t);
                            else
                                t_exit = std::min(t_exit, t);
                            if (t_enter > t_exit)
                                intersects = false;
                        }
                        if (!intersects)
                            break;
                    }
                    if (intersects && t_exit > t_enter) {
                        const double clipped_length = segment_mm * (t_exit - t_enter);
                        const double width0 = unscaled<double>(previous.w);
                        const double width1 = unscaled<double>(current.w);
                        const double clipped_width0 = width0 + (width1 - width0) * t_enter;
                        const double clipped_width1 = width0 + (width1 - width0) * t_exit;
                        summary.witness_length_mm += clipped_length;
                        summary.witness_width_area_mm2 += clipped_length * 0.5 * (clipped_width0 + clipped_width1);
                    }
                }
                const double w0 = unscaled<double>(line.junctions[i - 1].w);
                const double w1 = unscaled<double>(line.junctions[i].w);
                // Integral of the squared, linearly interpolated width along the segment.
                // This distinguishes width redistribution even when total material is conserved.
                summary.width_squared_length_mm3 += segment_mm * (w0 * w0 + w0 * w1 + w1 * w1) / 3.;
            }
        }
    }
    summary.width_span_mm = summary.maximum_width_mm - summary.minimum_width_mm;
    return summary;
}

WallSummary generate(const Polygon &outline, const WallToolPathsParams &params,
                     const BoundingBox *witness_bounds = nullptr)
{
    const double spacing_factor = 1. - 0.25 * M_PI;
    const coord_t bead_width_0 = scaled<coord_t>(0.42 - 0.2 * spacing_factor);
    const coord_t bead_width_x = scaled<coord_t>(0.45 - 0.2 * spacing_factor);
    const Polygons outlines{outline};
    WallToolPaths walls(outlines, bead_width_0, bead_width_x, 4, 0, 0.2, params);
    return summarize(walls.getToolPaths(), outline.bounding_box(), witness_bounds);
}

} // namespace arachne_wall_transition_contracts

TEST_CASE("Arachne wall settings map to the active wall-path controls", "[ArachneWallTransitionMapping]")
{
    using namespace arachne_wall_transition_contracts;
    const ConfiguredWall config = wall_config(250., 75., 37., 3, 0.06, 0.012);
    const WallToolPathsParams params = params_for(config);

    CHECK_THAT(params.wall_transition_length, Catch::Matchers::WithinAbs(1.0, 1e-6));
    CHECK_THAT(params.wall_transition_filter_deviation, Catch::Matchers::WithinAbs(0.3, 1e-6));
    CHECK_THAT(params.wall_transition_angle, Catch::Matchers::WithinAbs(37., 1e-6));
    CHECK(params.wall_distribution_count == 3);
    CHECK(params.wall_maximum_resolution == scaled<coord_t>(0.06));
    CHECK(params.wall_maximum_deviation == scaled<coord_t>(0.012));
}

TEST_CASE("Arachne minimum feature threshold clips only the analytic taper tip",
          "[Arachne][ArachneThresholds]")
{
    using namespace arachne_wall_transition_contracts;
    // This symmetric taper grows by 0.2 mm in total thickness per millimeter.
    // The witness x=[0.25,0.40] is below the 25% feature threshold (0.10 mm)
    // but above the 5% minimum-bead threshold (0.02 mm).
    const BoundingBox tip_witness(Point::new_scale(0.25, -0.04), Point::new_scale(0.40, 0.04));
    const auto no_feature_cut = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                            0., 5., 85., 0.5);
    const auto registered_representative = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                                       25., 5., 85., 0.5);
    const WallToolPathsParams no_cut_params = params_for(no_feature_cut);
    const WallToolPathsParams threshold_params = params_for(registered_representative);
    CHECK_THAT(no_cut_params.min_feature_size, Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(threshold_params.min_feature_size, Catch::Matchers::WithinAbs(0.1, 1e-6));
    CHECK_THAT(threshold_params.min_bead_width, Catch::Matchers::WithinAbs(0.02, 1e-6));

    const Polygon taper = thin_taper_outline();
    const WallSummary no_cut = generate(taper, no_cut_params, &tip_witness);
    const WallSummary thresholded = generate(taper, threshold_params, &tip_witness);
    for (const WallSummary &row : {no_cut, thresholded}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.length_mm > 0.5);
        CHECK(row.width_area_mm2 > 0.);
    }
    REQUIRE(no_cut.witness_length_mm > 0.05);
    CHECK(no_cut.witness_width_area_mm2 > 0.);
    CHECK_THAT(no_cut.witness_width_area_mm2 / no_cut.witness_length_mm,
               Catch::Matchers::WithinAbs(0.065, 0.012));
    CHECK_THAT(thresholded.witness_length_mm, Catch::Matchers::WithinAbs(0., 1e-9));
}

TEST_CASE("Arachne minimum bead percentage widens a thin output path",
          "[Arachne][ArachneThresholds]")
{
    using namespace arachne_wall_transition_contracts;
    const BoundingBox thin_taper_witness(Point::new_scale(0.25, -0.04), Point::new_scale(0.40, 0.04));
    const auto zero_bead_floor = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                             0., 0., 85., 0.5);
    const auto representative = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                            0., 85., 85., 0.5);
    const WallToolPathsParams zero_params = params_for(zero_bead_floor);
    const WallToolPathsParams representative_params = params_for(representative);
    CHECK_THAT(zero_params.min_bead_width, Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(representative_params.min_bead_width, Catch::Matchers::WithinAbs(0.34, 1e-6));

    const Polygon taper = thin_taper_outline();
    const WallSummary zero = generate(taper, zero_params, &thin_taper_witness);
    const WallSummary wider = generate(taper, representative_params, &thin_taper_witness);
    for (const WallSummary &row : {zero, wider}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.length_mm > 0.5);
        CHECK(row.width_area_mm2 > 0.);
        CHECK(row.minimum_width_mm > 0.);
    }
    REQUIRE(zero.witness_length_mm > 0.05);
    REQUIRE(wider.witness_length_mm > 0.05);
    CHECK(zero.witness_width_area_mm2 / zero.witness_length_mm < 0.10);
    CHECK(wider.witness_width_area_mm2 / wider.witness_length_mm >= 0.34 - 0.002);
}

TEST_CASE("Arachne uses the initial-layer bead threshold only on layer zero",
          "[Arachne][ArachneThresholds]")
{
    using namespace arachne_wall_transition_contracts;
    const auto split = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                   0., 50., 0., 0.5);
    const auto equal = wall_config(100., 25., 59., 1, 0.5, 0.025,
                                   0., 50., 50., 0.5);
    const WallToolPathsParams first_layer_params = params_for(split, 0);
    const WallToolPathsParams later_layer_params = params_for(split, 1);
    CHECK_THAT(first_layer_params.min_bead_width, Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(later_layer_params.min_bead_width, Catch::Matchers::WithinAbs(0.2, 1e-6));

    const BoundingBox thin_taper_witness(Point::new_scale(0.25, -0.04), Point::new_scale(0.40, 0.04));
    const Polygon taper = thin_taper_outline();
    const WallSummary first_layer = generate(taper, first_layer_params, &thin_taper_witness);
    const WallSummary later_layer = generate(taper, later_layer_params, &thin_taper_witness);
    const WallSummary equal_first = generate(taper, params_for(equal, 0), &thin_taper_witness);
    const WallSummary equal_later = generate(taper, params_for(equal, 1), &thin_taper_witness);
    for (const WallSummary &row : {first_layer, later_layer, equal_first, equal_later}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.length_mm > 0.5);
        CHECK(row.width_area_mm2 > 0.);
    }
    REQUIRE(first_layer.witness_length_mm > 0.05);
    REQUIRE(later_layer.witness_length_mm > 0.05);
    REQUIRE(equal_first.witness_length_mm > 0.05);
    REQUIRE(equal_later.witness_length_mm > 0.05);
    CHECK(first_layer.witness_width_area_mm2 / first_layer.witness_length_mm < 0.10);
    CHECK(later_layer.witness_width_area_mm2 / later_layer.witness_length_mm >= 0.2 - 0.002);
    CHECK_THAT(equal_first.witness_width_area_mm2 / equal_first.witness_length_mm,
               Catch::Matchers::WithinAbs(equal_later.witness_width_area_mm2 / equal_later.witness_length_mm, 0.002));
}

TEST_CASE("Arachne minimum wall length factor removes short open odd paths",
          "[Arachne][ArachneThresholds]")
{
    using namespace arachne_wall_transition_contracts;
    const auto no_length_filter = wall_config(100., 25., 10., 1, 0.5, 0.025,
                                               0., 50., 85., 0.);
    const auto maximum_length_filter = wall_config(100., 25., 10., 1, 0.5, 0.025,
                                                   0., 50., 85., 25.);
    const WallToolPathsParams no_filter_params = params_for(no_length_filter);
    const WallToolPathsParams max_filter_params = params_for(maximum_length_filter);
    CHECK_THAT(no_filter_params.min_length_factor, Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(max_filter_params.min_length_factor, Catch::Matchers::WithinAbs(25., 1e-6));

    Polygon outline;
    outline.points.emplace_back(Point::new_scale(0., 0.));
    outline.points.emplace_back(Point::new_scale(2., 0.));
    outline.points.emplace_back(Point::new_scale(2., 0.1));
    outline.points.emplace_back(Point::new_scale(0., 0.1));
    const WallSummary unfiltered = generate(outline, no_filter_params);
    const WallSummary filtered = generate(outline, max_filter_params);
    WallToolPathsParams top_zero_params = no_filter_params;
    WallToolPathsParams top_max_params = max_filter_params;
    top_zero_params.is_top_or_bottom_layer = true;
    top_max_params.is_top_or_bottom_layer = true;
    const WallSummary top_zero = generate(outline, top_zero_params);
    const WallSummary top_max = generate(outline, top_max_params);
    for (const WallSummary &row : {unfiltered, top_zero, top_max}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.length_mm > 0.);
        CHECK(row.width_area_mm2 > 0.);
    }
    REQUIRE(unfiltered.lines == 1);
    REQUIRE(unfiltered.open_odd_lines == 1);
    CHECK(unfiltered.minimum_width_mm >= 0.2 - 0.001);
    CHECK(filtered.lines == 0);
    CHECK(filtered.open_odd_lines == 0);
    CHECK(top_zero.lines == 1);
    CHECK(top_max.lines == 1);
    CHECK(top_zero.open_odd_lines == 1);
    CHECK(top_max.open_odd_lines == 1);
    CHECK(top_zero.lines == top_max.lines);
    CHECK(top_zero.junctions == top_max.junctions);
    CHECK(top_zero.open_odd_lines == top_max.open_odd_lines);
    CHECK_THAT(top_zero.length_mm, Catch::Matchers::WithinAbs(top_max.length_mm, 1e-9));
    CHECK_THAT(top_zero.width_area_mm2, Catch::Matchers::WithinAbs(top_max.width_area_mm2, 1e-9));
    CHECK_THAT(top_zero.minimum_width_mm, Catch::Matchers::WithinAbs(top_max.minimum_width_mm, 1e-9));
}

TEST_CASE("Arachne wall transitions preserve the scaled plus outline while changing wall geometry", "[ArachneWallTransition]")
{
    using namespace arachne_wall_transition_contracts;
    const Polygon outline = plus_outline();
    const WallSummary baseline = generate(outline, params_for(wall_config(100., 25., 10., 1, 0.5, 0.025)));
    const WallSummary distributed = generate(outline, params_for(wall_config(100., 25., 10., 3, 0.5, 0.025)));
    const WallSummary long_transition = generate(outline, params_for(wall_config(300., 25., 10., 3, 0.5, 0.025)));

    for (const WallSummary &row : {baseline, distributed, long_transition}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.width_span_mm > 0.05);
        CHECK(row.length_mm > 0.5);
    }

    const bool distribution_changed = std::abs(baseline.width_squared_length_mm3 - distributed.width_squared_length_mm3) > 1e-4 ||
                                      std::abs(baseline.maximum_width_mm - distributed.maximum_width_mm) > 1e-4 ||
                                      std::abs(baseline.width_area_mm2 - distributed.width_area_mm2) > 1e-3;
    CHECK(distribution_changed);
    const bool transition_changed = std::abs(distributed.width_squared_length_mm3 - long_transition.width_squared_length_mm3) > 1e-4 ||
                                    std::abs(distributed.maximum_width_mm - long_transition.maximum_width_mm) > 1e-4 ||
                                    std::abs(distributed.width_area_mm2 - long_transition.width_area_mm2) > 1e-3;
    CHECK(transition_changed);


}

TEST_CASE("Arachne wall resolution preserves a rounded wall while simplifying its sampling", "[ArachneWallResolution]")
{
    using namespace arachne_wall_transition_contracts;
    const Polygon outline = round_outline();
    const WallSummary fine = generate(outline, params_for(wall_config(100., 25., 10., 1, 0.005, 0.005)));
    const WallSummary coarse_resolution = generate(outline, params_for(wall_config(100., 25., 10., 1, 0.5, 0.005)));
    const WallSummary coarse_deviation = generate(outline, params_for(wall_config(100., 25., 10., 1, 0.005, 0.05)));
    const WallSummary coarse = generate(outline, params_for(wall_config(100., 25., 10., 1, 0.5, 0.05)));

    for (const WallSummary &row : {fine, coarse_resolution, coarse_deviation, coarse}) {
        REQUIRE(row.lines == 4);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.length_mm > 1.);
    }
    CHECK(fine.junctions > coarse_resolution.junctions);
    CHECK(coarse_deviation.junctions > coarse.junctions);
    CHECK(params_for(wall_config(100., 25., 10., 1, 0.5, 0.005)).wall_maximum_deviation == scaled<coord_t>(0.005));
    CHECK(params_for(wall_config(100., 25., 10., 1, 0.5, 0.05)).wall_maximum_deviation == scaled<coord_t>(0.05));

    // At radius 4 mm, a six-edge shortcut has about 0.0108 mm sagitta, between
    // the registered 0.005 and 0.05 mm deviation endpoints.
    const Polygon deviation_outline = round_outline(4.);
    const WallSummary strict_deviation = generate(deviation_outline, params_for(wall_config(100., 25., 10., 1, 0.5, 0.005)));
    const WallSummary permissive_deviation = generate(deviation_outline, params_for(wall_config(100., 25., 10., 1, 0.5, 0.05)));
    for (const WallSummary &row : {strict_deviation, permissive_deviation}) {
        REQUIRE(row.lines == 4);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.length_mm > 1.);
    }
    CHECK(strict_deviation.junctions > permissive_deviation.junctions);

    // Four convex circular tracks: their circumference changes by at most
    // 2*pi times a radial change. Include both rows' deviation budgets.
    const double length_budget_mm = 4. * 2. * M_PI * (0.005 + 0.05);
    CHECK_THAT(fine.length_mm, Catch::Matchers::WithinAbs(coarse.length_mm, length_budget_mm));
    REQUIRE(fine.width_area_mm2 > 0.);
    REQUIRE(coarse.width_area_mm2 > 0.);
}

TEST_CASE("Arachne wall deviation preserves a shallow boundary feature", "[Arachne][ArachneWallResolution]")
{
    using namespace arachne_wall_transition_contracts;
    const Polygon bump_outline = shallow_bump_outline(true);
    const Polygon flat_outline = shallow_bump_outline(false);
    const WallToolPathsParams strict_params = params_for(wall_config(100., 25., 10., 1, 0.5, 0.005));
    const WallToolPathsParams permissive_params = params_for(wall_config(100., 25., 10., 1, 0.5, 0.05));
    const WallSummary strict_bump = generate(bump_outline, strict_params);
    const WallSummary permissive_bump = generate(bump_outline, permissive_params);
    const WallSummary flat_control = generate(flat_outline, strict_params);

    CAPTURE(strict_bump.maximum_y_mm, permissive_bump.maximum_y_mm, flat_control.maximum_y_mm,
            strict_bump.minimum_width_mm, permissive_bump.minimum_width_mm, flat_control.minimum_width_mm);
    for (const WallSummary &row : {strict_bump, permissive_bump, flat_control}) {
        REQUIRE(row.lines == 4);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.length_mm > 1.);
    }
    CHECK(strict_bump.maximum_y_mm > flat_control.maximum_y_mm + 0.005);
    CHECK_THAT(permissive_bump.maximum_y_mm,
               Catch::Matchers::WithinAbs(flat_control.maximum_y_mm, 0.005));
}

TEST_CASE("Arachne one millimeter transition keeps low-angle wedge widths positive",
          "[Arachne][ArachneWallTransitionLength]")
{
    using namespace arachne_wall_transition_contracts;
    const WallToolPathsParams params = params_for(wall_config(250., 25., 1., 1, 0.005, 0.005));
    const WallSummary summary = generate(transition_wedge_outline(), params);

    CHECK_THAT(params.wall_transition_length, Catch::Matchers::WithinAbs(1., 1e-6));
    REQUIRE(summary.lines > 0);
    CHECK(summary.finite);
    CHECK(summary.inside_fixture);
    CHECK(summary.minimum_width_mm > 0.);
}


namespace arachne_skeletal_public_contracts {

Polygon polygon(std::initializer_list<std::pair<double, double>> coordinates)
{
    Polygon shape;
    for (const auto &[x, y] : coordinates)
        shape.points.emplace_back(Point::new_scale(x, y));
    return shape;
}

struct Summary {
    size_t paths = 0;
    size_t open_odd_paths = 0;
    size_t positive_width_junctions = 0;
    size_t varying_width_paths = 0;
    size_t witness_junctions = 0;
    double length_mm = 0.;
    bool finite = true;
    bool inside_outline_or_margin = true;
};

bool inside_outline_or_margin(const Polygon &shape, const Point &point, coord_t margin)
{
    if (shape.contains(point))
        return true;
    const Point projection = shape.point_projection(point);
    return (projection - point).cast<double>().norm() <= double(margin);
}

Summary generate(const Polygon &shape, bool filter_outermost_central_edges,
                 const BoundingBox *witness_bounds = nullptr)
{
    const coord_t outer_width = scaled<coord_t>(0.42);
    const coord_t inner_width = scaled<coord_t>(0.45);
    const coord_t min_bead_width = scaled<coord_t>(0.20);
    const coord_t min_feature_size = scaled<coord_t>(0.10);
    const coord_t transition_length = scaled<coord_t>(0.40);
    auto strategy = BeadingStrategyFactory::makeStrategy(
        outer_width, inner_width, transition_length, float(M_PI / 4.), true,
        min_bead_width, min_feature_size, 0.5, 0.5, 4, 0, 1);

    SkeletalTrapezoidation trapezoidation(Polygons{shape}, *strategy,
        strategy->getTransitioningAngle(), scaled<coord_t>(0.25),
        scaled<coord_t>(0.40), scaled<coord_t>(0.10), transition_length);
    std::vector<VariableWidthLines> paths;
    trapezoidation.generateToolpaths(paths, filter_outermost_central_edges);

    const coord_t margin = scaled<coord_t>(0.02);
    Summary result;
    for (const VariableWidthLines &inset : paths) {
        for (const ExtrusionLine &line : inset) {
            if (line.junctions.empty())
                continue;
            ++result.paths;
            if (line.is_odd && line.front().p != line.back().p)
                ++result.open_odd_paths;
            double path_minimum_width_mm = std::numeric_limits<double>::infinity();
            double path_maximum_width_mm = 0.;
            for (size_t index = 0; index < line.junctions.size(); ++index) {
                const ExtrusionJunction &junction = line.junctions[index];
                const double x = unscaled<double>(junction.p.x());
                const double y = unscaled<double>(junction.p.y());
                const double width = unscaled<double>(junction.w);
                result.finite &= std::isfinite(x) && std::isfinite(y) && std::isfinite(width);
                result.inside_outline_or_margin &= inside_outline_or_margin(shape, junction.p, margin);
                if (witness_bounds != nullptr && witness_bounds->contains(junction.p))
                    ++result.witness_junctions;
                if (junction.w > 0) {
                    ++result.positive_width_junctions;
                    path_minimum_width_mm = std::min(path_minimum_width_mm, width);
                    path_maximum_width_mm = std::max(path_maximum_width_mm, width);
                }
                if (index > 0) {
                    const double segment_mm = unscaled<double>(
                        (junction.p - line.junctions[index - 1].p).cast<double>().norm());
                    result.length_mm += segment_mm;
                }
            }
            if (path_maximum_width_mm > path_minimum_width_mm + 0.01)
                ++result.varying_width_paths;
        }
    }
    return result;
}

} // namespace arachne_skeletal_public_contracts

TEST_CASE("Arachne outer-central filtering loops sharp tapered walls", "[Arachne][SkeletalPublicAPI]")
{
    using namespace arachne_skeletal_public_contracts;
    // A long wedge gives the public filter a real acute outer corner and a wide region
    // where the beading strategy can emit multiple walls.
    const Polygon wedge = polygon({{0., 0.}, {30., 0.}, {15., 40.}});
    const Summary unfiltered = generate(wedge, false);
    const Summary filtered = generate(wedge, true);

    REQUIRE(unfiltered.paths > 0);
    REQUIRE(filtered.paths > 0);
    CHECK(unfiltered.finite);
    CHECK(filtered.finite);
    CHECK(unfiltered.inside_outline_or_margin);
    CHECK(filtered.inside_outline_or_margin);
    CHECK(unfiltered.open_odd_paths > filtered.open_odd_paths);
}

TEST_CASE("Arachne skeletal paths follow a concave variable-width outline", "[Arachne][SkeletalPublicAPI]")
{
    using namespace arachne_skeletal_public_contracts;
    // Two broad lobes joined by a narrower central neck force beading to propagate
    // through a concave branch while keeping the expected extent easy to check.
    const Polygon necked = polygon({
        {0., 0.}, {24., 0.}, {24., 8.}, {12.35, 8.}, {12.35, 16.}, {24., 16.},
        {24., 24.}, {0., 24.}, {0., 16.}, {11.65, 16.}, {11.65, 8.}, {0., 8.}
    });
    const BoundingBox neck_bounds(Point::new_scale(11.60, 8.0), Point::new_scale(12.40, 16.0));
    const Summary first = generate(necked, false, &neck_bounds);
    const Summary repeated = generate(necked, false);

    REQUIRE(first.paths > 0);
    REQUIRE(first.positive_width_junctions > 0);
    REQUIRE(first.varying_width_paths > 0);
    REQUIRE(first.witness_junctions > 0);
    CHECK(first.finite);
    CHECK(first.inside_outline_or_margin);
    CHECK_THAT(first.length_mm, Catch::Matchers::WithinAbs(repeated.length_mm, 0.001));
    CHECK(first.paths == repeated.paths);
    CHECK(first.positive_width_junctions == repeated.positive_width_junctions);
    CHECK(first.varying_width_paths == repeated.varying_width_paths);
}


namespace arachne_wide_neck_contracts {

struct RegionMeasure {
    double length_mm = 0.;
    double width_area_mm2 = 0.;
};

struct Summary {
    size_t paths = 0;
    size_t zero_width_junctions = 0;
    size_t negative_width_junctions = 0;
    size_t nonfinite_width_junctions = 0;
    size_t positive_width_segments = 0;
    bool finite = true;
    bool nonnegative_widths = true;
    bool inside_outline_or_margin = true;
    double width_squared_length_mm3 = 0.;
    RegionMeasure left_lobe;
    RegionMeasure neck;
    RegionMeasure right_lobe;
};

std::vector<VariableWidthLines> generate(const Polygon &outline, double transition_length_mm)
{
    const coord_t transition_length = scaled<coord_t>(transition_length_mm);
    auto strategy = BeadingStrategyFactory::makeStrategy(
        scaled<coord_t>(0.42), scaled<coord_t>(0.45), transition_length,
        float(M_PI / 4.0), true, scaled<coord_t>(0.28), scaled<coord_t>(0.10),
        0.5, 0.5, 8, 0, 2);
    SkeletalTrapezoidation trapezoidation(
        Polygons{outline}, *strategy, strategy->getTransitioningAngle(),
        scaled<coord_t>(0.25), scaled<coord_t>(0.40), scaled<coord_t>(0.10),
        transition_length);
    std::vector<VariableWidthLines> paths;
    trapezoidation.generateToolpaths(paths);
    return paths;
}

Summary summarize(const Polygon &outline, const std::vector<VariableWidthLines> &paths)
{
    Summary result;
    const coord_t margin = scaled<coord_t>(0.02);
    const auto add = [](RegionMeasure &region, double length_mm, double from_width_mm, double to_width_mm) {
        region.length_mm += length_mm;
        region.width_area_mm2 += length_mm * 0.5 * (from_width_mm + to_width_mm);
    };

    for (const VariableWidthLines &inset : paths) {
        for (const ExtrusionLine &line : inset) {
            if (line.junctions.size() < 2)
                continue;
            ++result.paths;
            for (const ExtrusionJunction &junction : line.junctions) {
                const double x = unscaled<double>(junction.p.x());
                const double y = unscaled<double>(junction.p.y());
                const double width = unscaled<double>(junction.w);
                const bool finite_width = std::isfinite(width);
                result.finite &= std::isfinite(x) && std::isfinite(y) && finite_width;
                result.nonnegative_widths &= finite_width && width >= 0.;
                if (!finite_width)
                    ++result.nonfinite_width_junctions;
                else if (width == 0.)
                    ++result.zero_width_junctions;
                else if (width < 0.)
                    ++result.negative_width_junctions;
                if (!outline.contains(junction.p)) {
                    const Point projection = outline.point_projection(junction.p);
                    const double distance = unscaled<double>((projection - junction.p).cast<double>().norm());
                    result.inside_outline_or_margin &= distance <= unscaled<double>(margin);
                }
            }

            for (size_t index = 1; index < line.junctions.size(); ++index) {
                const ExtrusionJunction &from = line.junctions[index - 1];
                const ExtrusionJunction &to = line.junctions[index];
                const double from_x = unscaled<double>(from.p.x());
                const double from_y = unscaled<double>(from.p.y());
                const double to_x = unscaled<double>(to.p.x());
                const double to_y = unscaled<double>(to.p.y());
                const double length_mm = std::hypot(to_x - from_x, to_y - from_y);
                const double midpoint_x = 0.5 * (from_x + to_x);
                const double midpoint_y = 0.5 * (from_y + to_y);
                const double from_width_mm = unscaled<double>(from.w);
                const double to_width_mm = unscaled<double>(to.w);
                // Skeletal output can retain zero-width contour markers. They are not
                // extrusion, so exclude segments whose two endpoints both have zero width.
                if (from_width_mm == 0. && to_width_mm == 0.)
                    continue;
                ++result.positive_width_segments;
                const double width_squared_mean =
                    (from_width_mm * from_width_mm + from_width_mm * to_width_mm + to_width_mm * to_width_mm) / 3.;
                result.width_squared_length_mm3 += length_mm * width_squared_mean;

                if (midpoint_x >= -11.0 && midpoint_x <= -7.0 && std::abs(midpoint_y) <= 3.25)
                    add(result.left_lobe, length_mm, from_width_mm, to_width_mm);
                if (midpoint_x >= -3.0 && midpoint_x <= 3.0 && std::abs(midpoint_y) <= 0.40)
                    add(result.neck, length_mm, from_width_mm, to_width_mm);
                if (midpoint_x >= 7.0 && midpoint_x <= 11.0 && std::abs(midpoint_y) <= 3.25)
                    add(result.right_lobe, length_mm, from_width_mm, to_width_mm);
            }
        }
    }
    return result;
}

} // namespace arachne_wide_neck_contracts

TEST_CASE("Arachne variable-width walls remain balanced through broad lobes and a narrow neck", "[Arachne][SkeletalPublicAPI]")
{
    using namespace arachne_wide_neck_contracts;
    // The two 8 mm tall lobes taper through 2 mm shoulders into a 1 mm wide,
    // 8 mm long neck. This large bead-count drop and the concave shoulders put
    // transition propagation on both sides of the neck without depending on a
    // particular generated junction or path ordering.
    const Polygon outline = arachne_skeletal_public_contracts::polygon({
        {-12., -4.}, {-6., -4.}, {-4., -0.5}, {4., -0.5}, {6., -4.}, {12., -4.},
        {12., 4.}, {6., 4.}, {4., 0.5}, {-4., 0.5}, {-6., 4.}, {-12., 4.}
    });
    const auto short_paths = generate(outline, 0.40);
    const auto long_paths = generate(outline, 2.40);
    const Summary short_transition = summarize(outline, short_paths);
    const Summary long_transition = summarize(outline, long_paths);

    CAPTURE(short_transition.left_lobe.length_mm, short_transition.neck.length_mm,
            short_transition.right_lobe.length_mm, long_transition.left_lobe.length_mm,
            long_transition.neck.length_mm, long_transition.right_lobe.length_mm,
            short_transition.zero_width_junctions, short_transition.negative_width_junctions,
            short_transition.nonfinite_width_junctions, long_transition.zero_width_junctions,
            long_transition.negative_width_junctions, long_transition.nonfinite_width_junctions,
            short_transition.width_squared_length_mm3, long_transition.width_squared_length_mm3);
    REQUIRE(long_transition.paths > 0);
    REQUIRE(short_transition.positive_width_segments > 0);
    REQUIRE(long_transition.positive_width_segments > 0);
    REQUIRE(long_transition.left_lobe.length_mm > 0.5);
    REQUIRE(short_transition.neck.length_mm > 4.0);
    REQUIRE(long_transition.neck.length_mm > 4.0);
    REQUIRE(long_transition.right_lobe.length_mm > 0.5);
    CHECK(short_transition.finite);
    CHECK(long_transition.finite);
    CHECK(short_transition.nonnegative_widths);
    CHECK(long_transition.nonnegative_widths);
    CHECK(short_transition.inside_outline_or_margin);
    CHECK(long_transition.inside_outline_or_margin);
    CHECK_THAT(long_transition.left_lobe.length_mm,
               Catch::Matchers::WithinRel(long_transition.right_lobe.length_mm, 0.05));
    CHECK_THAT(long_transition.left_lobe.width_area_mm2,
               Catch::Matchers::WithinRel(long_transition.right_lobe.width_area_mm2, 0.05));
    CHECK(std::abs(short_transition.width_squared_length_mm3 -
                   long_transition.width_squared_length_mm3) > 1e-3);
}


TEST_CASE("Arachne wall transition-angle boundaries change tapered-wall geometry", "[Arachne][ArachneWallTransitionAngle]")
{
    using namespace arachne_wall_transition_contracts;
    Polygon wedge;
    wedge.points.emplace_back(Point::new_scale(0., 0.));
    wedge.points.emplace_back(Point::new_scale(20., -5.359));
    wedge.points.emplace_back(Point::new_scale(20., 5.359));

    const auto low_angle_config = wall_config(100., 25., 1., 1, 0.005, 0.005);
    const auto high_angle_config = wall_config(100., 25., 59., 1, 0.005, 0.005);
    const WallToolPathsParams low_angle_params = params_for(low_angle_config);
    const WallToolPathsParams high_angle_params = params_for(high_angle_config);
    CHECK_THAT(low_angle_params.wall_transition_angle, Catch::Matchers::WithinAbs(1., 1e-6));
    CHECK_THAT(high_angle_params.wall_transition_angle, Catch::Matchers::WithinAbs(59., 1e-6));

    const WallSummary low_angle = generate(wedge, low_angle_params);
    const WallSummary high_angle = generate(wedge, high_angle_params);
    for (const WallSummary &row : {low_angle, high_angle}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.length_mm > 1.);
    }
    CHECK(std::abs(low_angle.width_squared_length_mm3 - high_angle.width_squared_length_mm3) > 1e-4);
}

TEST_CASE("Arachne wall transition length honors its zero boundary", "[Arachne][ArachneWallTransitionLength]")
{
    using namespace arachne_wall_transition_contracts;
    const Polygon outline = plus_outline();
    const auto zero_config = wall_config(0., 25., 10., 3, 0.005, 0.005);
    const auto normal_config = wall_config(100., 25., 10., 3, 0.005, 0.005);
    const WallToolPathsParams zero_params = params_for(zero_config);
    const WallToolPathsParams normal_params = params_for(normal_config);
    CHECK_THAT(zero_params.wall_transition_length, Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(normal_params.wall_transition_length, Catch::Matchers::WithinAbs(0.4, 1e-6));

    const WallSummary zero_length = generate(outline, zero_params);
    const WallSummary normal_length = generate(outline, normal_params);
    for (const WallSummary &row : {zero_length, normal_length}) {
        REQUIRE(row.lines > 0);
        CHECK(row.finite);
        CHECK(row.inside_fixture);
        CHECK(row.minimum_width_mm > 0.05);
        CHECK(row.width_span_mm > 0.05);
        CHECK(row.length_mm > 0.5);
    }
    CHECK(std::abs(zero_length.width_squared_length_mm3 - normal_length.width_squared_length_mm3) > 1e-4);
}

TEST_CASE("Arachne factory wrappers preserve nonlinear width thresholds", "[Arachne][SkeletalPublicAPI]")
{
    const coord_t min_output_width = scaled<coord_t>(0.28);
    const coord_t min_feature_width = scaled<coord_t>(0.10);

    for (const coord_t outer_wall_offset : {coord_t(0), scaled<coord_t>(0.02)}) {
        CAPTURE(unscaled<double>(outer_wall_offset));
        const auto widened = BeadingStrategyFactory::makeStrategy(
            scaled<coord_t>(0.42), scaled<coord_t>(0.45), scaled<coord_t>(0.40),
            float(M_PI / 4.0), true, min_output_width, min_feature_width,
            0.5, 0.5, 8, outer_wall_offset, 2);
        const std::vector<coord_t> thresholds = widened->getNonlinearThicknesses(1);
        CHECK(std::find(thresholds.begin(), thresholds.end(), min_output_width) != thresholds.end());
        CHECK(widened->getNonlinearThicknesses(9).empty());

        const auto without_widening = BeadingStrategyFactory::makeStrategy(
            scaled<coord_t>(0.42), scaled<coord_t>(0.45), scaled<coord_t>(0.40),
            float(M_PI / 4.0), false, min_output_width, min_feature_width,
            0.5, 0.5, 8, outer_wall_offset, 2);
        CHECK(without_widening->getNonlinearThicknesses(1).empty());
    }
}

TEST_CASE("Arachne taper preserves the output-width floor at its analytic thickness", "[Arachne][SkeletalPublicAPI]")
{
    constexpr double length_mm = 30.0;
    constexpr double half_base_width_mm = 3.0;
    constexpr double min_output_width_mm = 0.28;
    const double half_slope = half_base_width_mm / length_mm;
    const double expected_x = (min_output_width_mm / 2.0) *
        std::sqrt(1.0 + half_slope * half_slope) / half_slope;
    const Polygon taper = arachne_skeletal_public_contracts::polygon({
        {0.0, 0.0}, {length_mm, -half_base_width_mm}, {length_mm, half_base_width_mm}
    });

    auto strategy = BeadingStrategyFactory::makeStrategy(
        scaled<coord_t>(0.42), scaled<coord_t>(0.45), scaled<coord_t>(0.40),
        float(M_PI / 4.0), true, scaled<coord_t>(min_output_width_mm), scaled<coord_t>(0.10),
        0.5, 0.5, 8, 0, 2);
    const coord_t transition_length = scaled<coord_t>(0.40);
    SkeletalTrapezoidation trapezoidation(
        Polygons{taper}, *strategy, strategy->getTransitioningAngle(),
        scaled<coord_t>(0.25), scaled<coord_t>(0.40), scaled<coord_t>(0.10), transition_length);
    std::vector<VariableWidthLines> toolpaths;
    trapezoidation.generateToolpaths(toolpaths);

    // Sample the public piecewise-linear width at the analytic local thickness.
    // The contract is the width at that location, not a particular junction encoding.
    double nearest_axis_error = std::numeric_limits<double>::infinity();
    double nearest_width_mm = 0.0;
    for (const VariableWidthLines &inset : toolpaths) {
        for (const ExtrusionLine &line : inset) {
            for (size_t i = 1; i < line.junctions.size(); ++i) {
                const ExtrusionJunction &a = line.junctions[i - 1];
                const ExtrusionJunction &b = line.junctions[i];
                const double x_a = unscaled<double>(a.p.x());
                const double x_b = unscaled<double>(b.p.x());
                if (x_a == x_b)
                    continue;
                const double t = (expected_x - x_a) / (x_b - x_a);
                if (t < 0.0 || t > 1.0)
                    continue;
                const double y = unscaled<double>(a.p.y()) +
                    t * (unscaled<double>(b.p.y()) - unscaled<double>(a.p.y()));
                const double axis_error = std::abs(y);
                if (axis_error < nearest_axis_error) {
                    nearest_axis_error = axis_error;
                    nearest_width_mm = unscaled<double>(a.w) +
                        t * (unscaled<double>(b.w) - unscaled<double>(a.w));
                }
            }
        }
    }
    CAPTURE(expected_x, nearest_axis_error, nearest_width_mm);
    REQUIRE(std::isfinite(nearest_axis_error));
    CHECK(nearest_axis_error <= 0.02);
    CHECK_THAT(nearest_width_mm, Catch::Matchers::WithinAbs(min_output_width_mm, 0.01));
}


TEST_CASE("Arachne nonlinear markers respect factory cap boundaries and inset offsets", "[Arachne][SkeletalPublicAPI]")
{
    const coord_t minimum_output_width = scaled<coord_t>(0.28);
    for (const coord_t offset : {coord_t(0), scaled<coord_t>(0.02), scaled<coord_t>(-0.02)}) {
        for (const coord_t lower_count : {coord_t(0), coord_t(1), coord_t(8), coord_t(9)}) {
            for (const bool widening : {false, true}) {
                CAPTURE(offset, lower_count, widening);
                const auto strategy = BeadingStrategyFactory::makeStrategy(
                    scaled<coord_t>(0.42), scaled<coord_t>(0.45), scaled<coord_t>(0.40),
                    float(M_PI / 4.0), widening, minimum_output_width, scaled<coord_t>(0.10),
                    0.5, 0.5, 8, offset, 2);
                REQUIRE(strategy);
                const std::vector<coord_t> expected = widening && lower_count <= 8
                    ? std::vector<coord_t>{minimum_output_width} : std::vector<coord_t>{};
                CHECK(strategy->getNonlinearThicknesses(lower_count) == expected);
            }
        }
    }
}

// A long strip whose edge is almost straight, with shallow notches: the narrow internal solid infill
// outline of an OpenSCAD part, as FillConcentricInternal hands it to Arachne. Simplifying the edge meets
// nearly parallel lines whose intersection lies metres away; such a point must never replace a vertex.
TEST_CASE("Arachne toolpaths stay inside a nearly straight notched strip", "[Arachne][Regression]") {
    static const std::vector<std::pair<coord_t, coord_t>> coords = {
        {7087503, -23391709}, {7087132, -20561941}, {7086747, -20553248}, {7073628, -20405423},
        {7073626, -20392159}, {7086708, -20244320}, {7087091, -20235627}, {7086662, -16961945},
        {7086277, -16953252}, {7073158, -16805426}, {7073156, -16792162}, {7086238, -16644323},
        {7086621, -16635629}, {7086192, -13361943}, {7085807, -13353250}, {7072688, -13205426},
        {7072686, -13192162}, {7085768, -13044324}, {7086151, -13035631}, {7085722, -9761944},
        {7085337, -9753253}, {7072218, -9605425}, {7072216, -9592161}, {7085298, -9444322},
        {7085681, -9435629}, {7085253, -6161945}, {7084868, -6153252}, {7071749, -6005424},
        {7071747, -5992161}, {7084828, -5844323}, {7085211, -5835630}, {7084783, -2561944},
        {7084398, -2553251}, {7071279, -2405423}, {7071277, -2392160}, {7084358, -2244322},
        {7084741, -2235629}, {7084313, 1038057}, {7083928, 1046751}, {7070809, 1194575},
        {7070807, 1207839}, {7083888, 1355677}, {7084271, 1364370}, {7083843, 4638057},
        {7083458, 4646751}, {7070339, 4794575}, {7070337, 4807839}, {7083418, 4955677},
        {7083801, 4964370}, {7083372, 8238057}, {7082987, 8246750}, {7069868, 8394573},
        {7069866, 8407837}, {7082948, 8555676}, {7083331, 8564369}, {7082902, 11838056},
        {7082517, 11846749}, {7069398, 11994573}, {7069396, 12007837}, {7082478, 12155676},
        {7082861, 12164370}, {7082432, 15438057}, {7082047, 15446750}, {7068928, 15594573},
        {7068926, 15607837}, {7082008, 15755676}, {7082391, 15764369}, {7081962, 19038059},
        {7081577, 19046752}, {7068458, 19194574}, {7068456, 19207839}, {7081538, 19355678},
        {7081921, 19364372}, {7081495, 22594134}, {6593891, 22594071}, {6594318, 19358230},
        {6581172, 19201141}, {6594355, 19044073}, {6594788, 15758227}, {6581642, 15601139},
        {6594825, 15444071}, {6595258, 12158228}, {6582111, 12001139}, {6595295, 11844070},
        {6595728, 8558227}, {6582582, 8401139}, {6595765, 8244072}, {6596197, 4958229},
        {6583052, 4801135}, {6596236, 4644072}, {6596667, 1358228}, {6583522, 1201135},
        {6596706, 1044072}, {6597137, -2241771}, {6583992, -2398865}, {6597176, -2555929},
        {6597607, -5841771}, {6584462, -5998865}, {6597646, -6155929}, {6598078, -9441771},
        {6584931, -9598860}, {6598115, -9755930}, {6598548, -13041773}, {6585402, -13198861},
        {6598585, -13355929}, {6599018, -16641771}, {6585871, -16798860}, {6599055, -16955931},
        {6599488, -20241769}, {6586342, -20398858}, {6599525, -20555927}, {6599898, -23391773},
    };
    Polygon strip;
    for (const auto &[x, y] : coords)
        strip.points.emplace_back(x, y);
    // WallToolPaths keeps a reference to its outline, so the outline must outlive it.
    const Polygons outline{strip};

    // FillConcentricInternal's settings for a 0.4 mm nozzle, 0.4 mm lines at 0.2 mm layers.
    constexpr double nozzle_mm = 0.4, layer_height = 0.2;
    WallToolPathsParams params;
    params.min_bead_width                   = static_cast<float>(0.85 * nozzle_mm);
    params.min_feature_size                 = static_cast<float>(0.25 * nozzle_mm);
    params.wall_transition_length           = 0.4f;
    params.wall_transition_angle            = 10.f;
    params.wall_transition_filter_deviation = static_cast<float>(0.25 * nozzle_mm);
    params.wall_distribution_count          = 1;

    const coord_t spacing     = scaled<coord_t>(Flow::rounded_rectangle_extrusion_spacing(0.4f, static_cast<float>(layer_height)));
    const Point   size        = strip.bounding_box().size();
    const size_t  inset_count = static_cast<size_t>(std::max(size.x(), size.y()) / spacing + 1);

    WallToolPaths wall_tool_paths(outline, spacing, spacing, inset_count, 0, layer_height, params);
    const std::vector<VariableWidthLines> &toolpaths = wall_tool_paths.getToolPaths();

    BoundingBox bounds = strip.bounding_box();
    bounds.offset(scaled<coord_t>(0.1));
    size_t junctions = 0;
    for (const VariableWidthLines &lines : toolpaths)
        for (const ExtrusionLine &line : lines)
            for (const ExtrusionJunction &junction : line) {
                ++junctions;
                CAPTURE(junction.p.x(), junction.p.y());
                REQUIRE(bounds.contains(junction.p));
            }
    CHECK(junctions > 0);
}

// A sliver whose apex lies metres away gives a Voronoi diagram that rotating the input cannot repair.
// The skeletal graph built from such a diagram has edges without twins, so it must not be used.
TEST_CASE("Arachne generates no toolpaths from an unrepairable Voronoi diagram", "[Arachne][Regression]") {
    const Polygon sliver = GENERATE(Polygon{{7085722, -9761944}, {7086662, -16961944}, {8169022, static_cast<coord_t>(-8295690726)}},
                                    Polygon{{8805310, -23391484}, {8008853, static_cast<coord_t>(6064690973)}, {8534015, -23391518}});
    CAPTURE(sliver.points);
    const Polygons outline{sliver};

    std::vector<PolygonsSegmentIndex> segments;
    for (size_t point_idx = 0; point_idx < sliver.size(); ++point_idx)
        segments.emplace_back(&outline, 0, point_idx);
    Geometry::VoronoiDiagram voronoi;
    voronoi.construct_voronoi(segments.cbegin(), segments.cend());
    REQUIRE_FALSE(voronoi.is_valid());

    // FillConcentricInternal's settings for a 0.4 mm nozzle, 0.4 mm lines at 0.2 mm layers.
    const coord_t spacing        = scaled<coord_t>(Flow::rounded_rectangle_extrusion_spacing(0.4f, 0.2f));
    const coord_t min_bead_width = scaled<coord_t>(0.85 * 0.4);
    const auto    strategy       = BeadingStrategyFactory::makeStrategy(spacing, spacing, scaled<coord_t>(0.4), static_cast<float>(Geometry::deg2rad(10.)),
                                                                        /*print_thin_walls*/ false, min_bead_width, scaled<coord_t>(0.25 * 0.4),
                                                                        /*split_middle_threshold*/ 0.5, /*add_middle_threshold*/ 0.5,
                                                                        /*max_bead_count*/ 260, /*outer_wall_offset*/ 0, /*inward_distributed_center_wall_count*/ 1);

    SkeletalTrapezoidation wall_maker(outline, *strategy, strategy->getTransitioningAngle(), scaled<coord_t>(0.8), scaled<coord_t>(100.),
                                      scaled<coord_t>(0.25 * 0.4), scaled<coord_t>(0.4));
    std::vector<VariableWidthLines> toolpaths;
    wall_maker.generateToolpaths(toolpaths);

    size_t junctions = 0;
    for (const VariableWidthLines &lines : toolpaths)
        for (const ExtrusionLine &line : lines)
            junctions += line.size();
    CHECK(junctions == 0);
}

namespace {
// The perimeter settings of a 0.6 mm nozzle with 0.62 mm walls at 0.3 mm layers and one wall left, as on a
// tapering tip where only the outer wall still fits.
struct SingleWallSetup
{
    static constexpr double nozzle_mm = 0.6, width_mm = 0.62, layer_height = 0.3;
    const coord_t           width   = scaled<coord_t>(width_mm);
    const coord_t           spacing = scaled<coord_t>(Flow::rounded_rectangle_extrusion_spacing(float(width_mm), float(layer_height)));
    WallToolPathsParams     params;

    explicit SingleWallSetup(bool keep_last_printed_line)
    {
        params.min_bead_width                   = static_cast<float>(0.85 * nozzle_mm);
        params.min_feature_size                 = static_cast<float>(0.25 * nozzle_mm);
        params.wall_transition_length           = static_cast<float>(nozzle_mm);
        params.wall_transition_angle            = 10.f;
        params.wall_transition_filter_deviation = static_cast<float>(0.25 * nozzle_mm);
        params.wall_distribution_count          = 1;
        params.keep_last_printed_line           = keep_last_printed_line;
    }

    // Generates one wall for the outline and returns its printed lines; zero-width contour lines are not printed.
    std::vector<ExtrusionLine> printed_lines(const Polygon &shape) const
    {
        // WallToolPaths keeps a reference to its outline, so the outline must outlive it.
        const Polygons outline{shape};
        WallToolPaths  wall_tool_paths(outline, spacing, spacing, 1, -coord_t(width / 2 - spacing / 2), layer_height, params);
        std::vector<ExtrusionLine> lines;
        for (const VariableWidthLines &inset : wall_tool_paths.getToolPaths())
            for (const ExtrusionLine &line : inset)
                if (std::any_of(line.begin(), line.end(), [](const ExtrusionJunction &j) { return j.w > 0; }))
                    lines.push_back(line);
        return lines;
    }
};

Polygon rectangle(coord_t short_side, coord_t long_side)
{
    // Away from the origin, like a part on the bed.
    const Point o = Point::new_scale(100., 100.);
    return Polygon{o, o + Point(long_side, 0), o + Point(long_side, short_side), o + Point(0, short_side)};
}

Polygon rotated_regular_polygon(size_t sides, double diameter_mm, double phase)
{
    Polygon polygon;
    for (size_t i = 0; i < sides; ++i) {
        const double a = phase + 2. * M_PI * double(i) / double(sides);
        polygon.points.emplace_back(Point(scaled<double>(100. + diameter_mm / 2. * std::cos(a)), scaled<double>(100. + diameter_mm / 2. * std::sin(a))));
    }
    return polygon;
}
} // anonymous namespace

// Narrower than about 1.7 line widths an island prints as one centre bead. A near-square island's bead runs
// along its short central medial-axis edge, as long as the two sides differ, which is too short to print as a line.
TEST_CASE("Arachne keeps the only bead of a near-square island", "[Arachne][Regression]") {
    const double  side_mm = GENERATE(0.4, 0.6, 0.8, 0.9);
    const coord_t side    = scaled<coord_t>(side_mm);
    const coord_t excess  = GENERATE_COPY(coord_t(0), coord_t(6), coord_t(1000), side / 20, side / 5);
    const bool    top     = GENERATE(false, true);
    CAPTURE(side_mm, excess, top);

    SingleWallSetup setup(true);
    setup.params.is_top_or_bottom_layer = top;
    CHECK(setup.printed_lines(rectangle(side, side + excess)).size() == 1);
}

TEST_CASE("Arachne keeps the only bead of a small rotated polygon", "[Arachne][Regression]") {
    // Each of these lost its bead with a 0.1234 rad rotation, and printed one unrotated.
    const auto [sides, diameter_mm] = GENERATE(table<size_t, double>({{12, 0.45}, {12, 0.5}, {12, 0.75}, {64, 0.75}}));
    CAPTURE(sides, diameter_mm);

    const SingleWallSetup setup(true);
    CHECK(setup.printed_lines(rotated_regular_polygon(sides, diameter_mm, 0.1234)).size() == 1);
}

TEST_CASE("Arachne keeps the only bead as a line when it is long enough to print as one", "[Arachne][Regression]") {
    // A 0.9 x 1.8 mm island's bead is a straight line about 0.9 mm long. A large minimum wall length would remove
    // it; it must stay a line rather than shrink to a dot.
    SingleWallSetup setup(true);
    setup.params.min_length_factor = 5.f;
    const coord_t side             = scaled<coord_t>(0.9);

    const std::vector<ExtrusionLine> lines = setup.printed_lines(rectangle(side, 2 * side));
    REQUIRE(lines.size() == 1);
    // A dot would be 5/8 of the bead width, about 0.56 mm.
    CHECK(lines.front().getLength() > side * 3 / 4);
}

TEST_CASE("Arachne removes a near-square island's short bead unless asked to keep the last line", "[Arachne]") {
    // The option is off for fills and inner walls, where the outline is already surrounded by printed walls.
    const SingleWallSetup setup(false);
    const coord_t         side = scaled<coord_t>(0.9);
    CHECK(setup.printed_lines(rectangle(side, side + side / 20)).empty());
}
