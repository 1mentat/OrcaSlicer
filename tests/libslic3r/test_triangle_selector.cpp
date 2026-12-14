#include <catch2/catch_all.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "libslic3r/TriangleSelector.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Point.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include <vector>
#include <initializer_list>
#include <memory>
#include <cstddef>
#include <string>
#include <functional>
#include <utility>

using namespace Slic3r;

// A sphere gives well over ExtruderMax original facets, so every extruder state can be assigned
// to a facet of its own without any splitting getting in the way.
static TriangleMesh test_mesh() { return make_sphere(5., 2 * PI / 24); }

// Read the nibble_idx-th 4-bit group of a serialized bitstream, least significant bit first.
static int nibble_at(const std::vector<bool> &bitstream, size_t nibble_idx)
{
    int n = 0;
    for (size_t bit = 0; bit < 4; ++bit)
        n |= int(bitstream[nibble_idx * 4 + bit]) << bit;
    return n;
}

TEST_CASE("Every extruder state survives a serialize/deserialize round trip", "[TriangleSelector]")
{
    const TriangleMesh mesh      = test_mesh();
    const int          max_state = int(EnforcerBlockerType::ExtruderMax);
    REQUIRE(int(mesh.its.indices.size()) >= max_state);

    TriangleSelector selector(mesh);
    for (int state = 1; state <= max_state; ++state)
        selector.set_facet(state - 1, EnforcerBlockerType(state));

    TriangleSelector restored(mesh);
    restored.deserialize(selector.serialize());

    for (int state = 1; state <= max_state; ++state) {
        INFO("Extruder " << state);
        REQUIRE(restored.has_facets(EnforcerBlockerType(state)));
        REQUIRE(restored.num_facets(EnforcerBlockerType(state)) == 1);
    }
}

TEST_CASE("Serialized data reports the extruder states it uses", "[TriangleSelector]")
{
    const TriangleMesh mesh = test_mesh();
    TriangleSelector   selector(mesh);
    selector.set_facet(0, EnforcerBlockerType::Extruder16);
    selector.set_facet(1, EnforcerBlockerType::Extruder32);

    const TriangleSelector::TriangleSplittingData data = selector.serialize();

    REQUIRE(data.used_states.size() == size_t(EnforcerBlockerType::ExtruderMax) + 1);
    REQUIRE(data.used_states[size_t(EnforcerBlockerType::Extruder16)]);
    REQUIRE(data.used_states[size_t(EnforcerBlockerType::Extruder32)]);
    REQUIRE_FALSE(data.used_states[size_t(EnforcerBlockerType::Extruder17)]);

    SECTION("used_states recomputed from the bitstream agrees") {
        TriangleSelector::TriangleSplittingData recomputed = data;
        recomputed.reset_used_states();
        recomputed.update_used_states(0);
        REQUIRE(recomputed.used_states == data.used_states);
    }

    SECTION("has_facets on the raw data agrees") {
        REQUIRE(TriangleSelector::has_facets(data, EnforcerBlockerType::Extruder32));
        REQUIRE_FALSE(TriangleSelector::has_facets(data, EnforcerBlockerType::Extruder17));
    }
}

// States 3..17 must keep the pre-existing encoding ("11" prefix plus one nibble of state-3) so
// projects written by older builds stay readable and newly written ones stay readable by them.
TEST_CASE("Extruder states up to 17 keep the single-nibble encoding", "[TriangleSelector]")
{
    const int state = GENERATE(3, 8, 16, 17);

    TriangleSelector selector(test_mesh());
    selector.set_facet(0, EnforcerBlockerType(state));
    const std::vector<bool> bitstream = selector.serialize().bitstream;

    INFO("Extruder " << state);
    // Two nibbles: the "11"-prefixed leaf code, then the state itself.
    REQUIRE(bitstream.size() == 8);
    REQUIRE(nibble_at(bitstream, 0) == 0b1100);
    REQUIRE(nibble_at(bitstream, 1) == state - 3);
}

// States 18 and above set the state nibble to 0b1111 and carry (state-18) in one more nibble.
TEST_CASE("Extruder states above 17 are encoded in a second nibble", "[TriangleSelector]")
{
    const int state = GENERATE(18, 25, 32);

    TriangleSelector selector(test_mesh());
    selector.set_facet(0, EnforcerBlockerType(state));
    const std::vector<bool> bitstream = selector.serialize().bitstream;

    INFO("Extruder " << state);
    REQUIRE(bitstream.size() == 12);
    REQUIRE(nibble_at(bitstream, 0) == 0b1100);
    REQUIRE(nibble_at(bitstream, 1) == 0b1111);
    REQUIRE(nibble_at(bitstream, 2) == state - 18);
}

// Model.cpp writes these hex strings into the 3MF for colored mesh imports; the selector must
// decode exactly the states CONST_FILAMENTS assigns to them.
TEST_CASE("Extruder states match the CONST_FILAMENTS hex encoding", "[TriangleSelector]")
{
    struct Case { const char *hex; int state; };
    const auto c = GENERATE(values<Case>({
        {"8", 2}, {"0C", 3}, {"DC", 16}, {"EC", 17}, {"0FC", 18}, {"EFC", 32},
    }));

    // get_triangle_as_string emits the nibbles most significant first, so read the hex backwards.
    const std::string hex = c.hex;
    std::vector<bool> bitstream;
    for (auto it = hex.rbegin(); it != hex.rend(); ++it) {
        const int nibble = *it >= 'A' ? (*it - 'A' + 10) : (*it - '0');
        for (int bit = 0; bit < 4; ++bit)
            bitstream.push_back((nibble >> bit) & 1);
    }

    TriangleSelector::TriangleSplittingData data;
    data.triangles_to_split.emplace_back(0, 0);
    data.bitstream = bitstream;

    INFO("Hex " << c.hex << " -> extruder " << c.state);
    REQUIRE(TriangleSelector::has_facets(data, EnforcerBlockerType(c.state)));
}

// Pack 4-bit codes into a bitstream, least significant bit first, in the order the decoder reads them.
static std::vector<bool> pack_nibbles(const std::vector<int> &nibbles)
{
    std::vector<bool> bitstream;
    for (const int nibble : nibbles)
        for (int bit = 0; bit < 4; ++bit)
            bitstream.push_back((nibble >> bit) & 1);
    return bitstream;
}

TEST_CASE("A valid paint stream with nested splits round-trips bit for bit", "[TriangleSelector]")
{
    const TriangleMesh mesh = test_mesh();

    TriangleSelector::TriangleSplittingData data;
    data.triangles_to_split.emplace_back(0, 0);
    // A three-side split whose children, in stream order, are: a one-side split (side 2) into two
    // leaves, a two-side split (side 1) into leaves of states 20, 0 and 8, then two plain leaves.
    const std::vector<int> triangle_0 = {0b0011,
                                         0b1001, 0b1000, 0b0100,
                                         0b0110, 0b1100, 0b1111, 20 - 18, 0b0000, 0b1100, 8 - 3,
                                         0b1000,
                                         0b0100};
    data.bitstream = pack_nibbles(triangle_0);
    data.triangles_to_split.emplace_back(5, int(data.bitstream.size()));
    const std::vector<bool> triangle_5 = pack_nibbles({0b1100, 3 - 3});
    data.bitstream.insert(data.bitstream.end(), triangle_5.begin(), triangle_5.end());
    data.reset_used_states();
    REQUIRE(data.update_used_states(0));

    TriangleSelector restored(mesh);
    restored.deserialize(data);

    REQUIRE(restored.num_facets(EnforcerBlockerType::Extruder20) == 1);
    REQUIRE(restored.num_facets(EnforcerBlockerType::Extruder3) == 1);
    REQUIRE(restored.serialize() == data);
}

TEST_CASE("A truncated or malformed paint stream drops only the damaged triangle", "[TriangleSelector][Regression]")
{
    struct Case { const char *name; std::vector<int> nibbles; };
    const auto c = GENERATE(values<Case>({
        {"three-side split missing two children", {0b0011, 0b1000, 0b1000}},
        {"leaf missing its state nibble",         {0b1100}},
        {"leaf missing its second state nibble",  {0b1100, 0b1111}},
        {"splits nested past the end",            {0b0011, 0xF, 0xF, 0xF, 0xF, 0xF, 0xF, 0xF, 0xF,
                                                    0xF, 0xF, 0xF, 0xF, 0xF, 0xF, 0xF, 0xF}},
        {"one-side split of the nonexistent side 3", {0b1101, 0b1000, 0b1000}},
    }));
    INFO(c.name);

    const TriangleMesh mesh = test_mesh();
    TriangleSelector   intact(mesh);
    intact.set_facet(0, EnforcerBlockerType::Extruder2);

    // Triangle 0 stays intact, triangle 1 carries the damaged stream.
    TriangleSelector::TriangleSplittingData data = intact.serialize();
    data.triangles_to_split.emplace_back(1, int(data.bitstream.size()));
    const std::vector<bool> damaged = pack_nibbles(c.nibbles);
    data.bitstream.insert(data.bitstream.end(), damaged.begin(), damaged.end());

    TriangleSelector restored(mesh);
    REQUIRE_NOTHROW(restored.deserialize(data));
    // Triangle 1 unwinds completely, so the selector holds exactly the intact paint.
    REQUIRE(restored.serialize() == intact.serialize());

    REQUIRE_NOTHROW(TriangleSelector::has_facets(data, EnforcerBlockerType::Extruder3));

    TriangleSelector::TriangleSplittingData recomputed = data;
    recomputed.reset_used_states();
    REQUIRE_FALSE(recomputed.update_used_states(0));
    REQUIRE(std::none_of(recomputed.used_states.begin(), recomputed.used_states.end(), [](bool used) { return used; }));
}

namespace triangle_selector_painting {

namespace {

stl_vertex vertex(float x, float y, float z)
{
    stl_vertex result;
    result << x, y, z;
    return result;
}

stl_triangle_vertex_indices face(int a, int b, int c)
{
    stl_triangle_vertex_indices result;
    result << a, b, c;
    return result;
}

// Two coplanar triangles make the adjacency, clipping, and partial-brush
// expectations analytic while still exercising the selector's split tree.
indexed_triangle_set square_its()
{
    indexed_triangle_set result;
    result.vertices = { vertex(0.f, 0.f, 0.f), vertex(10.f, 0.f, 0.f),
                        vertex(10.f, 10.f, 0.f), vertex(0.f, 10.f, 0.f) };
    result.indices = { face(0, 1, 2), face(0, 2, 3) };
    return result;
}

indexed_triangle_set translated_square_its(float x_offset)
{
    indexed_triangle_set result = square_its();
    for (stl_vertex &v : result.vertices)
        v.x() += x_offset;
    return result;
}

// The second facet is lifted along the shared diagonal, so the two facet normals meet at
// acos(1 / sqrt(3)), about 54.7 degrees.
indexed_triangle_set folded_its()
{
    indexed_triangle_set result = square_its();
    result.vertices[3] = vertex(0.f, 10.f, 10.f);
    return result;
}

double area(const indexed_triangle_set &mesh)
{
    double result = 0.;
    for (const stl_triangle_vertex_indices &f : mesh.indices) {
        const stl_vertex &a = mesh.vertices[f(0)];
        const stl_vertex &b = mesh.vertices[f(1)];
        const stl_vertex &c = mesh.vertices[f(2)];
        result += .5 * double((b - a).cross(c - a).norm());
    }
    return result;
}

double painted_area(const TriangleSelector &selector, EnforcerBlockerType state)
{
    return area(selector.get_facets_strict(state));
}

TriangleMesh square_mesh()
{
    return TriangleMesh(square_its());
}

std::unique_ptr<TriangleSelector::Cursor> sphere_cursor(const Vec3f &center, float radius)
{
    return TriangleSelector::SinglePointCursor::cursor_factory(
        center, center + Vec3f(0.f, 0.f, 20.f), radius, TriangleSelector::CursorType::SPHERE,
        Transform3d::Identity(), TriangleSelector::ClippingPlane());
}

void select_patch(TriangleSelector &selector, const Vec3f &center, float radius, bool splitting)
{
    selector.select_patch(0, sphere_cursor(center, radius), EnforcerBlockerType::ENFORCER,
                          Transform3d::Identity(), splitting, 0.f, Vec3f::UnitZ(),
                          /* select_partially */ true);
}

TriangleSelector::TriangleSplittingData paint_first_face(const indexed_triangle_set &its,
                                                         EnforcerBlockerType state)
{
    const TriangleMesh mesh(its);
    TriangleSelector selector(mesh);
    selector.set_facet(0, state);
    return selector.serialize();
}

// Reads selector internals the same way the painting gizmo subclass does: seed fill contour
// coordinates and the triangle storage that garbage collection compacts.
struct InspectableSelector : TriangleSelector
{
    using TriangleSelector::TriangleSelector;

    size_t triangle_count() const { return m_triangles.size(); }
    size_t invalid_triangle_count() const
    {
        return size_t(std::count_if(m_triangles.begin(), m_triangles.end(), [](const Triangle &tr) { return !tr.valid(); }));
    }

    std::vector<Vec3f> contour_points() const
    {
        std::vector<Vec3f> points;
        for (const Vec2i32 &edge : get_seed_fill_contour()) {
            points.push_back(m_vertices[edge(0)].v);
            points.push_back(m_vertices[edge(1)].v);
        }
        return points;
    }
};

} // namespace

TEST_CASE("A sphere brush covering the whole mesh paints every facet whole", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    select_patch(selector, Vec3f(2.f, 2.f, 0.f), 20.f, true);

    CHECK(selector.num_facets(EnforcerBlockerType::ENFORCER) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER),
               Catch::Matchers::WithinAbs(100., 1e-4));
    CHECK(selector.select_unsplit_triangle(Vec3f(2.f, 2.f, 0.f), 0) >= 0);
}

TEST_CASE("A partial brush paints the part of the square inside its radius", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    select_patch(selector, Vec3f(2.f, 2.f, 0.f), 3.f, true);

    const double selected = painted_area(selector, EnforcerBlockerType::ENFORCER);
    const double remaining = painted_area(selector, EnforcerBlockerType::NONE);
    // The radius-3 disk centred at (2, 2) loses two circular segments past x = 0 and y = 0
    // (9 acos(2/3) - 2 sqrt(5) each) and gets back their small overlap below the origin.
    const double disk_in_square = 9. * PI - 2. * (9. * std::acos(2. / 3.) - 2. * std::sqrt(5.)) + 0.03;
    CHECK_THAT(selected, Catch::Matchers::WithinAbs(disk_in_square, 0.5));
    CHECK_THAT(selected + remaining, Catch::Matchers::WithinAbs(100., 1e-4));

    std::vector<int> sources;
    const indexed_triangle_set strict = selector.get_facets_strict(EnforcerBlockerType::ENFORCER, &sources);
    REQUIRE(sources.size() == strict.indices.size());
    for (int source : sources) {
        CHECK(source >= 0);
        CHECK(source <= 1);
    }
}

TEST_CASE("Seed fill follows coplanar adjacency and applies its pending state", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.seed_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0, Transform3d::Identity(),
                                        TriangleSelector::ClippingPlane(), 180.f);
    // Both coplanar facets are selected, so there is no internal contour.
    CHECK(selector.get_seed_fill_contour().empty());

    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::Extruder4);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder4) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
}

TEST_CASE("Seed fill clipping leaves the clipped neighbor untouched", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    // Clips points with y - x > 5: only the far corner (0, 10) of facet 1, none of facet 0.
    const TriangleSelector::ClippingPlane clip(std::array<float, 4>{ -1.f, 1.f, 0.f, 5.f });
    selector.seed_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0, Transform3d::Identity(), clip, 180.f);
    const auto contour = selector.get_seed_fill_contour();
    REQUIRE_FALSE(contour.empty());

    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
    CHECK(selector.num_facets(EnforcerBlockerType::ENFORCER) == 1);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 1);
}

TEST_CASE("Bucket fill distinguishes local selection from propagated selection", "[TriangleSelector]")
{
    SECTION("propagate marks both coplanar facets")
    {
        const TriangleMesh mesh = square_mesh();
        TriangleSelector selector(mesh);
        selector.bucket_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0,
                                              TriangleSelector::ClippingPlane(), 180.f, true, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
        CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 2);
    }

    SECTION("local mode marks only the hit facet")
    {
        const TriangleMesh mesh = square_mesh();
        TriangleSelector selector(mesh);
        selector.bucket_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0,
                                              TriangleSelector::ClippingPlane(), 180.f, false, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
        CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 1);
        CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 1);
    }
}

TEST_CASE("Seed and bucket fill stop at a fold sharper than the angle limit", "[TriangleSelector]")
{
    const TriangleMesh mesh(folded_its());
    for (const auto &[angle, expected] : {std::pair<float, int>{45.f, 1}, std::pair<float, int>{65.f, 2}}) {
        CAPTURE(angle);
        TriangleSelector seed(mesh);
        seed.seed_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0, Transform3d::Identity(),
                                        TriangleSelector::ClippingPlane(), angle);
        seed.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
        CHECK(seed.num_facets(EnforcerBlockerType::ENFORCER) == expected);

        TriangleSelector bucket(mesh);
        bucket.bucket_fill_select_triangles(Vec3f(7.f, 2.f, 0.f), 0,
                                            TriangleSelector::ClippingPlane(), angle, true, true);
        bucket.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
        CHECK(bucket.num_facets(EnforcerBlockerType::ENFORCER) == expected);
    }
}

TEST_CASE("State shifts and remapping preserve threshold semantics", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.set_facet(0, EnforcerBlockerType::Extruder2);
    selector.set_facet(1, EnforcerBlockerType::Extruder5);

    selector.shift_states_above(EnforcerBlockerType::Extruder5, 2);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder2) == 1);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder7) == 1);

    EnforcerBlockerStateMap state_map{};
    for (size_t i = 0; i < state_map.size(); ++i)
        state_map[i] = EnforcerBlockerType(i);
    state_map[size_t(EnforcerBlockerType::Extruder2)] = EnforcerBlockerType::Extruder8;
    state_map[size_t(EnforcerBlockerType::Extruder7)] = EnforcerBlockerType::Extruder9;
    selector.remap_triangle_state(state_map);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder8) == 1);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder9) == 1);
}

TEST_CASE("Grouped facet extraction keeps each whole-face state", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.set_facet(0, EnforcerBlockerType::ENFORCER);
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);

    std::vector<indexed_triangle_set> grouped;
    selector.get_facets(grouped);
    REQUIRE(grouped.size() > size_t(EnforcerBlockerType::BLOCKER));
    CHECK(grouped[size_t(EnforcerBlockerType::NONE)].indices.empty());
    CHECK(grouped[size_t(EnforcerBlockerType::ENFORCER)].indices.size() == 1);
    CHECK(grouped[size_t(EnforcerBlockerType::BLOCKER)].indices.size() == 1);
    CHECK_THAT(area(grouped[size_t(EnforcerBlockerType::ENFORCER)]), Catch::Matchers::WithinAbs(50., 1e-4));
    CHECK_THAT(area(grouped[size_t(EnforcerBlockerType::BLOCKER)]), Catch::Matchers::WithinAbs(50., 1e-4));
}

TEST_CASE("Remapping painting across a translated mesh preserves existing states", "[TriangleSelector]")
{
    const indexed_triangle_set source_its = square_its();
    const indexed_triangle_set target_its = translated_square_its(20.f);
    const TriangleSelector::TriangleSplittingData source_painting =
        paint_first_face(source_its, EnforcerBlockerType::ENFORCER);
    const TriangleSelector::TriangleSplittingData existing_painting =
        [&target_its] {
            const TriangleMesh mesh(target_its);
            TriangleSelector selector(mesh);
            selector.set_facet(1, EnforcerBlockerType::BLOCKER);
            return selector.serialize();
        }();
    const auto existing = std::optional<std::reference_wrapper<const TriangleSelector::TriangleSplittingData>>(
        std::cref(existing_painting));

    const TriangleSelector::TriangleSplittingData result = TriangleSelector::remap_painting(
        source_its, source_painting, target_its, Geometry::translation_transform(Vec3d(-20., 0., 0.)), existing);
    const TriangleMesh target_mesh(target_its);
    TriangleSelector restored{target_mesh};
    restored.deserialize(result);

    const double restored_enforcer = painted_area(restored, EnforcerBlockerType::ENFORCER);
    const double restored_blocker = painted_area(restored, EnforcerBlockerType::BLOCKER);
    // Remapping repaints the source facet through a cursor that may overlap the shared diagonal
    // slightly, so each half may move by a fraction of a square millimetre.
    CHECK_THAT(restored_enforcer + restored_blocker, Catch::Matchers::WithinAbs(100., 1e-3));
    CHECK_THAT(restored_enforcer, Catch::Matchers::WithinAbs(50., 0.5));
    CHECK_THAT(restored_blocker, Catch::Matchers::WithinAbs(50., 0.5));
}

TEST_CASE("Remapping empty painting does not invent target facets", "[TriangleSelector]")
{
    const indexed_triangle_set source_its = square_its();
    const indexed_triangle_set target_its = translated_square_its(20.f);
    const TriangleSelector::TriangleSplittingData empty_painting =
        TriangleSelector(TriangleMesh(source_its)).serialize();

    const TriangleSelector::TriangleSplittingData result = TriangleSelector::remap_painting(
        source_its, empty_painting, target_its, Geometry::translation_transform(Vec3d(-20., 0., 0.)), std::nullopt);
    CHECK(result.bitstream.empty());
    CHECK(result.triangles_to_split.empty());
}

TEST_CASE("Recursive bucket fill propagates through split same-state leaves", "[TriangleSelector][TriangleSelectorRecursive]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    select_patch(selector, Vec3f(2.f, 2.f, 0.f), 3.f, true);

    const double enforcer_before = painted_area(selector, EnforcerBlockerType::ENFORCER);
    const double none_before = painted_area(selector, EnforcerBlockerType::NONE);
    REQUIRE(enforcer_before > 0.);
    REQUIRE(none_before > 0.);
    CHECK_THAT(enforcer_before + none_before, Catch::Matchers::WithinAbs(100., 1e-3));

    TriangleSelector local(mesh);
    local.deserialize(selector.serialize());
    local.bucket_fill_select_triangles(Vec3f(8.f, 1.f, 0.f), 0,
                                       TriangleSelector::ClippingPlane(), 180.f, false, true);
    local.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
    const double local_area = painted_area(local, EnforcerBlockerType::BLOCKER);
    REQUIRE(local_area > 0.);
    REQUIRE(local_area < none_before);
    CHECK_THAT(painted_area(local, EnforcerBlockerType::ENFORCER),
               Catch::Matchers::WithinAbs(enforcer_before, 1e-3));

    selector.bucket_fill_select_triangles(Vec3f(8.f, 1.f, 0.f), 0,
                                          TriangleSelector::ClippingPlane(), 180.f, true, true);
    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);

    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER),
               Catch::Matchers::WithinAbs(enforcer_before, 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::BLOCKER),
               Catch::Matchers::WithinAbs(none_before, 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::NONE),
               Catch::Matchers::WithinAbs(0., 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER) +
                   painted_area(selector, EnforcerBlockerType::BLOCKER),
               Catch::Matchers::WithinAbs(100., 1e-3));
}

TEST_CASE("Recursive bucket fill stops at a different-state split-tree boundary", "[TriangleSelector][TriangleSelectorRecursive]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    select_patch(selector, Vec3f(2.f, 2.f, 0.f), 3.f, true);
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);

    const double enforcer_before = painted_area(selector, EnforcerBlockerType::ENFORCER);
    const double blocker_before = painted_area(selector, EnforcerBlockerType::BLOCKER);
    const double none_before = painted_area(selector, EnforcerBlockerType::NONE);
    REQUIRE(enforcer_before > 0.);
    REQUIRE_THAT(blocker_before, Catch::Matchers::WithinAbs(50., 1e-3));
    REQUIRE(none_before > 0.);

    selector.bucket_fill_select_triangles(Vec3f(8.f, 1.f, 0.f), 0,
                                          TriangleSelector::ClippingPlane(), 180.f, true, true);
    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::Extruder4);

    const double filled_area = painted_area(selector, EnforcerBlockerType::Extruder4);
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER),
               Catch::Matchers::WithinAbs(enforcer_before, 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::BLOCKER),
               Catch::Matchers::WithinAbs(blocker_before, 1e-3));
    CHECK_THAT(filled_area, Catch::Matchers::WithinAbs(none_before, 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::NONE),
               Catch::Matchers::WithinAbs(0., 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER) + blocker_before + filled_area,
               Catch::Matchers::WithinAbs(100., 1e-3));
}

TEST_CASE("Bucket fill contours follow a boundary through recursively split facets", "[TriangleSelector][TriangleSelectorRecursive]")
{
    const TriangleMesh mesh = square_mesh();
    InspectableSelector selector(mesh);
    select_patch(selector, Vec3f(2.f, 2.f, 0.f), 3.f, true);
    const double enforcer_before = painted_area(selector, EnforcerBlockerType::ENFORCER);
    REQUIRE(enforcer_before > 0.);

    selector.bucket_fill_select_triangles(Vec3f(8.f, 1.f, 0.f), 0,
                                          TriangleSelector::ClippingPlane(), 180.f, true, true);
    const std::vector<Vec2i32> contour = selector.get_seed_fill_contour();
    REQUIRE_FALSE(contour.empty());
    for (const Vec2i32 &edge : contour) {
        CHECK(edge(0) >= 0);
        CHECK(edge(1) >= 0);
        CHECK(edge(0) != edge(1));
    }
    // The fill boundary is the edge of the radius-3 patch, not the square's outline or the
    // shared diagonal; the slack covers the split triangles straddling the brush edge.
    const std::vector<Vec3f> points = selector.contour_points();
    CHECK(std::all_of(points.begin(), points.end(), [](const Vec3f &point) {
        const float distance = (point - Vec3f(2.f, 2.f, 0.f)).norm();
        return distance > 2.5f && distance < 3.5f;
    }));

    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER),
               Catch::Matchers::WithinAbs(enforcer_before, 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::NONE),
               Catch::Matchers::WithinAbs(0., 1e-3));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER) +
                   painted_area(selector, EnforcerBlockerType::BLOCKER),
               Catch::Matchers::WithinAbs(100., 1e-3));
}

TEST_CASE("Repainting split facets whole discards their split trees", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    select_patch(selector, Vec3f::Zero(), 2.f, true);
    REQUIRE_FALSE(selector.serialize().triangles_to_split.empty());
    REQUIRE(selector.num_facets(EnforcerBlockerType::ENFORCER) > 2);

    selector.set_facet(0, EnforcerBlockerType::BLOCKER);
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);
    TriangleSelector fresh(mesh);
    fresh.set_facet(0, EnforcerBlockerType::BLOCKER);
    fresh.set_facet(1, EnforcerBlockerType::BLOCKER);
    CHECK(selector.serialize() == fresh.serialize());
    CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::ENFORCER) == 0);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
}

TEST_CASE("Garbage collection compacts discarded split children without changing the painting", "[TriangleSelector]")
{
    const TriangleMesh mesh = square_mesh();
    InspectableSelector selector(mesh);
    select_patch(selector, Vec3f::Zero(), 2.f, true);
    // Collapsing facet 1 leaves its split children behind as garbage while facet 0 keeps a live
    // split tree whose child indices garbage collection has to renumber.
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);
    const auto before = selector.serialize();
    REQUIRE_FALSE(before.triangles_to_split.empty());
    const double enforcer_before = painted_area(selector, EnforcerBlockerType::ENFORCER);
    const double none_before     = painted_area(selector, EnforcerBlockerType::NONE);
    REQUIRE(enforcer_before > 0.);
    REQUIRE(none_before > 0.);
    const size_t triangles_before = selector.triangle_count();
    const size_t garbage_before   = selector.invalid_triangle_count();
    REQUIRE(garbage_before > 0);

    selector.garbage_collect();
    CHECK(selector.invalid_triangle_count() == 0);
    CHECK(selector.triangle_count() == triangles_before - garbage_before);
    // The surviving split tree of facet 0 serializes identically only if its child indices were
    // renumbered to the compacted positions.
    CHECK(selector.serialize() == before);
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::ENFORCER), Catch::Matchers::WithinAbs(enforcer_before, 1e-6));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::NONE), Catch::Matchers::WithinAbs(none_before, 1e-6));
    CHECK_THAT(painted_area(selector, EnforcerBlockerType::BLOCKER), Catch::Matchers::WithinAbs(50., 1e-4));
}

TEST_CASE("Used paint states are extracted in state order without duplicates", "[TriangleSelector]")
{
    TriangleSelector::TriangleSplittingData data;
    data.used_states.assign(size_t(EnforcerBlockerType::ExtruderMax) + 1, false);
    CHECK(TriangleSelector::extract_used_facet_states(data).empty());
    data.used_states[32] = true;
    data.used_states[1] = true;
    data.used_states[17] = true;
    const std::vector<EnforcerBlockerType> expected{
        EnforcerBlockerType::Extruder1, EnforcerBlockerType::Extruder17, EnforcerBlockerType::Extruder32};
    CHECK(TriangleSelector::extract_used_facet_states(data) == expected);
}

} // namespace triangle_selector_painting

namespace triangle_cursor_contracts {

namespace {
using Selector = TriangleSelector;
using Cursor = Selector::Cursor;
using Plane = Selector::ClippingPlane;

std::unique_ptr<Cursor> single(Selector::CursorType kind, float radius = 2.f,
                              const Transform3d &transform = Transform3d::Identity(),
                              const Plane &plane = Plane())
{
    return Selector::SinglePointCursor::cursor_factory(
        Vec3f::Zero(), Vec3f(0, 0, 10), radius, kind, transform, plane);
}

std::unique_ptr<Cursor> swept(Selector::CursorType kind,
                             const Transform3d &transform = Transform3d::Identity(),
                             const Plane &plane = Plane())
{
    return Selector::DoublePointCursor::cursor_factory(
        Vec3f(0, 0, 0), Vec3f(6, 0, 0), Vec3f(0, 0, 10), 2.f, kind, transform, plane);
}

// Cursor methods accept protected record types. Expose only construction of
// valid three-vertex inputs, without changing any selector implementation state.
struct CursorInput : Selector {
    static bool edge(const Cursor &cursor, const std::array<Vec3f, 3> &points)
    {
        const Triangle triangle(0, 1, 2, 0, EnforcerBlockerType::NONE);
        const std::vector<Vertex> vertices{Vertex(points[0]), Vertex(points[1]), Vertex(points[2])};
        return cursor.is_edge_inside_cursor(triangle, vertices);
    }
    static int count(const Cursor &cursor, const std::array<Vec3f, 3> &points)
    {
        const Triangle triangle(0, 1, 2, 0, EnforcerBlockerType::NONE);
        const std::vector<Vertex> vertices{Vertex(points[0]), Vertex(points[1]), Vertex(points[2])};
        return cursor.vertices_inside(triangle, vertices);
    }
};

Transform3d stretch()
{
    Transform3d transform = Transform3d::Identity();
    transform.scale(Vec3d(2, 3, 4));
    transform.translate(Vec3d(7, -2, 5));
    return transform;
}
}

TEST_CASE("A circular brush selects a projected disk at either depth", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = single(Selector::CIRCLE);
    for (float depth : {-5.f, 0.f, 8.f}) {
        CHECK(brush->is_mesh_point_inside(Vec3f(1, 1, depth)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(2.1f, 0, depth)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, -2.1f, depth)));
    }
}

TEST_CASE("A spherical brush limits selection in depth as well as in the plane", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = single(Selector::SPHERE);
    CHECK(brush->is_mesh_point_inside(Vec3f(1, 1, 1)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(1, 1, 2)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, 0, -3)));
}

TEST_CASE("Single-point brushes apply clipping in mesh coordinates", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = single(kind, 2.f, stretch(), Plane({1, 0, 0, 0}));
    CHECK(brush->is_mesh_point_inside(Vec3f(-0.2f, 0, 0)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0.2f, 0, 0)));
    CHECK(brush->is_mesh_point_inside(Vec3f(0, 0, 0)));
}

TEST_CASE("Nonuniform scaling keeps the brush radius in world units", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = single(kind, 2.f, stretch());
    CHECK(brush->is_mesh_point_inside(Vec3f(0.9f, 0, 0)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(1.1f, 0, 0)));
    CHECK(brush->is_mesh_point_inside(Vec3f(0, 0.6f, 0)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, 0.7f, 0)));
}

TEST_CASE("Uniform scaling converts a world brush radius to mesh units", "[TriangleSelector][TriangleCursor]")
{
    Transform3d transform = Transform3d::Identity();
    transform.scale(2.);
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = single(kind, 2.f, transform);
    CHECK(brush->is_mesh_point_inside(Vec3f(0.9f, 0, 0)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(1.1f, 0, 0)));
}

TEST_CASE("Projected brushes reject back-facing and tangent facets", "[TriangleSelector][TriangleCursor]")
{
    const bool use_stretch = GENERATE(false, true);
    const auto brush = single(Selector::CIRCLE, 2.f, use_stretch ? stretch() : Transform3d::Identity());
    const std::vector<Vec3f> normals{Vec3f::UnitZ(), -Vec3f::UnitZ(), Vec3f::UnitX()};
    CHECK(brush->is_facet_visible(0, normals));
    CHECK_FALSE(brush->is_facet_visible(1, normals));
    CHECK_FALSE(brush->is_facet_visible(2, normals));
}

TEST_CASE("Volume brushes can paint either side of a facet", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = swept(Selector::SPHERE);
    const std::vector<Vec3f> normals{Vec3f::UnitZ(), -Vec3f::UnitZ()};
    CHECK(brush->is_facet_visible(0, normals));
    CHECK(brush->is_facet_visible(1, normals));
}

TEST_CASE("A swept sphere selects both caps and the intervening cylinder", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = swept(Selector::SPHERE);
    for (const Vec3f &point : {Vec3f(-1, 0, 0), Vec3f(7, 0, 0), Vec3f(3, 1, 1)})
        CHECK(brush->is_mesh_point_inside(point));
    for (const Vec3f &point : {Vec3f(-3, 0, 0), Vec3f(9, 0, 0), Vec3f(3, 2, 2)})
        CHECK_FALSE(brush->is_mesh_point_inside(point));
}

TEST_CASE("A swept circle selects a projected capsule at either depth", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = swept(Selector::CIRCLE);
    for (float depth : {-10.f, 0.f, 10.f}) {
        for (float x : {-1.f, 3.f, 7.f})
            CHECK(brush->is_mesh_point_inside(Vec3f(x, 0.5f, depth)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(3, 3, depth)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(-3, 0, depth)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(9, 0, depth)));
    }
}

TEST_CASE("Swept brushes clip their endcaps and middle independently", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind, Transform3d::Identity(), Plane({0, 1, 0, 0}));
    for (float x : {-1.f, 3.f, 7.f}) {
        CHECK(brush->is_mesh_point_inside(Vec3f(x, -0.5f, 0)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(x, 0.5f, 0)));
    }
}

TEST_CASE("Nonuniformly scaled swept brushes retain their world thickness", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind, stretch());
    for (float x : {0.f, 3.f, 6.f}) {
        CHECK(brush->is_mesh_point_inside(Vec3f(x, 0.6f, 0)));
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(x, 0.8f, 0)));
    }
}

TEST_CASE("A swept pointer hits a facet under either endpoint", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind);
    for (float x : {0.f, 6.f})
        CHECK(brush->is_pointer_in_triangle(Vec3f(x-1, -1, 0), Vec3f(x+1, -1, 0), Vec3f(x, 1, 0)));
    CHECK_FALSE(brush->is_pointer_in_triangle(Vec3f(2, -1, 0), Vec3f(4, -1, 0), Vec3f(3, 1, 0)));
}

TEST_CASE("Brush vertex counts distinguish zero through three selected vertices", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = single(Selector::CIRCLE);
    std::array<Vec3f, 3> points{Vec3f(5, 0, 0), Vec3f(0, 5, 0), Vec3f(-5, 0, 0)};
    CHECK(CursorInput::count(*brush, points) == 0);
    for (size_t i = 0; i < points.size(); ++i) {
        points[i] = Vec3f(float(i) * 0.5f, 0, 0);
        CHECK(CursorInput::count(*brush, points) == int(i + 1));
    }
}

TEST_CASE("Circular brushes detect crossing edges whose endpoints are outside", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = single(Selector::CIRCLE);
    CHECK(CursorInput::edge(*brush, {Vec3f(-4, 0, 5), Vec3f(4, 0, 5), Vec3f(4, 5, 5)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(4, 3, 5), Vec3f(7, 3, 5), Vec3f(7, 5, 5)}));
}

TEST_CASE("Swept brushes detect edges across the middle of the stroke", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind);
    // Only the x = 3 edge comes within the radius, and it stays more than a radius away from
    // both centres (0,0,0) and (6,0,0), so only the cylinder/rectangle test can accept it.
    CHECK(CursorInput::edge(*brush, {Vec3f(3, -4, 0), Vec3f(3, 4, 0), Vec3f(3.1f, 4, 0)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(3, 4, 0), Vec3f(3, 8, 0), Vec3f(10, 8, 0)}));
}

TEST_CASE("Swept brushes detect edges across either round endcap", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind);
    for (float x : {-1.f, 7.f})
        CHECK(CursorInput::edge(*brush, {Vec3f(x, -4, 0), Vec3f(x, 4, 0), Vec3f(x+0.2f, 4, 0)}));
}

TEST_CASE("Transformed brush edge tests agree with their world-space radius", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind, stretch());
    // In world space the stroke runs from (14,-6,20) to (26,-6,20). The positive triangle maps to
    // x ~ 20, at least 4 from either centre, so it can only hit the middle of the stroke.
    CHECK(CursorInput::edge(*brush, {Vec3f(3, -2, 0), Vec3f(3, 2, 0), Vec3f(3.1f, 2, 0)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(3, 1, 0), Vec3f(3, 2, 0), Vec3f(7, 2, 0)}));
}

TEST_CASE("Height brushes select a world-space band with a small boundary tolerance", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = Selector::SinglePointCursor::cursor_factory(2.f, Vec3f(0, 0, 10), 3.f, Transform3d::Identity(), Plane());
    for (float z : {1.99f, 2.f, 3.f, 5.f, 5.01f})
        CHECK(brush->is_mesh_point_inside(Vec3f(100, -100, z)));
    for (float z : {1.9f, 5.1f})
        CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, 0, z)));
    CHECK_FALSE(brush->is_pointer_in_triangle(Vec3f(-1, -1, 3), Vec3f(1, -1, 3), Vec3f(0, 1, 3)));
}

TEST_CASE("Height brushes apply the complete object transform", "[TriangleSelector][TriangleCursor]")
{
    Transform3d transform = Transform3d::Identity();
    transform.translate(Vec3d(0, 0, 10));
    transform.scale(Vec3d(2, 3, 4));
    const auto brush = Selector::SinglePointCursor::cursor_factory(14.f, Vec3f(0, 0, 30), 4.f, transform, Plane());
    CHECK(brush->is_mesh_point_inside(Vec3f(0, 0, 1.5f)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, 0, 0.5f)));
    CHECK_FALSE(brush->is_mesh_point_inside(Vec3f(0, 0, 2.5f)));
}

TEST_CASE("Height brushes detect triangles spanning the band without an interior vertex", "[TriangleSelector][TriangleCursor]")
{
    const auto brush = Selector::SinglePointCursor::cursor_factory(2.f, Vec3f(0, 0, 10), 3.f, Transform3d::Identity(), Plane());
    CHECK(CursorInput::edge(*brush, {Vec3f(0, 0, 0), Vec3f(1, 0, 8), Vec3f(0, 1, 8)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(0, 0, 0), Vec3f(1, 0, 1), Vec3f(0, 1, 1)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(0, 0, 6), Vec3f(1, 0, 8), Vec3f(0, 1, 8)}));
    // The edge test widens the [2, 5] band by EPSILON on each side.
    const float just_inside  = float(5. + EPSILON / 2.);
    const float just_outside = float(5. + EPSILON * 2.);
    CHECK(CursorInput::edge(*brush, {Vec3f(0, 0, just_inside), Vec3f(1, 0, just_inside), Vec3f(0, 1, just_inside)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(0, 0, just_outside), Vec3f(1, 0, just_outside), Vec3f(0, 1, just_outside)}));
}

TEST_CASE("Cursor round ends exclude exact radius while capsule middle includes its boundary", "[TriangleSelector][TriangleCursor]")
{
    // Pins current behavior: the round ends compare with `<` and the capsule body with `<=`.
    // Nothing relies on the difference; update this test if the comparisons are unified.
    const auto single_kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto single_brush = single(single_kind);
    CHECK(single_brush->is_mesh_point_inside(Vec3f(1.999f, 0, 0)));
    CHECK_FALSE(single_brush->is_mesh_point_inside(Vec3f(2.f, 0, 0)));

    const auto swept_kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto swept_brush = swept(swept_kind);
    CHECK(swept_brush->is_mesh_point_inside(Vec3f(-1.999f, 0, 0)));
    CHECK_FALSE(swept_brush->is_mesh_point_inside(Vec3f(-2.f, 0, 0)));
    CHECK(swept_brush->is_mesh_point_inside(Vec3f(7.999f, 0, 0)));
    CHECK_FALSE(swept_brush->is_mesh_point_inside(Vec3f(8.f, 0, 0)));
    CHECK(swept_brush->is_mesh_point_inside(Vec3f(3.f, 2.f, 0)));
    CHECK_FALSE(swept_brush->is_mesh_point_inside(Vec3f(3.f, 2.001f, 0)));
}

} // namespace triangle_cursor_contracts

namespace triangle_selector_painting {

TEST_CASE("Seed fill follows coplanar adjacency and applies its pending state (original M029 fixture)", "[TriangleSelector][TriangleSelectorExtended]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.seed_fill_select_triangles(Vec3f(2.f, 2.f, 0.f), 0, Transform3d::Identity(),
                                        TriangleSelector::ClippingPlane(), 180.f);
    // Both coplanar facets are selected, so there is no internal contour.
    CHECK(selector.get_seed_fill_contour().empty());

    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::Extruder4);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder4) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
}

TEST_CASE("Seed fill clipping leaves the clipped neighbor untouched (original M029 fixture)", "[TriangleSelector][TriangleSelectorExtended]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    const TriangleSelector::ClippingPlane clip(std::array<float, 4>{ 0.f, 0.f, 1.f, -1.f });
    selector.seed_fill_select_triangles(Vec3f(2.f, 2.f, 0.f), 0, Transform3d::Identity(), clip, 180.f);
    const auto contour = selector.get_seed_fill_contour();
    REQUIRE_FALSE(contour.empty());

    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
    CHECK(selector.num_facets(EnforcerBlockerType::ENFORCER) == 1);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 1);
}

TEST_CASE("Bucket fill distinguishes local selection from propagated selection (original M029 fixture)", "[TriangleSelector][TriangleSelectorExtended]")
{
    SECTION("propagate marks both coplanar facets")
    {
        const TriangleMesh mesh = square_mesh();
        TriangleSelector selector(mesh);
        selector.bucket_fill_select_triangles(Vec3f(2.f, 2.f, 0.f), 0,
                                              TriangleSelector::ClippingPlane(), 180.f, true, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
        CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 2);
    }

    SECTION("local mode marks only the hit facet")
    {
        const TriangleMesh mesh = square_mesh();
        TriangleSelector selector(mesh);
        selector.bucket_fill_select_triangles(Vec3f(2.f, 2.f, 0.f), 0,
                                              TriangleSelector::ClippingPlane(), 180.f, false, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
        CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 1);
        CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 1);
    }
}

} // namespace triangle_selector_painting

namespace triangle_cursor_contracts {

TEST_CASE("Swept brushes detect edges across the middle of the stroke (original M029 fixture)", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind);
    CHECK(CursorInput::edge(*brush, {Vec3f(3, -4, 0), Vec3f(3, 4, 0), Vec3f(10, 4, 0)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(3, 4, 0), Vec3f(3, 8, 0), Vec3f(10, 8, 0)}));
}

TEST_CASE("Transformed brush edge tests agree with their world-space radius (original M029 fixture)", "[TriangleSelector][TriangleCursor]")
{
    const auto kind = GENERATE(Selector::CIRCLE, Selector::SPHERE);
    const auto brush = swept(kind, stretch());
    CHECK(CursorInput::edge(*brush, {Vec3f(3, -2, 0), Vec3f(3, 2, 0), Vec3f(7, 2, 0)}));
    CHECK_FALSE(CursorInput::edge(*brush, {Vec3f(3, 1, 0), Vec3f(3, 2, 0), Vec3f(7, 2, 0)}));
}

namespace original_m029_gc_contracts {

using triangle_selector_painting::square_mesh;
using triangle_selector_painting::area;

std::unique_ptr<Cursor> sphere_at_origin(float radius)
{
    return triangle_selector_painting::sphere_cursor(Vec3f::Zero(), radius);
}

TEST_CASE("Partial cursor painting conserves area through garbage collection (original M029 fixture)", "[TriangleSelector][TriangleCursor]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.select_patch(0, sphere_at_origin(2.f), EnforcerBlockerType::ENFORCER,
                          Transform3d::Identity(), true, 0.f, Vec3f::UnitZ(), true);
    const auto split_state = selector.serialize();
    REQUIRE_FALSE(split_state.bitstream.empty());
    REQUIRE_FALSE(split_state.triangles_to_split.empty());
    const double before = area(selector.get_facets_strict(EnforcerBlockerType::ENFORCER)) +
                          area(selector.get_facets_strict(EnforcerBlockerType::NONE));
    REQUIRE(selector.num_facets(EnforcerBlockerType::ENFORCER) > 0);
    CHECK_THAT(before, Catch::Matchers::WithinAbs(100., 1e-3));

    // Painting each complete facet with a new state collapses all split
    // children.  The serialized state still contains one record per painted
    // root facet; it must not contain child split records.
    selector.set_facet(0, EnforcerBlockerType::BLOCKER);
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);
    const auto collapsed = selector.serialize();
    TriangleSelector collapsed_expected(mesh);
    collapsed_expected.set_facet(0, EnforcerBlockerType::BLOCKER);
    collapsed_expected.set_facet(1, EnforcerBlockerType::BLOCKER);
    CHECK(collapsed == collapsed_expected.serialize());
    const double collapsed_area = area(selector.get_facets_strict(EnforcerBlockerType::BLOCKER)) +
                                  area(selector.get_facets_strict(EnforcerBlockerType::NONE));
    CHECK_THAT(collapsed_area, Catch::Matchers::WithinAbs(100., 1e-3));

    selector.garbage_collect();
    const auto compacted = selector.serialize();
    CHECK(compacted.bitstream == collapsed.bitstream);
    CHECK(compacted.triangles_to_split == collapsed.triangles_to_split);
    const double after = area(selector.get_facets_strict(EnforcerBlockerType::BLOCKER)) +
                         area(selector.get_facets_strict(EnforcerBlockerType::NONE));
    CHECK_THAT(after, Catch::Matchers::WithinAbs(collapsed_area, 1e-3));
    CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
}

TEST_CASE("Serialized states are stable across garbage collection (original M029 fixture)", "[TriangleSelector][TriangleCursor]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.set_facet(0, EnforcerBlockerType::ENFORCER);
    selector.set_facet(1, EnforcerBlockerType::BLOCKER);
    const auto serialized = selector.serialize();
    selector.garbage_collect();
    CHECK(selector.serialize() == serialized);
    CHECK(selector.num_facets(EnforcerBlockerType::ENFORCER) == 1);
    CHECK(selector.num_facets(EnforcerBlockerType::BLOCKER) == 1);
}

TEST_CASE("Coplanar paint selection reaches an adjacent facet through the shared edge (original M029 fixture)", "[TriangleSelector][TriangleCursor]")
{
    const TriangleMesh mesh = square_mesh();
    TriangleSelector selector(mesh);
    selector.seed_fill_select_triangles(Vec3f(2, 2, 0), 0, Transform3d::Identity(), Plane(), 180.f);
    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::Extruder3);
    CHECK(selector.num_facets(EnforcerBlockerType::Extruder3) == 2);
    CHECK(selector.num_facets(EnforcerBlockerType::NONE) == 0);
}

} // namespace original_m029_gc_contracts

} // namespace triangle_cursor_contracts


// Paint state's total area on a mesh and its area-weighted centroid, measured on the leaf triangles of the deserialized paint.
static std::pair<double, Vec3d> painted_area_and_centroid(const TriangleMesh &mesh, const TriangleSelector::TriangleSplittingData &data,
                                                          EnforcerBlockerType state)
{
    TriangleSelector selector(mesh);
    selector.deserialize(data);
    const indexed_triangle_set facets = selector.get_facets(state);
    double area = 0.;
    Vec3d  moment = Vec3d::Zero();
    for (const stl_triangle_vertex_indices &f : facets.indices) {
        const Vec3f &a = facets.vertices[f(0)], &b = facets.vertices[f(1)], &c = facets.vertices[f(2)];
        const double facet_area = 0.5 * double((b - a).cross(c - a).norm());
        area += facet_area;
        moment += facet_area * (a + b + c).cast<double>() / 3.;
    }
    return {area, area > 0. ? Vec3d(moment / area) : Vec3d::Zero()};
}

static double painted_area(const TriangleMesh &mesh, const TriangleSelector::TriangleSplittingData &data, EnforcerBlockerType state)
{
    return painted_area_and_centroid(mesh, data, state).first;
}

// Brush strokes cycling through every paint state over the sphere, deep enough to subdivide the facets.
// States 18 and up are serialized with an extra nibble, so they need covering too.
static TriangleSelector::TriangleSplittingData brush_paint(const TriangleMesh &mesh, int strokes)
{
    TriangleSelector selector(mesh);
    const int step = std::max(1, int(mesh.its.indices.size()) / strokes);
    for (int facet = 0, i = 0; facet < int(mesh.its.indices.size()); facet += step, ++i) {
        const stl_triangle_vertex_indices &f = mesh.its.indices[facet];
        const Vec3f center = (mesh.its.vertices[f(0)] + mesh.its.vertices[f(1)] + mesh.its.vertices[f(2)]) / 3.f;
        auto cursor = std::make_unique<TriangleSelector::Sphere>(center, 2.f * center, 1.f, Transform3d::Identity(),
                                                                 TriangleSelector::ClippingPlane());
        selector.select_patch(facet, std::move(cursor), EnforcerBlockerType(1 + i % int(EnforcerBlockerType::ExtruderMax)), Transform3d::Identity(), true);
    }
    return selector.serialize();
}

TEST_CASE("Remapping paint onto an unchanged mesh copies it exactly", "[TriangleSelector]")
{
    const TriangleMesh mesh  = make_sphere(20., 2 * PI / 48);
    const auto         paint = brush_paint(mesh, 64);
    REQUIRE(!paint.triangles_to_split.empty());

    SECTION("same coordinates") {
        REQUIRE(TriangleSelector::remap_painting(mesh.its, paint, mesh.its, Transform3d::Identity(), {}) == paint);
    }
    SECTION("target shifted, as after recentering a volume") {
        const Vec3d  shift(12.345, -6.789, 3.21);
        TriangleMesh shifted = mesh;
        shifted.translate(-shift.cast<float>());
        REQUIRE(TriangleSelector::remap_painting(mesh.its, paint, shifted.its, Geometry::translation_transform(shift), {}) == paint);
    }
}

TEST_CASE("Remapping paint onto a mesh with rotated triangle vertices keeps the paint", "[TriangleSelector]")
{
    const TriangleMesh mesh  = make_sphere(20., 2 * PI / 48);
    const auto         paint = brush_paint(mesh, 64);

    TriangleMesh rotated = mesh;
    for (size_t i = 0; i < rotated.its.indices.size(); ++i) {
        stl_triangle_vertex_indices &f = rotated.its.indices[i];
        for (size_t r = 0; r < i % 3; ++r)
            f = stl_triangle_vertex_indices(f(1), f(2), f(0));
    }

    const auto remapped = TriangleSelector::remap_painting(mesh.its, paint, rotated.its, Transform3d::Identity(), {});
    for (int state = 1; state <= int(EnforcerBlockerType::ExtruderMax); ++state) {
        const auto [expected_area, expected_centroid] = painted_area_and_centroid(mesh, paint, EnforcerBlockerType(state));
        const auto [area, centroid]                   = painted_area_and_centroid(rotated, remapped, EnforcerBlockerType(state));
        REQUIRE(expected_area > 0.);
        // A midpoint split gives every child the same share of the area whichever side is special,
        // so the area alone would not notice the paint landing on the wrong children. Its centroid does.
        REQUIRE_THAT(area, Catch::Matchers::WithinRel(expected_area, 1e-5));
        REQUIRE((centroid - expected_centroid).norm() < 1e-4);
    }
}

TEST_CASE("Remapping paint onto a changed triangle still paints it", "[TriangleSelector]")
{
    const TriangleMesh mesh = make_sphere(20., 2 * PI / 48);
    TriangleSelector   selector(mesh);
    selector.set_facet(0, EnforcerBlockerType::Extruder2);
    selector.set_facet(1, EnforcerBlockerType::Extruder3);
    const auto paint = selector.serialize();

    // Replace facet 0 by three facets meeting at its centroid, as a repair re-triangulating it would.
    indexed_triangle_set its = mesh.its;
    const stl_triangle_vertex_indices f = its.indices[0];
    its.vertices.emplace_back((its.vertices[f(0)] + its.vertices[f(1)] + its.vertices[f(2)]) / 3.f);
    const int c = int(its.vertices.size()) - 1;
    its.indices[0] = stl_triangle_vertex_indices(f(0), f(1), c);
    its.indices.emplace_back(f(1), f(2), c);
    its.indices.emplace_back(f(2), f(0), c);
    const TriangleMesh changed(its);

    const auto remapped = TriangleSelector::remap_painting(mesh.its, paint, changed.its, Transform3d::Identity(), {});
    // The changed facet is painted again geometrically, which is approximate. Its unchanged neighbor keeps its paint exactly.
    REQUIRE_THAT(painted_area(changed, remapped, EnforcerBlockerType::Extruder2),
                 Catch::Matchers::WithinRel(painted_area(mesh, paint, EnforcerBlockerType::Extruder2), 0.05));
    REQUIRE_THAT(painted_area(changed, remapped, EnforcerBlockerType::Extruder3),
                 Catch::Matchers::WithinRel(painted_area(mesh, paint, EnforcerBlockerType::Extruder3), 1e-5));
}

TEST_CASE("Remapping ignores existing paint whose triangle index is out of range", "[TriangleSelector][Regression]")
{
    const TriangleMesh mesh  = make_sphere(20., 2 * PI / 48);
    const auto         paint = brush_paint(mesh, 64);

    // deserialize() rejects this stream as a whole, so it must not keep any face from being copied either.
    TriangleSelector::TriangleSplittingData existing;
    existing.triangles_to_split.emplace_back(paint.triangles_to_split.front().triangle_idx, 0);
    existing.triangles_to_split.emplace_back(int(mesh.its.indices.size()) + 100, 4);
    existing.bitstream = pack_nibbles({1, 1});

    REQUIRE(TriangleSelector::remap_painting(mesh.its, paint, mesh.its, Transform3d::Identity(), std::cref(existing)) == paint);
}

TEST_CASE("Remapping paint from an inside out mesh does not copy it to faces facing the other way", "[TriangleSelector]")
{
    const TriangleMesh mesh  = make_sphere(20., 2 * PI / 48);
    const auto         paint = brush_paint(mesh, 64);

    // The same winding means the opposite facing here, as the source's normals are turned around.
    REQUIRE(TriangleSelector::remap_painting(mesh.its, paint, mesh.its, Transform3d::Identity(), {}, true).triangles_to_split.empty());
}

// Adds rectangles of two facets each to a mesh. Faces that meet share their vertices, which is what makes them neighbors.
struct PlanarFillMeshBuilder
{
    indexed_triangle_set its;

    int vertex(const Vec3f &v)
    {
        const auto it = std::find(its.vertices.begin(), its.vertices.end(), v);
        if (it != its.vertices.end())
            return int(it - its.vertices.begin());
        its.vertices.emplace_back(v);
        return int(its.vertices.size()) - 1;
    }

    void add_face(const Vec3f &a, const Vec3f &b, const Vec3f &c, const Vec3f &d)
    {
        its.indices.emplace_back(vertex(a), vertex(b), vertex(c));
        its.indices.emplace_back(vertex(a), vertex(c), vertex(d));
    }
};

// Faces of the steps test part, in the order planar_fill_steps() adds them. Each is a 10 x 10 rectangle.
// Slope, Top10, Wall and Top11 share their edges in that order; the other faces touch nothing.
enum PlanarFillFace {
    Top10,      // facing up at z = 10
    Top10Apart, // facing up at z = 10, not connected to Top10
    Top11,      // facing up at z = 11
    Top12,      // facing up at z = 12
    Wall,       // vertical, from Top10 up to Top11
    Slope,      // rising from Top10 to z = 10.5, touching no other face
};

// The part can be lowered, as centering it on load does. Its heights are then no longer exact as floats.
static TriangleMesh planar_fill_steps(double lowered_by = 0.)
{
    PlanarFillMeshBuilder mesh;
    auto z = [lowered_by](double height) { return float(height - lowered_by); };
    auto add_top = [&mesh](float x, float z) { mesh.add_face({x, 0, z}, {x + 10, 0, z}, {x + 10, 10, z}, {x, 10, z}); };
    add_top(0, z(10));
    add_top(30, z(10));
    add_top(10, z(11));
    add_top(50, z(12));
    mesh.add_face({10, 0, z(10)}, {10, 0, z(11)}, {10, 10, z(11)}, {10, 10, z(10)});
    mesh.add_face({0, 0, z(10)}, {0, 10, z(10)}, {-10, 10, z(10.5)}, {-10, 0, z(10.5)});
    return TriangleMesh(mesh.its);
}

// Faces of the plate test part, in the order planar_fill_plate() adds them: a 30 x 30 plate with its top at z = 10 and
// a square groove, 1 deep, around an island, like a debossed "0". All but Island and Shelf are bands of four rectangles.
enum PlanarFillPlateFace {
    PlateTop,    // facing up at z = 10, around the groove
    GrooveWall,  // from PlateTop down to GrooveFloor
    GrooveFloor, // facing up at z = 9, around the island
    IslandWall,  // from GrooveFloor up to Island
    Island,      // facing up at z = 10, inside the groove
    PlateSide,   // from PlateTop down to z = 0
    Trench,      // one rectangle, from the bottom of a PlateSide up to Shelf
    Shelf,       // one rectangle, facing up at z = 10 next to the plate
};

static TriangleMesh planar_fill_plate()
{
    PlanarFillMeshBuilder mesh;
    // Corners of a square around the middle of the plate, counter-clockwise seen from above.
    auto square = [](float half_size, float z) {
        return std::array<Vec3f, 4>{Vec3f(15 - half_size, 15 - half_size, z), Vec3f(15 + half_size, 15 - half_size, z),
                                    Vec3f(15 + half_size, 15 + half_size, z), Vec3f(15 - half_size, 15 + half_size, z)};
    };
    auto add_band = [&mesh](const std::array<Vec3f, 4> &from, const std::array<Vec3f, 4> &to) {
        for (int i = 0; i < 4; ++i)
            mesh.add_face(from[i], from[(i + 1) % 4], to[(i + 1) % 4], to[i]);
    };
    const std::array<Vec3f, 4> plate = square(15, 10), groove = square(5, 10), floor = square(5, 9), foot = square(2, 9), island = square(2, 10), bottom = square(15, 0);
    add_band(plate, groove);
    add_band(groove, floor);
    add_band(floor, foot);
    add_band(foot, island);
    mesh.add_face(island[0], island[1], island[2], island[3]);
    for (int i = 0; i < 4; ++i)
        mesh.add_face(plate[(i + 1) % 4], plate[i], bottom[i], bottom[(i + 1) % 4]);
    mesh.add_face(bottom[1], bottom[0], {0, -5, 10}, {30, -5, 10});
    mesh.add_face({30, -5, 10}, {0, -5, 10}, {0, -15, 10}, {30, -15, 10});
    return TriangleMesh(mesh.its);
}

// Faces of the ramp test part, in the order planar_fill_ramp() adds them: three segments, each 20 x 20, rising at 20, 30 and
// 45 degrees one after the other. The middle and the right one have a square pocket, 1 deep, like a debossed mark.
enum PlanarFillRampFace {
    LeftSegment,       // one rectangle
    MiddleSegment,     // band of four rectangles around the pocket
    MiddlePocketWall,  // band of four rectangles, from MiddleSegment down to MiddlePocketFloor
    MiddlePocketFloor, // one rectangle, parallel to MiddleSegment
    RightSegment,      // as the middle one
    RightPocketWall,
    RightPocketFloor,
};

static TriangleMesh planar_fill_ramp()
{
    PlanarFillMeshBuilder mesh;
    // The segment from one line across the ramp to the next, both given by their (x, z). Returns the end of the segment.
    auto add_segment = [&mesh](const Vec2f &from, float slope_deg, bool pocket) {
        const Vec2f dir(std::cos(Geometry::deg2rad(slope_deg)), std::sin(Geometry::deg2rad(slope_deg)));
        const Vec2f to = from + 20.f * dir;
        const std::array<Vec3f, 4> outline = {Vec3f(from.x(), 0, from.y()), Vec3f(to.x(), 0, to.y()), Vec3f(to.x(), 20, to.y()), Vec3f(from.x(), 20, from.y())};
        if (!pocket) {
            mesh.add_face(outline[0], outline[1], outline[2], outline[3]);
            return to;
        }
        // Corners of a square around the middle of the segment, in its plane or below it.
        const Vec3f along(dir.x(), 0, dir.y()), across(0, 1, 0), normal = along.cross(across);
        const Vec3f middle = 0.25f * (outline[0] + outline[1] + outline[2] + outline[3]);
        auto square = [&](float depth) {
            return std::array<Vec3f, 4>{middle - 4.f * along - 4.f * across - depth * normal, middle + 4.f * along - 4.f * across - depth * normal,
                                        middle + 4.f * along + 4.f * across - depth * normal, middle - 4.f * along + 4.f * across - depth * normal};
        };
        auto add_band = [&mesh](const std::array<Vec3f, 4> &outer, const std::array<Vec3f, 4> &inner) {
            for (int i = 0; i < 4; ++i)
                mesh.add_face(outer[i], outer[(i + 1) % 4], inner[(i + 1) % 4], inner[i]);
        };
        const std::array<Vec3f, 4> rim = square(0.f), floor = square(1.f);
        add_band(outline, rim);
        add_band(rim, floor);
        mesh.add_face(floor[0], floor[1], floor[2], floor[3]);
        return to;
    };
    Vec2f at(0.f, 0.f);
    at = add_segment(at, 20.f, false);
    at = add_segment(at, 30.f, true);
    at = add_segment(at, 45.f, true);
    return TriangleMesh(mesh.its);
}

// Facets of the given faces of the steps part.
static std::vector<int> facets_of(std::initializer_list<PlanarFillFace> faces)
{
    std::vector<int> facets;
    for (const PlanarFillFace face : faces) {
        facets.push_back(2 * face);
        facets.push_back(2 * face + 1);
    }
    std::sort(facets.begin(), facets.end());
    return facets;
}

// Facets of the given faces of a part whose face i has the facets from first_facet[i] up to first_facet[i + 1].
template<typename Face> static std::vector<int> facets_of(std::initializer_list<Face> faces, const int *first_facet)
{
    std::vector<int> facets;
    for (const Face face : faces)
        for (int facet = first_facet[face]; facet < first_facet[face + 1]; ++facet)
            facets.push_back(facet);
    std::sort(facets.begin(), facets.end());
    return facets;
}

// Facets of the given faces of the plate part.
static std::vector<int> facets_of(std::initializer_list<PlanarFillPlateFace> faces)
{
    static const int first_facet[] = {0, 8, 16, 24, 32, 34, 42, 44, 46};
    return facets_of(faces, first_facet);
}

// Facets of the given faces of the ramp part.
static std::vector<int> facets_of(std::initializer_list<PlanarFillRampFace> faces)
{
    static const int first_facet[] = {0, 2, 10, 18, 20, 28, 36, 38};
    return facets_of(faces, first_facet);
}

// Facets with paint on them, whole or in part.
static std::vector<int> painted_facets(const TriangleSelector &selector)
{
    std::vector<int> facets;
    for (const TriangleSelector::TriangleBitStreamMapping &mapping : selector.serialize().triangles_to_split)
        facets.push_back(mapping.triangle_idx);
    std::sort(facets.begin(), facets.end());
    return facets;
}

// Planar fill preview with the cursor in the middle of a facet, as hovering it does.
static void planar_preview(TriangleSelector &selector, const TriangleMesh &mesh, int facet, float plane_offset, bool connected = false)
{
    const stl_triangle_vertex_indices &indices = mesh.its.indices[facet];
    const Vec3f hit = (mesh.its.vertices[indices[0]] + mesh.its.vertices[indices[1]] + mesh.its.vertices[indices[2]]) / 3.f;
    selector.coplanar_select_triangles(hit, facet, Transform3d::Identity(), plane_offset, connected, 0.f, Vec3f::UnitZ());
}

// Planar fill as clicking a facet does. Returns the facets with paint on them.
static std::vector<int> planar_paint(TriangleSelector &selector, int facet, float plane_offset, bool connected = false, const Transform3d &trafo = Transform3d::Identity(),
                                     const TriangleSelector::ClippingPlane &clp = TriangleSelector::ClippingPlane())
{
    selector.coplanar_paint_triangles(facet, trafo, clp, plane_offset, connected, 0.f, Vec3f::UnitZ(), EnforcerBlockerType::ENFORCER);
    return painted_facets(selector);
}

TEST_CASE("Planar fill takes the faces on the clicked plane, connected or not", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    REQUIRE(planar_paint(selector, 2 * Top10, 0.f) == facets_of({Top10, Top10Apart}));
}

TEST_CASE("Planar fill takes parallel faces within the plane offset", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    SECTION("in mm") {
        REQUIRE(planar_paint(selector, 2 * Top10, 1.5f) == facets_of({Top10, Top10Apart, Top11}));
    }

    // Scaled to twice the size, Top11 is 2 mm above Top10.
    Transform3d twice = Transform3d::Identity();
    twice.scale(2.);

    SECTION("in mm of the scaled part, too small") {
        REQUIRE(planar_paint(selector, 2 * Top10, 1.5f, false, twice) == facets_of({Top10, Top10Apart}));
    }

    SECTION("in mm of the scaled part, large enough") {
        REQUIRE(planar_paint(selector, 2 * Top10, 3.f, false, twice) == facets_of({Top10, Top10Apart, Top11}));
    }
}

// Lowered by 6.2, the steps at 10 and 11 are at 3.8f and 4.8f, which are 1.00000024 apart.
TEST_CASE("Planar fill takes a face exactly at the plane offset, whatever the rounding", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps(6.2);
    TriangleSelector   selector(mesh);
    REQUIRE(mesh.its.vertices[mesh.its.indices[2 * Top11][0]].z() - mesh.its.vertices[mesh.its.indices[2 * Top10][0]].z() > 1.f);

    SECTION("at the offset") {
        REQUIRE(planar_paint(selector, 2 * Top10, 1.f) == facets_of({Top10, Top10Apart, Top11}));
    }

    SECTION("not with the offset one step of the slider lower") {
        REQUIRE(planar_paint(selector, 2 * Top10, 0.99f) == facets_of({Top10, Top10Apart}));
    }

    SECTION("with connected faces, the wall up to it too") {
        REQUIRE(planar_paint(selector, 2 * Top10, 1.f, true) == facets_of({Top10, Top11, Wall}));
    }
}

TEST_CASE("Connected planar fill takes parallel faces connected to the clicked one and the faces between them", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    SECTION("not a face on the same plane that is apart") {
        REQUIRE(planar_paint(selector, 2 * Top10, 0.f, true) == facets_of({Top10}));
    }

    SECTION("the wall between two parallel faces, not the slope that leads to none") {
        REQUIRE(planar_paint(selector, 2 * Top10, 1.5f, true) == facets_of({Top10, Top11, Wall}));
    }

    SECTION("not past a face that is out of the plane offset") {
        REQUIRE(planar_paint(selector, 2 * Top10, 0.75f, true) == facets_of({Top10}));
    }

    SECTION("the preview shows the same faces") {
        planar_preview(selector, mesh, 2 * Top10, 1.5f, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
        REQUIRE(painted_facets(selector) == facets_of({Top10, Top11, Wall}));
    }
}

TEST_CASE("Connected planar fill takes the parallel faces it encloses", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_plate();
    TriangleSelector   selector(mesh);

    SECTION("the island inside a groove that is out of the plane offset, not the shelf outside the plate") {
        REQUIRE(planar_paint(selector, 0, 0.f, true) == facets_of({PlateTop, Island}));
    }

    SECTION("the groove too once it is within the plane offset") {
        REQUIRE(planar_paint(selector, 0, 1.5f, true) == facets_of({PlateTop, GrooveWall, GrooveFloor, IslandWall, Island}));
    }

    SECTION("the plate from its island") {
        REQUIRE(planar_paint(selector, facets_of({Island}).front(), 1.5f, true) == facets_of({PlateTop, GrooveWall, GrooveFloor, IslandWall, Island}));
    }

    SECTION("without connected, the shelf as well") {
        REQUIRE(planar_paint(selector, 0, 0.f, false) == facets_of({PlateTop, Island, Shelf}));
    }

    // From the island the plate is neither connected nor enclosed, so the preview made on the plate must not be kept there.
    SECTION("the preview follows the cursor from the plate onto the island") {
        planar_preview(selector, mesh, 0, 0.f, true);
        planar_preview(selector, mesh, facets_of({Island}).front(), 0.f, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
        REQUIRE(painted_facets(selector) == facets_of({Island}));
    }
}

// The segments next to the clicked one are at another angle and touch no other face parallel to it, so they lead nowhere.
TEST_CASE("Connected planar fill stays on the clicked segment of a ramp", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_ramp();
    TriangleSelector   selector(mesh);
    const int          clicked      = facets_of({MiddleSegment}).front();
    const float        plane_offset = 7.f;

    // The whole ramp is within the plane offset of the clicked segment, so it is not the offset that keeps the other segments out.
    const stl_triangle_vertex_indices &corners = mesh.its.indices[clicked];
    const Vec3f &corner = mesh.its.vertices[corners[0]];
    const Vec3f  normal = (mesh.its.vertices[corners[1]] - corner).cross(mesh.its.vertices[corners[2]] - corner).normalized();
    float furthest = 0.f;
    for (const Vec3f &vertex : mesh.its.vertices)
        furthest = std::max(furthest, std::abs(normal.dot(vertex - corner)));
    REQUIRE(furthest < plane_offset);

    SECTION("with its pocket, without the segments next to it and their pocket") {
        REQUIRE(planar_paint(selector, clicked, plane_offset, true) == facets_of({MiddleSegment, MiddlePocketWall, MiddlePocketFloor}));
    }

    SECTION("the preview shows the same faces") {
        planar_preview(selector, mesh, clicked, plane_offset, true);
        selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
        REQUIRE(painted_facets(selector) == facets_of({MiddleSegment, MiddlePocketWall, MiddlePocketFloor}));
    }

    SECTION("without connected, the segment and the floor of its pocket") {
        REQUIRE(planar_paint(selector, clicked, plane_offset, false) == facets_of({MiddleSegment, MiddlePocketFloor}));
    }
}

TEST_CASE("Planar fill on overhangs only takes overhanging faces", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);
    const TriangleSelector::ClippingPlane no_clp;

    SECTION("nothing from a face that is not an overhang") {
        selector.coplanar_paint_triangles(2 * Top10, Transform3d::Identity(), no_clp, 1.5f, true, 45.f, Vec3f::UnitZ(), EnforcerBlockerType::ENFORCER);
        REQUIRE(painted_facets(selector).empty());
    }

    // Upside down the tops are overhangs. The wall is not, so it does not lead to Top11.
    SECTION("each face at another angle is tested") {
        selector.coplanar_paint_triangles(2 * Top10, Transform3d::Identity(), no_clp, 1.5f, true, 45.f, -Vec3f::UnitZ(), EnforcerBlockerType::ENFORCER);
        REQUIRE(painted_facets(selector) == facets_of({Top10}));
    }
}

TEST_CASE("Planar fill paints only what the section view shows", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    // Everything at x > 5 is hidden: half of Top10, and all of Top10Apart.
    const TriangleSelector::ClippingPlane clp({1.f, 0.f, 0.f, 5.f});
    REQUIRE(planar_paint(selector, 2 * Top10 + 1, 0.f, false, Transform3d::Identity(), clp) == facets_of({Top10}));

    // The visible half of Top10 has an area of 50, less what the triangles along the cut leave out.
    const indexed_triangle_set painted = selector.get_facets(EnforcerBlockerType::ENFORCER);
    double area = 0.;
    for (const stl_triangle_vertex_indices &indices : painted.indices) {
        const Vec3f &a = painted.vertices[indices[0]], &b = painted.vertices[indices[1]], &c = painted.vertices[indices[2]];
        REQUIRE(std::max({a.x(), b.x(), c.x()}) <= 5.001f);
        area += 0.5 * double((b - a).cross(c - a).norm());
    }
    REQUIRE(area > 48.);
}

TEST_CASE("Planar fill previews the whole fill again after painting", "[TriangleSelector]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    // The section view hides half of Top10 and all of Top10Apart from painting, but not from the preview.
    const TriangleSelector::ClippingPlane clp({1.f, 0.f, 0.f, 5.f});
    planar_paint(selector, 2 * Top10 + 1, 0.f, false, Transform3d::Identity(), clp);
    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::BLOCKER);
    REQUIRE(painted_facets(selector) == facets_of({Top10, Top10Apart}));
    REQUIRE(selector.num_facets(EnforcerBlockerType::ENFORCER) == 0);
}

// With a plane offset, a previewed facet of another plane gives a different selection than the previewed one.
TEST_CASE("Planar fill preview follows the cursor to a previewed facet of another plane", "[TriangleSelector][Regression]")
{
    const TriangleMesh mesh = planar_fill_steps();
    TriangleSelector   selector(mesh);

    planar_preview(selector, mesh, 2 * Top10, 1.5f); // previews Top10, Top10Apart and Top11
    planar_preview(selector, mesh, 2 * Top11, 1.5f); // Top12 is within the offset of Top11
    selector.seed_fill_apply_on_triangles(EnforcerBlockerType::ENFORCER);
    REQUIRE(painted_facets(selector) == facets_of({Top10, Top10Apart, Top11, Top12}));
}

// Paints a sphere of the given radius at the middle of the top face of a cube of the given size,
// shown at the given scale, and returns how many painted triangles that left.
static size_t painted_triangles(float size, float scale, float radius_world)
{
    const TriangleMesh mesh = make_cube(size, size, size);
    TriangleSelector selector(mesh);
    Transform3d trafo = Transform3d::Identity();
    trafo.scale(double(scale));
    const Vec3f center(0.5f * size, 0.5f * size, size);
    int top_facet = -1;
    for (int i = 0; i < int(mesh.its.indices.size()) && top_facet < 0; ++i) {
        const auto &f = mesh.its.indices[i];
        const Vec3f a = mesh.its.vertices[f[0]], b = mesh.its.vertices[f[1]], c = mesh.its.vertices[f[2]];
        if (a.z() == size && b.z() == size && c.z() == size)
            top_facet = i;
    }
    REQUIRE(top_facet >= 0);
    selector.select_patch(top_facet,
                          std::make_unique<TriangleSelector::Sphere>(center, center + Vec3f(0.f, 0.f, size), radius_world, trafo,
                                                                     TriangleSelector::ClippingPlane()),
                          EnforcerBlockerType::ENFORCER, trafo, true);
    return selector.get_facets(EnforcerBlockerType::ENFORCER).indices.size();
}

TEST_CASE("A brush splits a scaled-down mesh as finely as the same mesh at full size", "[TriangleSelector][Regression]")
{
    // A 1 mm cube, and a 100 mm cube shown at 1%: the same part in the world.
    const size_t full_size   = painted_triangles(1.f, 1.f, 0.25f);
    const size_t scaled_down = painted_triangles(100.f, 0.01f, 0.25f);
    CAPTURE(full_size, scaled_down);
    REQUIRE(full_size > 0);
    CHECK(scaled_down < 2 * full_size);
}
