#include <catch2/matchers/catch_matchers_string.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include "libslic3r/Format/STEP.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/TexturePainting.hpp"
#include <boost/filesystem/operations.hpp>
#include "libslic3r/Exception.hpp"
#include <admesh/stl.h>
#include "libslic3r/Format/bbs_3mf.hpp"
#include <limits>
#include <ios>
#include <cstring>
#include <cstdint>
#include <boost/nowide/fstream.hpp>
#include "test_utils.hpp"
#include <set>
#include "libslic3r/Arrange.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "libslic3r/CustomGCode.hpp"
#include "libslic3r/Config.hpp"
#include <boost/filesystem/path.hpp>
#include <memory>
#include <string>
#include <map>
#include <cstddef>
#include <array>
#include <cmath>
#include "libslic3r/libslic3r.h"
#include <tuple>
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/BuildVolume.hpp"
#include <catch2/catch_message.hpp>
#include <catch2/generators/catch_generators.hpp>
#include "libslic3r/ObjectID.hpp"
#include <catch2/catch_all.hpp>
#include <algorithm>
#include <cstddef>
#include <map>
#include <thread>
#include <utility>
#include <vector>
#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Point.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "libslic3r/MeshRepair.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/ObjectID.hpp"
#include "libslic3r/TriangleSelector.hpp"
#include "libslic3r/Geometry.hpp"

using namespace Slic3r;

// convex_hull_2d does not clip geometry below the bed, so these cases avoid
// sinking transforms.
TEST_CASE("A part's 2D convex hull is its footprint projected onto the bed", "[Model]")
{
    Model model;
    ModelObject* object = model.add_object();
    // Keep the cube's raw coordinates ([0,20] on every axis): the default
    // add_volume re-centers the geometry, which would move the footprint.
    object->add_volume(make_cube(20, 20, 20), ModelVolumeType::MODEL_PART, false);

    SECTION("identity transform yields the 20 mm square") {
        const Polygon hull   = object->convex_hull_2d(Geometry::Transformation{}.get_matrix());
        const BoundingBox bb = hull.bounding_box();
        CHECK(hull.size() == 4);
        CHECK(bb.min.x() == scaled(0.));
        CHECK(bb.min.y() == scaled(0.));
        CHECK(bb.max.x() == scaled(20.));
        CHECK(bb.max.y() == scaled(20.));
    }

    SECTION("scaling and offset move and grow the footprint") {
        Geometry::Transformation t;
        t.set_scaling_factor({2, 2, 2}); // cube now spans [0,40]
        t.set_offset({10, 5, 0});        // then shift +10 in X, +5 in Y

        const Polygon hull   = object->convex_hull_2d(t.get_matrix());
        const BoundingBox bb = hull.bounding_box();
        CHECK(hull.size() == 4);
        CHECK(bb.min.x() == scaled(10.));
        CHECK(bb.min.y() == scaled(5.));
        CHECK(bb.max.x() == scaled(50.));
        CHECK(bb.max.y() == scaled(45.));
    }
}

TEST_CASE("An object's raw mesh keeps the triangles of each part on its own vertices", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(30, 0, 0);
    object->add_volume(std::move(second), ModelVolumeType::MODEL_PART, false);

    // Two separate cubes stay two closed components, one around each cube.
    const std::vector<indexed_triangle_set> parts = its_split(object->raw_indexed_triangle_set());
    REQUIRE(parts.size() == 2);
    std::vector<double> min_x;
    for (const indexed_triangle_set &part : parts) {
        CHECK(part.indices.size() == 12);
        min_x.push_back(bounding_box(part).min.x());
    }
    std::sort(min_x.begin(), min_x.end());
    CHECK_THAT(min_x.front(), Catch::Matchers::WithinAbs(0., 1e-4));
    CHECK_THAT(min_x.back(), Catch::Matchers::WithinAbs(30., 1e-4));
}

TEST_CASE("Model lifecycle preserves material identity and mesh sharing", "[Model][ModelLifecycleSharing]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    object->name = "Lifecycle part";
    object->input_file = "lifecycle.stl";
    ModelVolume *part = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(part != nullptr);
    const ObjectID object_id = object->id();
    const ObjectID volume_id = part->id();

    CHECK(model.add_default_instances());
    REQUIRE(object->instances.size() == 1);
    CHECK(model.add_default_instances());
    CHECK(object->instances.size() == 1);

    ModelMaterial *material = model.add_material("red");
    REQUIRE(material != nullptr);
    material->apply({ { "color", "#ff0000" } });
    part->set_material_id("red");
    CHECK(part->material() == material);
    CHECK(material->attributes.at("color") == "#ff0000");
    CHECK(object->materials_count() == 1);

    ModelVolume *shared = object->add_volume_with_shared_mesh(*part, ModelVolumeType::NEGATIVE_VOLUME);
    REQUIRE(shared != nullptr);
    REQUIRE(object->volumes.size() == 2);
    CHECK(shared->mesh_ptr() == part->mesh_ptr());
    CHECK(shared->is_negative_volume());
    CHECK(object->parts_count() == 1);
    CHECK(object->facets_count() == 12);

    ModelObject *clone = model.add_object(*object);
    REQUIRE(clone != nullptr);
    REQUIRE(clone->volumes.size() == object->volumes.size());
    REQUIRE(clone->volumes.size() == 2);
    REQUIRE(clone->volumes.front() != nullptr);
    CHECK(clone->id() != object_id);
    CHECK(clone->volumes.front()->id() != volume_id);
    CHECK(clone->volumes.front()->mesh_ptr() == part->mesh_ptr());
    CHECK(clone->instances.size() == 1);

    CHECK(model.delete_object(clone));
    CHECK_FALSE(model.delete_object(ObjectID()));
    CHECK(model.delete_object(object_id));
    CHECK(model.objects.empty());
}



namespace model_bounds_contracts {
namespace {

void check_vec3d(const Vec3d &actual, const Vec3d &expected, double epsilon = 1e-5)
{
    CHECK_THAT(actual.x(), Catch::Matchers::WithinAbs(expected.x(), epsilon));
    CHECK_THAT(actual.y(), Catch::Matchers::WithinAbs(expected.y(), epsilon));
    CHECK_THAT(actual.z(), Catch::Matchers::WithinAbs(expected.z(), epsilon));
}


} // namespace
} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model instance transforms have analytic world and local bounds", "[Model][ModelInstanceBounds]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelInstance *instance = object->add_instance(Vec3d(20, 30, -5), Vec3d(2, 1, 1), Vec3d::Zero(), Vec3d::Ones());
    REQUIRE(instance != nullptr);

    const BoundingBoxf3 world_box = object->instance_bounding_box(*instance);
    check_vec3d(world_box.min, Vec3d(20, 30, -5), 1e-5);
    check_vec3d(world_box.max, Vec3d(40, 40, 5), 1e-5);
    const BoundingBoxf3 no_offset_box = object->instance_bounding_box(*instance, true);
    check_vec3d(no_offset_box.min, Vec3d(0, 0, 0), 1e-5);
    check_vec3d(no_offset_box.max, Vec3d(20, 10, 10), 1e-5);
    check_vec3d(object->raw_mesh_bounding_box().min, Vec3d(0, 0, 0), 1e-5);
    check_vec3d(object->raw_mesh_bounding_box().max, Vec3d(10, 10, 10), 1e-5);
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(-5., 1e-6));
    CHECK_THAT(object->max_z(), Catch::Matchers::WithinAbs(5., 1e-6));
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model instance centering and bed placement retain projected dimensions", "[Model][ModelInstancePlacement]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelInstance *instance = object->add_instance(Vec3d(20, 30, -5), Vec3d(2, 1, 1), Vec3d::Zero(), Vec3d::Ones());
    REQUIRE(instance != nullptr);

    CHECK(model.center_instances_around_point(Vec2d(0, 0)));
    CHECK_FALSE(model.center_instances_around_point(Vec2d(0, 0)));
    const Vec3d centered = object->bounding_box_exact().center();
    CHECK_THAT(centered.x(), Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(centered.y(), Catch::Matchers::WithinAbs(0., 1e-5));

    object->translate_instances(Vec3d(0, 0, -10));
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(-15., 1e-6));
    object->ensure_on_bed();
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(0., 1e-6));

    const Polygon instance_hull = instance->convex_hull_2d();
    CHECK(instance_hull.bounding_box().size().x() == scaled(20.));
    CHECK(instance_hull.bounding_box().size().y() == scaled(10.));
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model grid duplication rejects empty and multiple-object models", "[Model][ModelGridRejection]")
{
    Model empty_model;
    CHECK_THROWS(empty_model.duplicate_objects_grid(1, 1, 1.));

    Model two_objects;
    for (int i = 0; i < 2; ++i) {
        ModelObject *object = two_objects.add_object();
        REQUIRE(object != nullptr);
        REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false) != nullptr);
    }
    REQUIRE(two_objects.objects.size() == 2);
    CHECK_THROWS(two_objects.duplicate_objects_grid(1, 1, 1.));
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model grid duplication uses mesh dimensions for spacing", "[Model][ModelGridSpacing]")
{
    const bool has_initial_instance = GENERATE(false, true);
    CAPTURE(has_initial_instance);
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(10, 20, 7), ModelVolumeType::MODEL_PART, false) != nullptr);
    if (has_initial_instance)
        REQUIRE(object->add_instance() != nullptr);

    model.duplicate_objects_grid(2, 2, 5.);
    REQUIRE(object->instances.size() == 4);
    for (const ModelInstance *instance : object->instances)
        REQUIRE(instance != nullptr);
    check_vec3d(model.bounding_box_exact().size(), Vec3d(25, 45, 7), 1e-5);
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model print-volume classification follows instance movement", "[Model][ModelPrintVolumeState]")
{
    Model state_model;
    ModelObject *state_object = state_model.add_object();
    REQUIRE(state_object != nullptr);
    REQUIRE(state_object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelInstance *state_instance = state_object->add_instance();
    REQUIRE(state_instance != nullptr);
    const BuildVolume bed({Vec2d(0, 0), Vec2d(100, 0), Vec2d(100, 100), Vec2d(0, 100)}, 100., {}, {});
    CHECK(state_model.update_print_volume_state(bed) == 1);
    CHECK(state_instance->print_volume_state == ModelInstancePVS_Inside);
    state_instance->set_offset(Vec3d(95, 0, 0));
    state_object->invalidate_bounding_box();
    CHECK(state_model.update_print_volume_state(bed) == 0);
    CHECK(state_instance->print_volume_state == ModelInstancePVS_Partly_Outside);
    state_instance->set_offset(Vec3d(200, 0, 0));
    state_object->invalidate_bounding_box();
    CHECK(state_model.update_print_volume_state(bed) == 0);
    CHECK(state_instance->print_volume_state == ModelInstancePVS_Fully_Outside);
}

} // namespace model_bounds_contracts


namespace model_bounds_contracts {

TEST_CASE("Model object splitting preserves disconnected components and positions", "[Model][ModelObjectSplit]")
{
    Model split_model;
    ModelObject *source = split_model.add_object();
    REQUIRE(source != nullptr);
    source->name = "Disconnected";
    TriangleMesh disconnected = make_cube(10, 10, 10);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(Vec3f(30, 0, 0));
    disconnected.merge(second);
    REQUIRE(source->add_volume(std::move(disconnected), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(source->add_instance() != nullptr);
    ModelObjectPtrs split_objects;
    source->split(&split_objects, false);
    REQUIRE(split_objects.size() == 2);
    for (ModelObject *object : split_objects) {
        REQUIRE(object != nullptr);
        REQUIRE(object->volumes.size() == 1);
        REQUIRE(object->volumes.front() != nullptr);
        CHECK(object->parts_count() == 1);
        CHECK(object->facets_count() == 12);
        REQUIRE(object->instances.size() == 1);
        REQUIRE(object->instances.front() != nullptr);
    }
    std::vector<double> split_min_x;
    for (ModelObject *object : split_objects)
        split_min_x.push_back(object->instance_bounding_box(0).min.x());
    std::sort(split_min_x.begin(), split_min_x.end());
    REQUIRE(split_min_x.size() == 2);
    CHECK_THAT(split_min_x[0], Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(split_min_x[1], Catch::Matchers::WithinAbs(30., 1e-5));
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model volume merge preserves geometry and facet count", "[Model][ModelObjectMerge]")
{
    Model merge_model;
    ModelObject *merged = merge_model.add_object();
    REQUIRE(merged != nullptr);
    REQUIRE(merged->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false) != nullptr);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(Vec3f(30, 0, 0));
    REQUIRE(merged->add_volume(std::move(second), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(merged->add_instance() != nullptr);
    CHECK(merged->parts_count() == 2);
    CHECK(merged->facets_count() == 24);
    merged->merge();
    REQUIRE(merged->volumes.size() == 1);
    REQUIRE(merged->volumes.front() != nullptr);
    CHECK(merged->parts_count() == 1);
    CHECK(merged->facets_count() == 24);
    check_vec3d(merged->raw_mesh_bounding_box().size(), Vec3d(40, 10, 10), 1e-5);
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Model volume types preserve material and extruder semantics", "[Model][ModelVolumeSemantics]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *part = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    ModelVolume *negative = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::NEGATIVE_VOLUME, false);
    REQUIRE(part != nullptr);
    REQUIRE(negative != nullptr);
    object->config.set("extruder", 2);
    part->set_material_id("part-material");
    negative->set_material_id("negative-material");
    part->config.set("extruder", 3);

    CHECK(object->parts_count() == 1);
    CHECK(object->facets_count() == 12);
    CHECK(object->materials_count() == 2);
    CHECK(object->has_solid_mesh());
    CHECK(part->extruder_id() == 3);
    part->config.erase("extruder");
    CHECK(part->extruder_id() == 2);
    CHECK(part->get_extruders() == std::vector<int>{ 2 });
    CHECK(negative->get_extruders().empty());
    ModelVolume *modifier = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::PARAMETER_MODIFIER, false);
    ModelVolume *support = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::SUPPORT_BLOCKER, false);
    REQUIRE(modifier != nullptr);
    REQUIRE(support != nullptr);
    CHECK(support->get_extruders().empty());
    CHECK(modifier->is_modifier());
    CHECK(support->is_support_blocker());
    CHECK_FALSE(part->is_splittable());
    CHECK(ModelVolume::type_from_string(ModelVolume::type_to_string(ModelVolumeType::SUPPORT_ENFORCER)) == ModelVolumeType::SUPPORT_ENFORCER);
}

} // namespace model_bounds_contracts


namespace model_bounds_contracts {

TEST_CASE("Model unit conversion scales meshes and preserves conversion flags", "[Model][ModelUnitConversion]")
{
    Model unit_model;
    ModelObject *inch_object = unit_model.add_object();
    REQUIRE(inch_object != nullptr);
    ModelVolume *inch_volume = inch_object->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false);
    REQUIRE(inch_volume != nullptr);
    CHECK(unit_model.looks_like_imperial_units());
    unit_model.convert_from_imperial_units(true);
    check_vec3d(inch_volume->mesh().bounding_box().size(), Vec3d(25.4, 25.4, 25.4), 1e-4);
    CHECK(inch_volume->source.is_converted_from_inches);
    CHECK_FALSE(inch_volume->source.is_converted_from_meters);

    Model meter_model;
    ModelObject *meter_object = meter_model.add_object();
    REQUIRE(meter_object != nullptr);
    ModelVolume *meter_volume = meter_object->add_volume(make_cube(0.1, 0.1, 0.1), ModelVolumeType::MODEL_PART, false);
    REQUIRE(meter_volume != nullptr);
    CHECK(meter_model.looks_like_saved_in_meters());
    meter_model.convert_from_meters(true);
    check_vec3d(meter_volume->mesh().bounding_box().size(), Vec3d(100., 100., 100.), 1e-4);
    CHECK(meter_volume->source.is_converted_from_meters);
    CHECK_FALSE(meter_volume->source.is_converted_from_inches);
}

} // namespace model_bounds_contracts


namespace model_bounds_contracts {

TEST_CASE("Model cleanup removes only zero-volume objects", "[Model][ModelZeroVolumeCleanup]")
{
    Model model;
    ModelObject *empty = model.add_object();
    REQUIRE(empty != nullptr);
    TriangleMesh empty_mesh;
    REQUIRE(empty_mesh.volume() == 0.f);
    REQUIRE(empty->add_volume(std::move(empty_mesh), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelObject *solid = model.add_object();
    REQUIRE(solid != nullptr);
    REQUIRE(solid->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false) != nullptr);
    CHECK(model.removed_objects_with_zero_volume() == 1);
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    CHECK(model.objects.front()->facets_count() == 12);
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {
namespace {

void check_box(const BoundingBoxf3 &box, const Vec3d &min, const Vec3d &max, double epsilon = 1e-5)
{
    check_vec3d(box.min, min, epsilon);
    check_vec3d(box.max, max, epsilon);
}

} // namespace
} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("ModelObject mirror reflects each axis and restores cached bounds", "[Model][ModelMirror]")
{
    const auto [axis, reflected_min, reflected_max] = GENERATE(table<Axis, Vec3d, Vec3d>({
        { X, Vec3d(-4., 0., 0.), Vec3d(0., 6., 8.) },
        { Y, Vec3d(0., -6., 0.), Vec3d(4., 0., 8.) },
        { Z, Vec3d(0., 0., -8.), Vec3d(4., 6., 0.) },
    }));

    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(4.f, 6.f, 8.f), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(object->add_volume(make_cube(2.f, 3.f, 5.f), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(object->volumes.size() == 2);
    REQUIRE(object->add_instance() != nullptr);

    const BoundingBoxf3 before_approx = object->bounding_box_approx();
    const BoundingBoxf3 before_exact = object->bounding_box_exact();
    check_box(before_approx, Vec3d::Zero(), Vec3d(4., 6., 8.));
    check_box(before_exact, Vec3d::Zero(), Vec3d(4., 6., 8.));

    object->mirror(axis);

    check_box(object->bounding_box_approx(), reflected_min, reflected_max);
    check_box(object->bounding_box_exact(), reflected_min, reflected_max);
    for (const ModelVolume *volume : object->volumes) {
        REQUIRE(volume != nullptr);
        CHECK(volume->is_left_handed());
    }

    object->mirror(axis);

    check_box(object->bounding_box_approx(), Vec3d::Zero(), Vec3d(4., 6., 8.));
    check_box(object->bounding_box_exact(), Vec3d::Zero(), Vec3d(4., 6., 8.));
    for (const ModelVolume *volume : object->volumes) {
        REQUIRE(volume != nullptr);
        CHECK_FALSE(volume->is_left_handed());
    }
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {
namespace {

std::array<Vec3d, 8> centered_box_corners(const BoundingBoxf3 &bbox)
{
    const Vec3d lo = bbox.min.cast<double>();
    const Vec3d hi = bbox.max.cast<double>();
    return {
        Vec3d(lo.x(), lo.y(), lo.z()), Vec3d(lo.x(), lo.y(), hi.z()),
        Vec3d(lo.x(), hi.y(), lo.z()), Vec3d(lo.x(), hi.y(), hi.z()),
        Vec3d(hi.x(), lo.y(), lo.z()), Vec3d(hi.x(), lo.y(), hi.z()),
        Vec3d(hi.x(), hi.y(), lo.z()), Vec3d(hi.x(), hi.y(), hi.z())
    };
}

double max_corner_error(const Transform3d &chain, const BoundingBoxf3 &bbox)
{
    REQUIRE(chain.matrix().allFinite());
    double max_error = 0.;
    for (const Vec3d &corner : centered_box_corners(bbox)) {
        const double error = (chain * corner - corner).norm();
        REQUIRE(std::isfinite(error));
        max_error = std::max(max_error, error);
    }
    return max_error;
}

Vec3d transformed_box_size(const Transform3d &transform, const BoundingBoxf3 &bbox)
{
    REQUIRE(transform.matrix().allFinite());
    const auto corners = centered_box_corners(bbox);
    Vec3d minimum = transform * corners.front();
    REQUIRE(minimum.allFinite());
    Vec3d maximum = minimum;
    for (std::size_t i = 1; i < corners.size(); ++i) {
        const Vec3d point = transform * corners[i];
        REQUIRE(point.allFinite());
        minimum = minimum.cwiseMin(point);
        maximum = maximum.cwiseMax(point);
    }
    return maximum - minimum;
}

} // namespace
} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Volume-to-bed transform inverts uniform scale and rotation while ignoring translation", "[Model][Geometry][VolumeBedTransformation][VolumeBedUniform]")
{
    const BoundingBoxf3 bbox(Vec3d(-2., -3., -4.), Vec3d(2., 3., 4.));
    Geometry::Transformation instance;
    instance.set_scaling_factor(Vec3d(2., 2., 2.));
    instance.set_rotation(Z, Geometry::deg2rad(17.));
    instance.set_offset(Vec3d(37., -11., 5.));

    const Geometry::Transformation volume = Geometry::Transformation::volume_to_bed_transformation(instance, bbox);

    CHECK(volume.get_offset().isApprox(Vec3d::Zero(), 1e-12));
    CHECK_THAT(max_corner_error(instance.get_matrix_no_offset() * volume.get_matrix(), bbox),
               Catch::Matchers::WithinAbs(0., 1e-9));
    CHECK_THAT(volume.get_scaling_factor(X), Catch::Matchers::WithinAbs(0.5, 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Y), Catch::Matchers::WithinAbs(0.5, 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Z), Catch::Matchers::WithinAbs(0.5, 1e-12));
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Volume-to-bed transform cancels quarter-turn anisotropic mirror", "[Model][Geometry][VolumeBedTransformation][VolumeBedQuarterTurn]")
{
    const BoundingBoxf3 bbox(Vec3d(-2., -3., -4.), Vec3d(2., 3., 4.));
    Geometry::Transformation instance;
    instance.set_scaling_factor(Vec3d(2., 3., 4.));
    instance.set_rotation(Z, 0.5 * double(PI));
    instance.set_mirror(X, -1.);
    instance.set_offset(Vec3d(-17., 23., 9.));

    const Geometry::Transformation volume = Geometry::Transformation::volume_to_bed_transformation(instance, bbox);

    CHECK(volume.get_offset().isApprox(Vec3d::Zero(), 1e-12));
    CHECK_THAT(max_corner_error(instance.get_matrix_no_offset() * volume.get_matrix(), bbox),
               Catch::Matchers::WithinAbs(0., 1e-9));
    CHECK_THAT(volume.get_scaling_factor(X), Catch::Matchers::WithinAbs(1. / 3., 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Y), Catch::Matchers::WithinAbs(1. / 2., 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Z), Catch::Matchers::WithinAbs(1. / 4., 1e-12));
    // Rotation/reflection factors are not unique; the physical inverse and its
    // handedness are invariant under an equivalent matrix decomposition.
    const Transform3d expected = instance.get_matrix_no_offset().inverse();
    CHECK(volume.get_matrix().isApprox(expected, 1e-12));
    CHECK(volume.is_left_handed());
}

} // namespace model_bounds_contracts

namespace model_bounds_contracts {

TEST_CASE("Volume-to-bed transform keeps general rotation out of the volume", "[Model][Geometry][VolumeBedTransformation][VolumeBedGeneralRotation]")
{
    const BoundingBoxf3 bbox(Vec3d(-2., -3., -4.), Vec3d(2., 3., 4.));
    Geometry::Transformation instance;
    instance.set_scaling_factor(Vec3d(2., 3., 4.));
    instance.set_rotation(Z, Geometry::deg2rad(23.));
    instance.set_mirror(X, -1.);
    instance.set_offset(Vec3d(8., -19., 12.));

    const Geometry::Transformation volume = Geometry::Transformation::volume_to_bed_transformation(instance, bbox);

    CHECK(volume.get_offset().isApprox(Vec3d::Zero(), 1e-12));
    CHECK_THAT(volume.get_rotation().norm(), Catch::Matchers::WithinAbs(0., 1e-12));
    CHECK(volume.get_mirror().isApprox(Vec3d::Ones(), 1e-12));
    CHECK_THAT(volume.get_scaling_factor(X), Catch::Matchers::WithinAbs(0.5, 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Y), Catch::Matchers::WithinAbs(1. / 3., 1e-12));
    CHECK_THAT(volume.get_scaling_factor(Z), Catch::Matchers::WithinAbs(0.25, 1e-12));

    const Vec3d bed_size = transformed_box_size(volume.get_matrix(), bbox);
    CHECK_THAT(bed_size.x(), Catch::Matchers::WithinAbs(2., 1e-12));
    CHECK_THAT(bed_size.y(), Catch::Matchers::WithinAbs(2., 1e-12));
    CHECK_THAT(bed_size.z(), Catch::Matchers::WithinAbs(2., 1e-12));
}

} // namespace model_bounds_contracts

namespace model_extended_contracts {
namespace {

ModelObject *cube_object(Model &model, double size = 10., bool add_instance = true)
{
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(float(size), float(size), float(size)), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    if (add_instance) {
        REQUIRE(object->add_instance() != nullptr);
        REQUIRE(object->instances.size() == 1);
        REQUIRE(object->instances.front() != nullptr);
    }
    return object;
}

} // namespace
} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model copy and clone retain topology while clone IDs are independent", "[Model][ModelCopyClone]")
{
    Model original;
    ModelObject *object = cube_object(original);
    object->name = "copy-source";
    object->volumes.front()->name = "body";
    object->volumes.front()->set_material_id("blue");
    ModelMaterial *material = original.get_material("blue");
    REQUIRE(material != nullptr);
    material->apply({ { "color", "#0000ff" } });

    const ObjectID model_id = original.id();
    const ObjectID object_id = object->id();
    const ObjectID volume_id = object->volumes.front()->id();
    Model copied(original);
    REQUIRE(copied.id() == model_id);
    REQUIRE(copied.objects.size() == 1);
    REQUIRE(copied.objects.front() != nullptr);
    REQUIRE(copied.objects.front()->volumes.size() == 1);
    REQUIRE(copied.objects.front()->volumes.front() != nullptr);
    CHECK(copied.objects.front()->id() == object_id);
    CHECK(copied.objects.front()->volumes.front()->id() == volume_id);
    CHECK(copied.objects.front() != object);
    CHECK(copied.objects.front()->volumes.front()->mesh_ptr() == object->volumes.front()->mesh_ptr());
    const ModelMaterial *copied_material = copied.objects.front()->volumes.front()->material();
    REQUIRE(copied_material != nullptr);
    REQUIRE(copied_material->attributes.count("color") == 1);
    CHECK(copied_material->attributes.at("color") == "#0000ff");

    Model cloned = original.make_clone(original);
    REQUIRE(cloned.objects.size() == 1);
    REQUIRE(cloned.objects.front() != nullptr);
    REQUIRE(cloned.objects.front()->volumes.size() == 1);
    REQUIRE(cloned.objects.front()->volumes.front() != nullptr);
    CHECK(cloned.id() != model_id);
    CHECK(cloned.objects.front()->id() != object_id);
    CHECK(cloned.objects.front()->volumes.front()->id() != volume_id);
    CHECK(cloned.objects.front()->get_model() == &cloned);
    CHECK(cloned.objects.front()->volumes.front()->get_object() == cloned.objects.front());
    CHECK(model_object_list_equal(original, copied));
    CHECK_FALSE(model_object_list_equal(original, cloned));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model copy and move assignment preserve parent links and ownership", "[Model][ModelAssignmentOwnership]")
{
    Model source;
    ModelObject *object = cube_object(source);
    object->name = "source";
    ModelMaterial *material = source.add_material("PLA");
    REQUIRE(material != nullptr);
    material->attributes["type"] = "PLA";
    object->volumes.front()->set_material_id("PLA");
    const ObjectID model_id = source.id();

    Model copied;
    copied = source;
    REQUIRE(copied.id() == model_id);
    REQUIRE(copied.objects.size() == 1);
    REQUIRE(copied.objects.front() != nullptr);
    REQUIRE(copied.objects.front()->volumes.size() == 1);
    REQUIRE(copied.objects.front()->volumes.front() != nullptr);
    CHECK(copied.objects.front()->get_model() == &copied);
    CHECK(copied.objects.front()->volumes.front()->get_object() == copied.objects.front());
    const ModelMaterial *copied_material = copied.get_material("PLA");
    REQUIRE(copied_material != nullptr);
    CHECK(copied_material->get_model() == &copied);

    Model moved;
    moved = std::move(copied);
    CHECK(moved.id() == model_id);
    REQUIRE(moved.objects.size() == 1);
    REQUIRE(moved.objects.front() != nullptr);
    CHECK(moved.objects.front()->get_model() == &moved);
    CHECK(copied.objects.empty());
    CHECK(copied.materials.empty());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model and object meshes aggregate transformed instances exactly", "[Model][ModelAggregateMeshes]")
{
    Model model;
    ModelObject *object = cube_object(model);
    object->instances.front()->set_offset(Vec3d(5, 7, 2));
    ModelInstance *second = object->add_instance();
    REQUIRE(second != nullptr);
    REQUIRE(object->instances.size() == 2);
    second->set_offset(Vec3d(25, 7, 2));
    second->set_scaling_factor(Vec3d(2, 1, 1));

    const BoundingBoxf3 object_mesh_box = object->mesh().bounding_box();
    const BoundingBoxf3 model_mesh_box = model.mesh().bounding_box();
    model_bounds_contracts::check_box(object_mesh_box, Vec3d(5, 7, 2), Vec3d(45, 17, 12));
    model_bounds_contracts::check_box(model_mesh_box, Vec3d(5, 7, 2), Vec3d(45, 17, 12));
    model_bounds_contracts::check_box(object->instance_convex_hull_bounding_box(size_t(0)), Vec3d(5, 7, 2), Vec3d(15, 17, 12));
    model_bounds_contracts::check_box(object->instance_convex_hull_bounding_box(second), Vec3d(25, 7, 2), Vec3d(45, 17, 12));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model instance transform helpers separate translation from vector geometry", "[Model][ModelInstanceHelpers]")
{
    Model model;
    ModelObject *object = cube_object(model);
    ModelInstance *instance = object->instances.front();
    instance->set_offset(Vec3d(11, 13, 17));
    instance->set_scaling_factor(Vec3d(2, 3, 4));
    instance->set_rotation(Z, 0.5);

    const Vec3d transformed = instance->transform_vector(Vec3d(1, 0, 0));
    const Vec3d without_offset = instance->transform_vector(Vec3d(1, 0, 0), true);
    model_bounds_contracts::check_vec3d(without_offset, Vec3d(2. * std::cos(0.5), 2. * std::sin(0.5), 0.));
    model_bounds_contracts::check_vec3d(transformed, Vec3d(11. + 2. * std::cos(0.5), 13. + 2. * std::sin(0.5), 17.));
    model_bounds_contracts::check_vec3d(transformed - without_offset, Vec3d(11, 13, 17));

    BoundingBoxf3 source_box;
    source_box.merge(Vec3d::Zero());
    source_box.merge(Vec3d::Ones());
    model_bounds_contracts::check_box(instance->transform_bounding_box(source_box),
              Vec3d(11. - 3. * std::sin(0.5), 13., 17.),
              Vec3d(11. + 2. * std::cos(0.5), 13. + 2. * std::sin(0.5) + 3. * std::cos(0.5), 21.));

    Polygon polygon({ Point(0, 0), Point(scaled(1.), 0), Point(scaled(1.), scaled(1.)), Point(0, scaled(1.)) });
    instance->transform_polygon(&polygon);
    const double rotated_unit_extent = std::abs(std::cos(0.5)) + std::abs(std::sin(0.5));
    CHECK_THAT(double(polygon.bounding_box().size().x()), Catch::Matchers::WithinAbs(scaled(2. * rotated_unit_extent), 3.));
    CHECK_THAT(double(polygon.bounding_box().size().y()), Catch::Matchers::WithinAbs(scaled(3. * rotated_unit_extent), 3.));
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Scaling to fit respects the limiting X target", "[Model][ModelFitScaling]")
{
    Model model;
    ModelObject *object = cube_object(model);
    object->instances.front()->set_offset(Vec3d(10, 20, 30));
    const Vec3d before = object->bounding_box_exact().size().cast<double>();
    object->scale_to_fit(Vec3d(15, 30, 40));
    const Vec3d after = object->bounding_box_exact().size().cast<double>();

    const double factor = 15. / before.x();
    model_bounds_contracts::check_vec3d(after, before * factor);
    CHECK_THAT(after.x(), Catch::Matchers::WithinAbs(15., 1e-5));
    CHECK(after.y() < 30.);
    CHECK(after.z() < 40.);
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Volume transformations update mesh bounds and handedness", "[Model][ModelVolumeTransforms]")
{
    Model model;
    ModelObject *object = cube_object(model, 4., false);
    ModelVolume *volume = object->volumes.front();
    volume->center_geometry_after_creation();
    model_bounds_contracts::check_box(volume->mesh().bounding_box(), Vec3d(-2, -2, -2), Vec3d(2, 2, 2));
    CHECK_THAT(volume->source.mesh_offset.x(), Catch::Matchers::WithinAbs(2., 1e-5));

    volume->translate(Vec3d(3, 4, 5));
    volume->scale(Vec3d(2, 3, 4));
    model_bounds_contracts::check_vec3d(volume->get_offset(), Vec3d(5, 6, 7));
    model_bounds_contracts::check_vec3d(volume->get_scaling_factor(), Vec3d(2, 3, 4));
    CHECK_FALSE(volume->is_left_handed());
    volume->mirror(X);
    CHECK(volume->is_left_handed());
    volume->rotate(0.5, Z);
    CHECK_THAT(volume->get_rotation(Z), Catch::Matchers::WithinAbs(0.5, 1e-5));
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    CHECK(volume->get_convex_hull().facets_count() > 0);
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Model volume split preserves each disconnected solid and its assignment", "[Model][ModelVolumeSplit]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    TriangleMesh disconnected = make_cube(10, 10, 10);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(Vec3f(30, 0, 0));
    disconnected.merge(second);
    ModelVolume *volume = object->add_volume(std::move(disconnected), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);
    volume->name = "multi";
    volume->config.set("extruder", 2);
    REQUIRE(object->add_instance() != nullptr);
    REQUIRE(volume->is_splittable());

    const size_t created = volume->split(4, false);
    REQUIRE(created == 2);
    REQUIRE(object->volumes.size() == 2);
    std::vector<double> min_x;
    for (const ModelVolume *part : object->volumes) {
        REQUIRE(part != nullptr);
        REQUIRE(part->is_model_part());
        CHECK(part->mesh().facets_count() == 12);
        CHECK(part->get_extruders() == std::vector<int>{ 2 });
        REQUIRE(part->get_convex_hull_shared_ptr() != nullptr);
        CHECK(part->get_convex_hull().facets_count() > 0);
        min_x.push_back(part->mesh().transformed_bounding_box(part->get_matrix()).min.x());
    }
    std::sort(min_x.begin(), min_x.end());
    CHECK_THAT(min_x[0], Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(min_x[1], Catch::Matchers::WithinAbs(30., 1e-5));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Merging selected volumes retains unselected volume geometry", "[Model][ModelSelectedMerge]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *left = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(left != nullptr);
    left->set_offset(Vec3d(0, 0, 0));
    ModelVolume *right = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(right != nullptr);
    right->set_offset(Vec3d(20, 0, 0));
    ModelVolume *modifier = object->add_volume(make_cube(5, 5, 5), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(modifier != nullptr);
    modifier->set_offset(Vec3d(40, 0, 0));
    REQUIRE(object->add_instance() != nullptr);

    std::vector<int> selected{ 0, 1 };
    // merge_volumes returns detached objects; Model provides their owning cleanup.
    Model merged_model;
    merged_model.objects = object->merge_volumes(selected);
    const ModelObjectPtrs &result = merged_model.objects;
    REQUIRE(result.size() == 1);
    REQUIRE(result.front() != nullptr);
    REQUIRE(result.front()->volumes.size() == 2);
    REQUIRE(result.front()->volumes.front() != nullptr);
    REQUIRE(result.front()->volumes.back() != nullptr);
    CHECK(result.front()->volumes.front()->is_model_part());
    CHECK(result.front()->volumes.back()->is_modifier());
    model_bounds_contracts::check_box(result.front()->volumes.front()->mesh().transformed_bounding_box(result.front()->volumes.front()->get_matrix()),
              Vec3d(0, 0, 0), Vec3d(30, 10, 10));
    model_bounds_contracts::check_box(result.front()->volumes.back()->mesh().transformed_bounding_box(result.front()->volumes.back()->get_matrix()),
              Vec3d(40, 0, 0), Vec3d(45, 5, 5));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Multipart conversion preserves world geometry and material volume count", "[Model][ModelMultipartConversion]")
{
    Model model;
    ModelObject *first = cube_object(model, 10.);
    first->name = "first";
    first->input_file = (boost::filesystem::path("model-input") / "first.stl").make_preferred().string();
    first->instances.front()->set_offset(Vec3d(3, 4, 0));
    ModelObject *second = cube_object(model, 5.);
    second->name = "second";
    second->input_file = (boost::filesystem::path("model-input") / "second.stl").make_preferred().string();
    second->instances.front()->set_offset(Vec3d(30, 4, 5));
    const BoundingBoxf3 before = model.mesh().bounding_box();
    REQUIRE(model.looks_like_multipart_object());

    model.convert_multipart_object(2);
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 2);
    REQUIRE(model.objects.front()->volumes[0] != nullptr);
    REQUIRE(model.objects.front()->volumes[1] != nullptr);
    CHECK(model.objects.front()->instances.empty());
    model_bounds_contracts::check_box(model.objects.front()->full_raw_mesh_bounding_box(), before.min.cast<double>(), before.max.cast<double>());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Multipart detection distinguishes equal and different minimum Z", "[Model][ModelMultipartDetection]")
{
    Model model;
    cube_object(model, 10.);
    ModelObject *second = cube_object(model, 5.);
    second->instances.front()->set_offset(Vec3d(30, 0, 0));
    CHECK_FALSE(model.looks_like_multipart_object());
    second->instances.front()->set_offset(Vec3d(30, 0, 2));
    second->invalidate_bounding_box();
    CHECK(model.looks_like_multipart_object());
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Baking rotated instances preserves world bounds and removes unsupported transforms", "[Model][ModelBakeRotation]")
{
    Model model;
    ModelObject *object = cube_object(model);
    ModelInstance *first = object->instances.front();
    first->set_offset(Vec3d(10, 20, 0));
    first->set_rotation(Z, 0.37);
    first->set_scaling_factor(Vec3d(2, 1, 1));
    ModelInstance *second = object->add_instance(*first);
    REQUIRE(second != nullptr);
    REQUIRE(object->instances.size() == 2);
    second->set_offset(Vec3d(40, 20, 0));
    object->volumes.front()->source.input_file = "bake-source.stl";
    const BoundingBoxf3 before = object->mesh().bounding_box();

    object->bake_xy_rotation_into_meshes(0);
    REQUIRE(object->instances.size() == 2);
    REQUIRE(object->instances[0] != nullptr);
    REQUIRE(object->instances[1] != nullptr);
    first = object->instances[0];
    second = object->instances[1];
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    const BoundingBoxf3 after = object->mesh().bounding_box();
    model_bounds_contracts::check_box(after, before.min.cast<double>(), before.max.cast<double>(), 1e-4);
    CHECK_THAT(first->get_rotation(Z), Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(second->get_rotation(Z), Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK(first->get_scaling_factor().x() > 0.);
    CHECK(first->get_mirror().isApprox(Vec3d::Ones(), 1e-6));
    CHECK(object->volumes.front()->source.input_file.empty());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model predicates distinguish ordinary, multipart, and advanced features", "[Model][ModelPredicates]")
{
    Model ordinary;
    ModelObject *ordinary_object = cube_object(ordinary);
    CHECK_FALSE(model_has_multi_part_objects(ordinary));
    CHECK_FALSE(model_has_advanced_features(ordinary));

    Model multipart;
    ModelObject *multipart_object = cube_object(multipart);
    REQUIRE(multipart_object->add_volume(make_cube(2, 2, 2), ModelVolumeType::PARAMETER_MODIFIER, false) != nullptr);
    REQUIRE(multipart_object->add_instance() != nullptr);
    CHECK(model_has_multi_part_objects(multipart));
    CHECK(model_has_advanced_features(multipart));

    Model configured;
    ModelObject *configured_object = cube_object(configured);
    configured_object->config.set("extruder", 1);
    CHECK_FALSE(model_has_advanced_features(configured));
    configured_object->config.set_key_value("custom_model_setting", new ConfigOptionInt(3));
    CHECK(model_has_advanced_features(configured));
    CHECK(ordinary_object->has_solid_mesh());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Model volume change predicates ignore filtered modifiers and detect transforms", "[Model][ModelChangePredicates]")
{
    Model source;
    ModelObject *source_object = cube_object(source);
    REQUIRE(source_object->add_volume(make_cube(2, 2, 2), ModelVolumeType::PARAMETER_MODIFIER, false) != nullptr);
    Model changed(source);
    REQUIRE(changed.objects.size() == 1);
    REQUIRE(changed.objects.front() != nullptr);
    REQUIRE(changed.objects.front()->volumes.size() == 2);
    REQUIRE(changed.objects.front()->volumes[0] != nullptr);
    REQUIRE(changed.objects.front()->volumes[1] != nullptr);
    REQUIRE(model_object_list_equal(source, changed));
    CHECK_FALSE(model_volume_list_changed(*source_object, *changed.objects.front(), ModelVolumeType::MODEL_PART));
    CHECK_FALSE(model_volume_list_changed(*source_object, *changed.objects.front(), { ModelVolumeType::MODEL_PART }));

    changed.objects.front()->volumes.front()->set_offset(Vec3d(2, 0, 0));
    CHECK(model_volume_list_changed(*source_object, *changed.objects.front(), ModelVolumeType::MODEL_PART));
    CHECK_FALSE(model_volume_list_changed(*source_object, *changed.objects.front(), ModelVolumeType::PARAMETER_MODIFIER));
    changed.objects.front()->volumes.front()->set_offset(Vec3d::Zero());
    changed.objects.front()->delete_volume(1);
    CHECK(model_volume_list_changed(*source_object, *changed.objects.front(), ModelVolumeType::PARAMETER_MODIFIER));
    CHECK(model_object_list_extended(source, changed) == false);
    changed.add_object();
    CHECK(model_object_list_extended(source, changed));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Filament slot remapping updates object and volume assignments together", "[Model][ModelSlotRemapping]")
{
    Model model;
    ModelObject *object = cube_object(model);
    object->config.set("extruder", 2);
    object->volumes.front()->config.set("extruder", 3);
    remap_model_filament_slots(model, { { 1, 0 }, { 2, 1 } });
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
    CHECK(object->config.extruder() == 1);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->volumes.front()->config.option("extruder")) != nullptr);
    CHECK(object->volumes.front()->config.extruder() == 2);

    remap_model_filament_slots(model, {});
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
    CHECK(object->config.extruder() == 1);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->volumes.front()->config.option("extruder")) != nullptr);
    CHECK(object->volumes.front()->config.extruder() == 2);
    object->volumes.front()->update_extruder_count(1);
    CHECK_FALSE(object->volumes.front()->config.has("extruder"));
    CHECK(object->volumes.front()->extruder_id() == 1);
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Filament deletion preserves mixed assignments and removes stale explicit assignments", "[Model][ModelFilamentDeletion]")
{
    Model model;
    ModelObject *object = cube_object(model, 2.);
    ModelVolume *volume = object->volumes.front();
    volume->config.set("extruder", 6);
    volume->update_extruder_count_when_delete_filament(4, 1, 4, {0, 0, 0, 0, 0, 0});
    CHECK_FALSE(volume->config.has("extruder"));
    volume->config.set("extruder", 6);
    volume->update_extruder_count_when_delete_filament(4, 1, 4, {0, 0, 0, 0, 0, 1});
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(volume->config.option("extruder")) != nullptr);
    CHECK(volume->config.extruder() == 6);
    volume->config.set("extruder", 2);
    volume->update_extruder_count(1);
    CHECK_FALSE(volume->config.has("extruder"));
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Adjusting minimum Z preserves instance spacing while moving a sinking object", "[Model][ModelAdjustMinimumZ]")
{
    Model model;
    ModelObject *object = cube_object(model);
    object->instances.front()->set_offset(Vec3d(2, 3, -6));
    ModelInstance *fixed = object->add_instance();
    REQUIRE(fixed != nullptr);
    REQUIRE(object->instances.size() == 2);
    fixed->set_offset(Vec3d(40, 3, 2));
    const double fixed_z = fixed->get_offset(Z);
    model.adjust_min_z();
    CHECK_THAT(object->instances.front()->get_offset(Z), Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(fixed->get_offset(Z), Catch::Matchers::WithinAbs(fixed_z + 6., 1e-6));
    CHECK_THAT(model.bounding_box_exact().min.z(), Catch::Matchers::WithinAbs(0., 1e-6));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Instance Z queries follow scaling and translation of printable volumes", "[Model][ModelInstanceZ]")
{
    Model model;
    ModelObject *object = cube_object(model, 10.);
    ModelInstance *instance = object->instances.front();
    instance->set_scaling_factor(Vec3d(1, 1, 2));
    instance->set_offset(Vec3d(0, 0, 3));
    CHECK_THAT(object->get_instance_min_z(0), Catch::Matchers::WithinAbs(3., 1e-5));
    CHECK_THAT(object->get_instance_max_z(0), Catch::Matchers::WithinAbs(23., 1e-5));
}

} // namespace model_extended_contracts

TEST_CASE("Volume type names round-trip every persisted model category", "[Model][ModelPersistedTypes]")
{
    const std::vector<std::pair<ModelVolumeType, std::string>> types{
        {ModelVolumeType::MODEL_PART, "normal_part"},
        {ModelVolumeType::NEGATIVE_VOLUME, "negative_part"},
        {ModelVolumeType::PARAMETER_MODIFIER, "modifier_part"},
        {ModelVolumeType::SUPPORT_ENFORCER, "support_enforcer"},
        {ModelVolumeType::SUPPORT_BLOCKER, "support_blocker"},
        {ModelVolumeType::PRECISE_SEAM_CENTER, "precise_seam_center"},
        {ModelVolumeType::PRECISE_SEAM_LEFT, "precise_seam_left"},
        {ModelVolumeType::PRECISE_SEAM_RIGHT, "precise_seam_right"},
        {ModelVolumeType::PRECISE_SEAM_ENFORCED, "precise_seam_enforced"},
        {ModelVolumeType::PRECISE_SEAM_BLOCKED, "precise_seam_blocked"},
        {ModelVolumeType::PRECISE_SEAM_NEUTRAL, "precise_seam_neutral"},
    };
    for (const auto &[type, name] : types) {
        CHECK(ModelVolume::type_to_string(type) == name);
        CHECK(ModelVolume::type_from_string(name) == type);
    }
    CHECK(ModelVolume::type_from_string("unrecognized") == ModelVolumeType::MODEL_PART);
}

namespace model_extended_contracts {

TEST_CASE("Volume sorting orders precise seam strength and semantic volume types", "[Model][ModelVolumeSorting]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::SUPPORT_ENFORCER, false) != nullptr);
    REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::PRECISE_SEAM_NEUTRAL, false) != nullptr);
    REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::PRECISE_SEAM_CENTER, false) != nullptr);
    REQUIRE(object->add_volume(make_cube(1, 1, 1), ModelVolumeType::PARAMETER_MODIFIER, false) != nullptr);
    object->sort_volumes(true);
    REQUIRE(object->volumes.size() == 5);
    for (const ModelVolume *volume : object->volumes)
        REQUIRE(volume != nullptr);
    CHECK(object->volumes[0]->is_model_part());
    CHECK(object->volumes[1]->is_modifier());
    CHECK(object->volumes[2]->is_support_enforcer());
    CHECK(object->volumes[3]->is_precise_seam_strong());
    CHECK(object->volumes[4]->is_precise_seam_weak());
    object->sort_volumes(false);
    REQUIRE(object->volumes.size() == 5);
    REQUIRE(object->volumes.front() != nullptr);
    CHECK(object->volumes.front()->is_model_part());
}

} // namespace model_extended_contracts

TEST_CASE("Named object overload records source metadata and export filename", "[Model][ModelSourceExportMetadata]")
{
    Model model;
    const boost::filesystem::path directory("model-input");
    const std::string source_path = (directory / "source.stl").make_preferred().string();
    const std::string export_path = (directory / "part").make_preferred().string();
    ModelObject *object = model.add_object("part", source_path.c_str(), make_cube(4, 4, 4));
    REQUIRE(object != nullptr);
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    CHECK(object->name == "part");
    CHECK(object->input_file == source_path);
    CHECK(object->volumes.front()->source.input_file == source_path);
    CHECK(object->volumes.front()->source.object_idx == 0);
    CHECK(object->volumes.front()->source.volume_idx == 0);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
    CHECK(object->config.extruder() == 1);
    CHECK(object->get_export_filename() == export_path);
    CHECK(model.propose_export_file_name_and_path().empty());
    REQUIRE(object->add_instance() != nullptr);
    CHECK(model.propose_export_file_name_and_path() == export_path);
    CHECK(model.propose_export_file_name_and_path("3mf") == (directory / "part.3mf").make_preferred().string());
}

TEST_CASE("Object export statistics use printable volume determinants and names", "[Model][ModelExportStatistics]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    const boost::filesystem::path directory("model-input");
    object->name = "named";
    object->input_file = (directory / "source.stl").make_preferred().string();
    ModelVolume *part = object->add_volume(make_cube(2, 2, 2), ModelVolumeType::MODEL_PART, false);
    ModelVolume *modifier = object->add_volume(make_cube(4, 4, 4), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(part != nullptr);
    REQUIRE(modifier != nullptr);
    modifier->set_offset(Vec3d(100, 0, 0));
    REQUIRE(object->add_instance() != nullptr);
    CHECK(object->get_export_filename() == (directory / "named").make_preferred().string());
    CHECK_THAT(object->get_object_stl_stats().volume, Catch::Matchers::WithinAbs(8., 1e-4));
    part->set_scaling_factor(Vec3d(2, 3, 4));
    CHECK_THAT(object->get_object_stl_stats().volume, Catch::Matchers::WithinAbs(192., 1e-3));
    CHECK(object->get_object_stl_stats().number_of_parts == 1);
    CHECK(object->has_solid_mesh());
    CHECK(object->facets_count() == 12);
}


namespace model_extended_contracts {

TEST_CASE("Backup IDs remain stable and advance independently of object IDs", "[Model][ModelBackupIds]")
{
    Model model;
    ModelObject *first = cube_object(model);
    ModelObject *second = cube_object(model);
    model.set_object_backup_id(*first, 1);
    CHECK(first->get_backup_id() == 1);
    CHECK(first->get_backup_id() == 1);
    model.set_object_backup_id(*second, 42);
    CHECK(second->get_backup_id() == 42);
    ModelObject *third = cube_object(model);
    CHECK(model.get_object_backup_id(*third) == 43);
    CHECK(model.get_object_backup_id(*third) == 43);
}

} // namespace model_extended_contracts

TEST_CASE("Model metadata and plate custom code have explicit current-plate selection", "[Model][ModelPlateMetadata]")
{
    Model model;
    model.SetDesigner("Ada", "user-7");
    REQUIRE(model.design_info != nullptr);
    CHECK(model.design_info->Designer == "Ada");
    CHECK(model.design_info->DesignerUserId == "user-7");
    model.plates_custom_gcodes[2].gcodes.push_back(CustomGCode::Item{1., CustomGCode::Custom, 1, "", "plate2"});
    model.curr_plate_index = 2;
    REQUIRE(model.get_curr_plate_custom_gcodes().gcodes.size() == 1);
    CHECK(model.get_curr_plate_custom_gcodes().gcodes.front().extra == "plate2");
    model.curr_plate_index = 9;
    CHECK(model.get_curr_plate_custom_gcodes().gcodes.empty());
}


namespace model_extended_contracts {

TEST_CASE("Centering can include modifiers while printable-only centering excludes them", "[Model][ModelCentering]")
{
    Model model;
    ModelObject *object = cube_object(model, 10., false);
    ModelVolume *modifier = object->add_volume(make_cube(4, 4, 4), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(modifier != nullptr);
    modifier->set_offset(Vec3d(100, 0, 0));
    REQUIRE(object->add_instance() != nullptr);
    object->center_around_origin(false);
    object->invalidate_bounding_box();
    CHECK_THAT(object->raw_mesh_bounding_box().center().x(), Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(object->full_raw_mesh_bounding_box().center().x(), Catch::Matchers::WithinAbs(47., 1e-5));
    object->center_around_origin(true);
    CHECK_THAT(object->full_raw_mesh_bounding_box().center().x(), Catch::Matchers::WithinAbs(0., 1e-5));
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Ensure-on-bed respects auto-drop and the negative-Z allowance", "[Model][ModelAutoDrop]")
{
    Model model;
    ModelObject *object = cube_object(model);
    object->instances.front()->set_offset(Vec3d(0, 0, -5));
    object->invalidate_bounding_box();
    object->ensure_on_bed();
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(0., 1e-6));
    object->instances.front()->set_offset(Vec3d(0, 0, -5));
    object->invalidate_bounding_box();
    object->auto_drop = false;
    object->ensure_on_bed();
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(-5., 1e-6));
    object->auto_drop = true;
    object->invalidate_bounding_box();
    object->ensure_on_bed(true);
    CHECK_THAT(object->min_z(), Catch::Matchers::WithinAbs(-5., 1e-6));
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Deleting the last instance and clearing instances invalidate world geometry", "[Model][ModelInstanceDeletion]")
{
    Model model;
    ModelObject *object = cube_object(model);
    REQUIRE(object->add_instance(Vec3d(30, 0, 0), Vec3d::Ones(), Vec3d::Zero(), Vec3d::Ones()) != nullptr);
    REQUIRE(object->instances.size() == 2);
    CHECK(object->bounding_box_exact().size().x() > 30.);
    object->delete_last_instance();
    REQUIRE(object->instances.size() == 1);
    REQUIRE(object->instances.front() != nullptr);
    CHECK_THAT(object->bounding_box_exact().size().x(), Catch::Matchers::WithinAbs(10., 1e-5));
    object->clear_instances();
    CHECK(object->instances.empty());
    CHECK_THROWS(object->raw_bounding_box());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Deleting one of two volumes folds its transform into the remaining instance", "[Model][ModelVolumeDeletion]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *removed = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(removed != nullptr);
    removed->set_offset(Vec3d(20, 0, 0));
    ModelVolume *remaining = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(remaining != nullptr);
    remaining->set_offset(Vec3d(5, 0, 0));
    ModelInstance *instance = object->add_instance(Vec3d(7, 0, 0), Vec3d::Ones(), Vec3d::Zero(), Vec3d::Ones());
    REQUIRE(instance != nullptr);
    REQUIRE(object->volumes.size() == 2);
    const BoundingBoxf3 before_remaining = remaining->mesh().transformed_bounding_box(instance->get_matrix() * remaining->get_matrix());
    object->delete_volume(0);
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    REQUIRE(object->instances.size() == 1);
    REQUIRE(object->instances.front() != nullptr);
    instance = object->instances.front();
    model_bounds_contracts::check_vec3d(object->volumes.front()->get_offset(), Vec3d::Zero());
    model_bounds_contracts::check_box(object->instance_bounding_box(*instance), before_remaining.min.cast<double>(), before_remaining.max.cast<double>());
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Raw printable mesh excludes modifiers and reverses mirrored winding", "[Model][ModelRawPrintableMesh]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *part = object->add_volume(make_cube(2, 2, 2), ModelVolumeType::MODEL_PART, false);
    ModelVolume *modifier = object->add_volume(make_cube(20, 20, 20), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(part != nullptr);
    REQUIRE(modifier != nullptr);
    modifier->set_offset(Vec3d(100, 0, 0));
    const indexed_triangle_set before = object->raw_indexed_triangle_set();
    REQUIRE_FALSE(before.indices.empty());
    REQUIRE(before.indices.size() == part->mesh().its.indices.size());
    CHECK(before.indices.front() == part->mesh().its.indices.front());
    part->set_mirror(X, -1.);
    REQUIRE(part->is_left_handed());
    const indexed_triangle_set mirrored = object->raw_indexed_triangle_set();
    REQUIRE(mirrored.indices.size() == before.indices.size());
    CHECK(mirrored.indices.front() != before.indices.front());
    CHECK(mirrored.indices.front()[0] == before.indices.front()[1]);
    CHECK(mirrored.indices.front()[1] == before.indices.front()[0]);
    CHECK(mirrored.indices.front()[2] == before.indices.front()[2]);
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Convex hull cache separates translation from shape changes", "[Model][ModelHullCache]")
{
    Model model;
    ModelObject *object = cube_object(model, 10., false);
    ModelVolume *volume = object->volumes.front();
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    const Polygon &base = volume->get_convex_hull_2d(Transform3d::Identity());
    const auto base_box = base.bounding_box();
    Transform3d translated = Transform3d::Identity();
    translated.translation() = Vec3d(20, 30, 0);
    const Polygon &moved = volume->get_convex_hull_2d(translated);
    CHECK(moved.bounding_box().min.x() == base_box.min.x() + scaled(20.));
    CHECK(moved.bounding_box().min.y() == base_box.min.y() + scaled(30.));
    volume->set_scaling_factor(Vec3d(2, 1, 1));
    const Polygon &scaled_hull = volume->get_convex_hull_2d(Transform3d::Identity());
    CHECK(scaled_hull.bounding_box().size().x() == scaled(20.));
    CHECK(scaled_hull.bounding_box().size().y() == scaled(10.));
}

} // namespace model_extended_contracts


namespace model_extended_contracts {

TEST_CASE("Volume conversion resets offset and records the source unit", "[Model][ModelConversionOffset]")
{
    Model model;
    ModelObject *object = cube_object(model, 1., false);
    ModelVolume *volume = object->volumes.front();
    volume->set_offset(Vec3d(5, 6, 7));
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    volume->convert_from_imperial_units();
    model_bounds_contracts::check_vec3d(volume->mesh().bounding_box().size().cast<double>(), Vec3d(25.4, 25.4, 25.4), 1e-3);
    model_bounds_contracts::check_vec3d(volume->get_offset(), Vec3d::Zero());
    CHECK(volume->source.is_converted_from_inches);
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Partial unit conversion clones only selected volumes and preserves metadata", "[Model][ModelUnitConversion][ModelPartialUnitConversion]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *inch = object->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false);
    REQUIRE(inch != nullptr);
    inch->name = "inch";
    inch->source.input_file = "inch.stl";
    ModelVolume *untouched = object->add_volume(make_cube(2, 2, 2), ModelVolumeType::MODEL_PART, false);
    REQUIRE(untouched != nullptr);
    untouched->name = "millimeter";

    Model converted_model;
    object->convert_units(converted_model.objects, ConversionType::CONV_FROM_INCH, { 0 });
    REQUIRE(converted_model.objects.size() == 1);
    REQUIRE(converted_model.objects.front() != nullptr);
    REQUIRE(converted_model.objects.front()->volumes.size() == 2);
    REQUIRE(converted_model.objects.front()->volumes[0] != nullptr);
    REQUIRE(converted_model.objects.front()->volumes[1] != nullptr);
    model_bounds_contracts::check_vec3d(
        converted_model.objects.front()->volumes[0]->mesh().bounding_box().size().cast<double>(),
        Vec3d(25.4, 25.4, 25.4), 1e-3);
    model_bounds_contracts::check_vec3d(
        converted_model.objects.front()->volumes[1]->mesh().bounding_box().size().cast<double>(),
        Vec3d(2, 2, 2), 1e-5);
    CHECK(converted_model.objects.front()->volumes[0]->source.is_converted_from_inches);
    CHECK_FALSE(converted_model.objects.front()->volumes[1]->source.is_converted_from_inches);
    CHECK(converted_model.objects.front()->volumes[0]->name == "inch");
    CHECK(converted_model.objects.front()->volumes[0]->source.input_file == "inch.stl");
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Only-one-part and connector cleanup distinguish model and auxiliary volumes", "[Model][ModelConnectorCleanup]")
{
    Model model;
    ModelObject *object = cube_object(model, 2., false);
    ModelVolume *part = object->volumes.front();
    CHECK(part->is_the_only_one_part());
    ModelVolume *modifier = object->add_volume(make_cube(1, 1, 1), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(modifier != nullptr);
    const ObjectID modifier_id = modifier->id();
    CHECK(part->is_the_only_one_part());
    ModelVolume *other = object->add_volume(make_cube(1, 1, 1), ModelVolumeType::MODEL_PART, false);
    REQUIRE(other != nullptr);
    CHECK_FALSE(part->is_the_only_one_part());
    other->cut_info.is_connector = true;
    other->cut_info.is_processed = true;
    object->delete_connectors();
    REQUIRE(object->volumes.size() == 2);
    const auto modifier_it = std::find_if(object->volumes.begin(), object->volumes.end(),
        [modifier_id](const ModelVolume *volume) { return volume != nullptr && volume->id() == modifier_id; });
    REQUIRE(modifier_it != object->volumes.end());
    modifier = *modifier_it;
    modifier->cut_info.is_connector = true;
    object->invalidate_cut();
    CHECK_FALSE(modifier->cut_info.is_connector);
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Material painting round-trips serialized triangle state and resets", "[Model][ModelPaintingState]")
{
    Model model;
    ModelObject *object = cube_object(model, 2., false);
    ModelVolume *volume = object->volumes.front();
    REQUIRE_FALSE(volume->mesh().its.indices.empty());
    volume->mmu_segmentation_facets.set_triangle_from_string(0, "8");
    CHECK(volume->mmu_segmentation_facets.get_triangle_as_string(0) == "8");
    CHECK_FALSE(volume->mmu_segmentation_facets.get_data().bitstream.empty());
    CHECK(volume->is_mm_painted());
    const auto saved = volume->save_painting();
    REQUIRE(saved.has_value());
    volume->reset_extra_facets();
    CHECK_FALSE(volume->is_any_painted());
    volume->restore_painting(saved);
    CHECK(volume->is_mm_painted());
    volume->reset_extra_facets();
    CHECK_FALSE(volume->save_painting().has_value());
}

} // namespace model_extended_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Model volumes report painted and assigned extruders", "[Model][ModelPainting]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *unpainted = object->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false);
    ModelVolume *painted = object->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(unpainted != nullptr);
    REQUIRE(painted != nullptr);

    CHECK(unpainted->get_extruders() == std::vector<int>{ 1 });

    painted->config.set("extruder", 4);
    REQUIRE(painted->mesh().its.indices.size() >= 2);
    TriangleSelector selector(painted->mesh());
    selector.set_facet(0, EnforcerBlockerType::Extruder2);
    selector.set_facet(1, EnforcerBlockerType::Extruder32);
    REQUIRE(painted->mmu_segmentation_facets.set(selector));

    const std::vector<int> expected_extruders{ 2, 32, 4 };
    CHECK(painted->get_extruders() == expected_extruders);
    CHECK(unpainted->get_extruders() == std::vector<int>{ 1 });
}

} // namespace model_painted_geometry_contracts

namespace model_extended_contracts {

TEST_CASE("OBJ face and vertex filament imports reject malformed cardinality and record painted slots", "[Model][ModelObjColorCardinality]")
{
    Model face_model;
    ModelObject *face_object = cube_object(face_model, 2., false);
    const std::size_t faces = face_object->volumes.front()->mesh().its.indices.size();
    REQUIRE(faces > 0);
    CHECK_FALSE(Model::obj_import_face_color_deal({}, 1, &face_model));
    CHECK_FALSE(Model::obj_import_face_color_deal(std::vector<unsigned char>(faces - 1, 2), 1, &face_model));
    REQUIRE(Model::obj_import_face_color_deal(std::vector<unsigned char>(faces, 2), 1, &face_model));
    CHECK(face_object->is_mm_painted());
    CHECK(face_object->volumes.front()->get_extruders_from_multi_material_painting() == std::vector<std::size_t>{1});

    Model vertex_model;
    ModelObject *vertex_object = cube_object(vertex_model, 2., false);
    const std::size_t vertices = vertex_object->volumes.front()->mesh().its.vertices.size();
    REQUIRE(vertices > 0);
    CHECK_FALSE(Model::obj_import_vertex_color_deal(std::vector<unsigned char>(vertices - 1, 2), 1, &vertex_model));
    REQUIRE(Model::obj_import_vertex_color_deal(std::vector<unsigned char>(vertices, 2), 1, &vertex_model));
    CHECK(vertex_object->is_mm_painted());
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Print-volume classification distinguishes inside, outside, and mixed model parts", "[Model][ModelMixedPrintVolume]")
{
    Model model;
    const BuildVolume bed({Vec2d(0, 0), Vec2d(100, 0), Vec2d(100, 100), Vec2d(0, 100)}, 100., {}, {});
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelVolume *second = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(second != nullptr);
    second->set_offset(Vec3d(200, 0, 0));
    ModelInstance *instance = object->add_instance();
    REQUIRE(instance != nullptr);
    object->invalidate_bounding_box();
    REQUIRE(object->volumes.size() == 2);
    for (const ModelVolume *volume : object->volumes) {
        REQUIRE(volume != nullptr);
        REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    }
    CHECK(instance->calc_print_volume_state(bed) == ModelInstancePVS_Partly_Outside);
    second->set_offset(Vec3d(200, 0, 0));
    instance->set_offset(Vec3d(200, 0, 0));
    object->invalidate_bounding_box();
    CHECK(instance->calc_print_volume_state(bed) == ModelInstancePVS_Fully_Outside);
    instance->set_offset(Vec3d(10, 10, 0));
    second->set_offset(Vec3d(0, 0, 0));
    object->invalidate_bounding_box();
    CHECK(instance->calc_print_volume_state(bed) == ModelInstancePVS_Inside);
}

} // namespace model_extended_contracts

namespace model_extended_contracts {

TEST_CASE("Arrange polygon reports transformed footprint and material support assignments", "[Model][ModelArrangeFootprint]")
{
    Model model;
    ModelObject *object = cube_object(model, 10.);
    object->volumes.front()->config.set("extruder", 2);
    DynamicPrintConfig global;
    global.set_key_value("enable_support", new ConfigOptionBool(true));
    global.set_key_value("support_filament", new ConfigOptionInt(3));
    global.set_key_value("support_interface_filament", new ConfigOptionInt(2));
    arrangement::ArrangePolygon arranged;
    object->instances.front()->set_offset(Vec3d(12, 15, 4));
    object->instances.front()->set_rotation(Z, 0.25);
    REQUIRE(object->volumes.front()->get_convex_hull_shared_ptr() != nullptr);
    object->instances.front()->get_arrange_polygon(&arranged, global);
    CHECK(arranged.poly.contour.size() == 4);
    CHECK(arranged.translation == Vec2crd(scaled(12.), scaled(15.)));
    CHECK_THAT(arranged.rotation, Catch::Matchers::WithinAbs(0.25, 1e-9));
    const std::set<int> extruders(arranged.extrude_ids.begin(), arranged.extrude_ids.end());
    CHECK(extruders == std::set<int>{2, 3});
}

} // namespace model_extended_contracts

namespace model_import_contracts {
namespace {

void write_binary(const std::string &path, const std::vector<unsigned char> &bytes)
{
    boost::nowide::ofstream out(path, std::ios::binary);
    REQUIRE(out.good());
    out.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    out.close();
    REQUIRE(out.good());
}

void write_cube_binary_stl(const std::string &path, std::size_t header_size = 80)
{
    static_assert(sizeof(float) == sizeof(std::uint32_t) && std::numeric_limits<float>::is_iec559);
    const indexed_triangle_set cube = its_make_cube(10., 20., 30.);
    REQUIRE(cube.indices.size() == 12);
    std::vector<unsigned char> bytes(header_size, 0);
    const auto append_u32 = [&bytes](std::uint32_t value) {
        for (unsigned int shift = 0; shift < 32; shift += 8)
            bytes.push_back(static_cast<unsigned char>(value >> shift));
    };
    const auto append_float = [&append_u32](float value) {
        std::uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        append_u32(bits);
    };
    append_u32(static_cast<std::uint32_t>(cube.indices.size()));
    for (const Vec3i32 &face : cube.indices) {
        REQUIRE(face.minCoeff() >= 0);
        REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < cube.vertices.size());
        for (int axis = 0; axis < 3; ++axis)
            append_float(0.f);
        for (int corner = 0; corner < 3; ++corner)
            for (int axis = 0; axis < 3; ++axis)
                append_float(cube.vertices[face[corner]][axis]);
        bytes.push_back(0);
        bytes.push_back(0);
    }
    write_binary(path, bytes);
}

} // namespace
} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import reads binary STL geometry and records its source", "[Model][ModelImport][STL][ModelBinaryStl]")
{
    ScopedTemporaryFile stl(".stl");
    write_cube_binary_stl(stl.string());
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(stl.string()));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
    CHECK(model.objects.front()->input_file == stl.string());
    REQUIRE(model.objects.front()->instances.size() == 1);
    CHECK_THAT(model.objects.front()->raw_mesh().volume(), Catch::Matchers::WithinRel(6000., 1e-5));
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import can suppress STL default instances", "[Model][ModelImport][STL][ModelStlInstanceOption]")
{
    ScopedTemporaryFile stl(".stl");
    write_cube_binary_stl(stl.string());
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(stl.string(), nullptr, nullptr, LoadStrategy::Default));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.objects.front()->instances.empty());
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("OLTP import uses the STL path while preserving geometry", "[Model][ModelImport][OLTP][ModelOltp]")
{
    ScopedTemporaryFile oltp(".oltp");
    write_cube_binary_stl(oltp.string(), 256);
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(oltp.string(), nullptr, nullptr, LoadStrategy::AddDefaultInstances));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    REQUIRE(model.objects.front()->instances.size() == 1);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("STL import reports nonempty bounded progress callbacks", "[Model][ModelImport][STL][ModelStlProgress]")
{
    ScopedTemporaryFile stl(".stl");
    write_cube_binary_stl(stl.string());
    int callbacks                = 0;
    int last_current             = -1;
    int last_total               = -1;
    bool invalid_progress        = false;
    ImportstlProgressFn progress = [&](int current, int total, bool& cancel, std::string& id, std::string& stage) {
        cancel = false;
        ++callbacks;
        last_current = current;
        last_total   = total;
        if (current < 0 || total <= 0 || current > total || !id.empty() || !stage.empty())
            invalid_progress = true;
    };
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(stl.string(), nullptr, nullptr, LoadStrategy::Default, nullptr, nullptr, nullptr, nullptr,
                                                  nullptr, progress));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    CHECK(callbacks > 0);
    CHECK(last_total > 0);
    CHECK(last_current >= 0);
    CHECK_FALSE(invalid_progress);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("STL cancellation is surfaced as an import failure", "[Model][ModelImport][STL][ModelStlCancel]")
{
    ScopedTemporaryFile stl(".stl");
    write_cube_binary_stl(stl.string());
    bool callback_called         = false;
    ImportstlProgressFn progress = [&](int, int, bool& cancel, std::string&, std::string&) {
        callback_called = true;
        cancel          = true;
    };
    CHECK_THROWS_AS(Model::read_from_file(stl.string(), nullptr, nullptr, LoadStrategy::Default, nullptr, nullptr, nullptr, nullptr,
                                          nullptr, progress),
                    Slic3r::RuntimeError);
    CHECK(callback_called);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import accepts the repository ASCII STL fixture variants", "[Model][ModelImport][STL][ModelAsciiStl]")
{
    const std::array<const char*, 3> names = {"ASCII/20mmbox-LF.stl", "ASCII/20mmbox-CRLF.stl", "ASCII/20mmbox-nonstandard.stl"};
    for (const char* name : names) {
        CAPTURE(name);
        const boost::filesystem::path input = boost::filesystem::path(TEST_DATA_DIR) / "test_stl" / name;
        REQUIRE(boost::filesystem::is_regular_file(input));
        Model model;
        REQUIRE_NOTHROW(model = Model::read_from_file(input.string()));
        REQUIRE(model.objects.size() == 1);
        REQUIRE(model.objects.front() != nullptr);
        REQUIRE(model.objects.front()->volumes.size() == 1);
        REQUIRE(model.objects.front()->volumes.front() != nullptr);
        model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(20., 20., 20.), 1e-5);
    }
}

} // namespace model_import_contracts

namespace model_import_contracts {
namespace {

void write_text(const std::string &path, const std::string &contents)
{
    boost::nowide::ofstream out(path, std::ios::binary);
    REQUIRE(out.good());
    out << contents;
    out.close();
    REQUIRE(out.good());
}

} // namespace
} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import rejects malformed STL and unknown extensions", "[Model][ModelImport][Errors][ModelStlFormatErrors]")
{
    SECTION("malformed STL") {
        ScopedTemporaryFile malformed(".stl");
        write_text(malformed.string(), "solid incomplete\n facet normal 0 0 1\n");
        CHECK_THROWS_AS(Model::read_from_file(malformed.string()), Slic3r::RuntimeError);
    }

    SECTION("valid STL bytes under an unsupported suffix") {
        ScopedTemporaryFile recognized(".stl");
        ScopedTemporaryFile unknown(".model");
        write_cube_binary_stl(recognized.string());
        Model model;
        REQUIRE_NOTHROW(model = Model::read_from_file(recognized.string()));
        REQUIRE(model.objects.size() == 1);
        REQUIRE(model.objects.front() != nullptr);
        REQUIRE(boost::filesystem::copy_file(recognized.path(), unknown.path()));
        CHECK_THROWS_AS(Model::read_from_file(unknown.string()), Slic3r::RuntimeError);
    }
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import reports malformed OBJ files", "[Model][ModelImport][OBJ][Errors][ModelObjFormatErrors]")
{
    ScopedTemporaryFile obj(".obj");
    write_text(obj.string(), "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99\n");
    CHECK_THROWS_AS(Model::read_from_file(obj.string()), Slic3r::RuntimeError);
}

} // namespace model_import_contracts

namespace model_import_contracts {
namespace {

std::string plain_obj()
{
    return "o triangle\n"
           "v 0 0 0\n"
           "v 12 0 0\n"
           "v 0 8 0\n"
           "v 0 0 5\n"
           "f 1 2 3\n"
           "f 1 4 2\n"
           "f 1 3 4\n"
           "f 2 4 3\n";
}

std::string colored_obj()
{
    return "o colored\n"
           "v 0 0 0 1 0 0\n"
           "v 10 0 0 0.5 0.5 0\n"
           "v 0 10 0 0 0 0.25\n"
           "v 0 0 10 0.25 1 0.75\n"
           "f 1 2 3\n"
           "f 1 4 2\n"
           "f 1 3 4\n"
           "f 2 4 3\n";
}

std::string material_obj(const std::string& mtl_name)
{
    return "mtllib " + mtl_name +
           "\n"
           "usemtl red\n"
           "v 0 0 0\n"
           "v 10 0 0\n"
           "v 0 10 0\n"
           "v 0 0 10\n"
           "f 1 2 3\n"
           "usemtl blue\n"
           "f 1 4 2\n"
           "f 1 3 4\n"
           "f 2 4 3\n";
}

} // namespace
} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import preserves plain OBJ bounds and topology", "[Model][ModelImport][OBJ][ModelObjGeometry]")
{
    ScopedTemporaryFile obj(".obj");
    write_text(obj.string(), plain_obj());
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string(), nullptr, nullptr, LoadStrategy::Default));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.objects.front()->raw_mesh().facets_count() == 4);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(12., 8., 5.), 1e-5);
    CHECK(model.objects.front()->instances.empty());
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import turns OBJ vertex colors into per-face colors", "[Model][ModelImport][OBJ][Colors][ModelObjVertexColors]")
{
    ScopedTemporaryFile obj(".obj");
    write_text(obj.string(), colored_obj());
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string()));
    REQUIRE(model.texture_mesh != nullptr);
    REQUIRE(model.texture_mesh->precomputed_face_colors.size() == 4);
    REQUIRE(model.texture_mesh->precomputed_vertex_colors.size() == 4);
    CHECK(model.texture_mesh->precomputed_face_colors[0] == std::array<std::size_t, 3>{127, 42, 21});
    CHECK(model.texture_mesh->precomputed_face_colors[1] == std::array<std::size_t, 3>{148, 127, 63});
    CHECK(model.texture_mesh->precomputed_face_colors[2] == std::array<std::size_t, 3>{106, 85, 85});
    CHECK(model.texture_mesh->precomputed_face_colors[3] == std::array<std::size_t, 3>{63, 127, 85});
    const std::array<std::array<float, 4>, 4> expected_colors = {
        {{1.f, 0.f, 0.f, 1.f}, {.5f, .5f, 0.f, 1.f}, {0.f, 0.f, .25f, 1.f}, {.25f, 1.f, .75f, 1.f}}};
    for (std::size_t vertex = 0; vertex < expected_colors.size(); ++vertex)
        for (std::size_t channel = 0; channel < expected_colors[vertex].size(); ++channel)
            CHECK_THAT(model.texture_mesh->precomputed_vertex_colors[vertex][channel], Catch::Matchers::WithinAbs(expected_colors[vertex][channel], 1e-6));
    const std::array<std::array<float, 3>, 4> expected_vertices = {{{0.f, 0.f, 0.f}, {10.f, 0.f, 0.f}, {0.f, 10.f, 0.f}, {0.f, 0.f, 10.f}}};
    REQUIRE(model.texture_mesh->vertices.size() == expected_vertices.size());
    for (std::size_t vertex = 0; vertex < expected_vertices.size(); ++vertex)
        for (std::size_t axis = 0; axis < expected_vertices[vertex].size(); ++axis)
            CHECK_THAT(model.texture_mesh->vertices[vertex][axis], Catch::Matchers::WithinAbs(expected_vertices[vertex][axis] - 5.f, 1e-6));
    // Model volumes center their mesh; OBJ import repairs inward winding.
    CHECK(model.texture_mesh->indices == std::vector<std::array<int, 3>>{{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}});
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 10., 10.), 1e-5);
    CHECK_THAT(model.objects.front()->raw_mesh().volume(), Catch::Matchers::WithinRel(1000. / 6., 1e-5));
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import maps OBJ material colors to face colors", "[Model][ModelImport][OBJ][Colors][ModelObjMaterialColors]")
{
    ScopedTemporaryDir directory("model-obj-materials");
    const auto obj = directory.path() / "material.obj";
    const auto mtl = directory.path() / "material.mtl";
    write_text(mtl.string(), "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
    write_text(obj.string(), material_obj(mtl.filename().string()));
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string()));
    REQUIRE(model.texture_mesh != nullptr);
    REQUIRE(model.texture_mesh->precomputed_face_colors.size() == 4);
    CHECK(model.texture_mesh->precomputed_face_colors[0] == std::array<std::size_t, 3>{255, 0, 0});
    CHECK(model.texture_mesh->precomputed_face_colors[1] == std::array<std::size_t, 3>{0, 0, 255});
    CHECK(model.texture_mesh->precomputed_face_colors[2] == std::array<std::size_t, 3>{0, 0, 255});
    CHECK(model.texture_mesh->precomputed_face_colors[3] == std::array<std::size_t, 3>{0, 0, 255});
}

} // namespace model_import_contracts

namespace model_import_contracts {
namespace {

std::string material_obj_with_uv_without_texture(const std::string& mtl_name)
{
    return "mtllib " + mtl_name +
           "\n"
           "usemtl painted\n"
           "v 0 0 0\n"
           "v 10 0 0\n"
           "v 0 10 0\n"
           "vt 0.1 0.2\n"
           "vt 0.4 0.5\n"
           "vt 0.8 0.9\n"
           "f 1/1 2/2 3/3\n";
}

std::string textured_obj_without_uv(const std::string& mtl_name)
{
    return "mtllib " + mtl_name +
           "\n"
           "usemtl painted\n"
           "v 0 0 0\n"
           "v 10 0 0\n"
           "v 0 10 0\n"
           "f 1 2 3\n";
}

std::string textured_obj(const std::string& mtl_name)
{
    return "mtllib " + mtl_name +
           "\n"
           "usemtl painted\n"
           "v 0 0 0\n"
           "v 10 0 0\n"
           "v 0 10 0\n"
           "vt 0.1 0.2\n"
           "vt 0.4 0.5\n"
           "vt 0.8 0.9\n"
           "f 1/1 2/2 3/3\n";
}

void write_valid_texture(const std::string& path)
{
    const std::vector<std::uint8_t> pixels = {
        255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 0,
    };
    REQUIRE(png::write_rgb_to_file(path, 2, 2, pixels));
}

} // namespace
} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import retains OBJ texture bytes and flipped UVs", "[Model][ModelImport][OBJ][Texture][ModelObjTexture]")
{
    ScopedTemporaryDir directory("model-obj-texture");
    const auto obj = directory.path() / "texture.obj";
    const auto mtl = directory.path() / "texture.mtl";
    const auto texture = directory.path() / "texture.png";
    write_valid_texture(texture.string());
    write_text(mtl.string(), "newmtl painted\nKd .2 .4 .6\nmap_Kd " + texture.filename().string() + "\n");
    write_text(obj.string(), textured_obj(mtl.filename().string()));
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string()));
    REQUIRE(model.texture_mesh != nullptr);
    REQUIRE(model.texture_mesh->textures.size() == 1);
    const auto& encoded = model.texture_mesh->textures[0].data;
    REQUIRE_FALSE(encoded.empty());
    REQUIRE(png::is_png(png::ReadBuf{encoded.data(), encoded.size()}));
    png::ImageColorscale decoded;
    REQUIRE(png::decode_colored_png(png::ReadBuf{encoded.data(), encoded.size()}, decoded));
    CHECK(decoded.cols == 2);
    CHECK(decoded.rows == 2);
    CHECK(decoded.bytes_per_pixel == 3);
    // The colored PNG decoder returns rows bottom-up.
    CHECK(decoded.buf == std::vector<std::uint8_t>{0, 0, 255, 255, 255, 0, 255, 0, 0, 0, 255, 0});
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.objects.front()->input_file == obj.string());
    CHECK(model.objects.front()->raw_mesh().facets_count() == 1);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 10., 0.), 1e-5);
    REQUIRE(model.texture_mesh->uv_coords.size() == 3);
    CHECK_THAT(model.texture_mesh->uv_coords[0][0], Catch::Matchers::WithinAbs(.1, 1e-6));
    CHECK_THAT(model.texture_mesh->uv_coords[0][1], Catch::Matchers::WithinAbs(.8, 1e-6));
    CHECK_THAT(model.texture_mesh->uv_coords[1][0], Catch::Matchers::WithinAbs(.4, 1e-6));
    CHECK_THAT(model.texture_mesh->uv_coords[1][1], Catch::Matchers::WithinAbs(.5, 1e-6));
    CHECK_THAT(model.texture_mesh->uv_coords[2][0], Catch::Matchers::WithinAbs(.8, 1e-6));
    CHECK_THAT(model.texture_mesh->uv_coords[2][1], Catch::Matchers::WithinAbs(.1, 1e-6));
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("OBJ UVs without a texture retain material face colors", "[Model][ModelImport][OBJ][Texture][ModelObjUvMaterial]")
{
    ScopedTemporaryDir directory("model-obj-texture");
    const auto obj = directory.path() / "texture.obj";
    const auto mtl = directory.path() / "texture.mtl";
    write_text(mtl.string(), "newmtl painted\nKd .2 .4 .6\n");
    write_text(obj.string(), material_obj_with_uv_without_texture(mtl.filename().string()));
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string()));
    REQUIRE(model.texture_mesh != nullptr);
    REQUIRE(model.texture_mesh->precomputed_face_colors.size() == 1);
    CHECK(model.texture_mesh->precomputed_face_colors[0] == std::array<std::size_t, 3>{51, 102, 153});
    CHECK(model.texture_mesh->textures.empty());
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.objects.front()->raw_mesh().facets_count() == 1);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("OBJ texture material without UVs does not publish a textured mesh", "[Model][ModelImport][OBJ][Texture][ModelObjNoUv]")
{
    ScopedTemporaryDir directory("model-obj-texture");
    const auto obj = directory.path() / "texture.obj";
    const auto mtl = directory.path() / "texture.mtl";
    const auto texture = directory.path() / "texture.png";
    write_valid_texture(texture.string());
    write_text(mtl.string(), "newmtl painted\nKd .2 .4 .6\nmap_Kd " + texture.filename().string() + "\n");
    write_text(obj.string(), textured_obj_without_uv(mtl.filename().string()));
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(obj.string()));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.texture_mesh == nullptr);
    CHECK(model.objects.front()->raw_mesh().facets_count() == 1);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model import reads the supported AMF extension and rejects malformed XML", "[Model][ModelImport][AMF][ModelAmfMillimeter]")
{
    ScopedTemporaryFile amf(".amf");
    write_text(amf.string(), "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                             "<amf unit=\"millimeter\"><object id=\"0\"><mesh><vertices>"
                             "<vertex><coordinates><x>0</x><y>0</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>10</x><y>0</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>0</x><y>10</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>0</x><y>0</y><z>10</z></coordinates></vertex>"
                             "</vertices><volume><triangle><v1>0</v1><v2>2</v2><v3>1</v3></triangle>"
                             "<triangle><v1>0</v1><v2>1</v2><v3>3</v3></triangle>"
                             "<triangle><v1>0</v1><v2>3</v2><v3>2</v3></triangle>"
                             "<triangle><v1>1</v1><v2>2</v2><v3>3</v3></triangle></volume></mesh></object></amf>");
    bool is_inches = true;
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(amf.string(), nullptr, nullptr, LoadStrategy::Default, nullptr, nullptr, &is_inches));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK_FALSE(is_inches);
    CHECK_THAT(model.objects.front()->raw_mesh().volume(), Catch::Matchers::WithinRel(1000. / 6., 1e-5));

    ScopedTemporaryFile bad(".amf");
    write_text(bad.string(), "<amf><object>");
    CHECK_THROWS_AS(Model::read_from_file(bad.string()), Slic3r::RuntimeError);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("AMF inch units are reported while preserving source coordinates", "[Model][ModelImport][AMF][ModelAmfInch]")
{
    ScopedTemporaryFile amf(".amf");
    write_text(amf.string(), "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                             "<amf unit=\"inch\"><object id=\"0\"><mesh><vertices>"
                             "<vertex><coordinates><x>0</x><y>0</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>1</x><y>0</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>0</x><y>1</y><z>0</z></coordinates></vertex>"
                             "<vertex><coordinates><x>0</x><y>0</y><z>1</z></coordinates></vertex>"
                             "</vertices><volume>"
                             "<triangle><v1>0</v1><v2>2</v2><v3>1</v3></triangle>"
                             "<triangle><v1>0</v1><v2>1</v2><v3>3</v3></triangle>"
                             "<triangle><v1>0</v1><v2>3</v2><v3>2</v3></triangle>"
                             "<triangle><v1>1</v1><v2>2</v2><v3>3</v3></triangle>"
                             "</volume></mesh></object></amf>");
    bool is_inches = false;
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(amf.string(), nullptr, nullptr, LoadStrategy::Default, nullptr, nullptr, &is_inches));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(is_inches);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d::Ones(), 1e-5);
}

} // namespace model_import_contracts

namespace model_import_contracts {
namespace {

void store_archive(const std::string& path)
{
    ScopedTemporaryDir backup("orca_model_import_store");
    Model model;
    ModelObject* object = model.add_object();
    REQUIRE(object != nullptr);
    object->name        = "archive-cube";
    REQUIRE(object->add_volume(make_cube(10., 20., 30.)) != nullptr);
    REQUIRE(object->add_instance() != nullptr);

    model.set_backup_path(backup.string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    PlateData plate;
    plate.plate_index = 0;
    plate.plate_name  = "Import fixture";

    StoreParams params;
    params.path   = path;
    params.model  = &model;
    params.config = &config;
    params.plate_data_list.push_back(&plate);
    params.strategy = SaveStrategy::Zip64 | SaveStrategy::Silence;
    REQUIRE(store_bbs_3mf(params));
}

Model read_archive(const std::string& path, En3mfType& type, LoadStrategy options = LoadStrategy::LoadModel | LoadStrategy::LoadConfig)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    Semver version;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });
    return Model::read_from_archive(path, &config, &substitutions, type, options, &plates, &presets, &version);
}

} // namespace
} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_file imports a generated BBS archive with model options", "[Model][ModelImport][Archive][ModelArchiveFileOptions]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_read");
    ScopedTemporaryFile archive(".3mf");
    store_archive(archive.string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    bool is_bbl = false;
    Semver version;
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_file(archive.string(), &config, &substitutions,
                                                  LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances,
                                                  &plates, &presets, &is_bbl, &version));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    REQUIRE(model.objects.front()->instances.size() == 1);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
    CHECK(model.objects.front()->input_file == archive.string());
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_file preserves an archive's explicit instance without adding another", "[Model][ModelImport][Archive][ModelArchiveFileInstance]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_no_instances");
    ScopedTemporaryFile archive(".3mf");
    store_archive(archive.string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });
    Model model;
    REQUIRE_NOTHROW(
        model = Model::read_from_file(archive.string(), &config, &substitutions, LoadStrategy::LoadModel | LoadStrategy::LoadConfig,
                                      &plates, &presets));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    CHECK(model.objects.front()->instances.size() == 1);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_archive identifies the generated archive origin and restores geometry", "[Model][ModelImport][Archive][ModelArchiveOrigin]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_archive");
    ScopedTemporaryFile archive(".3mf");
    store_archive(archive.string());
    En3mfType type = En3mfType::From_Other;
    Model model;
    REQUIRE_NOTHROW(model = read_archive(archive.string(), type,
                                         LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    REQUIRE(model.objects.front()->instances.size() == 1);
    model_bounds_contracts::check_vec3d(model.objects.front()->raw_mesh_bounding_box().size(), Vec3d(10., 20., 30.), 1e-5);
    CHECK(type == En3mfType::From_Orca);
    CHECK(model.objects.front()->input_file == archive.string());
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_archive reports progress stages after loading", "[Model][ModelImport][Archive][ModelArchiveProgress]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_progress");
    ScopedTemporaryFile archive(".3mf");
    store_archive(archive.string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    En3mfType type = En3mfType::From_Other;
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    Semver version;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });
    std::vector<std::tuple<int, int, int>> progress_records;
    Import3mfProgressFn progress = [&](int stage, int current, int total, bool& cancel) {
        progress_records.emplace_back(stage, current, total);
        cancel = false;
    };
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_archive(archive.string(), &config, &substitutions, type,
                                                     LoadStrategy::LoadModel | LoadStrategy::LoadConfig, &plates, &presets, &version,
                                                     progress));
    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front() != nullptr);
    REQUIRE(model.objects.front()->volumes.size() == 1);
    REQUIRE(model.objects.front()->volumes.front() != nullptr);
    REQUIRE_FALSE(progress_records.empty());
    CHECK(std::any_of(progress_records.begin(), progress_records.end(),
                      [](const auto& record) { return std::get<0>(record) == IMPORT_STAGE_UPDATE_GCODE; }));
    CHECK(std::any_of(progress_records.begin(), progress_records.end(),
                      [](const auto& record) { return std::get<0>(record) == IMPORT_STAGE_CHECK_MODE_GCODE; }));
    for (const auto& [stage, current, total] : progress_records) {
        CHECK(stage >= 0);
        CHECK(current >= 0);
        CHECK(total >= 0);
        CHECK(current <= total);
    }
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_archive cancellation is surfaced after archive load", "[Model][ModelImport][Archive][ModelArchiveInstanceCancel]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_read");
    ScopedTemporaryFile archive_file(".3mf");
    store_archive(archive_file.string());
    const std::string archive = archive_file.string();
    REQUIRE(boost::filesystem::is_regular_file(archive_file.path()));
    En3mfType control_type = En3mfType::From_Other;
    Model control = read_archive(archive, control_type,
        LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances);
    REQUIRE_FALSE(control.objects.empty());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    En3mfType type = En3mfType::From_Other;
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    Semver version;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });
    bool callback_called         = false;
    Import3mfProgressFn progress = [&](int stage, int, int, bool& cancel) {
        cancel = false;
        if (stage == IMPORT_STAGE_ADD_INSTANCE) {
            callback_called = true;
            cancel          = true;
        }
    };
    CHECK_THROWS_AS(Model::read_from_archive(archive, &config, &substitutions, type,
                                             LoadStrategy::LoadModel | LoadStrategy::LoadConfig | LoadStrategy::AddDefaultInstances,
                                             &plates, &presets, &version, progress),
                    Slic3r::RuntimeError);
    CHECK(callback_called);
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model archive progress cancellation is honored at each post-load stage", "[Model][ModelImport][Archive][ModelArchivePostloadCancel][ModelImportCancellation]")
{
    const int cancelled_stage = GENERATE(IMPORT_STAGE_UPDATE_GCODE, IMPORT_STAGE_CHECK_MODE_GCODE);
    CAPTURE(cancelled_stage);
    ScopedSlic3rTemporaryDir backup("orca_model_import_post_load_cancel");
    ScopedTemporaryFile archive(".3mf");
    model_import_contracts::store_archive(archive.string());
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    En3mfType type = En3mfType::From_Other;
    PlateDataPtrs plates;
    std::vector<Preset *> presets;
    Semver version;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset *preset : presets)
            delete preset;
    });
    bool callback_called = false;
    std::vector<int> progress_stages;
    Import3mfProgressFn progress = [&](int stage, int, int, bool &cancel) {
        progress_stages.push_back(stage);
        cancel = stage == cancelled_stage;
        if (cancel)
            callback_called = true;
    };

    CHECK_THROWS_AS(Model::read_from_archive(archive.string(), &config, &substitutions, type,
                                             LoadStrategy::LoadModel | LoadStrategy::LoadConfig,
                                             &plates, &presets, &version, progress),
                    Slic3r::RuntimeError);
    CHECK(callback_called);
    REQUIRE_FALSE(progress_stages.empty());
    const auto requested_stage = std::find(progress_stages.begin(), progress_stages.end(), cancelled_stage);
    REQUIRE(requested_stage != progress_stages.end());
    // Cancellation is terminal: callbacks before the selected post-load stage are
    // allowed, but no later stage may be observed. CHECK_MODE therefore proves that
    // UPDATE ran first, while UPDATE remains a one-callback cancellation.
    CHECK(requested_stage == progress_stages.end() - 1);
    if (cancelled_stage == IMPORT_STAGE_CHECK_MODE_GCODE) {
        const auto update_stage = std::find(progress_stages.begin(), progress_stages.end(), IMPORT_STAGE_UPDATE_GCODE);
        REQUIRE(update_stage != progress_stages.end());
        CHECK(update_stage < requested_stage);
    }
}

} // namespace model_import_contracts

namespace model_import_contracts {

TEST_CASE("Model read_from_archive rejects malformed archives and unsupported suffixes", "[Model][ModelImport][Archive][ModelArchiveErrors][Errors]")
{
    ScopedSlic3rTemporaryDir backup("orca_model_import_errors");
    ScopedTemporaryFile malformed(".3mf");
    write_text(malformed.string(), "not a zip archive");
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Enable};
    En3mfType type = En3mfType::From_Other;
    PlateDataPtrs plates;
    std::vector<Preset*> presets;
    ScopeGuard cleanup([&]() {
        release_PlateData_list(plates);
        for (Preset* preset : presets)
            delete preset;
    });

    CHECK_THROWS_AS(Model::read_from_archive(malformed.string(), &config, &substitutions, type,
                                               LoadStrategy::LoadModel | LoadStrategy::LoadConfig, &plates, &presets), Slic3r::RuntimeError);

    ScopedTemporaryFile unknown(".obj");
    write_text(unknown.string(), plain_obj());
    CHECK_THROWS_AS(Model::read_from_archive(unknown.string(), &config, &substitutions, type,
                                               LoadStrategy::LoadModel | LoadStrategy::LoadConfig, &plates, &presets), Slic3r::RuntimeError);

    ScopedTemporaryFile amf(".zip.amf");
    write_text(amf.string(), "not an amf archive");
    CHECK_THROWS_AS(Model::read_from_archive(amf.string(), &config, &substitutions, type,
                                               LoadStrategy::LoadModel | LoadStrategy::LoadConfig, &plates, &presets), Slic3r::RuntimeError);
}

} // namespace model_import_contracts

namespace model_step_wrapper_contracts {
namespace {

void require_named_step_model(const Model &model, const std::string &input_file, bool expect_default_instance)
{
    REQUIRE(model.objects.size() == 1);
    const ModelObject *object = model.objects.front();
    REQUIRE(object != nullptr);
    REQUIRE(object->volumes.size() == 3);
    CHECK(object->input_file == input_file);

    const std::array<const char *, 3> expected_names{
        "pi\xC3\xA8" "ce", "Geh\xC3\xA4use", "bracket"};
    for (std::size_t i = 0; i < expected_names.size(); ++i) {
        const ModelVolume *volume = object->volumes[i];
        REQUIRE(volume != nullptr);
        CHECK(volume->name == expected_names[i]);
        CHECK(volume->source.input_file == input_file);
        TriangleMesh mesh = volume->mesh();
        const double volume_mm3 = std::abs(static_cast<double>(mesh.volume()));
        CHECK(std::isfinite(volume_mm3));
        CHECK(volume_mm3 > 0.0);
        CHECK(volume->mesh().facets_count() > 0);
    }

    if (expect_default_instance)
        CHECK(object->instances.size() == 1);
    else
        CHECK(object->instances.empty());
}

} // namespace
} // namespace model_step_wrapper_contracts

namespace model_step_wrapper_contracts {

TEST_CASE("Model STEP wrapper imports named solids and adds a default instance",
          "[Model][ModelImport][Step][ModelStepWrapper][ModelStepNamed]")
{
    ScopedSlic3rTemporaryDir temporary("model-step-wrapper");
    const std::string input_file = (boost::filesystem::path(TEST_DATA_DIR) / "utf8_part_names.step").string();
    REQUIRE(boost::filesystem::is_regular_file(input_file));
    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_step(input_file,
                                                  LoadStrategy::AddDefaultInstances,
                                                  nullptr, nullptr, nullptr,
                                                  0.003, 0.5, false));
    require_named_step_model(model, input_file, true);
}

} // namespace model_step_wrapper_contracts

namespace model_step_wrapper_contracts {

TEST_CASE("Model STEP wrapper passes requested options to the mesh callback",
          "[Model][ModelImport][Step][ModelStepWrapper][ModelStepOptions]")
{
    ScopedSlic3rTemporaryDir temporary("model-step-wrapper");
    const std::string input_file = (boost::filesystem::path(TEST_DATA_DIR) / "utf8_part_names.step").string();
    REQUIRE(boost::filesystem::is_regular_file(input_file));
    int callback_calls = 0;
    double callback_linear_deflection = -1.0;
    double callback_angle_deflection = -1.0;
    bool callback_split_compound = true;
    auto mesh_options = [&](Step &, double &linear_deflection, double &angle_deflection,
                            bool &is_split_compound) {
        ++callback_calls;
        callback_linear_deflection = linear_deflection;
        callback_angle_deflection = angle_deflection;
        callback_split_compound = is_split_compound;
        linear_deflection = 0.05;
        angle_deflection = 0.25;
        is_split_compound = true;
        return 0;
    };

    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_step(input_file, LoadStrategy::Default,
                                                  nullptr, nullptr, mesh_options,
                                                  0.003, 0.5, false));
    REQUIRE(callback_calls == 1);
    CHECK_THAT(callback_linear_deflection, Catch::Matchers::WithinAbs(0.003, 1e-12));
    CHECK_THAT(callback_angle_deflection, Catch::Matchers::WithinAbs(0.5, 1e-12));
    CHECK_FALSE(callback_split_compound);
    require_named_step_model(model, input_file, false);
}

} // namespace model_step_wrapper_contracts

namespace model_step_wrapper_contracts {

TEST_CASE("Model STEP wrapper cancellation returns an empty model",
          "[Model][ModelImport][Step][ModelStepWrapper][ModelStepCancel]")
{
    ScopedSlic3rTemporaryDir temporary("model-step-wrapper");
    const std::string input_file = (boost::filesystem::path(TEST_DATA_DIR) / "utf8_part_names.step").string();
    REQUIRE(boost::filesystem::is_regular_file(input_file));
    bool callback_called = false;
    auto cancel = [&](Step &, double &, double &, bool &) {
        callback_called = true;
        return -1;
    };

    Model model;
    REQUIRE_NOTHROW(model = Model::read_from_step(input_file, LoadStrategy::Default,
                                                  nullptr, nullptr, cancel,
                                                  0.003, 0.5, false));
    REQUIRE(callback_called);
    CHECK(model.objects.empty());
    CHECK(model.materials.empty());
}

} // namespace model_step_wrapper_contracts

namespace model_step_wrapper_contracts {

TEST_CASE("Model STEP wrapper classifies malformed input as a load failure",
          "[Model][ModelImport][Step][ModelStepWrapper][ModelStepError][ModelImportErrors]")
{
    ScopedSlic3rTemporaryDir temporary("model-step-wrapper");
    ScopedTemporaryFile malformed(".step");
    model_import_contracts::write_text(malformed.string(),
        "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1 = ;\nENDSEC;\nEND-ISO-10303-21;\n");
    CHECK_THROWS_MATCHES(Model::read_from_step(malformed.string(), LoadStrategy::Default,
                                            nullptr, nullptr, nullptr,
                                            0.003, 0.5, false),
                      Slic3r::RuntimeError,
                      Catch::Matchers::MessageMatches(Catch::Matchers::ContainsSubstring("Loading of a model file failed.")));
}

} // namespace model_step_wrapper_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model lifecycle transfers project metadata and the backup path",
          "[Model][ModelLifecycle1][ModelLifecycle][Bbs3mfLifecycle]")
{
    ScopedSlic3rTemporaryDir temporary("model-backup-transfer");
    ScopedTemporaryDir backup{"orca_model_lifecycle_transfer"};
    Model source;
    source.set_backup_path(backup.string());
    source.design_info = std::make_shared<ModelDesignInfo>();
    source.design_info->Designer = "source-designer";
    source.model_info = std::make_shared<ModelInfo>();
    source.model_info->model_name = "source-model";
    source.profile_info = std::make_shared<ModelProfileInfo>();
    source.profile_info->ProfileTile = "source-profile";
    source.mk_name = "maker";
    source.md_name = {"key"};
    source.md_value = {"value"};

    Model destination;
    destination.load_from(source);
    CHECK(destination.get_backup_path() == backup.string());
    REQUIRE(destination.design_info != nullptr);
    CHECK(destination.design_info->Designer == "source-designer");
    REQUIRE(destination.model_info != nullptr);
    CHECK(destination.model_info->model_name == "source-model");
    REQUIRE(destination.profile_info != nullptr);
    CHECK(destination.profile_info->ProfileTile == "source-profile");
    CHECK(destination.mk_name == "maker");
    CHECK(destination.md_name == std::vector<std::string>{"key"});
    CHECK(destination.md_value == std::vector<std::string>{"value"});
    CHECK(source.design_info == nullptr);
    CHECK(source.model_info == nullptr);
    CHECK(source.profile_info == nullptr);

    const std::string auxiliary = destination.get_auxiliary_file_temp_path();
    CHECK(boost::filesystem::is_directory(auxiliary));
    destination.set_need_backup();
    CHECK(destination.is_need_backup());
    REQUIRE(boost::filesystem::is_directory(backup.path()));
    destination.remove_backup_path_if_exist();
    CHECK_FALSE(boost::filesystem::exists(backup.path()));
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model object lifecycle records source metadata, material copies, and transforms",
          "[Model][ModelLifecycle2][ModelLifecycle]")
{
    Model model;
    ModelObject *object = model.add_object("named-part", "source.stl", make_cube(10., 10., 10.));
    REQUIRE(object != nullptr);
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    REQUIRE(object->add_instance() != nullptr);
    CHECK(object->name == "named-part");
    CHECK(object->input_file == "source.stl");
    CHECK(object->volumes.front()->name == "named-part");
    CHECK(object->volumes.front()->source.input_file == "source.stl");

    ModelMaterial *base = model.add_material("base");
    REQUIRE(base != nullptr);
    base->attributes["color"] = "#ff0000";
    ModelMaterial *copy = model.add_material("copy", *base);
    REQUIRE(copy != nullptr);
    REQUIRE(copy->attributes.count("color") == 1);
    CHECK(copy->attributes.at("color") == "#ff0000");

    CHECK_THAT(model.bounding_box_approx().max.z(), Catch::Matchers::WithinAbs(10., 1e-6));
    CHECK_THAT(model.max_z(), Catch::Matchers::WithinAbs(10., 1e-6));
    ModelVolume *volume = object->volumes.front();
    REQUIRE(volume != nullptr);
    volume->set_offset(Vec3d(1., 2., 3.));
    volume->set_rotation(Z, Geometry::deg2rad(15.));
    volume->set_scaling_factor(Vec3d(1.5, 1.25, 1.));
    const Vec3d offset = volume->get_offset();
    CHECK_THAT(offset.x(), Catch::Matchers::WithinAbs(1., 1e-9));
    CHECK_THAT(offset.y(), Catch::Matchers::WithinAbs(2., 1e-9));
    CHECK_THAT(offset.z(), Catch::Matchers::WithinAbs(3., 1e-9));
    CHECK_THAT(volume->get_rotation(Z), Catch::Matchers::WithinAbs(Geometry::deg2rad(15.), 1e-9));
    CHECK_THAT(volume->get_scaling_factor(X), Catch::Matchers::WithinAbs(1.5, 1e-9));
    const Transform3d before_mirror = volume->get_transformation().get_matrix();
    volume->set_mirror(X, -1.);
    const Transform3d after_mirror = volume->get_transformation().get_matrix();
    CHECK(after_mirror.linear().col(0).isApprox(-before_mirror.linear().col(0), 1e-9));
    CHECK(after_mirror.linear().col(1).isApprox(before_mirror.linear().col(1), 1e-9));
    CHECK(after_mirror.linear().col(2).isApprox(before_mirror.linear().col(2), 1e-9));
    CHECK(after_mirror.translation().isApprox(before_mirror.translation(), 1e-9));
    CHECK(volume->is_left_handed());

    object->scale(2.);
    object->mirror(Y);
    CHECK_FALSE(object->is_multiparts());
    model.delete_material("copy");
    CHECK(model.get_material("copy") == nullptr);
    model.clear_materials();
    CHECK(model.materials.empty());
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("ModelObject boolean replacement preserves analytic solid geometry", "[Model][ModelLifecycle3][ModelBoolean]")
{
    constexpr double body_edge = 10.;
    constexpr double cutter_edge = 4.;
    constexpr double cutter_height = 12.;
    constexpr double overlap_height = 10.; // The cutter spans the body's full Z interval.
    const std::string operation = GENERATE("A_NOT_B", "UNION");
    CAPTURE(operation);

    Model model;
    ModelObject *body = model.add_object();
    REQUIRE(body != nullptr);
    body->name = "body";
    REQUIRE(body->add_volume(make_cube(float(body_edge), float(body_edge), float(body_edge)), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(body->add_instance() != nullptr);

    ModelObject *cutter = model.add_object();
    REQUIRE(cutter != nullptr);
    REQUIRE(cutter->add_volume(make_cube(float(cutter_edge), float(cutter_edge), float(cutter_height)), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(cutter->add_instance() != nullptr);
    REQUIRE(body->instances.size() == 1);
    REQUIRE(body->instances.front() != nullptr);
    REQUIRE(cutter->volumes.size() == 1);
    REQUIRE(cutter->volumes.front() != nullptr);
    REQUIRE(cutter->instances.size() == 1);
    REQUIRE(cutter->instances.front() != nullptr);
    cutter->instances.front()->set_offset(Vec3d(3., 3., -1.));

    REQUIRE(body->volumes.size() == 1);
    REQUIRE(body->volumes.front() != nullptr);
    REQUIRE(body->make_boolean(cutter, operation));
    REQUIRE(body->volumes.size() == 1);
    REQUIRE(body->volumes.front() != nullptr);
    REQUIRE(body->volumes.front()->is_model_part());

    const double body_volume = body_edge * body_edge * body_edge;
    const double cutter_volume = cutter_edge * cutter_edge * cutter_height;
    const double overlap_volume = cutter_edge * cutter_edge * overlap_height;
    const double expected_volume = operation == "A_NOT_B" ? body_volume - overlap_volume
                                                            : body_volume + cutter_volume - overlap_volume;
    const TriangleMesh result_mesh = body->volumes.front()->mesh();
    REQUIRE_FALSE(result_mesh.its.vertices.empty());
    REQUIRE_FALSE(result_mesh.its.indices.empty());
    for (const Vec3f &vertex : result_mesh.its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : result_mesh.its.indices) {
        REQUIRE(face[0] >= 0);
        REQUIRE(face[1] >= 0);
        REQUIRE(face[2] >= 0);
        REQUIRE(static_cast<size_t>(face[0]) < result_mesh.its.vertices.size());
        REQUIRE(static_cast<size_t>(face[1]) < result_mesh.its.vertices.size());
        REQUIRE(static_cast<size_t>(face[2]) < result_mesh.its.vertices.size());
    }
    const double actual_volume = std::abs(static_cast<double>(its_volume(result_mesh.its)));
    CHECK_THAT(actual_volume, Catch::Matchers::WithinRel(expected_volume, 2e-3));

    const TriangleMesh world_mesh = body->raw_mesh();
    const BoundingBoxf3 bounds = world_mesh.bounding_box();
    CHECK(bounds.min.allFinite());
    CHECK(bounds.max.allFinite());
    CHECK(bounds.min.x() <= 0.001f);
    CHECK(bounds.min.y() <= 0.001f);
    CHECK(bounds.max.x() >= 9.999f);
    CHECK(bounds.max.y() >= 9.999f);
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("ModelObject boolean rejects a multi-volume source without mutation", "[Model][ModelLifecycle4][ModelBoolean]")
{
    Model model;
    ModelObject *body = model.add_object();
    REQUIRE(body != nullptr);
    REQUIRE(body->add_volume(make_cube(10.f, 10.f, 10.f), ModelVolumeType::MODEL_PART, false) != nullptr);
    TriangleMesh second = make_cube(2.f, 2.f, 2.f);
    second.translate(Vec3f(20.f, 0.f, 0.f));
    REQUIRE(body->add_volume(std::move(second), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(body->add_instance() != nullptr);

    REQUIRE(body->volumes.size() == 2);
    REQUIRE(body->volumes[0] != nullptr);
    REQUIRE(body->volumes[1] != nullptr);
    const ObjectID first_id = body->volumes[0]->id();
    const ObjectID second_id = body->volumes[1]->id();
    const indexed_triangle_set first_its = body->volumes[0]->mesh().its;
    const indexed_triangle_set second_its = body->volumes[1]->mesh().its;
    TriangleMesh before_world = body->raw_mesh();
    const double source_volume = std::abs(static_cast<double>(its_volume(before_world.its)));

    ModelObject *cutter = model.add_object();
    REQUIRE(cutter != nullptr);
    REQUIRE(cutter->add_volume(make_cube(4.f, 4.f, 12.f), ModelVolumeType::MODEL_PART, false) != nullptr);
    REQUIRE(cutter->add_instance() != nullptr);
    REQUIRE(body->instances.size() == 1);
    REQUIRE(body->instances.front() != nullptr);
    REQUIRE(cutter->volumes.size() == 1);
    REQUIRE(cutter->volumes.front() != nullptr);
    REQUIRE(cutter->instances.size() == 1);
    REQUIRE(cutter->instances.front() != nullptr);
    cutter->instances.front()->set_offset(Vec3d(3., 3., -1.));

    CHECK_FALSE(body->make_boolean(cutter, "A_NOT_B"));
    REQUIRE(body->volumes.size() == 2);
    REQUIRE(body->volumes[0] != nullptr);
    REQUIRE(body->volumes[1] != nullptr);
    CHECK(body->volumes[0]->id() == first_id);
    CHECK(body->volumes[1]->id() == second_id);
    const indexed_triangle_set &after_first = body->volumes[0]->mesh().its;
    const indexed_triangle_set &after_second = body->volumes[1]->mesh().its;
    REQUIRE(after_first.vertices.size() == first_its.vertices.size());
    REQUIRE(after_first.indices.size() == first_its.indices.size());
    REQUIRE(after_second.vertices.size() == second_its.vertices.size());
    REQUIRE(after_second.indices.size() == second_its.indices.size());
    for (size_t i = 0; i < first_its.vertices.size(); ++i)
        for (int axis = 0; axis < 3; ++axis)
            CHECK_THAT(static_cast<double>(after_first.vertices[i][axis]),
                       Catch::Matchers::WithinAbs(static_cast<double>(first_its.vertices[i][axis]), 0.));
    for (size_t i = 0; i < first_its.indices.size(); ++i)
        for (int axis = 0; axis < 3; ++axis)
            REQUIRE(after_first.indices[i][axis] == first_its.indices[i][axis]);
    for (size_t i = 0; i < second_its.vertices.size(); ++i)
        for (int axis = 0; axis < 3; ++axis)
            CHECK_THAT(static_cast<double>(after_second.vertices[i][axis]),
                       Catch::Matchers::WithinAbs(static_cast<double>(second_its.vertices[i][axis]), 0.));
    for (size_t i = 0; i < second_its.indices.size(); ++i)
        for (int axis = 0; axis < 3; ++axis)
            REQUIRE(after_second.indices[i][axis] == second_its.indices[i][axis]);
    TriangleMesh after_world = body->raw_mesh();
    CHECK_THAT(std::abs(static_cast<double>(its_volume(after_world.its))), Catch::Matchers::WithinRel(source_volume, 1e-6));
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model speed and material state feed public process heuristics", "[Model][ModelLifecycle5][ModelProcessHeuristics]")
{
    const GlobalSpeedMap saved_speed_map = Model::printSpeedMap;
    const std::map<size_t, ExtruderParams> saved_extruder_params = Model::extruderParamsMap;
    ScopeGuard restore_model_static_state([&]() {
        Model::printSpeedMap = saved_speed_map;
        Model::extruderParamsMap = saved_extruder_params;
    });

    const auto [maximum_key, global_maximum, object_maximum] = GENERATE(
        table<const char *, double, double>({
            { "inner_wall_speed", 160., 96. },
            { "outer_wall_speed", 160., 96. },
            { "sparse_infill_speed", 160., 96. },
            { "internal_solid_infill_speed", 160., 96. },
            { "top_surface_speed", 160., 96. },
            { "support_speed", 160., 96. },
        }));
    CAPTURE(maximum_key);

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_key_value("printable_area", new ConfigOptionPoints{
        Vec2d(0., 0.), Vec2d(100., 0.), Vec2d(100., 100.), Vec2d(0., 100.)
    });
    config.set_deserialize_strict({
        { "inner_wall_speed", "40" },
        { "outer_wall_speed", "55" },
        { "sparse_infill_speed", "70" },
        { "internal_solid_infill_speed", "85" },
        { "top_surface_speed", "95" },
        { "support_speed", "110" },
        { "nozzle_temperature", "240,210" },
    });
    config.set_key_value(maximum_key, new ConfigOptionFloatsNullable{ global_maximum });
    config.set_key_value("filament_type", new ConfigOptionStrings({ "PETG", "PLA" }));
    PrintConfig print_config = PrintConfig::defaults();
    print_config.bed_exclude_area.values.clear();
    Model::setPrintSpeedTable(config, print_config);
    Model::setExtruderParams(config, 2);

    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *petg = object->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(petg != nullptr);
    ModelVolume *pla = object->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(pla != nullptr);
    petg->config.set("extruder", 1);
    pla->config.set("extruder", 2);

    // Each row makes one of the six explicit global speed keys the independently
    // known maximum, so every aggregation branch is observable.
    CHECK_THAT(Model::findMaxSpeed(object), Catch::Matchers::WithinAbs(global_maximum, 1e-9));
    DynamicPrintConfig object_config;
    object_config.set_deserialize_strict({
        { "inner_wall_speed", "31" },
        { "outer_wall_speed", "32" },
        { "sparse_infill_speed", "33" },
        { "internal_solid_infill_speed", "34" },
        { "top_surface_speed", "35" },
        { "support_speed", "36" },
        { "small_perimeter_speed", "20" },
        { "small_support_perimeter_speed", "25" },
    });
    object->config.assign_config(object_config);
    object->config.set_key_value(maximum_key, new ConfigOptionFloatsNullable{ object_maximum });
    CHECK_THAT(Model::findMaxSpeed(object), Catch::Matchers::WithinAbs(object_maximum, 1e-9));

    // PETG and PLA have distinct public material thermal-length contracts; the group
    // overload must retain the shortest member rather than an insertion-order value.
    CHECK_THAT(Model::getThermalLength(petg), Catch::Matchers::WithinAbs(100., 1e-9));
    CHECK_THAT(Model::getThermalLength(pla), Catch::Matchers::WithinAbs(200., 1e-9));
    CHECK_THAT(Model::getThermalLength(std::vector<ModelVolume *>{ petg, pla }),
               Catch::Matchers::WithinAbs(100., 1e-9));
    CHECK_THAT(Model::getThermalLength(std::vector<ModelVolume *>{ pla, petg, nullptr }),
               Catch::Matchers::WithinAbs(100., 1e-9));
    CHECK_THAT(Model::getThermalLength(std::vector<ModelVolume *>{ nullptr, pla }),
               Catch::Matchers::WithinAbs(200., 1e-9));
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model reusable collection detaches volumes and preserves ownership metadata", "[Model][ModelLifecycle6][ModelReusableLifecycle]")
{
    Model model;
    ModelMaterial *material = model.add_material("reusable-material");
    REQUIRE(material != nullptr);
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *part = object->add_volume(make_cube(4., 4., 4.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(part != nullptr);
    ModelVolume *modifier = object->add_volume(make_cube(2., 2., 2.), ModelVolumeType::PARAMETER_MODIFIER, false);
    REQUIRE(modifier != nullptr);
    REQUIRE(object->add_instance() != nullptr);
    const ObjectID part_id = part->id();
    const ObjectID modifier_id = modifier->id();

    REQUIRE(material->get_model() == &model);
    REQUIRE(object->get_model() == &model);
    REQUIRE(object->instances.size() == 1);
    REQUIRE(object->instances.front() != nullptr);
    REQUIRE(object->instances.front()->get_object() == object);
    REQUIRE(part->get_object() == object);
    REQUIRE(modifier->get_object() == object);

    const ModelVolumePtrs original_volumes{ part, modifier };
    const ModelObjectPtrs original_objects{ object };
    // collect_reusable_objects transfers raw pointers without deleting them. Restore
    // the exact original owners on every exit so retained-ownership mutants cannot
    // create duplicate owners or double-delete the detached objects.
    ScopeGuard restore_ownership([&]() {
        object->volumes = original_volumes;
        model.objects = original_objects;
    });

    std::vector<ObjectBase *> reusable;
    model.collect_reusable_objects(reusable);

    REQUIRE(model.objects.empty());
    REQUIRE(reusable.size() == 3);
    CHECK(reusable[0] == object);
    CHECK(reusable[1] == part);
    CHECK(reusable[2] == modifier);
    CHECK(object->volumes.empty());
    REQUIRE(object->volume_ids.size() == 2);
    CHECK(object->volume_ids[0] == part_id);
    CHECK(object->volume_ids[1] == modifier_id);
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model repaired mesh error counts aggregate each stored diagnostic", "[Model][ModelLifecycle7][ModelRepairedErrors]")
{
    const auto mesh_with_errors = [](const RepairedMeshErrors &errors) {
        TriangleMesh source = make_cube(4., 4., 4.);
        indexed_triangle_set its = source.its;
        return TriangleMesh(std::move(its), errors);
    };

    RepairedMeshErrors first_errors;
    first_errors.degenerate_facets = 1;
    first_errors.edges_fixed = 2;
    first_errors.facets_removed = 3;
    first_errors.facets_reversed = 4;
    first_errors.backwards_edges = 5;
    RepairedMeshErrors second_errors;
    second_errors.facets_reversed = 2;

    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *first = object->add_volume(mesh_with_errors(first_errors), ModelVolumeType::MODEL_PART, false);
    REQUIRE(first != nullptr);
    ModelVolume *second = object->add_volume(mesh_with_errors(second_errors), ModelVolumeType::MODEL_PART, false);
    REQUIRE(second != nullptr);

    REQUIRE(object->volumes.size() == 2);
    CHECK(first->get_repaired_errors_count() == 15);
    CHECK(second->get_repaired_errors_count() == 2);
    CHECK(object->get_repaired_errors_count(0) == 15);
    CHECK(object->get_repaired_errors_count(1) == 2);
    CHECK(object->get_repaired_errors_count() == 17);
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model unit heuristics distinguish cut groups and unrestricted conversion", "[Model][ModelLifecycle8][ModelUnitConversion]")
{
    Model only_small_cut;
    ModelObject *small_cut_object = only_small_cut.add_object();
    REQUIRE(small_cut_object != nullptr);
    REQUIRE(small_cut_object->add_volume(make_cube(1., 1., 1.), ModelVolumeType::MODEL_PART, false) != nullptr);
    small_cut_object->cut_id = CutObjectBase(ObjectID(7001), 1, 0);
    CHECK(only_small_cut.looks_like_imperial_units());

    Model mixed_cut_group;
    ModelObject *small_part = mixed_cut_group.add_object();
    REQUIRE(small_part != nullptr);
    REQUIRE(small_part->add_volume(make_cube(1., 1., 1.), ModelVolumeType::MODEL_PART, false) != nullptr);
    small_part->cut_id = CutObjectBase(ObjectID(7002), 1, 0);
    ModelObject *large_part = mixed_cut_group.add_object();
    REQUIRE(large_part != nullptr);
    REQUIRE(large_part->add_volume(make_cube(3., 3., 3.), ModelVolumeType::MODEL_PART, false) != nullptr);
    large_part->cut_id = CutObjectBase(ObjectID(7002), 1, 0);
    CHECK_FALSE(mixed_cut_group.looks_like_imperial_units());

    Model imperial;
    ModelObject *imperial_object = imperial.add_object();
    REQUIRE(imperial_object != nullptr);
    ModelVolume *imperial_volume = imperial_object->add_volume(make_cube(3., 3., 3.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(imperial_volume != nullptr);
    REQUIRE(imperial_volume->get_convex_hull_shared_ptr() != nullptr);
    imperial.convert_from_imperial_units(false);
    CHECK_THAT(imperial_volume->mesh().bounding_box().size().x(), Catch::Matchers::WithinAbs(76.2, 1e-4));
    CHECK(imperial_volume->source.is_converted_from_inches);

    Model metric;
    ModelObject *metric_object = metric.add_object();
    REQUIRE(metric_object != nullptr);
    ModelVolume *metric_volume = metric_object->add_volume(make_cube(.3, .3, .3), ModelVolumeType::MODEL_PART, false);
    REQUIRE(metric_volume != nullptr);
    REQUIRE(metric_volume->get_convex_hull_shared_ptr() != nullptr);
    metric.convert_from_meters(false);
    CHECK_THAT(metric_volume->mesh().bounding_box().size().x(), Catch::Matchers::WithinAbs(300., 1e-3));
    CHECK(metric_volume->source.is_converted_from_meters);
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Model instance auto brim width varies with adhesion at fixed speed and geometry", "[Model][ModelLifecycle9][ModelAutoBrim]")
{
    const GlobalSpeedMap saved_speed_map = Model::printSpeedMap;
    const std::map<size_t, ExtruderParams> saved_extruder_params = Model::extruderParamsMap;
    ScopeGuard restore_model_static_state([&]() {
        Model::printSpeedMap = saved_speed_map;
        Model::extruderParamsMap = saved_extruder_params;
    });
    Model::printSpeedMap = {};
    Model::printSpeedMap.maxSpeed = 100.;
    Model::printSpeedMap.perimeterSpeed = 100.;
    Model::printSpeedMap.externalPerimeterSpeed = 100.;
    Model::printSpeedMap.infillSpeed = 100.;
    Model::printSpeedMap.solidInfillSpeed = 100.;
    Model::printSpeedMap.topSolidInfillSpeed = 100.;
    Model::printSpeedMap.supportSpeed = 100.;
    Model::printSpeedMap.smallPerimeterSpeed = 100.;
    Model::printSpeedMap.smallSupportPerimeterSpeed = 100.;
    Model::extruderParamsMap.clear();

    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    REQUIRE(object->add_volume(make_cube(2., 2., 100.), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelInstance *instance = object->add_instance();
    REQUIRE(instance != nullptr);

    const double narrow_brim = instance->get_auto_brim_width(0., 0.225);
    const double wide_brim = instance->get_auto_brim_width(0., 1.);
    CHECK_THAT(narrow_brim, Catch::Matchers::WithinAbs(0., 1e-9));
    CHECK_THAT(wide_brim, Catch::Matchers::WithinAbs(3. * std::sqrt(2.), 1e-9));
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Copying a model object through Model preserves owned volumes and instances", "[Model][ModelLifecycle10][ModelOwnership][ModelCopy]")
{
    Model model;
    ModelObject *source = model.add_object("copy-source", "source.stl", make_cube(4., 5., 6.));
    REQUIRE(source != nullptr);
    REQUIRE(source->volumes.size() == 1);
    REQUIRE(source->volumes.front() != nullptr);
    REQUIRE(source->add_instance() != nullptr);
    ModelInstance *second = source->add_instance();
    REQUIRE(second != nullptr);
    second->set_offset(Vec3d(20., 3., 1.));
    const ObjectID object_id = source->id();
    const ObjectID volume_id = source->volumes.front()->id();
    const Vec3d second_offset = second->get_offset();

    // Model::add_object is the public ownership/copy API: the clone receives
    // distinct IDs, remains parented by this Model, and leaves the source intact.
    ModelObject *copy = model.add_object(*source);

    REQUIRE(copy != nullptr);
    REQUIRE(copy != source);
    REQUIRE(copy->id() != object_id);
    REQUIRE(copy->volumes.size() == 1);
    REQUIRE(copy->instances.size() == 2);
    REQUIRE(copy->volumes.front() != nullptr);
    REQUIRE(copy->instances.front() != nullptr);
    REQUIRE(copy->instances.back() != nullptr);
    CHECK(copy->name == "copy-source");
    CHECK(copy->input_file == "source.stl");
    CHECK(copy->volumes.front()->id() != volume_id);
    CHECK(copy->volumes.front()->get_object() == copy);
    CHECK(copy->instances.front()->get_object() == copy);
    CHECK(copy->instances.back()->get_object() == copy);
    CHECK(copy->instances.back()->get_offset().isApprox(second_offset, 1e-9));
    CHECK(copy->get_model() == &model);
    CHECK(source->get_model() == &model);
    CHECK(source->volumes.size() == 1);
    CHECK(source->instances.size() == 2);
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Named object insertion keeps source mesh geometry and records volume metadata", "[Model][ModelLifecycle11][ModelOwnership][ModelGeometry]")
{
    const TriangleMesh input = make_cube(4., 5., 6.);
    const BoundingBoxf3 input_box = input.bounding_box();
    TriangleMesh input_for_volume = input;
    const double input_volume = std::abs(static_cast<double>(input_for_volume.volume()));

    const std::string source_path = (boost::filesystem::path("input") / "source.stl").string();
    Model model;
    ModelObject *object = model.add_object("named-part", source_path.c_str(), input);
    REQUIRE(object != nullptr);
    REQUIRE(object->volumes.size() == 1);
    const ModelVolume *volume = object->volumes.front();
    REQUIRE(volume != nullptr);

    CHECK(object->instances.empty());
    CHECK(object->name == "named-part");
    CHECK(object->input_file == source_path);
    CHECK(volume->name == "named-part");
    CHECK(volume->source.input_file == source_path);
    CHECK(volume->source.object_idx == 0);
    CHECK(volume->source.volume_idx == 0);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
    CHECK(object->config.extruder() == 1);
    TriangleMesh volume_mesh = volume->mesh();
    REQUIRE_FALSE(volume_mesh.its.vertices.empty());
    REQUIRE_FALSE(volume_mesh.its.indices.empty());
    for (const Vec3f &vertex : volume_mesh.its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : volume_mesh.its.indices) {
        REQUIRE(face.minCoeff() >= 0);
        REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < volume_mesh.its.vertices.size());
    }
    CHECK_THAT(std::abs(static_cast<double>(volume_mesh.volume())),
               Catch::Matchers::WithinAbs(input_volume, 1e-5));
    CHECK_THAT(input.bounding_box().min.x(), Catch::Matchers::WithinAbs(input_box.min.x(), 1e-6));
    CHECK_THAT(input.bounding_box().max.y(), Catch::Matchers::WithinAbs(input_box.max.y(), 1e-6));
}

} // namespace model_lifecycle_contracts

namespace model_lifecycle_contracts {

TEST_CASE("Shifting painted filament states moves only states at or above the threshold", "[Model][ModelLifecycle12][ModelPainting][ModelOwnership]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *volume = object->add_volume(make_cube(4., 4., 4.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);

    REQUIRE(volume->mesh().its.indices.size() >= 3);
    REQUIRE_FALSE(volume->mesh().its.vertices.empty());
    for (const Vec3f &vertex : volume->mesh().its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : volume->mesh().its.indices) {
        REQUIRE(face.minCoeff() >= 0);
        REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < volume->mesh().its.vertices.size());
    }
    TriangleSelector selector(volume->mesh());
    selector.set_facet(0, EnforcerBlockerType::Extruder2);
    selector.set_facet(1, EnforcerBlockerType::Extruder3);
    selector.set_facet(2, EnforcerBlockerType::Extruder4);
    REQUIRE(volume->mmu_segmentation_facets.set(selector));
    REQUIRE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder2));
    REQUIRE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder3));
    REQUIRE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder4));

    volume->mmu_segmentation_facets.shift_states_above(*volume, EnforcerBlockerType::Extruder3, 2);

    CHECK(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder2));
    CHECK_FALSE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder3));
    CHECK_FALSE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder4));
    CHECK(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder5));
    CHECK(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder6));
    CHECK(volume->mmu_segmentation_facets.get_facets(*volume, EnforcerBlockerType::Extruder2).indices.size() == 1);
    CHECK(volume->mmu_segmentation_facets.get_facets(*volume, EnforcerBlockerType::Extruder5).indices.size() == 1);
    CHECK(volume->mmu_segmentation_facets.get_facets(*volume, EnforcerBlockerType::Extruder6).indices.size() == 1);
}

} // namespace model_lifecycle_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Splitting a painted disconnected model restores component facet state", "[Model][ModelPaintGeometry1][ModelSplit][ModelPainting]")
{
    Model model;
    ModelObject *source = model.add_object();
    REQUIRE(source != nullptr);
    source->name = "painted-disconnected";
    source->config.set("extruder", 1);
    TriangleMesh disconnected = make_cube(10, 10, 10);
    TriangleMesh second = make_cube(10, 10, 10);
    second.translate(Vec3f(30, 0, 0));
    disconnected.merge(second);
    ModelVolume *volume = source->add_volume(std::move(disconnected), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);
    volume->name = "painted-volume";
    volume->source.input_file = "painted-disconnected.stl";
    volume->config.set("extruder", 2);
    REQUIRE(source->add_instance() != nullptr);

    REQUIRE(volume->mesh().its.indices.size() >= 1);
    REQUIRE_FALSE(volume->mesh().its.vertices.empty());
    for (const Vec3f &vertex : volume->mesh().its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : volume->mesh().its.indices) {
        REQUIRE(face.minCoeff() >= 0);
        REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < volume->mesh().its.vertices.size());
    }
    TriangleSelector selector(volume->mesh());
    selector.set_facet(0, EnforcerBlockerType::Extruder2);
    REQUIRE(volume->mmu_segmentation_facets.set(selector));
    REQUIRE(volume->mmu_segmentation_facets.has_facets(*volume, EnforcerBlockerType::Extruder2));

    ModelObjectPtrs outputs;
    source->split(&outputs, true);
    REQUIRE(outputs.size() == 2);
    for (ModelObject *output : outputs) {
        REQUIRE(output != nullptr);
        REQUIRE(output->instances.size() == 1);
        REQUIRE(output->instances.front() != nullptr);
        REQUIRE(output->volumes.size() == 1);
        REQUIRE(output->volumes.front() != nullptr);
        REQUIRE_FALSE(output->volumes.front()->mesh().its.vertices.empty());
        REQUIRE_FALSE(output->volumes.front()->mesh().its.indices.empty());
        const auto bounds = output->instance_bounding_box(0);
        REQUIRE(bounds.min.allFinite());
        REQUIRE(bounds.max.allFinite());
    }
    std::sort(outputs.begin(), outputs.end(), [](const ModelObject *lhs, const ModelObject *rhs) {
        return lhs->instance_bounding_box(0).min.x() < rhs->instance_bounding_box(0).min.x();
    });

    CHECK_THAT(outputs[0]->instance_bounding_box(0).min.x(), Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(outputs[0]->instance_bounding_box(0).max.x(), Catch::Matchers::WithinAbs(10., 1e-5));
    CHECK_THAT(outputs[1]->instance_bounding_box(0).min.x(), Catch::Matchers::WithinAbs(30., 1e-5));
    CHECK_THAT(outputs[1]->instance_bounding_box(0).max.x(), Catch::Matchers::WithinAbs(40., 1e-5));
    for (ModelObject *output : outputs) {
        REQUIRE(dynamic_cast<const ConfigOptionInt *>(output->config.option("extruder")) != nullptr);
        CHECK(output->config.extruder() == 2);
        CHECK_FALSE(output->volumes.front()->config.has("extruder"));
        CHECK(output->volumes.front()->source.input_file.empty());
    }
    CHECK(outputs[0]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::Extruder2));
    CHECK_FALSE(outputs[1]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::Extruder2));
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Splitting a multi-volume model copies per-volume facet state and configuration", "[Model][ModelPaintGeometry2][ModelSplit][ModelPainting]")
{
    Model model;
    ModelObject *source = model.add_object();
    REQUIRE(source != nullptr);
    source->name = "painted-multivolume";
    source->config.set("extruder", 1);
    ModelVolume *left = source->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    ModelVolume *right = source->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    REQUIRE(left != nullptr);
    REQUIRE(right != nullptr);
    left->name = "left";
    right->name = "right";
    left->source.input_file = "left.stl";
    right->source.input_file = "right.stl";
    right->set_offset(Vec3d(30., 0., 0.));
    left->config.set("extruder", 2);
    right->config.set("extruder", 3);
    REQUIRE(source->add_instance() != nullptr);

    REQUIRE(left->mesh().its.indices.size() >= 8);
    REQUIRE(right->mesh().its.indices.size() >= 8);
    for (const ModelVolume *volume : std::array<const ModelVolume *, 2>{left, right}) {
        REQUIRE_FALSE(volume->mesh().its.vertices.empty());
        for (const Vec3f &vertex : volume->mesh().its.vertices)
            REQUIRE(vertex.allFinite());
        for (const Vec3i32 &face : volume->mesh().its.indices) {
            REQUIRE(face.minCoeff() >= 0);
            REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < volume->mesh().its.vertices.size());
        }
    }
    TriangleSelector left_support(left->mesh());
    left_support.set_facet(0, EnforcerBlockerType::ENFORCER);
    REQUIRE(left->supported_facets.set(left_support));
    TriangleSelector left_seam(left->mesh());
    left_seam.set_facet(1, EnforcerBlockerType::BLOCKER);
    REQUIRE(left->seam_facets.set(left_seam));
    TriangleSelector left_material(left->mesh());
    left_material.set_facet(2, EnforcerBlockerType::Extruder2);
    REQUIRE(left->mmu_segmentation_facets.set(left_material));
    TriangleSelector left_fuzzy(left->mesh());
    left_fuzzy.set_facet(3, EnforcerBlockerType::ENFORCER);
    REQUIRE(left->fuzzy_skin_facets.set(left_fuzzy));

    TriangleSelector right_support(right->mesh());
    right_support.set_facet(4, EnforcerBlockerType::ENFORCER);
    REQUIRE(right->supported_facets.set(right_support));
    TriangleSelector right_seam(right->mesh());
    right_seam.set_facet(5, EnforcerBlockerType::BLOCKER);
    REQUIRE(right->seam_facets.set(right_seam));
    TriangleSelector right_material(right->mesh());
    right_material.set_facet(6, EnforcerBlockerType::Extruder3);
    REQUIRE(right->mmu_segmentation_facets.set(right_material));
    TriangleSelector right_fuzzy(right->mesh());
    right_fuzzy.set_facet(7, EnforcerBlockerType::ENFORCER);
    REQUIRE(right->fuzzy_skin_facets.set(right_fuzzy));

    REQUIRE(left->supported_facets.has_facets(*left, EnforcerBlockerType::ENFORCER));
    REQUIRE(left->seam_facets.has_facets(*left, EnforcerBlockerType::BLOCKER));
    REQUIRE(left->mmu_segmentation_facets.has_facets(*left, EnforcerBlockerType::Extruder2));
    REQUIRE(left->fuzzy_skin_facets.has_facets(*left, EnforcerBlockerType::ENFORCER));
    REQUIRE(right->supported_facets.has_facets(*right, EnforcerBlockerType::ENFORCER));
    REQUIRE(right->seam_facets.has_facets(*right, EnforcerBlockerType::BLOCKER));
    REQUIRE(right->mmu_segmentation_facets.has_facets(*right, EnforcerBlockerType::Extruder3));
    REQUIRE(right->fuzzy_skin_facets.has_facets(*right, EnforcerBlockerType::ENFORCER));

    ModelObjectPtrs outputs;
    source->split(&outputs, false);
    REQUIRE(outputs.size() == 2);
    for (ModelObject *output : outputs) {
        REQUIRE(output != nullptr);
        REQUIRE(output->instances.size() == 1);
        REQUIRE(output->instances.front() != nullptr);
        REQUIRE(output->volumes.size() == 1);
        REQUIRE(output->volumes.front() != nullptr);
        REQUIRE_FALSE(output->volumes.front()->mesh().its.vertices.empty());
        REQUIRE_FALSE(output->volumes.front()->mesh().its.indices.empty());
        const auto bounds = output->instance_bounding_box(0);
        REQUIRE(bounds.min.allFinite());
        REQUIRE(bounds.max.allFinite());
    }
    std::sort(outputs.begin(), outputs.end(), [](const ModelObject *lhs, const ModelObject *rhs) {
        return lhs->instance_bounding_box(0).min.x() < rhs->instance_bounding_box(0).min.x();
    });

    CHECK(outputs[0]->volumes.front()->name == "left");
    CHECK(outputs[1]->volumes.front()->name == "right");
    CHECK_THAT(outputs[0]->instance_bounding_box(0).min.x(), Catch::Matchers::WithinAbs(0., 1e-5));
    CHECK_THAT(outputs[0]->instance_bounding_box(0).max.x(), Catch::Matchers::WithinAbs(10., 1e-5));
    CHECK_THAT(outputs[1]->instance_bounding_box(0).min.x(), Catch::Matchers::WithinAbs(30., 1e-5));
    CHECK_THAT(outputs[1]->instance_bounding_box(0).max.x(), Catch::Matchers::WithinAbs(40., 1e-5));
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(outputs[0]->config.option("extruder")) != nullptr);
    CHECK(outputs[0]->config.extruder() == 2);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(outputs[1]->config.option("extruder")) != nullptr);
    CHECK(outputs[1]->config.extruder() == 3);
    CHECK_FALSE(outputs[0]->volumes.front()->config.has("extruder"));
    CHECK_FALSE(outputs[1]->volumes.front()->config.has("extruder"));
    CHECK(outputs[0]->volumes.front()->source.input_file.empty());
    CHECK(outputs[1]->volumes.front()->source.input_file.empty());
    CHECK(outputs[0]->volumes.front()->get_offset().isApprox(Vec3d::Zero(), 1e-6));
    CHECK(outputs[1]->volumes.front()->get_offset().isApprox(Vec3d::Zero(), 1e-6));
    CHECK(outputs[0]->volumes.front()->supported_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::ENFORCER));
    CHECK(outputs[0]->volumes.front()->seam_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::BLOCKER));
    CHECK(outputs[0]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::Extruder2));
    CHECK(outputs[0]->volumes.front()->fuzzy_skin_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::ENFORCER));
    CHECK(outputs[1]->volumes.front()->supported_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::ENFORCER));
    CHECK(outputs[1]->volumes.front()->seam_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::BLOCKER));
    CHECK(outputs[1]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::Extruder3));
    CHECK(outputs[1]->volumes.front()->fuzzy_skin_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::ENFORCER));
    CHECK_FALSE(outputs[0]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[0]->volumes.front(), EnforcerBlockerType::Extruder3));
    CHECK_FALSE(outputs[1]->volumes.front()->mmu_segmentation_facets.has_facets(
        *outputs[1]->volumes.front(), EnforcerBlockerType::Extruder2));
    // Each category uses different triangle indices on the two source volumes.
    // Verify that copying keeps those indices paired with the correct geometry.
    const std::array<const ModelVolume *, 2> originals{left, right};
    for (size_t idx = 0; idx < originals.size(); ++idx) {
        const ModelVolume &actual = *outputs[idx]->volumes.front();
        const ModelVolume &expected = *originals[idx];
        CHECK(actual.supported_facets.equals(expected.supported_facets));
        CHECK(actual.seam_facets.equals(expected.seam_facets));
        CHECK(actual.mmu_segmentation_facets.equals(expected.mmu_segmentation_facets));
        CHECK(actual.fuzzy_skin_facets.equals(expected.fuzzy_skin_facets));
    }
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {
namespace {

struct FacetAreaCentroid {
    double area { 0. };
    Vec3d  centroid { Vec3d::Zero() };
};


FacetAreaCentroid facet_area_centroid(const indexed_triangle_set &its)
{
    FacetAreaCentroid result;
    for (const Vec3f &vertex : its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : its.indices) {
        for (int corner = 0; corner < 3; ++corner) {
            REQUIRE(face[corner] >= 0);
            REQUIRE(static_cast<size_t>(face[corner]) < its.vertices.size());
        }
        const Vec3d a = its.vertices[face[0]].cast<double>();
        const Vec3d b = its.vertices[face[1]].cast<double>();
        const Vec3d c = its.vertices[face[2]].cast<double>();
        const double area = (b - a).cross(c - a).norm() * 0.5;
        result.area += area;
        result.centroid += area * (a + b + c) / 3.;
    }
    if (result.area > 0.)
        result.centroid /= result.area;
    return result;
}

double triangle_area(const std::array<Vec3f, 3> &points)
{
    return (points[1] - points[0]).cross(points[2] - points[0]).norm() * 0.5;
}

} // namespace
} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("OBJ vertex colors assign semantic regions to filament facets", "[Model][ModelPaintGeometry3][ModelGapContracts]")
{
    auto check_triangle = [](const std::array<Vec3f, 3> &points, const std::array<unsigned char, 3> &colors) {
        CAPTURE(colors[0], colors[1], colors[2]);
        indexed_triangle_set its;
        its.vertices.assign(points.begin(), points.end());
        its.indices.emplace_back(0, 1, 2);
        std::vector<unsigned char> vertex_colors(colors.begin(), colors.end());

        Model model;
        ModelObject *object = model.add_object();
        REQUIRE(object != nullptr);
        ModelVolume *volume = object->add_volume(TriangleMesh(std::move(its)), ModelVolumeType::MODEL_PART, false);
        REQUIRE(volume != nullptr);
        REQUIRE(facet_area_centroid(volume->mesh().its).area > 0.);
        REQUIRE(Model::obj_import_vertex_color_deal(vertex_colors, 1, &model));
        REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
        CHECK(object->config.extruder() == 1);
        REQUIRE(dynamic_cast<const ConfigOptionInt *>(volume->config.option("extruder")) != nullptr);
        CHECK(volume->config.extruder() == 1);

        if (colors[0] <= 1 && colors[1] <= 1 && colors[2] <= 1) {
            CHECK_FALSE(volume->is_mm_painted());
            CHECK(volume->mmu_segmentation_facets.get_facets(*volume, EnforcerBlockerType::Extruder2).indices.empty());
            return;
        }

        const double source_area = triangle_area(points);
        auto state = [&](EnforcerBlockerType type) {
            return facet_area_centroid(volume->mmu_segmentation_facets.get_facets(*volume, type));
        };
        auto check_region_corners = [&](unsigned char color) {
            const indexed_triangle_set facets =
                volume->mmu_segmentation_facets.get_facets(*volume, static_cast<EnforcerBlockerType>(color));
            const auto color_state = facet_area_centroid(facets);
            REQUIRE(color_state.area > 0.);
            std::array<bool, 3> includes_corner{};
            for (const Vec3i32 &triangle : facets.indices)
                for (int index = 0; index < 3; ++index) {
                    const Vec3d vertex = facets.vertices[triangle[index]].cast<double>();
                    for (size_t corner = 0; corner < points.size(); ++corner)
                        if ((vertex - points[corner].cast<double>()).norm() <= 1e-5)
                            includes_corner[corner] = true;
                }
            for (size_t corner = 0; corner < points.size(); ++corner) {
                if (colors[corner] == color)
                    CHECK(includes_corner[corner]);
                else
                    CHECK_FALSE(includes_corner[corner]);
            }
        };

        if (colors[0] == colors[1] && colors[1] == colors[2]) {
            const auto colored = state(static_cast<EnforcerBlockerType>(colors[0]));
            CHECK_THAT(colored.area, Catch::Matchers::WithinAbs(source_area, 1e-5));
            for (int extruder = 2; extruder <= 4; ++extruder)
                if (extruder != colors[0])
                    CHECK_THAT(state(static_cast<EnforcerBlockerType>(extruder)).area,
                               Catch::Matchers::WithinAbs(0., 1e-9));
            return;
        }

        if (colors[0] != colors[1] && colors[1] != colors[2] && colors[0] != colors[2]) {
            FacetAreaCentroid total;
            for (size_t corner = 0; corner < 3; ++corner) {
                const auto color_state = state(static_cast<EnforcerBlockerType>(colors[corner]));
                REQUIRE(color_state.area > 0.);
                total.area += color_state.area;
                check_region_corners(colors[corner]);
            }
            CHECK_THAT(total.area, Catch::Matchers::WithinAbs(source_area, 1e-5));
            return;
        }

        size_t singleton_corner = 0;
        if (colors[0] == colors[1]) singleton_corner = 2;
        else if (colors[1] == colors[2]) singleton_corner = 0;
        else singleton_corner = 1;
        unsigned char singleton_color = colors[singleton_corner];
        unsigned char repeated_color = colors[(singleton_corner + 1) % 3];
        const auto singleton = state(static_cast<EnforcerBlockerType>(singleton_color));
        const auto repeated = state(static_cast<EnforcerBlockerType>(repeated_color));
        REQUIRE(singleton.area > 0.);
        REQUIRE(repeated.area > 0.);
        check_region_corners(singleton_color);
        check_region_corners(repeated_color);
        CHECK(singleton.area < repeated.area);
        CHECK_THAT(singleton.area + repeated.area, Catch::Matchers::WithinAbs(source_area, 1e-5));
        CHECK_THAT(state(EnforcerBlockerType::Extruder4).area, Catch::Matchers::WithinAbs(0., 1e-9));
    };

    const std::array<Vec3f, 3> acute_triangle{ Vec3f(0.f, 0.f, 0.f), Vec3f(2.f, 0.f, 0.f), Vec3f(0.4f, 1.4f, 0.f) };
    check_triangle(acute_triangle, { 1, 1, 1 });
    check_triangle(acute_triangle, { 0, 0, 0 });
    check_triangle(acute_triangle, { 4, 4, 4 });
    check_triangle(acute_triangle, { 3, 2, 2 });
    check_triangle(acute_triangle, { 2, 3, 2 });
    check_triangle(acute_triangle, { 2, 2, 3 });

    const std::array<std::array<Vec3f, 3>, 3> distinct_shapes{{
        { Vec3f(0.f, 0.f, 0.f), Vec3f(2.f, 0.f, 0.f), Vec3f(-0.2f, 1.5f, 0.f) },
        { Vec3f(0.f, 0.f, 0.f), Vec3f(2.f, 0.f, 0.f), Vec3f(2.2f, 1.5f, 0.f) },
        { Vec3f(0.f, 0.f, 0.f), Vec3f(2.f, 0.f, 0.f), Vec3f(1.f, -0.8f, 0.f) }
    }};
    // The three fixtures put the obtuse corner at indices 0, 1, and 2 respectively.
    for (const auto &shape : distinct_shapes)
        check_triangle(shape, { 2, 3, 4 });
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("OBJ face colors leave unpainted facets in the default state", "[Model][ModelPaintGeometry8][ModelGapContracts]")
{
    TriangleMesh source = make_cube(2., 2., 2.);
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *volume = object->add_volume(TriangleMesh(source), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);
    REQUIRE(facet_area_centroid(volume->mesh().its).area > 0.);
    REQUIRE(source.its.indices.size() >= 2);
    REQUIRE(facet_area_centroid(source.its).area > 0.);
    std::vector<unsigned char> face_colors(source.its.indices.size(), 0);
    std::vector<Vec3d> expected_painted_centroids;
    double expected_painted_area = 0.;
    for (size_t face_idx = 0; face_idx < face_colors.size(); face_idx += 2) {
        face_colors[face_idx] = 2;
        const Vec3i32 face = source.its.indices[face_idx];
        const Vec3d a = source.its.vertices[face[0]].cast<double>();
        const Vec3d b = source.its.vertices[face[1]].cast<double>();
        const Vec3d c = source.its.vertices[face[2]].cast<double>();
        expected_painted_area += (b - a).cross(c - a).norm() * 0.5;
        expected_painted_centroids.emplace_back((a + b + c) / 3.);
    }

    REQUIRE(expected_painted_area > 0.);
    REQUIRE(Model::obj_import_face_color_deal(face_colors, 1, &model));

    const indexed_triangle_set painted_facets =
        volume->mmu_segmentation_facets.get_facets(*volume, EnforcerBlockerType::Extruder2);
    const auto painted = facet_area_centroid(painted_facets);
    CHECK_THAT(painted.area, Catch::Matchers::WithinAbs(expected_painted_area, 1e-5));
    CHECK(painted.area < facet_area_centroid(source.its).area);
    std::vector<bool> matched(expected_painted_centroids.size(), false);
    for (const Vec3i32 &face : painted_facets.indices) {
        const Vec3d a = painted_facets.vertices[face[0]].cast<double>();
        const Vec3d b = painted_facets.vertices[face[1]].cast<double>();
        const Vec3d c = painted_facets.vertices[face[2]].cast<double>();
        const Vec3d center = (a + b + c) / 3.;
        size_t matched_index = expected_painted_centroids.size();
        for (size_t i = 0; i < expected_painted_centroids.size(); ++i)
            if ((center - expected_painted_centroids[i]).norm() < 1e-5) {
                matched_index = i;
                break;
            }
        REQUIRE(matched_index < expected_painted_centroids.size());
        CHECK_FALSE(matched[matched_index]);
        matched[matched_index] = true;
    }
    CHECK(std::all_of(matched.begin(), matched.end(), [](bool value) { return value; }));
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(object->config.option("extruder")) != nullptr);
    CHECK(object->config.extruder() == 1);
    REQUIRE(dynamic_cast<const ConfigOptionInt *>(volume->config.option("extruder")) != nullptr);
    CHECK(volume->config.extruder() == 1);
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Volume affine transformation updates mesh and convex hull geometry", "[Model][ModelPaintGeometry4][ModelGapContracts]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *volume = object->add_volume(make_cube(2., 4., 6.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);

    const BoundingBoxf3 source_bounds = volume->mesh().bounding_box();
    const ObjectID old_id = volume->id();
    ModelInstance *instance = object->add_instance();
    REQUIRE(instance != nullptr);
    instance->set_rotation(Vec3d(0.2, 0.3, 0.));
    instance->set_scaling_factor(Vec3d(1.5, 2., 1.25));
    const BoundingBoxf3 expected_bounds =
        source_bounds.transformed(instance->get_transformation().get_matrix());

    // Bake a non-quarter-turn, nonuniform instance transform through the public
    // object API. The volume's transform_this_mesh overloads are protected.
    object->bake_xy_rotation_into_meshes(0);
    REQUIRE(object->volumes.size() == 1);
    REQUIRE(object->volumes.front() != nullptr);
    REQUIRE(object->instances.size() == 1);
    REQUIRE(object->instances.front() != nullptr);
    volume = object->volumes.front();
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    instance = object->instances.front();

    model_bounds_contracts::check_box(volume->mesh().bounding_box(), expected_bounds.min, expected_bounds.max);
    model_bounds_contracts::check_box(volume->get_convex_hull().bounding_box(), expected_bounds.min, expected_bounds.max);
    CHECK(volume->id() != old_id);
    model_bounds_contracts::check_vec3d(instance->get_scaling_factor(), Vec3d::Ones(), 1e-12);
    model_bounds_contracts::check_vec3d(instance->get_rotation(), Vec3d::Zero(), 1e-12);
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Direct meter conversion scales the volume and clears its offset", "[Model][ModelPaintGeometry5][ModelGapContracts]")
{
    Model model;
    CHECK_FALSE(model.looks_like_saved_in_meters());
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    ModelVolume *volume = object->add_volume(make_cube(0.1, 0.2, 0.3), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume != nullptr);
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    volume->set_offset(Vec3d(1., 2., 3.));
    CHECK(model.looks_like_saved_in_meters());
    const BoundingBoxf3 source_bounds = volume->mesh().bounding_box();
    Transform3d meter_scale = Transform3d::Identity();
    meter_scale.scale(Vec3d::Constant(1000.));
    const BoundingBoxf3 expected_bounds = source_bounds.transformed(meter_scale);

    volume->convert_from_meters();

    model_bounds_contracts::check_box(volume->mesh().bounding_box(), expected_bounds.min, expected_bounds.max, 1e-4);
    REQUIRE(volume->get_convex_hull_shared_ptr() != nullptr);
    model_bounds_contracts::check_box(volume->get_convex_hull().bounding_box(), expected_bounds.min, expected_bounds.max, 1e-4);
    model_bounds_contracts::check_vec3d(volume->get_offset(), Vec3d::Zero(), 1e-12);
    CHECK(volume->source.is_converted_from_meters);
    CHECK_FALSE(volume->source.is_converted_from_inches);
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Model fuzzy-skin query follows painted volume state", "[Model][ModelPaintGeometry6][ModelGapContracts]")
{
    Model model;
    ModelObject *plain = model.add_object();
    ModelObject *painted = model.add_object();
    REQUIRE(plain != nullptr);
    REQUIRE(painted != nullptr);
    REQUIRE(plain->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false) != nullptr);
    ModelVolume *painted_volume = painted->add_volume(make_cube(2., 2., 2.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(painted_volume != nullptr);

    CHECK_FALSE(model.is_fuzzy_skin_painted());
    REQUIRE(painted_volume->mesh().its.indices.size() >= 1);
    REQUIRE_FALSE(painted_volume->mesh().its.vertices.empty());
    for (const Vec3f &vertex : painted_volume->mesh().its.vertices)
        REQUIRE(vertex.allFinite());
    for (const Vec3i32 &face : painted_volume->mesh().its.indices) {
        REQUIRE(face.minCoeff() >= 0);
        REQUIRE(static_cast<std::size_t>(face.maxCoeff()) < painted_volume->mesh().its.vertices.size());
    }
    TriangleSelector selector(painted_volume->mesh());
    selector.set_facet(0, EnforcerBlockerType::FUZZY_SKIN);
    REQUIRE(painted_volume->fuzzy_skin_facets.set(selector));
    CHECK(painted->is_fuzzy_skin_painted());
    CHECK(model.is_fuzzy_skin_painted());

    painted_volume->reset_extra_facets();
    CHECK_FALSE(painted->is_fuzzy_skin_painted());
    CHECK_FALSE(model.is_fuzzy_skin_painted());
}

} // namespace model_painted_geometry_contracts

namespace model_painted_geometry_contracts {

TEST_CASE("Cut connector query distinguishes connector volumes", "[Model][ModelPaintGeometry7][ModelGapContracts]")
{
    Model model;
    ModelObject *object = model.add_object();
    REQUIRE(object != nullptr);
    object->cut_id = CutObjectBase(ObjectID(91001), 1, 0);
    ModelVolume *part = object->add_volume(make_cube(4., 4., 4.), ModelVolumeType::MODEL_PART, false);
    ModelVolume *connector = object->add_volume(make_cube(1., 1., 1.), ModelVolumeType::MODEL_PART, false);
    REQUIRE(part != nullptr);
    REQUIRE(connector != nullptr);

    CHECK_FALSE(object->has_connectors());
    connector->cut_info.is_connector = true;
    CHECK(object->has_connectors());
    connector->cut_info.is_connector = false;
    part->cut_info.is_connector = true;
    CHECK(object->has_connectors());
    part->cut_info.is_connector = false;
    CHECK_FALSE(object->has_connectors());
}

} // namespace model_painted_geometry_contracts
TEST_CASE("An instance added from another's scale, rotation and mirror matches it", "[Model]")
{
    // Add instance and Fill bed copy an instance this way.
    const int case_idx = GENERATE(0, 1);
    Transform3d trafo = Transform3d::Identity();
    if (case_idx == 0)
        trafo.linear() = Eigen::AngleAxisd(0.5 * PI, Vec3d::UnitZ()).toRotationMatrix() * Vec3d(-1., 1., 1.).asDiagonal();
    else
        trafo.linear() << 4.4408921e-16,   0.819152044,    0.573576436,
                          1.0,            -4.4408921e-16, -1.11022302e-16,
                         -5.55111512e-17, -0.573576436,    0.819152044;
    CAPTURE(case_idx);

    Model model;
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(10, 20, 30));
    ModelInstance *original = object->add_instance();
    original->set_transformation(Geometry::Transformation(trafo));
    const ModelInstance *copy = object->add_instance(original->get_offset(), original->get_scaling_factor(),
                                                     original->get_rotation(), original->get_mirror());
    CHECK(copy->get_matrix().linear().isApprox(original->get_matrix().linear(), 1e-9));
}

namespace {

// A flat triangle first, then a cube for each offset, all in one mesh.
TriangleMesh flat_triangle_then_cubes(const std::vector<double> &cube_offsets)
{
    indexed_triangle_set its;
    its.vertices = {{-20.f, 0.f, 0.f}, {-10.f, 0.f, 0.f}, {-15.f, 5.f, 0.f}};
    its.indices  = {{0, 1, 2}};
    for (double offset : cube_offsets) {
        TriangleMesh cube = make_cube(10, 10, 10);
        cube.translate(float(offset), 0.f, 0.f);
        its_merge(its, cube.its);
    }
    return TriangleMesh(its);
}

} // namespace

TEST_CASE("Splitting a scaled object keeps each part in place in the assembly view", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelInstance *instance = object->add_instance();
    instance->set_scaling_factor(Vec3d::Constant(2.));
    Geometry::Transformation assembly = instance->get_transformation();
    assembly.set_rotation(Z, 0.5 * PI);
    assembly.set_offset(Vec3d(40., 30., 10.));
    instance->set_assemble_transformation(assembly);

    std::vector<Transform3d> expected;
    for (double x : {0., 20.}) {
        ModelVolume *volume = object->add_volume(make_cube(10., 10., 10.));
        volume->set_offset(Vec3d(x, 0., 0.));
        expected.push_back(assembly.get_matrix() * volume->get_matrix());
    }

    ModelObjectPtrs parts;
    object->split(&parts, false);
    REQUIRE(parts.size() == expected.size());
    for (size_t i = 0; i < parts.size(); ++i) {
        const ModelObject &part = *parts[i];
        const Transform3d actual = part.instances.front()->get_assemble_transformation().get_matrix() * part.volumes.front()->get_matrix();
        CHECK(actual.isApprox(expected[i]));
    }
}

TEST_CASE("Splitting a part drops pieces enclosing no volume and keeps the part itself", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(flat_triangle_then_cubes({0., 30.}), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume->is_splittable());

    CHECK(volume->split(1, false) == 2);
    REQUIRE(object->volumes.size() == 2);
    CHECK(std::find(object->volumes.begin(), object->volumes.end(), volume) != object->volumes.end());
    for (const ModelVolume *part : object->volumes) {
        CHECK(part->mesh().facets_count() == 12);
        CHECK_FALSE(part->is_splittable());
    }
}

TEST_CASE("A part asked from several threads at once whether it can be split answers the same for all", "[Model]")
{
    // The PrintObjects made from one ModelObject prepare their infill at the same time, and each asks the object's first
    // part whether it can be split, which fills a cache in the part. Without the lock around the cache the answers
    // still agree on most runs: ThreadSanitizer is what reports the race.
    Model model;
    ModelObject *object = model.add_object();
    const ModelVolume *volume = object->add_volume(flat_triangle_then_cubes({0., 30.}), ModelVolumeType::MODEL_PART, false);

    std::vector<char>        answers(8, 0);
    std::vector<std::thread> threads;
    for (size_t i = 0; i < answers.size(); ++ i)
        threads.emplace_back([volume, &answers, i] { answers[i] = volume->is_splittable() ? 1 : 0; });
    for (std::thread &thread : threads)
        thread.join();

    CHECK(std::all_of(answers.begin(), answers.end(), [](char answer) { return answer == 1; }));
}

TEST_CASE("Splitting a part with a single solid piece keeps just that piece", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(flat_triangle_then_cubes({0.}), ModelVolumeType::MODEL_PART, false);

    CHECK(volume->split(1, false) == 1);
    REQUIRE(object->volumes.size() == 1);
    CHECK(object->volumes.front() == volume);
    CHECK(volume->mesh().facets_count() == 12);
}

TEST_CASE("Splitting a part made only of pieces enclosing no volume leaves it whole", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    indexed_triangle_set its;
    its.vertices = {{0.f, 0.f, 0.f}, {10.f, 0.f, 0.f}, {5.f, 5.f, 0.f}, {20.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {25.f, 5.f, 0.f}};
    its.indices  = {{0, 1, 2}, {3, 4, 5}};
    ModelVolume *volume = object->add_volume(TriangleMesh(its), ModelVolumeType::MODEL_PART, false);

    CHECK(volume->split(1, false) == 1);
    REQUIRE(object->volumes.size() == 1);
    CHECK(object->volumes.front() == volume);
    CHECK(volume->mesh().facets_count() == 2);
}

TEST_CASE("Splitting an object gives each negative part and modifier to the pieces it overlaps", "[Model]")
{
    // Two cubes 30 mm apart, in one part or in two.
    const bool two_parts = GENERATE(false, true);
    CAPTURE(two_parts);
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh left  = make_cube(10, 10, 10);
    TriangleMesh right = make_cube(10, 10, 10);
    right.translate(30.f, 0.f, 0.f);
    if (two_parts) {
        object->add_volume(std::move(left), ModelVolumeType::MODEL_PART, false);
        object->add_volume(std::move(right), ModelVolumeType::MODEL_PART, false);
    } else {
        left.merge(right);
        object->add_volume(std::move(left), ModelVolumeType::MODEL_PART, false);
    }
    TriangleMesh hole = make_cube(2, 2, 12);
    hole.translate(4.f, 4.f, -1.f);
    const ModelVolume *negative = object->add_volume(std::move(hole), ModelVolumeType::NEGATIVE_VOLUME, false);
    TriangleMesh block = make_cube(4, 4, 4);
    block.translate(33.f, 3.f, 3.f);
    const ModelVolume *modifier = object->add_volume(std::move(block), ModelVolumeType::PARAMETER_MODIFIER, false);
    TriangleMesh bar = make_cube(30, 2, 2);
    bar.translate(5.f, 4.f, 4.f);
    const ModelVolume *spanning = object->add_volume(std::move(bar), ModelVolumeType::PARAMETER_MODIFIER, false);
    object->add_instance()->set_offset(Vec3d(100., 50., 0.));

    auto world_bbox = [](const ModelObject &object, const ModelVolume &volume) {
        return volume.mesh().bounding_box().transformed(object.instances.front()->get_matrix() * volume.get_matrix());
    };
    const BoundingBoxf3 negative_bbox = world_bbox(*object, *negative);
    const BoundingBoxf3 modifier_bbox = world_bbox(*object, *modifier);
    const BoundingBoxf3 spanning_bbox = world_bbox(*object, *spanning);

    ModelObjectPtrs new_objects;
    object->split(&new_objects, false);
    REQUIRE(new_objects.size() == 2);
    for (const ModelObject *piece : new_objects) {
        REQUIRE(piece->volumes.size() == 3);
        const bool is_left = world_bbox(*piece, *piece->volumes.front()).min.x() < 120.;
        CAPTURE(is_left);
        // Each stays where it was, and the bar across both pieces goes to both.
        const ModelVolume  &own      = *piece->volumes[1];
        const BoundingBoxf3 expected = is_left ? negative_bbox : modifier_bbox;
        CHECK(own.type() == (is_left ? ModelVolumeType::NEGATIVE_VOLUME : ModelVolumeType::PARAMETER_MODIFIER));
        CHECK((world_bbox(*piece, own).min - expected.min).norm() < 1e-4);
        CHECK((world_bbox(*piece, own).max - expected.max).norm() < 1e-4);
        const ModelVolume &bar_copy = *piece->volumes[2];
        CHECK(bar_copy.type() == ModelVolumeType::PARAMETER_MODIFIER);
        CHECK((world_bbox(*piece, bar_copy).min - spanning_bbox.min).norm() < 1e-4);
        CHECK((world_bbox(*piece, bar_copy).max - spanning_bbox.max).norm() < 1e-4);
    }
}

TEST_CASE("Splitting an object gives a painted modifier to the pieces of its part that hold its paint", "[Model]")
{
    // Two cubes 30 mm apart, in one part or in two, with paint on the right cube only.
    const bool two_parts = GENERATE(false, true);
    CAPTURE(two_parts);
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh left  = make_cube(10, 10, 10);
    TriangleMesh right = make_cube(10, 10, 10);
    right.translate(30.f, 0.f, 0.f);
    const ModelVolume *host = nullptr;
    if (two_parts) {
        object->add_volume(std::move(left), ModelVolumeType::MODEL_PART, false);
        host = object->add_volume(std::move(right), ModelVolumeType::MODEL_PART, false);
    } else {
        left.merge(right);
        host = object->add_volume(std::move(left), ModelVolumeType::MODEL_PART, false);
    }
    ModelVolume *painted_modifier = object->add_painted_modifier(*host);
    const indexed_triangle_set &its = painted_modifier->mesh().its;
    TriangleSelector selector(painted_modifier->mesh());
    for (int facet_idx = 0; facet_idx < int(its.indices.size()); ++facet_idx)
        if (its.vertices[its.indices[facet_idx][0]].x() > 20.f)
            selector.set_facet(facet_idx, EnforcerBlockerType::ENFORCER);
    painted_modifier->painted_modifier_facets.set(selector);
    object->add_instance()->set_offset(Vec3d(100., 50., 0.));

    ModelObjectPtrs new_objects;
    object->split(&new_objects, false);
    REQUIRE(new_objects.size() == 2);
    for (const ModelObject *piece : new_objects) {
        const BoundingBoxf3 part_bbox = piece->volumes.front()->mesh().bounding_box().transformed(
            piece->instances.front()->get_matrix() * piece->volumes.front()->get_matrix());
        const bool is_left = part_bbox.min.x() < 120.;
        CAPTURE(is_left);
        if (is_left) {
            CHECK(piece->volumes.size() == 1);
            continue;
        }
        REQUIRE(piece->volumes.size() == 2);
        const ModelVolume &copy = *piece->volumes.back();
        REQUIRE(copy.is_painted_modifier());
        CHECK(piece->painted_modifier_host(copy) == piece->volumes.front());
        CHECK(copy.mesh_ptr() == piece->volumes.front()->mesh_ptr());
        // Every face of the right cube stays painted.
        CHECK(copy.painted_modifier_facets.get_facets_strict(copy, EnforcerBlockerType::ENFORCER).indices.size() == 12);
    }
}

TEST_CASE("Replacing a part's mesh updates whether it can be split", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh two_cubes = make_cube(10, 10, 10);
    TriangleMesh second    = make_cube(10, 10, 10);
    second.translate(30.f, 0.f, 0.f);
    two_cubes.merge(second);
    ModelVolume *volume = object->add_volume(std::move(two_cubes), ModelVolumeType::MODEL_PART, false);
    REQUIRE(volume->is_splittable());

    volume->set_mesh(make_cube(10, 10, 10));
    CHECK_FALSE(volume->is_splittable());
}

TEST_CASE("Repairing a part replaces its mesh only when the repair changes it", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    TriangleMesh flipped = make_cube(10, 10, 10);
    std::swap(flipped.its.indices.front()[1], flipped.its.indices.front()[2]);
    ModelVolume *broken = object->add_volume(std::move(flipped), ModelVolumeType::MODEL_PART, false);
    TriangleMesh cube = make_cube(10, 10, 10);
    cube.translate(30.f, 0.f, 0.f);
    ModelVolume *valid = object->add_volume(std::move(cube), ModelVolumeType::MODEL_PART, false);
    const ObjectID broken_id = broken->id();
    const ObjectID valid_id  = valid->id();

    MeshRepairStats stats;
    REQUIRE(broken->repair(false, &stats));
    CHECK(stats.modified);
    CHECK(broken->id() != broken_id);
    CHECK_THAT(its_volume(broken->mesh().its), Catch::Matchers::WithinRel(1000., 1e-6));
    CHECK_FALSE(broken->get_convex_hull().empty());

    REQUIRE(valid->repair(false, &stats));
    CHECK_FALSE(stats.modified);
    CHECK(valid->id() == valid_id);
}

// A cube whose raw mesh spans [0, size] on every axis, with one instance at plate_offset on the plate.
static ModelObject *add_cube(Model &model, double size, const Vec3d &plate_offset)
{
    ModelObject *object = model.add_object();
    object->add_volume(make_cube(size, size, size), ModelVolumeType::MODEL_PART, false);
    object->add_instance()->set_offset(plate_offset);
    return object;
}

TEST_CASE("An object placed in the assembly view goes 10 mm to the right of the others", "[Model]")
{
    Model model;
    ModelObject *placed = add_cube(model, 20., Vec3d::Zero());
    placed->instances.front()->set_assemble_transformation(placed->instances.front()->get_transformation());
    const Vec3d plate_offset(128., 128., 5.);
    ModelObject *added = add_cube(model, 10., plate_offset);

    model.set_assembly_pos(added);

    const BoundingBoxf3 placed_box = placed->bounding_box_in_assembly_view();
    const BoundingBoxf3 added_box  = added->bounding_box_in_assembly_view();
    CHECK(added->instances.front()->is_assemble_initialized());
    CHECK_THAT(added_box.min.x(), Catch::Matchers::WithinAbs(placed_box.max.x() + 10., 1e-6));
    CHECK_THAT(added_box.center().y(), Catch::Matchers::WithinAbs(placed_box.center().y(), 1e-6));
    // The height comes from the plate, and the plate itself is left alone.
    CHECK_THAT(added_box.min.z(), Catch::Matchers::WithinAbs(plate_offset.z(), 1e-6));
    CHECK_THAT((added->instances.front()->get_offset() - plate_offset).norm(), Catch::Matchers::WithinAbs(0., 1e-6));
}

TEST_CASE("An object alone in the assembly view is centred on the origin and keeps its instance layout", "[Model]")
{
    Model model;
    ModelObject *object = add_cube(model, 10., {100., 100., 0.});
    object->add_instance()->set_offset({130., 100., 0.});

    model.set_assembly_pos(object);

    const BoundingBoxf3 box = object->bounding_box_in_assembly_view();
    CHECK_THAT(box.center().x(), Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(box.center().y(), Catch::Matchers::WithinAbs(0., 1e-6));
    const Vec3d spacing = object->instances[1]->get_assemble_offset() - object->instances[0]->get_assemble_offset();
    CHECK_THAT((spacing - Vec3d(30., 0., 0.)).norm(), Catch::Matchers::WithinAbs(0., 1e-6));
}

TEST_CASE("Ignored objects do not push an object aside in the assembly view", "[Model]")
{
    Model model;
    ModelObject *ignored = add_cube(model, 20., Vec3d::Zero());
    ignored->instances.front()->set_assemble_transformation(ignored->instances.front()->get_transformation());
    ModelObject *object = add_cube(model, 10., {128., 128., 0.});

    model.set_assembly_pos(object, {ignored});

    const BoundingBoxf3 box = object->bounding_box_in_assembly_view();
    CHECK_THAT(box.center().x(), Catch::Matchers::WithinAbs(0., 1e-6));
    CHECK_THAT(box.center().y(), Catch::Matchers::WithinAbs(0., 1e-6));
}
namespace {

// A box of the given size whose lowest corner is at `corner` in the file's coordinates. The mesh keeps them, unless
// `as_reader` centers it and keeps the same place in the volume's offset, as the file readers do.
ModelVolume *add_box(ModelObject *object, const Vec3d &size, const Vec3d &corner, bool as_reader = false)
{
    TriangleMesh box = make_cube(size.x(), size.y(), size.z());
    box.translate(corner.cast<float>());
    return object->add_volume(std::move(box), ModelVolumeType::MODEL_PART, as_reader);
}

// The vertices of every volume (or only of the model parts) of every instance of every object, in world coordinates,
// in a stable order.
std::vector<Vec3d> world_vertices(const Model &model, bool parts_only = false)
{
    std::vector<Vec3d> points;
    for (const ModelObject *object : model.objects)
        for (const ModelInstance *instance : object->instances)
            for (const ModelVolume *volume : object->volumes)
                if (!parts_only || volume->is_model_part())
                    for (const Vec3f &p : volume->mesh().its.vertices)
                        points.push_back(instance->get_matrix() * volume->get_matrix() * p.cast<double>());
    return points;
}

// The box around the given points.
BoundingBoxf3 points_box(const std::vector<Vec3d> &points)
{
    BoundingBoxf3 bb;
    for (const Vec3d &p : points)
        bb.merge(p);
    return bb;
}

// The larger distance between the matching corners of two boxes.
double box_distance(const BoundingBoxf3 &a, const BoundingBoxf3 &b) { return std::max((a.min - b.min).norm(), (a.max - b.max).norm()); }

// Largest distance between two lists of points of equal length.
double max_distance(const std::vector<Vec3d> &a, const std::vector<Vec3d> &b)
{
    REQUIRE(a.size() == b.size());
    double distance = 0.;
    for (size_t i = 0; i < a.size(); ++i)
        distance = std::max(distance, (a[i] - b[i]).norm());
    return distance;
}

// The points turned by `angle` around the vertical axis through `center`.
std::vector<Vec3d> turned(const std::vector<Vec3d> &points, double angle, const Vec2d &center)
{
    const Vec3d       center_3d(center.x(), center.y(), 0.);
    const Transform3d around = Geometry::translation_transform(center_3d) * Geometry::rotation_transform(angle * Vec3d::UnitZ()) *
                               Geometry::translation_transform(-center_3d);
    std::vector<Vec3d> out;
    for (const Vec3d &p : points)
        out.push_back(around * p);
    return out;
}

// The XY center of the box around the given points.
Vec2d layout_center(const std::vector<Vec3d> &points)
{
    const BoundingBoxf3 bb = points_box(points);
    return {bb.center().x(), bb.center().y()};
}

// The linear parts (rotation, scale, mirror) of the volumes and of the instances of an object.
std::vector<Matrix3d> linear_parts(const ModelObject &object)
{
    std::vector<Matrix3d> parts;
    for (const ModelVolume *volume : object.volumes)
        parts.push_back(volume->get_matrix().linear());
    for (const ModelInstance *instance : object.instances)
        parts.push_back(instance->get_matrix().linear());
    return parts;
}

} // namespace

TEST_CASE("Centering a placed object keeps it where it stands", "[Model]")
{
    const bool as_reader = GENERATE(false, true);
    CAPTURE(as_reader);

    Model model;
    ModelObject *object = model.add_object();
    // A part far from its object's origin, placed by its instance, as an AMF constellation leaves it, with a
    // modifier reaching beyond it.
    add_box(object, {20., 10., 5.}, {100., 50., 0.}, as_reader);
    TriangleMesh modifier = make_cube(40., 10., 10.);
    modifier.translate(90.f, 50.f, 0.f);
    object->add_volume(std::move(modifier), ModelVolumeType::PARAMETER_MODIFIER, false);
    object->add_instance()->set_offset({5., 7., 0.});
    const std::vector<Vec3d> before = world_vertices(model);

    model.rotate_and_center_objects(0.);

    CHECK_THAT(max_distance(world_vertices(model), before), Catch::Matchers::WithinAbs(0., 1e-4));
    CHECK_THAT(object->full_raw_mesh_bounding_box().center().norm(), Catch::Matchers::WithinAbs(0., 1e-4));
    // The instance compensates the centering, so there is nothing for merging or export to undo.
    CHECK_THAT(object->origin_translation.norm(), Catch::Matchers::WithinAbs(0., 1e-9));
}

TEST_CASE("Turning placed objects of different heights keeps them on the bed", "[Model]")
{
    const double angle  = GENERATE(0., 0.25 * PI);
    const double raised = GENERATE(0., 1.);
    CAPTURE(angle, raised);

    Model model;
    ModelObject *low  = model.add_object();
    ModelObject *flat = model.add_object();
    add_box(low, {20., 10., 5.}, {0., 0., 0.});
    add_box(flat, {30., 30., 2.}, {0., 0., raised});
    low->add_instance()->set_offset({110., 110., 0.});
    flat->add_instance()->set_offset({150., 125., 0.});
    // Fill the bounding box caches first, so a stale cache would show.
    REQUIRE_THAT(low->min_z(), Catch::Matchers::WithinAbs(0., 1e-6));
    REQUIRE_THAT(flat->min_z(), Catch::Matchers::WithinAbs(raised, 1e-6));

    model.rotate_and_center_objects(angle);

    CHECK_THAT(low->min_z(), Catch::Matchers::WithinAbs(0., 1e-4));
    CHECK_THAT(flat->min_z(), Catch::Matchers::WithinAbs(raised, 1e-4));
    CHECK(model.looks_like_multipart_object() == (raised != 0.));
}

TEST_CASE("Turning placed objects turns their whole layout around its center", "[Model]")
{
    Model model;
    ModelObject *bracket = model.add_object();
    ModelObject *plate   = model.add_object();
    add_box(bracket, {20., 10., 5.}, {0., 0., 0.});
    // A part at an offset inside its object turns with it.
    add_box(bracket, {4., 4., 8.}, {25., 0., 0.});
    add_box(plate, {30., 30., 2.}, {40., 40., 0.});
    bracket->add_instance()->set_offset({110., 110., 0.});
    bracket->add_instance()->set_offset({110., 140., 0.});
    // A turned and scaled copy still takes the rotation in its volumes.
    ModelInstance *plate_instance = plate->add_instance();
    plate_instance->set_offset({150., 125., 0.});
    plate_instance->set_rotation({0., 0., 0.3});
    plate_instance->set_scaling_factor({1.5, 1.5, 1.5});
    // A modifier reaching far to one side turns with its object but does not move the layout's center.
    TriangleMesh modifier = make_cube(60., 5., 5.);
    modifier.translate(200.f, 0.f, 0.f);
    bracket->add_volume(std::move(modifier), ModelVolumeType::PARAMETER_MODIFIER, false);
    // An object with nothing in it takes no part in the layout.
    model.add_object()->add_instance();
    // Fill the bounding box caches first, so a stale cache would show.
    for (const ModelObject *object : model.objects) {
        object->bounding_box_exact();
        object->raw_mesh_bounding_box();
    }

    const double                angle        = 0.5 * PI;
    const std::vector<Vec3d>    before       = world_vertices(model);
    const Vec2d                 center       = layout_center(world_vertices(model, true));
    const std::vector<Matrix3d> plate_before = linear_parts(*plate);
    // The modifier must reach outside the parts, or counting it would not move the center.
    REQUIRE((layout_center(before) - center).norm() > 1.);

    model.rotate_and_center_objects(angle);

    CHECK_THAT(max_distance(world_vertices(model), turned(before, angle, center)), Catch::Matchers::WithinAbs(0., 1e-3));
    // Instances that commute with the turn keep their own rotation and scale; the volumes take the turn.
    const Matrix3d              turn        = Geometry::rotation_transform(angle * Vec3d::UnitZ()).linear();
    const std::vector<Matrix3d> plate_after = linear_parts(*plate);
    CHECK(plate_after[0].isApprox(turn * plate_before[0], 1e-9));
    CHECK(plate_after[1].isApprox(plate_before[1], 1e-9));
    // The caches follow the change.
    for (const ModelObject *object : model.objects) {
        if (object->volumes.empty())
            continue;
        BoundingBoxf3 raw;
        for (const ModelVolume *volume : object->volumes)
            if (volume->is_model_part())
                raw.merge(volume->mesh().transformed_bounding_box(volume->get_matrix()));
        CHECK_THAT(box_distance(object->raw_mesh_bounding_box(), raw), Catch::Matchers::WithinAbs(0., 1e-4));
        BoundingBoxf3 exact;
        for (size_t i = 0; i < object->instances.size(); ++i)
            exact.merge(object->instance_bounding_box(i));
        CHECK_THAT(box_distance(object->bounding_box_exact(), exact), Catch::Matchers::WithinAbs(0., 1e-4));
    }
}

TEST_CASE("Turning keeps mirrored, tilted and skewed instances in the turned layout", "[Model]")
{
    const int case_idx = GENERATE(0, 1, 2, 3, 4);
    CAPTURE(case_idx);
    Transform3d linear = Transform3d::Identity();
    switch (case_idx) {
    case 0: linear.linear() = Vec3d(-1., 1., 1.).asDiagonal(); break;                            // mirror X
    case 1: linear.linear() = Vec3d(-1., -1., 1.).asDiagonal(); break;                           // both horizontal mirrors
    case 2: linear.linear() = Eigen::AngleAxisd(0.5, Vec3d::UnitX()).toRotationMatrix(); break; // tilt about X
    case 3: linear.linear() << 1., 0.3, 0., 0., 1., 0., 0., 0., 1.; break;                      // skew in XY
    default: linear.linear() = Vec3d(2., 1., 1.).asDiagonal(); break;                            // uneven XY scale
    }

    Model model;
    ModelObject *object = model.add_object();
    add_box(object, {20., 10., 5.}, {100., 0., 0.});
    add_box(object, {4., 4., 8.}, {125., 0., 0.});
    // One plain copy and one transformed copy of the same object: both must stay right.
    object->add_instance()->set_offset({60., 60., 0.});
    ModelInstance *transformed = object->add_instance();
    transformed->set_transformation(Geometry::Transformation(Geometry::translation_transform({160., 90., 0.}) * linear));

    const double                angle         = -0.25 * PI;
    const std::vector<Vec3d>    before        = world_vertices(model);
    const Vec2d                 center        = layout_center(before);
    const std::vector<Matrix3d> linear_before = linear_parts(*object);

    model.rotate_and_center_objects(angle);

    CHECK_THAT(max_distance(world_vertices(model), turned(before, angle, center)), Catch::Matchers::WithinAbs(0., 1e-3));
    // Both horizontal mirrors commute with the turn, so the volumes take it; otherwise every instance of the object
    // takes it and the shared volumes keep theirs.
    const Matrix3d              turn         = Geometry::rotation_transform(angle * Vec3d::UnitZ()).linear();
    const std::vector<Matrix3d> linear_after = linear_parts(*object);
    const size_t                volumes      = object->volumes.size();
    for (size_t i = 0; i < linear_after.size(); ++i) {
        CAPTURE(i);
        const bool turned_here = (i < volumes) == (case_idx == 1);
        CHECK(linear_after[i].isApprox(turned_here ? Matrix3d(turn * linear_before[i]) : linear_before[i], 1e-9));
    }
}

TEST_CASE("Merging turned objects into one keeps every part where it stands", "[Model]")
{
    Model model;
    ModelObject *bracket = model.add_object();
    ModelObject *plate   = model.add_object();
    add_box(bracket, {20., 10., 5.}, {100., 50., 0.});
    add_box(plate, {30., 30., 2.}, {-40., 10., 3.});
    bracket->add_instance()->set_offset({10., 20., 0.});
    plate->add_instance()->set_offset({60., 20., 0.});

    model.rotate_and_center_objects(0.25 * PI);
    const std::vector<Vec3d> standing = world_vertices(model);
    model.convert_multipart_object(1);

    // The merged object has no instance yet: its parts are in world coordinates.
    REQUIRE(model.objects.size() == 1);
    std::vector<Vec3d> merged;
    for (const ModelVolume *volume : model.objects.front()->volumes)
        for (const Vec3f &p : volume->mesh().its.vertices)
            merged.push_back(volume->get_matrix() * p.cast<double>());
    CHECK_THAT(max_distance(merged, standing), Catch::Matchers::WithinAbs(0., 1e-3));
}

TEST_CASE("Unplaced objects turn around the file origin and keep their height", "[Model]")
{
    Model model;
    ModelObject *bracket = model.add_object();
    ModelObject *plate   = model.add_object();
    add_box(bracket, {20., 10., 5.}, {100., 50., 0.});
    add_box(plate, {30., 30., 2.}, {-40., 10., 3.});
    // Unplaced objects lie in the file's coordinates; origin_translation records how far they were centered.
    auto file_points = [&model]() {
        std::vector<Vec3d> points;
        for (const ModelObject *object : model.objects)
            for (const ModelVolume *volume : object->volumes)
                for (const Vec3f &p : volume->mesh().its.vertices)
                    points.push_back(volume->get_matrix() * p.cast<double>() - object->origin_translation);
        return points;
    };
    const double             angle  = 0.5 * PI;
    const std::vector<Vec3d> before = file_points();

    model.rotate_and_center_objects(angle);

    CHECK_THAT(max_distance(file_points(), turned(before, angle, Vec2d::Zero())), Catch::Matchers::WithinAbs(0., 1e-3));
    for (const ModelObject *object : model.objects) {
        const BoundingBoxf3 bb = object->full_raw_mesh_bounding_box();
        CHECK_THAT(bb.center().x(), Catch::Matchers::WithinAbs(0., 1e-4));
        CHECK_THAT(bb.center().y(), Catch::Matchers::WithinAbs(0., 1e-4));
        CHECK_THAT(object->origin_translation.z(), Catch::Matchers::WithinAbs(0., 1e-9));
    }
    CHECK_THAT(bracket->full_raw_mesh_bounding_box().min.z(), Catch::Matchers::WithinAbs(0., 1e-4));
    CHECK_THAT(plate->full_raw_mesh_bounding_box().min.z(), Catch::Matchers::WithinAbs(3., 1e-4));
}

TEST_CASE("Unplaced objects scaled to millimetres still merge on a common base", "[Model]")
{
    Model model;
    ModelObject *tall = model.add_object();
    ModelObject *flat = model.add_object();
    add_box(tall, {2., 1., 0.5}, {0., 0., 0.});
    add_box(flat, {3., 3., 0.2}, {5., 0., 0.});

    model.rotate_and_center_objects(0.);
    // The rest of the import as it runs for several files loaded as one object.
    model.convert_from_imperial_units(false);
    for (ModelObject *object : model.objects)
        object->center_around_origin(false);
    model.convert_multipart_object(1);

    REQUIRE(model.objects.size() == 1);
    REQUIRE(model.objects.front()->volumes.size() == 2);
    std::vector<double> bases;
    for (const ModelVolume *volume : model.objects.front()->volumes)
        bases.push_back(volume->mesh().transformed_bounding_box(volume->get_matrix()).min.z());
    CHECK_THAT(bases.front(), Catch::Matchers::WithinAbs(bases.back(), 1e-3));
}

TEST_CASE("Converting a part's units keeps its material", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    volume->set_material_id("mat_a");

    ModelObjectPtrs converted;
    object->convert_units(converted, ConversionType::CONV_FROM_INCH, {});

    REQUIRE(converted.size() == 1);
    REQUIRE(converted.front()->volumes.size() == 1);
    CHECK(converted.front()->volumes.front()->material_id() == "mat_a");

    // convert_units() hands its objects to the caller unowned; give them to a model so they are freed.
    Model owner;
    owner.objects = std::move(converted);
}

TEST_CASE("Converting a part's units keeps an id whose material is missing", "[Model]")
{
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *volume = object->add_volume(make_cube(10, 10, 10), ModelVolumeType::MODEL_PART, false);
    volume->set_material_id("mat_a");
    model.delete_material("mat_a");

    ModelObjectPtrs converted;
    object->convert_units(converted, ConversionType::CONV_FROM_INCH, {});

    REQUIRE(converted.size() == 1);
    REQUIRE(converted.front()->volumes.size() == 1);
    CHECK(converted.front()->volumes.front()->material_id() == "mat_a");

    // convert_units() hands its objects to the caller unowned; give them to a model so they are freed.
    Model owner;
    owner.objects = std::move(converted);
}

TEST_CASE("Per-feature filament assignments follow mixed slots at each model scope", "[Model][FilamentMixer]")
{
    const char *key = GENERATE("outer_wall_filament_id", "inner_wall_filament_id", "sparse_infill_filament_id",
                               "internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id");
    CAPTURE(key);
    Model model;
    ModelObject *object = model.add_object();
    ModelVolume *part = object->add_volume(make_cube(10, 10, 10));
    ModelVolume *painted_modifier = object->add_painted_modifier(*part);
    auto &modifier = object->add_volume(make_cube(5, 5, 5), ModelVolumeType::PARAMETER_MODIFIER)->config;
    auto &range = object->layer_config_ranges[{0., 5.}];
    auto &material = model.add_material("shared")->config;
    auto &inherited = object->layer_config_ranges[{5., 10.}];
    auto &physical = model.add_object()->config;
    physical.set(key, 2);
    inherited.set("extruder", 0);

    ModelConfig *scopes[] = {&object->config, &part->config, &modifier, &painted_modifier->config, &range, &material};
    for (ModelConfig *config : scopes)
        config->set(key, 3);
    remap_model_filament_configs(model, {{2, 3}, {3, 4}}, true);
    auto check_assignments = [&](int expected) {
        for (const ModelConfig *config : scopes)
            CHECK(config->opt_int(key) == expected);
        CHECK(physical.opt_int(key) == 2);
        CHECK_FALSE(inherited.has(key));
    };
    check_assignments(4);
    remap_model_filament_configs(model, {{2, -1}, {3, 2}, {4, 3}}, false);
    check_assignments(3);
    remap_model_filament_slots(model, {{2, 4}});
    check_assignments(5);
    // Merge the selected slot into slot 4, then remove it without a replacement.
    remap_model_filament_configs(model, {{4, 3}}, false);
    check_assignments(4);
    remap_model_filament_configs(model, {{3, -1}}, false);
    check_assignments(0);
}

TEST_CASE("Imported vertex colors paint every face that touches another filament", "[Model][Regression]")
{
    // Filament 1 everywhere but one corner of the cube, in filament 2.
    const int corner = GENERATE(range(0, 8));
    Model model;
    model.add_object()->add_volume(make_cube(10., 10., 10.));
    const ModelVolume &volume = *model.objects.front()->volumes.front();
    const indexed_triangle_set &its = volume.mesh().its;
    REQUIRE(its.vertices.size() == 8);
    std::vector<unsigned char> vertex_filaments(its.vertices.size(), 1);
    vertex_filaments[corner] = 2;
    REQUIRE(Model::obj_import_vertex_color_deal(vertex_filaments, 1, &model));
    for (size_t i = 0; i < its.indices.size(); ++i) {
        const auto &face = its.indices[i];
        const bool touches_corner = face[0] == corner || face[1] == corner || face[2] == corner;
        CAPTURE(corner, i);
        CHECK(volume.mmu_segmentation_facets.get_triangle_as_string(int(i)).empty() == ! touches_corner);
    }
}

TEST_CASE("An object's small perimeter speeds in percent are taken of its own wall and support speeds", "[Model]")
{
    // The object's keys come sorted, and small_support_perimeter_speed sorts before support_speed.
    struct Speeds { const char *base_key; const char *small_key; };
    const Speeds speeds = GENERATE(Speeds{ "outer_wall_speed", "small_perimeter_speed" },
                                   Speeds{ "support_speed", "small_support_perimeter_speed" });
    CAPTURE(speeds.small_key);

    // Every global speed is 50 mm/s, except the base speed at 150 mm/s.
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    for (const char *key : { "inner_wall_speed", "outer_wall_speed", "sparse_infill_speed",
                             "internal_solid_infill_speed", "top_surface_speed", "support_speed" })
        config.set_key_value(key, new ConfigOptionFloatsNullable{ 50. });
    config.set_key_value(speeds.base_key, new ConfigOptionFloatsNullable{ 150. });
    PrintConfig print_config;
    print_config.apply(config, true);
    Model::setPrintSpeedTable(config, print_config);

    // The object prints its base speed at 40 mm/s and its small perimeters at twice that, the fastest it prints.
    Model model;
    ModelObject *object = model.add_object();
    object->config.set_key_value(speeds.base_key, new ConfigOptionFloatsNullable{ 40. });
    object->config.set_key_value(speeds.small_key,
                                 new ConfigOptionFloatsOrPercentsNullable{ FloatOrPercent(200., true) });
    CHECK_THAT(Model::findMaxSpeed(object), Catch::Matchers::WithinAbs(80., 1e-9));
}
