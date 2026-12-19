#include <catch2/catch_all.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <catch2/generators/catch_generators.hpp>
#include "catch2/catch_approx.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PrintConfigConstants.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/libslic3r.h"

#include "test_utils.hpp"

#include <cereal/types/polymorphic.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/vector.hpp>
#include <cereal/archives/binary.hpp>

#include <boost/nowide/cstdlib.hpp>
#include <boost/property_tree/ptree.hpp>
#include <boost/nowide/fstream.hpp>
#include "libslic3r/Config.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <ios>
#include <limits>
#include <string>
#include <initializer_list>
#include <memory>
#include <ostream>
#include <map>
#include <iterator>
#include <nlohmann/json.hpp>

#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>
#include <catch2/matchers/catch_matchers_vector.hpp>

using namespace Slic3r;

SCENARIO("Generic config validation performs as expected.", "[Config]") {
    GIVEN("A config generated from default options") {
        Slic3r::DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
        WHEN( "outer_wall_line_width is set to 250%, a valid value") {
            config.set_deserialize_strict("outer_wall_line_width", "250%");
            THEN( "The config is read as valid.") {
                REQUIRE(config.validate().empty());
            }
        }
        WHEN( "outer_wall_line_width is set to -10, an invalid value") {
            config.set("outer_wall_line_width", -10);
            THEN( "Validate returns error") {
                REQUIRE_FALSE(config.validate().empty());
            }
        }

        WHEN( "wall_loops is set to -10, an invalid value") {
            config.set("wall_loops", -10);
            THEN( "Validate returns error") {
                REQUIRE_FALSE(config.validate().empty());
            }
        }
    }
}

SCENARIO("Config accessor functions perform as expected.", "[Config]") {
    GIVEN("A config generated from default options") {
        Slic3r::DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();
        WHEN("A boolean option is set to a boolean value") {
            REQUIRE_NOTHROW(config.set("gcode_comments", true));
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionBool>("gcode_comments")->getBool() == true);
            }
        }
        WHEN("A boolean option is set to a string value representing a 0 or 1") {
            CHECK_NOTHROW(config.set_deserialize_strict("gcode_comments", "1"));
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionBool>("gcode_comments")->getBool() == true);
            }
        }
        WHEN("A boolean option is set to a string value representing something other than 0 or 1") {
            THEN("A BadOptionTypeException exception is thrown.") {
                REQUIRE_THROWS_AS(config.set("gcode_comments", "Z"), BadOptionTypeException);
            }
            AND_THEN("Value is unchanged.") {
                REQUIRE(config.opt<ConfigOptionBool>("gcode_comments")->getBool() == false);
            }
        }
        WHEN("A boolean option is set to an int value") {
            THEN("A BadOptionTypeException exception is thrown.") {
                REQUIRE_THROWS_AS(config.set("gcode_comments", 1), BadOptionTypeException);
            }
        }
        WHEN("A numeric option is set from serialized string") {
            config.set_deserialize_strict("raft_layers", "20");
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionInt>("raft_layers")->getInt() == 20);
            }
        }
	WHEN("An integer-based option is set through the integer interface") {
	    config.set("raft_layers", 100);
	    THEN("The underlying value is set correctly.") {
		REQUIRE(config.opt<ConfigOptionInt>("raft_layers")->getInt() == 100);
	    }
        }
        WHEN("An floating-point option is set through the integer interface") {
            config.set("max_bridge_length", 10);
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionFloat>("max_bridge_length")->getFloat() == 10.0);
            }
        }
        WHEN("A floating-point option is set through the double interface") {
            config.set("max_bridge_length", 5.5);
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionFloat>("max_bridge_length")->getFloat() == 5.5);
            }
        }
        WHEN("An integer-based option is set through the double interface") {
            THEN("A BadOptionTypeException exception is thrown.") {
                REQUIRE_THROWS_AS(config.set("top_shell_layers", 5.5), BadOptionTypeException);
            }
        }
        WHEN("A numeric option is set to a non-numeric value.") {
	    auto prev_value = config.opt<ConfigOptionFloat>("max_bridge_length")->getFloat();
            THEN("A BadOptionTypeException exception is thrown.") {
                REQUIRE_THROWS_AS(config.set_deserialize_strict("max_bridge_length", "zzzz"), BadOptionValueException);
            }
            THEN("The value does not change.") {
                REQUIRE(config.opt<ConfigOptionFloat>("max_bridge_length")->getFloat() == prev_value);
            }
        }
        WHEN("A string option is set through the string interface") {
            config.set("machine_end_gcode", "100");
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionString>("machine_end_gcode")->value == "100");
            }
        }
        WHEN("A string option is set through the integer interface") {
            config.set("machine_end_gcode", 100);
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionString>("machine_end_gcode")->value == "100");
            }
        }
        WHEN("A string option is set through the double interface") {
            config.set("machine_end_gcode", 100.5);
            THEN("The underlying value is set correctly.") {
                REQUIRE(config.opt<ConfigOptionString>("machine_end_gcode")->value == float_to_string_decimal_point(100.5));
            }
        }
        WHEN("A float or percent is set as a percent through the string interface.") {
            config.set_deserialize_strict("initial_layer_line_width", "100%");
            THEN("Value and percent flag are 100/true") {
                auto tmp = config.opt<ConfigOptionFloatOrPercent>("initial_layer_line_width");
                REQUIRE(tmp->percent == true);
                REQUIRE(tmp->value == 100);
            }
        }
        WHEN("A float or percent is set as a float through the string interface.") {
            config.set_deserialize_strict("initial_layer_line_width", "100");
            THEN("Value and percent flag are 100/false") {
                auto tmp = config.opt<ConfigOptionFloatOrPercent>("initial_layer_line_width");
                REQUIRE(tmp->percent == false);
                REQUIRE(tmp->value == 100);
            }
        }
        WHEN("A float or percent is set as a float through the int interface.") {
            config.set("initial_layer_line_width", 100);
            THEN("Value and percent flag are 100/false") {
                auto tmp = config.opt<ConfigOptionFloatOrPercent>("initial_layer_line_width");
                REQUIRE(tmp->percent == false);
                REQUIRE(tmp->value == 100);
            }
        }
        WHEN("A float or percent is set as a float through the double interface.") {
            config.set("initial_layer_line_width", 100.5);
            THEN("Value and percent flag are 100.5/false") {
                auto tmp = config.opt<ConfigOptionFloatOrPercent>("initial_layer_line_width");
                REQUIRE(tmp->percent == false);
                REQUIRE(tmp->value == 100.5);
            }
        }
        WHEN("A numeric vector is set from serialized string") {
	    config.set_deserialize_strict("temperature_vitrification", "10,20");
            THEN("The underlying value is set correctly.") {
                CHECK(config.opt<ConfigOptionInts>("temperature_vitrification")->get_at(0) == 10);
                CHECK(config.opt<ConfigOptionInts>("temperature_vitrification")->get_at(1) == 20);
            }
        }
	// FIXME: Design better accessors for vector elements
	// The following isn't supported and probably shouldn't be:
	// WHEN("An integer-based vector option is set through the integer interface") {
	//     config.set("temperature_vitrification", 100);
	//     THEN("The underlying value is set correctly.") {
	// 	REQUIRE(config.opt<ConfigOptionInts>("temperature_vitrification")->get_at(0) == 100);
	//     }
        // }
	WHEN("An integer-based vector option is set through the set_key_value interface") {
	    config.set_key_value("temperature_vitrification", new ConfigOptionInts{10,20});
	    THEN("The underlying value is set correctly.") {
                CHECK(config.opt<ConfigOptionInts>("temperature_vitrification")->get_at(0) == 10);
                CHECK(config.opt<ConfigOptionInts>("temperature_vitrification")->get_at(1) == 20);
	    }
        }
        WHEN("An invalid option is requested during set.") {
            THEN("A BadOptionTypeException exception is thrown.") {
                REQUIRE_THROWS_AS(config.set("deadbeef_invalid_option", 1), UnknownOptionException);
                REQUIRE_THROWS_AS(config.set("deadbeef_invalid_option", 1.0), UnknownOptionException);
                REQUIRE_THROWS_AS(config.set("deadbeef_invalid_option", "1"), UnknownOptionException);
                REQUIRE_THROWS_AS(config.set("deadbeef_invalid_option", true), UnknownOptionException);
            }
        }

        WHEN("An invalid option is requested during get.") {
            THEN("A UnknownOptionException exception is thrown.") {
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionString>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionFloat>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionInt>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionBool>("deadbeef_invalid_option", false), UnknownOptionException);
            }
        }
        WHEN("An invalid option is requested during opt.") {
            THEN("A UnknownOptionException exception is thrown.") {
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionString>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionFloat>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionInt>("deadbeef_invalid_option", false), UnknownOptionException);
                REQUIRE_THROWS_AS(config.option_throw<ConfigOptionBool>("deadbeef_invalid_option", false), UnknownOptionException);
            }
        }

        WHEN("getX called on an unset option.") {
            THEN("The default is returned.") {
                REQUIRE(config.opt_float("layer_height") == INITIAL_LAYER_HEIGHT);
                REQUIRE(config.opt_int("raft_layers") == INITIAL_RAFT_LAYERS);
                REQUIRE(config.opt_bool("reduce_crossing_wall") == INITIAL_REDUCE_CROSSING_WALL);
            }
        }

        WHEN("opt_float called on an option that has been set.") {
            config.set("layer_height", INITIAL_LAYER_HEIGHT*2);
            THEN("The set value is returned.") {
                REQUIRE(config.opt_float("layer_height") == INITIAL_LAYER_HEIGHT*2);
            }
        }
    }
}

SCENARIO("Config ini load/save interface", "[Config]") {
    WHEN("new_from_ini is called") {
		Slic3r::DynamicPrintConfig config;
		std::string path = std::string(TEST_DATA_DIR) + "/test_config/new_from_ini.ini";
		config.load_from_ini(path, ForwardCompatibilitySubstitutionRule::Disable);
        THEN("Config object contains ini file options.") {
			REQUIRE(config.option_throw<ConfigOptionStrings>("filament_colour", false)->values.size() == 1);
			REQUIRE(config.option_throw<ConfigOptionStrings>("filament_colour", false)->values.front() == "#ABCD");
        }
    }
}

TEST_CASE("Flush-volume warning predicate respects used filament transitions", "[Config][Regression]")
{
    const std::vector<double> multipliers = {1.0};

    SECTION("Single used filament does not trigger warning with zero transition entries")
    {
        const std::vector<double> matrix = {
            0.0, 0.0,
            0.0, 0.0
        };
        const std::vector<int> used_filaments = {1};

        REQUIRE_FALSE(has_zero_flush_volume_for_used_filaments(matrix, multipliers, used_filaments));
    }

    SECTION("Two used filaments trigger warning when transition flush entry is zero")
    {
        const std::vector<double> matrix = {
            0.0, 0.0,
            0.0, 0.0
        };
        const std::vector<int> used_filaments = {1, 2};

        REQUIRE(has_zero_flush_volume_for_used_filaments(matrix, multipliers, used_filaments));
    }

    SECTION("Two used filaments do not trigger warning when transitions are non-zero")
    {
        const std::vector<double> matrix = {
            0.0, 280.0,
            280.0, 0.0
        };
        const std::vector<int> used_filaments = {1, 2};

        REQUIRE_FALSE(has_zero_flush_volume_for_used_filaments(matrix, multipliers, used_filaments));
    }

    SECTION("Zero multiplier still triggers warning when multiple filaments are used")
    {
        const std::vector<double> matrix = {
            0.0, 280.0,
            280.0, 0.0
        };
        const std::vector<double> zero_multiplier = {0.0};
        const std::vector<int> used_filaments = {1, 2};

        REQUIRE(has_zero_flush_volume_for_used_filaments(matrix, zero_multiplier, used_filaments));
    }
}

TEST_CASE("Enum list options copied from the print config defaults read and write their names", "[Config]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    // z_hop_types defaults to Slope Lift.
    CHECK(config.opt_serialize("z_hop_types") == "Slope Lift");
    config.set_deserialize_strict("z_hop_types", "Normal Lift");
    CHECK(config.opt_serialize("z_hop_types") == "Normal Lift");
}

// TODO: https://github.com/SoftFever/OrcaSlicer/issues/11269 - Is this test still relevant? Delete if not.
// It was failing so at least "nozzle_type" and "extruder_printable_area" could not be serialized
// and an exception was thrown, but "nozzle_type" has been around for at least 3 months now.
// So maybe this test and the serialization logic in Config.?pp should be deleted if it doesn't get used.
SCENARIO("DynamicPrintConfig serialization", "[Config]") {
    WHEN("DynamicPrintConfig is serialized and deserialized") {
        FullPrintConfig full_print_config;
        DynamicPrintConfig cfg;
        cfg.apply(full_print_config, false);

        std::string serialized;
        // try {
            std::ostringstream ss;
            cereal::BinaryOutputArchive oarchive(ss);
            oarchive(cfg);
            serialized = ss.str();
        // } catch (const std::runtime_error & /* e */) {
        //     // e.what();
        // }
	CAPTURE(serialized.length());

        THEN("Config object contains ini file options.") {
            DynamicPrintConfig cfg2;
            // try {
                std::stringstream ss(serialized);
                cereal::BinaryInputArchive iarchive(ss);
                iarchive(cfg2);
            // } catch (const std::runtime_error & /* e */) {
            //     // e.what();
            // }
	    CAPTURE(cfg.diff_report(cfg2));
            REQUIRE(cfg == cfg2);
        }
    }
}

SCENARIO("update_non_diff_values_to_base_config preserves child vectors when child has more extruders than parent",
         "[Config][Variant]") {
    GIVEN("A 2-extruder child printer config inheriting from a 1-extruder parent") {
        Slic3r::DynamicPrintConfig child;
        Slic3r::DynamicPrintConfig parent;

        child.set_key_value("nozzle_diameter",           new Slic3r::ConfigOptionFloats({0.4, 0.4}));
        child.set_key_value("printer_extruder_id",       new Slic3r::ConfigOptionInts({1, 2}));
        child.set_key_value("printer_extruder_variant",  new Slic3r::ConfigOptionStrings({"Direct Drive Standard", "Direct Drive Standard"}));
        child.set_key_value("retraction_length",         new Slic3r::ConfigOptionFloats({1.5, 1.5}));

        parent.set_key_value("nozzle_diameter",          new Slic3r::ConfigOptionFloats({0.4}));
        parent.set_key_value("printer_extruder_id",      new Slic3r::ConfigOptionInts({1}));
        parent.set_key_value("printer_extruder_variant", new Slic3r::ConfigOptionStrings({"Direct Drive Standard"}));
        parent.set_key_value("retraction_length",        new Slic3r::ConfigOptionFloats({0.8}));

        const Slic3r::t_config_option_keys keys = {
            "retraction_length", "printer_extruder_id", "printer_extruder_variant"
        };
        const std::set<std::string> different_keys = {
            "retraction_length", "printer_extruder_id", "printer_extruder_variant"
        };

        WHEN("update_non_diff_values_to_base_config is called") {
            std::string id_name  = "printer_extruder_id";
            std::string var_name = "printer_extruder_variant";
            child.update_non_diff_values_to_base_config(
                parent, keys, different_keys, id_name, var_name,
                Slic3r::printer_options_with_variant_1,
                Slic3r::printer_options_with_variant_2);

            THEN("printer_extruder_id retains size 2") {
                REQUIRE(child.option<Slic3r::ConfigOptionInts>("printer_extruder_id")->values.size() == 2);
            }
            THEN("printer_extruder_variant retains size 2") {
                REQUIRE(child.option<Slic3r::ConfigOptionStrings>("printer_extruder_variant")->values.size() == 2);
            }
            THEN("retraction_length retains size 2") {
                REQUIRE(child.option<Slic3r::ConfigOptionFloats>("retraction_length")->values.size() == 2);
            }
            THEN("printer_extruder_id values are preserved for both extruders") {
                auto* pe_id = child.option<Slic3r::ConfigOptionInts>("printer_extruder_id");
                REQUIRE(pe_id->values.size() == 2);
                REQUIRE(pe_id->values[0] == 1);
                REQUIRE(pe_id->values[1] == 2);
            }
        }
    }
}

SCENARIO("update_diff_values_to_child_config tolerates legacy machine-limit vector sizes",
         "[Config][Variant]") {
    // Regression: loading a user printer preset that inherits a non-BBL multi-extruder base and
    // overrides stride-2 machine limits used to throw in ConfigOptionVector::set_only_diff
    // ("invalid diff_index size"). The base's machine-limit vectors get length-extended by the
    // nozzle count while it carries no printer_extruder_variant, so the base length (nozzles*2)
    // no longer matches variant_index.size()*2. The throw was caught upstream and DELETED the
    // user's preset file. The merge must instead degrade gracefully.
    GIVEN("A 4-nozzle parent with stride-2 limits extended to nozzles*2 but no printer_extruder_variant") {
        Slic3r::DynamicPrintConfig parent;
        Slic3r::DynamicPrintConfig child;

        parent.set_key_value("nozzle_diameter",
            new Slic3r::ConfigOptionFloats({0.4, 0.4, 0.4, 0.4}));
        parent.set_key_value("machine_max_acceleration_x",
            new Slic3r::ConfigOptionFloats({25000, 25000, 25000, 25000, 25000, 25000, 25000, 25000}));

        // Child user preset declares 4 extruder variants and overrides the machine limit.
        child.set_key_value("printer_extruder_id",
            new Slic3r::ConfigOptionInts({1, 2, 3, 4}));
        child.set_key_value("printer_extruder_variant",
            new Slic3r::ConfigOptionStrings({"Direct Drive Standard", "Direct Drive Standard",
                                             "Direct Drive Standard", "Direct Drive Standard"}));
        child.set_key_value("machine_max_acceleration_x",
            new Slic3r::ConfigOptionFloats({8000, 8000, 8000, 8000, 8000, 8000, 8000, 8000}));

        WHEN("update_diff_values_to_child_config merges the child overrides") {
            std::string id_name  = "printer_extruder_id";
            std::string var_name = "printer_extruder_variant";

            THEN("it does not throw on the legacy size mismatch") {
                REQUIRE_NOTHROW(parent.update_diff_values_to_child_config(
                    child, id_name, var_name,
                    Slic3r::printer_options_with_variant_1,
                    Slic3r::printer_options_with_variant_2));

                AND_THEN("the child's overridden machine limit is preserved") {
                    auto* mx = parent.option<Slic3r::ConfigOptionFloats>("machine_max_acceleration_x");
                    REQUIRE(mx != nullptr);
                    REQUIRE(mx->values.size() >= 2);
                    REQUIRE_THAT(mx->values[0], Catch::Matchers::WithinAbs(8000.0, 1e-6));
                    REQUIRE_THAT(mx->values[1], Catch::Matchers::WithinAbs(8000.0, 1e-6));
                }
            }
        }
    }
}

TEST_CASE("A variant index comes from the same variant and id, else the id's first variant", "[Config][Variant]") {
    const std::vector<std::string> variant_list{"Direct Drive Standard", "Direct Drive High Flow", "Direct Drive Standard"};
    const std::vector<int>         variant_ids{1, 1, 2};

    SECTION("same variant and id") {
        CHECK(Slic3r::find_variant_index("Direct Drive High Flow", 1, variant_list, variant_ids) == 1);
        CHECK(Slic3r::find_variant_index("Direct Drive Standard", 2, variant_list, variant_ids) == 2);
    }
    SECTION("a variant the id lacks falls back to the id's first variant") {
        CHECK(Slic3r::find_variant_index("Bowden Standard", 1, variant_list, variant_ids) == 0);
        CHECK(Slic3r::find_variant_index("Direct Drive High Flow", 2, variant_list, variant_ids) == 2);
    }
    SECTION("an id with no variants matches none") {
        CHECK(Slic3r::find_variant_index("Direct Drive Standard", 3, variant_list, variant_ids) == -1);
    }
    SECTION("a negative id or a list without ids matches any id") {
        CHECK(Slic3r::find_variant_index("Direct Drive High Flow", -1, variant_list, variant_ids) == 1);
        CHECK(Slic3r::find_variant_index("Direct Drive High Flow", 2, variant_list, {}) == 1);
    }
    SECTION("a variant past a shorter id list gets no variant index") {
        CHECK(Slic3r::map_variant_indices(variant_list, {1}, variant_list, variant_ids) == std::vector<int>{0, -1, -1});
    }
    SECTION("a list without variant strings has one variant per id, and an empty one a single variant") {
        CHECK(Slic3r::map_variant_indices(variant_list, variant_ids, {}, {1, 2}) == std::vector<int>{0, 0, 1});
        CHECK(Slic3r::map_variant_indices(variant_list, variant_ids, {}, {}) == std::vector<int>{0, 0, 0});
    }
}

SCENARIO("update_diff_values_to_child_config keeps a child's values on variants it does not list",
         "[Config][Variant]") {
    std::set<std::string> no_keys;
    auto variants = [](std::initializer_list<std::string> names) { return new Slic3r::ConfigOptionStrings(names); };

    GIVEN("A filament parent with three variants") {
        Slic3r::DynamicPrintConfig parent;
        parent.set_key_value("filament_extruder_variant",
            variants({"Direct Drive Standard", "Bowden Standard", "Direct Drive High Flow"}));
        parent.set_deserialize_strict("nozzle_temperature", "220,220,220");

        WHEN("the child was saved when the parent had only its first variant") {
            Slic3r::DynamicPrintConfig child;
            child.set_key_value("filament_extruder_variant", variants({"Direct Drive Standard"}));
            child.set_deserialize_strict("nozzle_temperature", "199");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("the child's value applies to every variant") {
                REQUIRE(parent.opt_serialize("nozzle_temperature") == "199,199,199");
            }
        }
        WHEN("the child lists every variant, in another order") {
            Slic3r::DynamicPrintConfig child;
            child.set_key_value("filament_extruder_variant",
                variants({"Bowden Standard", "Direct Drive High Flow", "Direct Drive Standard"}));
            child.set_deserialize_strict("nozzle_temperature", "190,205,199");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("each variant keeps its own value") {
                REQUIRE(parent.opt_serialize("nozzle_temperature") == "199,190,205");
            }
        }
        WHEN("the child lists no variants") {
            Slic3r::DynamicPrintConfig child;
            child.set_deserialize_strict("nozzle_temperature", "199");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("the child's value applies to every variant") {
                REQUIRE(parent.opt_serialize("nozzle_temperature") == "199,199,199");
            }
        }
    }

    GIVEN("A two-extruder printer parent with two variants per extruder") {
        Slic3r::DynamicPrintConfig parent;
        parent.set_key_value("printer_extruder_variant",
            variants({"Direct Drive Standard", "Direct Drive High Flow", "Direct Drive Standard", "Direct Drive High Flow"}));
        parent.set_key_value("printer_extruder_id", new Slic3r::ConfigOptionInts({1, 1, 2, 2}));
        parent.set_deserialize_strict("retraction_length", "0.8,0.8,0.8,0.8");

        WHEN("the child lists only the Standard variant of each extruder") {
            Slic3r::DynamicPrintConfig child;
            child.set_key_value("printer_extruder_variant", variants({"Direct Drive Standard", "Direct Drive Standard"}));
            child.set_key_value("printer_extruder_id", new Slic3r::ConfigOptionInts({1, 2}));
            child.set_deserialize_strict("retraction_length", "1.1,2.2");
            parent.update_diff_values_to_child_config(child, "printer_extruder_id", "printer_extruder_variant",
                                                      Slic3r::printer_options_with_variant_1,
                                                      Slic3r::printer_options_with_variant_2);
            THEN("each extruder's High Flow variant takes that extruder's value") {
                REQUIRE(parent.opt_serialize("retraction_length") == "1.1,1.1,2.2,2.2");
            }
        }
        WHEN("the child lists no variants") {
            Slic3r::DynamicPrintConfig child;
            child.set_deserialize_strict("retraction_length", "1.1");
            parent.update_diff_values_to_child_config(child, "printer_extruder_id", "printer_extruder_variant",
                                                      Slic3r::printer_options_with_variant_1,
                                                      Slic3r::printer_options_with_variant_2);
            THEN("only the first extruder's variants take the child's value") {
                REQUIRE(parent.opt_serialize("retraction_length") == "1.1,1.1,0.8,0.8");
            }
        }
    }
}

SCENARIO("update_non_diff_values_to_base_config keeps a project's changed values on variants it does not list",
         "[Config][Variant]") {
    std::set<std::string> no_keys;
    auto variants = [](std::initializer_list<std::string> names) { return new Slic3r::ConfigOptionStrings(names); };

    GIVEN("A filament base with three variants") {
        Slic3r::DynamicPrintConfig base;
        base.set_key_value("filament_extruder_variant",
            variants({"Direct Drive Standard", "Bowden Standard", "Direct Drive High Flow"}));
        base.set_deserialize_strict("nozzle_temperature", "220,220,220");

        WHEN("the project was saved when the base had only its first variant") {
            Slic3r::DynamicPrintConfig project;
            project.set_key_value("filament_extruder_variant", variants({"Direct Drive Standard"}));
            project.set_deserialize_strict("nozzle_temperature", "199");

            AND_WHEN("the project lists the value as changed") {
                project.update_non_diff_values_to_base_config(base, project.keys(), {"nozzle_temperature"}, "", "filament_extruder_variant",
                                                              Slic3r::filament_options_with_variant, no_keys);
                THEN("the project's value applies to every variant") {
                    REQUIRE(project.opt_serialize("nozzle_temperature") == "199,199,199");
                }
            }
            AND_WHEN("the project does not list the value as changed") {
                project.update_non_diff_values_to_base_config(base, project.keys(), {}, "", "filament_extruder_variant",
                                                              Slic3r::filament_options_with_variant, no_keys);
                THEN("the base's values replace it") {
                    REQUIRE(project.opt_serialize("nozzle_temperature") == "220,220,220");
                }
            }
        }
        WHEN("the project lists every variant, in another order") {
            Slic3r::DynamicPrintConfig project;
            project.set_key_value("filament_extruder_variant",
                variants({"Bowden Standard", "Direct Drive High Flow", "Direct Drive Standard"}));
            project.set_deserialize_strict("nozzle_temperature", "190,205,199");
            project.update_non_diff_values_to_base_config(base, project.keys(), {"nozzle_temperature"}, "", "filament_extruder_variant",
                                                          Slic3r::filament_options_with_variant, no_keys);
            THEN("each variant keeps its own value") {
                REQUIRE(project.opt_serialize("nozzle_temperature") == "199,190,205");
            }
        }
        WHEN("the project lists no variants") {
            Slic3r::DynamicPrintConfig project;
            project.set_deserialize_strict("nozzle_temperature", "199");
            project.update_non_diff_values_to_base_config(base, project.keys(), {"nozzle_temperature"}, "", "filament_extruder_variant",
                                                          Slic3r::filament_options_with_variant, no_keys);
            THEN("the project's value applies to every variant") {
                REQUIRE(project.opt_serialize("nozzle_temperature") == "199,199,199");
            }
        }
    }

    GIVEN("A two-extruder printer base with two variants per extruder") {
        Slic3r::DynamicPrintConfig base;
        base.set_key_value("printer_extruder_variant",
            variants({"Direct Drive Standard", "Direct Drive High Flow", "Direct Drive Standard", "Direct Drive High Flow"}));
        base.set_key_value("printer_extruder_id", new Slic3r::ConfigOptionInts({1, 1, 2, 2}));
        base.set_deserialize_strict("retraction_length", "0.8,0.8,0.8,0.8");

        WHEN("the project lists only the Standard variant of each extruder") {
            Slic3r::DynamicPrintConfig project;
            project.set_key_value("printer_extruder_variant", variants({"Direct Drive Standard", "Direct Drive Standard"}));
            project.set_key_value("printer_extruder_id", new Slic3r::ConfigOptionInts({1, 2}));
            project.set_deserialize_strict("retraction_length", "1.1,2.2");
            project.update_non_diff_values_to_base_config(base, project.keys(), {"retraction_length"}, "printer_extruder_id", "printer_extruder_variant",
                                                          Slic3r::printer_options_with_variant_1,
                                                          Slic3r::printer_options_with_variant_2);
            THEN("each extruder's High Flow variant takes that extruder's value") {
                REQUIRE(project.opt_serialize("retraction_length") == "1.1,1.1,2.2,2.2");
            }
        }
        WHEN("the project lists only the Standard variant of each extruder, and the variant lists as changed") {
            Slic3r::DynamicPrintConfig project;
            project.set_key_value("printer_extruder_variant", variants({"Direct Drive Standard", "Direct Drive Standard"}));
            project.set_key_value("printer_extruder_id", new Slic3r::ConfigOptionInts({1, 2}));
            project.set_deserialize_strict("machine_max_speed_x", "300,100,400,150");
            base.set_deserialize_strict("machine_max_speed_x", "500,200,500,200,500,200,500,200");
            project.update_non_diff_values_to_base_config(base, project.keys(),
                                                          {"machine_max_speed_x", "printer_extruder_id", "printer_extruder_variant"},
                                                          "printer_extruder_id", "printer_extruder_variant",
                                                          Slic3r::printer_options_with_variant_1,
                                                          Slic3r::printer_options_with_variant_2);
            THEN("the variant lists are the base's") {
                REQUIRE(project.opt_serialize("printer_extruder_variant") == base.opt_serialize("printer_extruder_variant"));
                REQUIRE(project.opt_serialize("printer_extruder_id") == "1,1,2,2");
            }
            THEN("each extruder's High Flow variant takes that extruder's pair of limits") {
                REQUIRE(project.opt_serialize("machine_max_speed_x") == "300,100,300,100,400,150,400,150");
            }
        }
        WHEN("the project lists no variants") {
            Slic3r::DynamicPrintConfig project;
            project.set_deserialize_strict("retraction_length", "1.1");
            project.update_non_diff_values_to_base_config(base, project.keys(), {"retraction_length"}, "printer_extruder_id", "printer_extruder_variant",
                                                          Slic3r::printer_options_with_variant_1,
                                                          Slic3r::printer_options_with_variant_2);
            THEN("only the first extruder's variants take the project's value") {
                REQUIRE(project.opt_serialize("retraction_length") == "1.1,1.1,0.8,0.8");
            }
        }
    }
}

// SCENARIO("DynamicPrintConfig JSON serialization", "[Config]") {
//     WHEN("DynamicPrintConfig is serialized and deserialized") {
// 	auto now = std::chrono::high_resolution_clock::now();
// 	auto timestamp = now.time_since_epoch().count();
// 	std::stringstream ss;
// 	ss << "catch_test_serialization_" << timestamp << ".json";
// 	std::string filename = (fs::temp_directory_path() / ss.str()).string();

// TODO: Finish making a unit test for JSON serialization
//         FullPrintConfig full_print_config;
//         DynamicPrintConfig cfg;
//         cfg.apply(full_print_config, false);

//         std::string serialized;
//         try {
//             std::ostringstream ss;
//             cereal::BinaryOutputArchive oarchive(ss);
//             oarchive(cfg);
//             serialized = ss.str();
//         } catch (const std::runtime_error & /* e */) {
//             // e.what();
//         }
// 	CAPTURE(serialized.length());

//         THEN("Config object contains ini file options.") {
//             DynamicPrintConfig cfg2;
//             try {
//                 std::stringstream ss(serialized);
//                 cereal::BinaryInputArchive iarchive(ss);
//                 iarchive(cfg2);
//             } catch (const std::runtime_error & /* e */) {
//                 // e.what();
//             }
// 	    CAPTURE(cfg.diff_report(cfg2));
//             REQUIRE(cfg == cfg2);
//         }
//     }
// }

TEST_CASE("save_to_json round-trips plugin capability references as strings", "[Config][plugins]") {
    ScopedTemporaryFile tmp(".json");
    const std::vector<std::string> refs = {
        "local_plugin;;inset",
        "cloud_plugin;550e8400-e29b-41d4-a716-446655440000;inset"
    };

    std::unique_ptr<DynamicPrintConfig> config_ptr(
        DynamicPrintConfig::new_from_defaults_keys({"slicing_pipeline_plugin"}));
    DynamicPrintConfig config = std::move(*config_ptr);
    config.option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = refs;
    config.save_to_json(tmp.string(), "test_preset", "User", "1.0.0.0");

    nlohmann::json j;
    {
        boost::nowide::ifstream ifs(tmp.string());
        ifs >> j;
    }
    REQUIRE(j["slicing_pipeline_plugin"] == nlohmann::json(refs));
    CHECK_FALSE(j.contains("plugins"));

    DynamicPrintConfig reloaded = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    REQUIRE(reloaded.load_from_json(tmp.string(), substitutions, true, key_values, reason) == 0);
    CHECK(reason.empty());
    CHECK(reloaded.option<ConfigOptionStrings>("slicing_pipeline_plugin")->values == refs);
}

TEST_CASE("Config JSON loading parses grouped geometry in flat and nested forms", "[Config]") {
    const std::string area_json = GENERATE(
        std::string(R"(["0x0,20x0,20x20,0x20","5x5,15x5,15x15,5x15"])"),
        std::string(R"([["0x0,20x0,20x20,0x20"],["5x5,15x5,15x15,5x15"]])"));
    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream out(tmp.string());
        REQUIRE(out.is_open());
        out << "{\"extruder_printable_area\":" << area_json << "}";
        out.close();
        REQUIRE(out.good());
    }

    // Exercise ConfigBase's schema-driven JSON loader without DynamicPrintConfig's
    // print-specific legacy filtering, while retaining the registered print option types.
    struct PrintSchemaConfig : DynamicConfig {
        const ConfigDef *def() const override { return &print_config_def; }
    };
    PrintSchemaConfig config;
    const ConfigSubstitutions substitutions = config.load(
        tmp.string(), ForwardCompatibilitySubstitutionRule::Disable);
    CHECK(substitutions.empty());

    const ConfigOptionPointsGroups *areas = config.option<ConfigOptionPointsGroups>("extruder_printable_area");
    REQUIRE(areas != nullptr);
    REQUIRE(areas->values.size() == 2);
    const Vec2ds expected_areas[] = {
        { Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.) },
        { Vec2d(5., 5.), Vec2d(15., 5.), Vec2d(15., 15.), Vec2d(5., 15.) },
    };
    for (size_t group = 0; group < areas->values.size(); ++group) {
        REQUIRE(areas->values[group].size() == expected_areas[group].size());
        for (size_t point = 0; point < expected_areas[group].size(); ++point) {
            CHECK_THAT(areas->values[group][point].x(), Catch::Matchers::WithinAbs(expected_areas[group][point].x(), 1e-9));
            CHECK_THAT(areas->values[group][point].y(), Catch::Matchers::WithinAbs(expected_areas[group][point].y(), 1e-9));
        }
    }
}

TEST_CASE("Config JSON loading joins an aliased array in its target option's format", "[Config]") {
    // The only alias in print_config_def is a floats option, whose ',' separator
    // is also the loader's fallback, so declare an aliased strings option here.
    // Strings must be joined as quoted, escaped, ';'-separated items; only the
    // loader's own alias lookup can tell that "legacy_labels" is a strings option.
    struct AliasConfigDef : ConfigDef {
        AliasConfigDef()
        {
            ConfigOptionDef *def = this->add("labels", coStrings);
            def->aliases = { "legacy_labels" };
            def->set_default_value(new ConfigOptionStrings());
        }
    };
    static const AliasConfigDef alias_config_def;
    struct AliasConfig : DynamicConfig {
        const ConfigDef *def() const override { return &alias_config_def; }
    };

    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream out(tmp.string());
        REQUIRE(out.is_open());
        out << R"({"legacy_labels":["first, with comma","second; \"quoted\""]})";
        out.close();
        REQUIRE(out.good());
    }

    AliasConfig config;
    const ConfigSubstitutions substitutions = config.load(tmp.string(), ForwardCompatibilitySubstitutionRule::Disable);
    CHECK(substitutions.empty());
    const ConfigOptionStrings *labels = config.option<ConfigOptionStrings>("labels");
    REQUIRE(labels != nullptr);
    CHECK(labels->values == std::vector<std::string>{"first, with comma", "second; \"quoted\""});
    CHECK(config.option("legacy_labels") == nullptr);
}

TEST_CASE("an empty hotend rack list stays empty through save_to_json and load_from_json", "[Config][MultiNozzle]") {
    // A project saved on a printer without a hotend rack writes these lists as []. Reading [] back
    // must not make a one-element list (a float list used to come back as {0}).
    ScopedTemporaryFile tmp(".json");
    const std::vector<std::string> keys = {"extruder_nozzle_diameter", "extruder_nozzle_slot", "ams_nozzle_idx", "filament_diameter_map"};

    std::unique_ptr<DynamicPrintConfig> config_ptr(DynamicPrintConfig::new_from_defaults_keys(keys));
    DynamicPrintConfig config = std::move(*config_ptr);
    config.option<ConfigOptionFloats>("extruder_nozzle_diameter", true)->values.clear();
    config.option<ConfigOptionInts>("extruder_nozzle_slot", true)->values.clear();
    config.option<ConfigOptionInts>("ams_nozzle_idx", true)->values.clear();
    config.option<ConfigOptionStrings>("filament_diameter_map", true)->values.clear();
    config.save_to_json(tmp.string(), "project_settings", "project", "1.0.0.0");

    nlohmann::json j;
    {
        boost::nowide::ifstream ifs(tmp.string());
        ifs >> j;
    }
    for (const std::string &key : keys)
        REQUIRE(j[key] == nlohmann::json::array());

    // Start from non-empty lists so the load has to clear them.
    DynamicPrintConfig reloaded = DynamicPrintConfig::full_print_config();
    reloaded.option<ConfigOptionFloats>("extruder_nozzle_diameter", true)->values = {0.4, 0.2};
    reloaded.option<ConfigOptionInts>("extruder_nozzle_slot", true)->values = {0, 1};
    reloaded.option<ConfigOptionInts>("ams_nozzle_idx", true)->values = {0};
    reloaded.option<ConfigOptionStrings>("filament_diameter_map", true)->values = {"0.4"};

    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    REQUIRE(reloaded.load_from_json(tmp.string(), substitutions, true, key_values, reason) == 0);
    CHECK(reason.empty());
    CHECK(reloaded.option<ConfigOptionFloats>("extruder_nozzle_diameter")->values.empty());
    CHECK(reloaded.option<ConfigOptionInts>("extruder_nozzle_slot")->values.empty());
    CHECK(reloaded.option<ConfigOptionInts>("ams_nozzle_idx")->values.empty());
    CHECK(reloaded.option<ConfigOptionStrings>("filament_diameter_map")->values.empty());
}

TEST_CASE("a filled hotend rack list keeps its values through save_to_json and load_from_json", "[Config][MultiNozzle]") {
    ScopedTemporaryFile tmp(".json");
    std::unique_ptr<DynamicPrintConfig> config_ptr(DynamicPrintConfig::new_from_defaults_keys({"extruder_nozzle_diameter", "extruder_nozzle_slot"}));
    DynamicPrintConfig config = std::move(*config_ptr);
    config.option<ConfigOptionFloats>("extruder_nozzle_diameter", true)->values = {0.4, 0.2};
    config.option<ConfigOptionInts>("extruder_nozzle_slot", true)->values = {0, 3};
    config.save_to_json(tmp.string(), "project_settings", "project", "1.0.0.0");

    DynamicPrintConfig reloaded = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    REQUIRE(reloaded.load_from_json(tmp.string(), substitutions, true, key_values, reason) == 0);
    CHECK(reloaded.option<ConfigOptionFloats>("extruder_nozzle_diameter")->values == std::vector<double>{0.4, 0.2});
    CHECK(reloaded.option<ConfigOptionInts>("extruder_nozzle_slot")->values == std::vector<int>{0, 3});
}

TEST_CASE("load_from_json hands a preset's include list to the caller instead of the config", "[Config]") {
    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream ofs(tmp.string());
        ofs << R"({"type":"machine","name":"P","instantiation":"true","include":["T start","T end"],"machine_end_gcode":"M84"})";
    }
    DynamicPrintConfig config;
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    REQUIRE(config.load_from_json(tmp.string(), substitutions, false, key_values, reason) == 0);
    CHECK(reason.empty());
    CHECK(key_values["include"] == R"(["T start","T end"])");
    CHECK_FALSE(config.has("include"));
    CHECK(substitutions.unrecogized_keys.empty());
    CHECK(config.opt_string("machine_end_gcode") == "M84");
}

TEST_CASE("the command line has one run option and no MCP-named one", "[Config]") {
    CHECK(cli_misc_config_def.has("run"));
    CHECK(cli_misc_config_def.has("unrestricted_scripts"));
    CHECK(cli_misc_config_def.has("cad"));
    CHECK(cli_misc_config_def.has("outputdir"));
    CHECK_FALSE(cli_misc_config_def.has("mcp_run"));
    CHECK_FALSE(cli_misc_config_def.has("mcp_run_out"));
    CHECK_FALSE(cli_misc_config_def.has("mcp_token"));
    CHECK(cli_misc_config_def.has("mcp"));
    CHECK(cli_misc_config_def.has("mcp_port"));
    CHECK(cli_misc_config_def.has("mcp_stdio"));
}

TEST_CASE("save_to_json writes the same document to a stream as to a file", "[Config]") {
    DynamicPrintConfig config;
    config.set_key_value("layer_height", new ConfigOptionFloat(0.2));
    config.set_key_value("wall_loops", new ConfigOptionInt(3));
    config.set_key_value("filament_type", new ConfigOptionStrings({ "PLA", "PETG" }));
    config.set_key_value("machine_start_gcode", new ConfigOptionString("G28\nG1 Z5"));

    ScopedTemporaryFile tmp(".json");
    config.save_to_json(tmp.string(), "test_preset", "User", "1.0.0.0");
    std::string file_contents;
    {
        boost::nowide::ifstream ifs(tmp.string());
        file_contents.assign(std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>());
    }
    // The file format: one tab per nesting level and a trailing newline.
    REQUIRE_FALSE(file_contents.empty());
    CHECK(file_contents.rfind("{\n\t\"", 0) == 0);
    CHECK(file_contents.back() == '\n');

    std::ostringstream strict, replaced;
    config.save_to_json(strict, "test_preset", "User", "1.0.0.0");
    config.save_to_json(replaced, "test_preset", "User", "1.0.0.0", true);
    CHECK(strict.str() == file_contents);
    CHECK(replaced.str() == file_contents);
    CHECK(nlohmann::json::parse(strict.str())["machine_start_gcode"] == "G28\nG1 Z5");
}

TEST_CASE("save_to_json replaces invalid UTF-8 in a stream only when asked", "[Config]") {
    DynamicPrintConfig config;
    config.set_key_value("machine_start_gcode", new ConfigOptionString("G28 ; \xff"));

    std::ostringstream strict, replaced;
    CHECK_THROWS_AS(config.save_to_json(strict, "test_preset", "User", "1.0.0.0"), nlohmann::json::type_error);
    REQUIRE_NOTHROW(config.save_to_json(replaced, "test_preset", "User", "1.0.0.0", true));
    CHECK(nlohmann::json::parse(replaced.str())["machine_start_gcode"] == "G28 ; \xEF\xBF\xBD");
}

TEST_CASE("save_to_json leaves an existing file untouched when the config cannot be serialized", "[Config]") {
    DynamicPrintConfig config;
    config.set_key_value("machine_start_gcode", new ConfigOptionString("G28 ; \xff"));

    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream ofs(tmp.string());
        ofs << "previous";
    }
    CHECK_THROWS_AS(config.save_to_json(tmp.string(), "test_preset", "User", "1.0.0.0"), nlohmann::json::type_error);

    boost::nowide::ifstream ifs(tmp.string());
    const std::string contents((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    CHECK(contents == "previous");
}

TEST_CASE("plugin capability references survive string-map serialization", "[Config][plugins]") {
    const std::vector<std::string> refs = {
        "master_plugin;;header-stamp",
        "Sample Plugin;1f998ea9-0183-4cc5-957f-4eef659ba4e6;G-code Benchmark (.py)"
    };

    DynamicPrintConfig original = DynamicPrintConfig::full_print_config();
    original.option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = refs;

    std::map<std::string, std::string> serialized{
        {"slicing_pipeline_plugin", original.option<ConfigOptionStrings>("slicing_pipeline_plugin")->serialize()}
    };
    CHECK(serialized["slicing_pipeline_plugin"].find("\"master_plugin;;header-stamp\"") != std::string::npos);

    DynamicPrintConfig reloaded = DynamicPrintConfig::full_print_config();
    reloaded.load_string_map(serialized, ForwardCompatibilitySubstitutionRule::Disable);

    CHECK(reloaded.option<ConfigOptionStrings>("slicing_pipeline_plugin")->values == refs);
}

TEST_CASE("parse_capability_ref parses local and cloud references", "[Config][plugin]") {
    const auto local = Slic3r::parse_capability_ref("local_plugin;;post_process");
    REQUIRE(local.has_value());
    CHECK(local->name == "local_plugin");
    CHECK(local->capability_name == "post_process");
    CHECK(local->uuid.empty());

    const auto cloud = Slic3r::parse_capability_ref(
        "cloud_plugin;550e8400-e29b-41d4-a716-446655440000;post_process");
    REQUIRE(cloud.has_value());
    CHECK(cloud->name == "cloud_plugin");
    CHECK(cloud->capability_name == "post_process");
    CHECK(cloud->uuid == "550e8400-e29b-41d4-a716-446655440000");
}

TEST_CASE("parse_capability_ref rejects malformed input", "[Config][plugin]") {
    CHECK_FALSE(Slic3r::parse_capability_ref("").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref("plugin").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref("plugin;uuid").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref(";;capability").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref(";uuid;capability").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref("plugin;;").has_value());
    CHECK_FALSE(Slic3r::parse_capability_ref("plugin;uuid;").has_value());
}

namespace {
// Installs a stub capability resolver that echoes the capability type into the reference, so tests
// can assert each plugin-backed option resolved with its own ConfigOptionDef::plugin_type. Resets
// the global resolver on teardown -- tests run in random order and other cases assert the
// no-resolver behavior (an absent "plugins" manifest).
struct PluginResolverFixture {
    PluginResolverFixture() {
        ConfigBase::set_resolve_capability_fn([](const std::string& name, const std::string& type) {
            return name.empty() ? std::string() : name + ";;" + type;
        });
    }
    ~PluginResolverFixture() { ConfigBase::set_resolve_capability_fn(nullptr); }
};
} // namespace

TEST_CASE_METHOD(PluginResolverFixture,
    "update_plugin_manifest derives references generically from plugin-backed options",
    "[Config][plugins]") {
    // Both scalar (printer_agent) and vector (slicing_pipeline_plugin) options opt in via a non-empty
    // ConfigOptionDef::plugin_type (is_plugin_backed) and are resolved with it -- there is no hardcoded
    // per-option switch. printer_agent in particular relies on its plugin_type metadata being wired up
    // (it is edited via a dedicated widget, not the plugin_picker).
    std::unique_ptr<DynamicPrintConfig> config_ptr(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "printer_agent"}));
    DynamicPrintConfig config = std::move(*config_ptr);
    config.option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"sp"};
    config.option<ConfigOptionString>("printer_agent", true)->value            = "agent";

    config.update_plugin_manifest();
    const std::vector<std::string> manifest = config.option<ConfigOptionStrings>("plugins")->values;

    using Catch::Matchers::VectorContains;
    REQUIRE_THAT(manifest, VectorContains(std::string("sp;;slicing-pipeline")));
    REQUIRE_THAT(manifest, VectorContains(std::string("agent;;printer-connection")));
    CHECK(manifest.size() == 2);
}

TEST_CASE_METHOD(PluginResolverFixture,
    "update_plugin_manifest de-duplicates references and skips unset options",
    "[Config][plugins]") {
    std::unique_ptr<DynamicPrintConfig> config_ptr(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "printer_agent"}));
    DynamicPrintConfig config = std::move(*config_ptr);
    config.option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"x", "x"};  // duplicate
    // printer_agent stays at its default empty value -> contributes nothing to the manifest.

    config.update_plugin_manifest();
    const std::vector<std::string> manifest = config.option<ConfigOptionStrings>("plugins")->values;

    CHECK(manifest == std::vector<std::string>{"x;;slicing-pipeline"});
}

TEST_CASE_METHOD(PluginResolverFixture,
    "a printer preset config keeps its manifest in printer_plugins",
    "[Config][plugins]") {
    // The full print config applies the printer preset after the process preset, so a printer manifest
    // stored in "plugins" would replace the process preset's.
    std::unique_ptr<DynamicPrintConfig> printer(DynamicPrintConfig::new_from_defaults_keys(
        {"printer_agent", "printer_plugins"}));
    printer->option<ConfigOptionString>("printer_agent", true)->value = "agent";

    printer->update_plugin_manifest();
    CHECK(printer->option("plugins") == nullptr);
    CHECK(printer->option<ConfigOptionStrings>("printer_plugins")->values == std::vector<std::string>{"agent;;printer-connection"});

    // A full config holds both keys and keeps the combined manifest in "plugins".
    std::unique_ptr<DynamicPrintConfig> full(DynamicPrintConfig::new_from_defaults_keys(
        {"printer_agent", "printer_plugins", "plugins"}));
    full->option<ConfigOptionString>("printer_agent", true)->value = "agent";
    full->update_plugin_manifest();
    CHECK(full->option<ConfigOptionStrings>("plugins")->values == std::vector<std::string>{"agent;;printer-connection"});
    CHECK(full->option<ConfigOptionStrings>("printer_plugins")->values.empty());
}

TEST_CASE("update_plugin_manifest keeps the entry of a capability that is not loaded here", "[Config][plugins]") {
    // Saving a preset on a machine that lacks one of its plugins must not drop that plugin from the
    // manifest other machines read.
    ConfigBase::set_resolve_capability_fn([](const std::string& name, const std::string& type) {
        return name == "offline" || name == "gone" ? std::string() : name + ";;" + type;
    });
    std::unique_ptr<DynamicPrintConfig> config(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "plugins"}));
    config->option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"offline", "here", "gone"};
    config->option<ConfigOptionStrings>("plugins", true)->values = {"Pack;3f2a6c1e;offline", "Other;9b1d;stale"};

    config->update_plugin_manifest();
    ConfigBase::set_resolve_capability_fn(nullptr);
    // "gone" resolves nowhere and has no previous entry; the stale entry nobody references is dropped.
    CHECK(config->option<ConfigOptionStrings>("plugins")->values ==
          std::vector<std::string>{"Pack;3f2a6c1e;offline", "here;;slicing-pipeline"});
}

TEST_CASE("unresolved_plugin_capabilities reports exactly the values the manifest drops", "[Config][plugins]") {
    // GUI save entry points use this query to warn before a preset loses a plugin reference, so it
    // must match the serializer's notion of "unresolved" -- same options, same resolver calls.
    ConfigBase::set_resolve_capability_fn([](const std::string& name, const std::string& type) {
        return name == "offline" ? std::string() : name + ";;" + type;
    });
    std::unique_ptr<DynamicPrintConfig> config(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "printer_agent", "plugins"}));
    config->option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"offline", "here"};
    config->option<ConfigOptionString>("printer_agent", true)->value              = "agent";

    const std::vector<UnresolvedPluginCapability> unresolved = config->unresolved_plugin_capabilities();
    config->update_plugin_manifest();
    const std::vector<std::string> manifest = config->option<ConfigOptionStrings>("plugins")->values;
    ConfigBase::set_resolve_capability_fn(nullptr);

    // Only the value no plugin can provide is reported; the resolved ones are not.
    REQUIRE(unresolved.size() == 1);
    CHECK(unresolved.front().opt_key == "slicing_pipeline_plugin");
    CHECK(unresolved.front().capability_name == "offline");
    // ... and the manifest holds the complementary set of references (keys() is in sorted order,
    // so printer_agent comes first).
    CHECK(manifest == std::vector<std::string>{"agent;;printer-connection", "here;;slicing-pipeline"});
}

TEST_CASE("unresolved_plugin_capabilities is empty without a resolver", "[Config][plugins]") {
    // CLI/headless leaves the loaded manifest untouched when it serializes, so nothing is lost and
    // there is nothing to prompt about.
    ConfigBase::set_resolve_capability_fn(nullptr);
    std::unique_ptr<DynamicPrintConfig> config(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "plugins"}));
    config->option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"offline"};
    CHECK(config->unresolved_plugin_capabilities().empty());
}

TEST_CASE("unresolved_plugin_capabilities skips a value whose manifest entry is kept", "[Config][plugins]") {
    // A save on a machine without the plugin keeps the entry the manifest already holds, so no
    // reference is lost and there is nothing to prompt about.
    ConfigBase::set_resolve_capability_fn([](const std::string& name, const std::string& type) {
        return name == "offline" ? std::string() : name + ";;" + type;
    });
    std::unique_ptr<DynamicPrintConfig> config(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "plugins"}));
    config->option<ConfigOptionStrings>("slicing_pipeline_plugin", true)->values = {"offline"};
    config->option<ConfigOptionStrings>("plugins", true)->values = {"Pack;3f2a6c1e;offline"};

    const std::vector<UnresolvedPluginCapability> unresolved = config->unresolved_plugin_capabilities();
    config->update_plugin_manifest();
    const std::vector<std::string> manifest = config->option<ConfigOptionStrings>("plugins")->values;
    ConfigBase::set_resolve_capability_fn(nullptr);

    CHECK(unresolved.empty());
    CHECK(manifest == std::vector<std::string>{"Pack;3f2a6c1e;offline"});
}

TEST_CASE("A printer preset keeps the printer_plugins entry of a capability not loaded here", "[Config][plugins]") {
    ConfigBase::set_resolve_capability_fn([](const std::string& name, const std::string& type) {
        return name == "gone" ? std::string() : name + ";;" + type;
    });
    std::unique_ptr<DynamicPrintConfig> config(DynamicPrintConfig::new_from_defaults_keys(
        {"printer_agent", "printer_plugins"}));
    config->option<ConfigOptionString>("printer_agent", true)->value = "gone";
    config->option<ConfigOptionStrings>("printer_plugins", true)->values = {"Pack;3f2a6c1e;gone"};

    const std::vector<UnresolvedPluginCapability> unresolved = config->unresolved_plugin_capabilities();
    config->update_plugin_manifest();
    const std::vector<std::string> manifest = config->option<ConfigOptionStrings>("printer_plugins")->values;
    ConfigBase::set_resolve_capability_fn(nullptr);

    CHECK(unresolved.empty());
    CHECK(manifest == std::vector<std::string>{"Pack;3f2a6c1e;gone"});
    CHECK(config->option("plugins") == nullptr);
}

TEST_CASE("Legacy printer plugin references move into printer_plugins on load", "[Config][plugins]") {
    // A printer preset written before "printer_plugins" existed carries its references under the
    // process preset's key, which is not a printer option; remove_invalid_keys would report and drop
    // them, and the notice for a plugin this machine lacks would go with them.
    std::unique_ptr<DynamicPrintConfig> defaults(DynamicPrintConfig::new_from_defaults_keys(Preset::printer_options()));
    DynamicPrintConfig                  child(*defaults);
    child.option<ConfigOptionStrings>("printer_plugins")->values = {"Parent Agent;1111;agent"};
    child.set_key_value("plugins", new ConfigOptionStrings{"Child Agent;2222;agent"});

    // Merged, not replaced: the child file holds only its own references, the parent's manifest is
    // already in the config the child was built from.
    CHECK(Preset::remove_invalid_keys(child, *defaults).empty());
    CHECK(child.option("plugins") == nullptr);
    CHECK(child.option<ConfigOptionStrings>("printer_plugins")->values ==
          std::vector<std::string>{"Parent Agent;1111;agent", "Child Agent;2222;agent"});

    // A process preset keeps its own manifest: "plugins" is one of its keys.
    std::unique_ptr<DynamicPrintConfig> print_defaults(DynamicPrintConfig::new_from_defaults_keys(
        {"slicing_pipeline_plugin", "plugins"}));
    DynamicPrintConfig print(*print_defaults);
    print.option<ConfigOptionStrings>("plugins")->values = {"Pack;3333;pipeline"};
    CHECK(Preset::remove_invalid_keys(print, *print_defaults).empty());
    CHECK(print.option<ConfigOptionStrings>("plugins")->values == std::vector<std::string>{"Pack;3333;pipeline"});

    // A print preset that somehow holds both keys must still keep its own manifest: the migration only
    // runs for a printer config, else "plugins" would move into a key the same check then strips.
    DynamicPrintConfig both(*print_defaults);
    both.option<ConfigOptionStrings>("plugins")->values = {"Pack;3333;pipeline"};
    both.set_key_value("printer_plugins", new ConfigOptionStrings{"Pack;4444;asset"});
    CHECK(Preset::remove_invalid_keys(both, *print_defaults) == "printer_plugins");
    CHECK(both.option<ConfigOptionStrings>("plugins")->values == std::vector<std::string>{"Pack;3333;pipeline"});
    CHECK(both.option("printer_plugins") == nullptr);
}
TEST_CASE("H2C/A2L-era multi-nozzle and pre-heat config keys exist", "[config]") {
    // Foundation keys backing H2C 6-nozzle cluster grouping, the pre-heat/pre-cool time
    // model, and wipe-tower nozzle-change handling. Defaults must keep existing
    // single-nozzle printers behaving identically.
    Slic3r::DynamicPrintConfig config = Slic3r::DynamicPrintConfig::full_print_config();

    // Printer / per-extruder options
    REQUIRE(config.option<ConfigOptionIntsNullable>("extruder_max_nozzle_count") != nullptr);
    REQUIRE(config.option<ConfigOptionIntsNullable>("extruder_max_nozzle_count")->values == std::vector<int>{1});
    REQUIRE(config.option<ConfigOptionBool>("enable_pre_heating") != nullptr);
    REQUIRE(config.option<ConfigOptionBool>("enable_pre_heating")->value == false);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("hotend_cooling_rate") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("hotend_heating_rate") != nullptr);
    REQUIRE(config.option<ConfigOptionFloat>("machine_hotend_change_time") != nullptr);
    REQUIRE(config.option<ConfigOptionFloat>("machine_prepare_compensation_time") != nullptr);

    // Filament pre-cooling / ramming / nozzle-change (nc) options
    REQUIRE(config.option<ConfigOptionIntsNullable>("filament_pre_cooling_temperature") != nullptr);
    REQUIRE(config.option<ConfigOptionIntsNullable>("filament_pre_cooling_temperature_nc") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_preheat_temperature_delta") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_retract_length_nc") != nullptr);
    REQUIRE(config.option<ConfigOptionFloats>("filament_change_length_nc") != nullptr);
    REQUIRE(config.option<ConfigOptionFloats>("filament_prime_volume_nc") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_ramming_travel_time") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_ramming_travel_time_nc") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_ramming_volumetric_speed") != nullptr);
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_ramming_volumetric_speed_nc") != nullptr);

    // Spot-check defaults that must not alter existing behavior.
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_retract_length_nc")->values == std::vector<double>{10.});
    REQUIRE(config.option<ConfigOptionFloats>("filament_prime_volume_nc")->values == std::vector<double>{60.});
    REQUIRE(config.option<ConfigOptionIntsNullable>("filament_pre_cooling_temperature_nc")->values == std::vector<int>{0});
    REQUIRE(config.option<ConfigOptionFloatsNullable>("filament_ramming_volumetric_speed")->values == std::vector<double>{-1});
}

SCENARIO("ConfigOptionVector::set_to_index with stride=1 copies values correctly", "[Config][set_to_index]") {
    GIVEN("A destination vector and a source vector with 3 values") {
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionFloats src({10.0, 20.0, 30.0});
        std::vector<int> variant_index = {0, 1, 2};
        int stride = 1;

        WHEN("set_to_index is called with stride=1") {
            dest.set_to_index(&src, variant_index, stride);

            THEN("The destination contains the source values") {
                REQUIRE(dest.values.size() == 3);
                REQUIRE(dest.values[0] == 10.0);
                REQUIRE(dest.values[1] == 20.0);
                REQUIRE(dest.values[2] == 30.0);
            }
        }
    }

    GIVEN("A destination vector and a source vector with subset mapping") {
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionFloats src({100.0, 200.0, 300.0});
        std::vector<int> variant_index = {1, 2};
        int stride = 1;

        WHEN("set_to_index maps only indices 1 and 2") {
            dest.set_to_index(&src, variant_index, stride);

            THEN("Only the mapped values are copied, default fills the others") {
                REQUIRE(dest.values.size() == 2);
                REQUIRE(dest.values[0] == 200.0);
                REQUIRE(dest.values[1] == 300.0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index with stride=2 copies grouped values correctly", "[Config][set_to_index]") {
    GIVEN("A destination vector and a source vector with stride=2 (e.g., nozzle groups)") {
        // Source has 4 groups of 2 values each: (10,11), (20,21), (30,31), (40,41)
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionFloats src({10.0, 11.0, 20.0, 21.0, 30.0, 31.0, 40.0, 41.0});
        int stride = 2;

        WHEN("set_to_index maps groups 0, 1, 3") {
            std::vector<int> variant_index = {0, 1, 3};
            dest.set_to_index(&src, variant_index, stride);

            THEN("The destination has 3 groups (6 values) mapped correctly") {
                REQUIRE(dest.values.size() == 6);
                // Group 0: (10, 11)
                REQUIRE(dest.values[0] == 10.0);
                REQUIRE(dest.values[1] == 11.0);
                // Group 1: (20, 21)
                REQUIRE(dest.values[2] == 20.0);
                REQUIRE(dest.values[3] == 21.0);
                // Group 3: (40, 41)
                REQUIRE(dest.values[4] == 40.0);
                REQUIRE(dest.values[5] == 41.0);
            }
        }
    }

    GIVEN("A destination and a single-group source") {
        Slic3r::ConfigOptionFloats dest({0.0});
        // Source has 1 group of 2 values
        Slic3r::ConfigOptionFloats src({50.0, 60.0});
        int stride = 2;

        WHEN("set_to_index maps group 0 from a single-group source") {
            std::vector<int> variant_index = {0};
            dest.set_to_index(&src, variant_index, stride);

            THEN("The destination contains the single group correctly") {
                REQUIRE(dest.values.size() == 2);
                REQUIRE(dest.values[0] == 50.0);
                REQUIRE(dest.values[1] == 60.0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index handles empty dest_index", "[Config][set_to_index]") {
    GIVEN("A destination and source with stride=2") {
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionFloats src({10.0, 11.0, 20.0, 21.0});
        std::vector<int> variant_index = {};
        int stride = 2;

        WHEN("set_to_index is called with an empty index vector") {
            dest.set_to_index(&src, variant_index, stride);

            THEN("The destination is resized to 0") {
                REQUIRE(dest.values.size() == 0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index handles nil values in source", "[Config][set_to_index]") {
    GIVEN("A source with a nil group (stride=2)") {
        Slic3r::ConfigOptionFloatsNullable dest({0.0});
        Slic3r::ConfigOptionFloatsNullable src({10.0, 11.0,
            Slic3r::ConfigOptionFloatsNullable::nil_value(), Slic3r::ConfigOptionFloatsNullable::nil_value(),
            30.0, 31.0});
        int stride = 2;

        WHEN("set_to_index maps all groups including the nil one") {
            std::vector<int> variant_index = {0, 1, 2};
            dest.set_to_index(&src, variant_index, stride);

            THEN("Non-nil groups are copied and the nil group keeps the default") {
                REQUIRE(dest.values.size() == 6);
                // Group 0: (10, 11) — copied
                REQUIRE(dest.values[0] == 10.0);
                REQUIRE(dest.values[1] == 11.0);
                // Group 1: nil — keeps default (the front value = 10.0)
                REQUIRE(dest.values[2] == 10.0);
                REQUIRE(dest.values[3] == 10.0);
                // Group 2: (30, 31) — copied
                REQUIRE(dest.values[4] == 30.0);
                REQUIRE(dest.values[5] == 31.0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index handles out-of-bounds dest_index", "[Config][set_to_index]") {
    GIVEN("A source with only 2 groups (4 values) but dest_index references group 3") {
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionFloats src({10.0, 11.0, 20.0, 21.0}); // 2 groups of stride 2
        int stride = 2;

        WHEN("set_to_index maps group 3 which is out of bounds") {
            std::vector<int> variant_index = {0, 3}; // group 3 is out of range
            dest.set_to_index(&src, variant_index, stride);

            THEN("Group 0 is copied, group 3 falls back to default without crashing") {
                REQUIRE(dest.values.size() == 4);
                // Group 0: (10, 11) — copied
                REQUIRE(dest.values[0] == 10.0);
                REQUIRE(dest.values[1] == 11.0);
                // Group 3: out of bounds — keeps default (10.0 = src.values.front())
                REQUIRE(dest.values[2] == 10.0);
                REQUIRE(dest.values[3] == 10.0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index handles negative dest_index values", "[Config][set_to_index]") {
    GIVEN("A destination and source with a negative entry in dest_index") {
        // The dest is initially empty, so resize fills all slots with src.values.front().
        Slic3r::ConfigOptionFloats dest;
        Slic3r::ConfigOptionFloats src({100.0, 101.0, 200.0, 201.0});
        int stride = 2;

        WHEN("set_to_index maps group 0 and a negative index") {
            std::vector<int> variant_index = {-1, 0};
            dest.set_to_index(&src, variant_index, stride);

            THEN("The negative index is skipped, the valid group is copied") {
                REQUIRE(dest.values.size() == 4);
                // Position 0 (variant_index[0] = -1): skipped, keeps default fill
                // from resize (src.values.front() = 100.0, applied to all new elements)
                REQUIRE(dest.values[0] == 100.0);
                REQUIRE(dest.values[1] == 100.0);
                // Position 1 (variant_index[1] = 0): copied from group 0 of src
                REQUIRE(dest.values[2] == 100.0);
                REQUIRE(dest.values[3] == 101.0);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index handles single-element groups with stride=1", "[Config][set_to_index]") {
    GIVEN("A destination re-mapping one variant index with a stride=1 source") {
        // Simulates the PrintObject.cpp code path: stride=1, variant_index={1}
        Slic3r::ConfigOptionFloats dest({99.0, 99.0, 99.0, 99.0}); // pre-sized for 4 extruders
        Slic3r::ConfigOptionFloats src({0.5, 0.6, 0.7, 0.8});      // 4 extruder values
        std::vector<int> variant_index = {1}; // only extruder 1 is active
        int stride = 1;

        WHEN("set_to_index is called") {
            dest.set_to_index(&src, variant_index, stride);

            THEN("Only the mapped value is copied, rest are defaulted") {
                REQUIRE(dest.values.size() == 1);
                REQUIRE(dest.values[0] == 0.6);
            }
        }
    }
}

SCENARIO("ConfigOptionVector::set_to_index throws on incompatible type", "[Config][set_to_index]") {
    GIVEN("A Floats destination and an Ints source") {
        Slic3r::ConfigOptionFloats dest({0.0});
        Slic3r::ConfigOptionInts src({1, 2, 3});
        std::vector<int> variant_index = {0};
        int stride = 1;

        WHEN("set_to_index is called with mismatched types") {
            THEN("A ConfigurationError is thrown") {
                REQUIRE_THROWS_AS(dest.set_to_index(&src, variant_index, stride), Slic3r::ConfigurationError);
            }
        }
    }
}

TEST_CASE("read_cli applies valid values and collects non-option arguments", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--nozzle-temperature", "210,190", "--reduce-crossing-wall=1", "model.3mf"};
    REQUIRE(config.read_cli(5, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionInts>("nozzle_temperature")->values == std::vector<int>{210, 190});
    REQUIRE(config.opt<ConfigOptionBool>("reduce_crossing_wall")->value);
    REQUIRE(extra == t_config_option_keys{"model.3mf"});
    REQUIRE(keys == t_config_option_keys{"nozzle_temperature", "reduce_crossing_wall"});
}

TEST_CASE("read_cli stops option parsing after the positional delimiter", "[Config][ConfigCLI]")
{
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {
        "orca-slicer", "--nozzle-temperature", "210", "--", "--top-shell-layers", "model.3mf"
    };

    REQUIRE(config.read_cli(6, argv, &extra, &keys));
    const auto* temperature = config.opt<Slic3r::ConfigOptionInts>("nozzle_temperature");
    REQUIRE(temperature != nullptr);
    CHECK(temperature->values == std::vector<int>{210});
    CHECK(extra == t_config_option_keys{"--top-shell-layers", "model.3mf"});
    CHECK(keys == t_config_option_keys{"nozzle_temperature"});
}

TEST_CASE("read_cli rejects unknown options and missing scalar values", "[Config][ConfigCLI]")
{
    SECTION("unknown option")
    {
        Slic3r::DynamicPrintConfig config;
        t_config_option_keys extra, keys;
        const char* argv[] = {"orca-slicer", "--not-an-orca-setting"};

        CHECK_FALSE(config.read_cli(2, argv, &extra, &keys));
        CHECK(extra.empty());
        CHECK(keys.empty());
        CHECK(config.keys().empty());
    }

    SECTION("missing scalar value")
    {
        Slic3r::DynamicPrintConfig config;
        t_config_option_keys extra, keys;
        const char* argv[] = {"orca-slicer", "--top-shell-layers"};

        CHECK_FALSE(config.read_cli(2, argv, &extra, &keys));
        CHECK(extra.empty());
        CHECK(keys.empty());
        CHECK(config.keys().empty());
    }
}

TEST_CASE("read_cli rejects nil for a non-nullable vector option", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--nozzle-temperature", "nil"};
    REQUIRE_FALSE(config.read_cli(3, argv, &extra, &keys));
}

TEST_CASE("read_cli rejects an invalid boolean value", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--reduce-crossing-wall=maybe"};
    REQUIRE_FALSE(config.read_cli(2, argv, &extra, &keys));
}

TEST_CASE("read_cli accepts the common spellings of a boolean value", "[Config]") {
    const auto [text, expected] = GENERATE(table<const char*, bool>({
        {"--reduce-crossing-wall=1", true},
        {"--reduce-crossing-wall=true", true},
        {"--reduce-crossing-wall=Yes", true},
        {"--reduce-crossing-wall=on", true},
        {"--reduce-crossing-wall=enabled", true},
        {"--reduce-crossing-wall=TRUE", true},
        {"--reduce-crossing-wall=oN", true},
        {"--reduce-crossing-wall=0", false},
        {"--reduce-crossing-wall=false", false},
        {"--reduce-crossing-wall=No", false},
        {"--reduce-crossing-wall=off", false},
        {"--reduce-crossing-wall=disabled", false},
        {"--reduce-crossing-wall=FALSE", false},
        {"--reduce-crossing-wall=DiSaBlEd", false},
    }));

    DYNAMIC_SECTION(text) {
        Slic3r::DynamicPrintConfig config;
        t_config_option_keys extra, keys;
        const char* argv[] = {"orca-slicer", text};
        REQUIRE(config.read_cli(2, argv, &extra, &keys));
        REQUIRE(config.opt<ConfigOptionBool>("reduce_crossing_wall")->value == expected);
    }
}

TEST_CASE("read_cli accepts the common boolean spellings inside a bools vector", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=true,no,1"};
    REQUIRE(config.read_cli(2, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{1, 0, 1});
}

TEST_CASE("read_cli trims whitespace around boolean spellings", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--reduce-crossing-wall= true ", "--filament-soluble= true , no ,1"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBool>("reduce_crossing_wall")->value);
    REQUIRE(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{1, 0, 1});
}

TEST_CASE("read_cli normalizes boolean spellings when a bools vector is repeated", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=true", "--filament-soluble=off"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{1, 0});
}

TEST_CASE("read_cli keeps nil alongside boolean spellings in a nullable bools vector", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--enable-overhang-speed=nil,yes,off"};
    REQUIRE(config.read_cli(2, argv, &extra, &keys));
    auto* opt = config.opt<ConfigOptionBoolsNullable>("enable_overhang_speed");
    REQUIRE(opt != nullptr);
    REQUIRE(opt->values.size() == 3);
    REQUIRE(opt->is_nil(0));
    REQUIRE(opt->values[1] == 1);
    REQUIRE(opt->values[2] == 0);
}

TEST_CASE("read_cli rejects an empty item inside a bools vector", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=true,,1"};
    REQUIRE_FALSE(config.read_cli(2, argv, &extra, &keys));
}

TEST_CASE("read_cli rejects an unknown spelling next to a valid one in a bools vector", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=true,affirmative"};
    REQUIRE_FALSE(config.read_cli(2, argv, &extra, &keys));
}

// The normalization lives in read_cli's boolean branches, so options of other types keep the
// value verbatim - a path named "on" or a colour named "true" must not turn into "1".
TEST_CASE("read_cli leaves boolean spellings alone for non-boolean options", "[Config]") {
    SECTION("string option") {
        Slic3r::DynamicPrintAndCLIConfig config;
        t_config_option_keys extra, keys;
        const char* argv[] = {"orca-slicer", "--logfile=true"};
        REQUIRE(config.read_cli(2, argv, &extra, &keys));
        REQUIRE(config.opt<ConfigOptionString>("logfile")->value == "true");
    }
    SECTION("strings vector option") {
        Slic3r::DynamicPrintConfig config;
        t_config_option_keys extra, keys;
        const char* argv[] = {"orca-slicer", "--filament-colour=on;off"};
        REQUIRE(config.read_cli(2, argv, &extra, &keys));
        REQUIRE(config.opt<ConfigOptionStrings>("filament_colour")->values == std::vector<std::string>{"on", "off"});
    }
}

TEST_CASE("read_cli treats a bare boolean flag as true without consuming the next argument", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--reduce-crossing-wall", "model.3mf"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBool>("reduce_crossing_wall")->value);
    REQUIRE(extra == t_config_option_keys{"model.3mf"});
}

TEST_CASE("read_cli rejects an invalid scalar numeric value", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--top-shell-layers", "several"};
    REQUIRE_FALSE(config.read_cli(3, argv, &extra, &keys));
}

TEST_CASE("A scalar option keeps its value when deserializing fails", "[Config]") {
    using Catch::Matchers::WithinAbs;

    SECTION("float") {
        ConfigOptionFloat opt(7.5);
        REQUIRE_FALSE(opt.deserialize("abc"));
        CHECK_THAT(opt.value, WithinAbs(7.5, 1e-9));
    }
    SECTION("int") {
        ConfigOptionInt opt(3);
        REQUIRE_FALSE(opt.deserialize("abc"));
        CHECK(opt.value == 3);
    }
    SECTION("percent") {
        ConfigOptionPercent opt(40.);
        REQUIRE_FALSE(opt.deserialize("abc%"));
        CHECK_THAT(opt.value, WithinAbs(40., 1e-9));
    }
    SECTION("float or percent") {
        ConfigOptionFloatOrPercent opt(0.4, false);
        REQUIRE_FALSE(opt.deserialize("abc%"));
        CHECK_THAT(opt.value, WithinAbs(0.4, 1e-9));
        CHECK_FALSE(opt.percent);
    }
    SECTION("point") {
        ConfigOptionPoint opt(Vec2d(1., 2.));
        REQUIRE_FALSE(opt.deserialize("5,abc"));
        CHECK(opt.value == Vec2d(1., 2.));
    }
    SECTION("point3") {
        ConfigOptionPoint3 opt(Vec3d(1., 2., 3.));
        REQUIRE_FALSE(opt.deserialize("5,6,abc"));
        CHECK(opt.value == Vec3d(1., 2., 3.));
    }
}

TEST_CASE("A scalar option still takes a valid value", "[Config]") {
    using Catch::Matchers::WithinAbs;

    ConfigOptionFloatOrPercent opt(0.4, false);
    REQUIRE(opt.deserialize("50%"));
    CHECK_THAT(opt.value, WithinAbs(50., 1e-9));
    CHECK(opt.percent);

    ConfigOptionPoint point;
    REQUIRE(point.deserialize("3x4"));
    CHECK(point.value == Vec2d(3., 4.));
}

TEST_CASE("read_cli appends values when a vector option is repeated", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--nozzle-temperature", "210", "--nozzle-temperature", "190,200"};
    REQUIRE(config.read_cli(5, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionInts>("nozzle_temperature")->values == std::vector<int>{210, 190, 200});
    // the key is recorded once, on first use
    REQUIRE(keys == t_config_option_keys{"nozzle_temperature"});
}

TEST_CASE("read_cli parses a bools vector given in the --flag=values form", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=1,0,1"};
    REQUIRE(config.read_cli(2, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{1, 0, 1});
}

TEST_CASE("read_cli rejects an invalid value inside a bools vector", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble=1,maybe"};
    REQUIRE_FALSE(config.read_cli(2, argv, &extra, &keys));
}

TEST_CASE("read_cli appends true for a bare bools vector flag", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-soluble"};
    REQUIRE(config.read_cli(2, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{1});
}

TEST_CASE("read_cli splits a strings vector on semicolons and unescapes quoted items", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-colour", "#FF0000;\"a\\nb\";#00FF00"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    auto& values = config.opt<ConfigOptionStrings>("filament_colour")->values;
    REQUIRE(values == std::vector<std::string>{"#FF0000", "a\nb", "#00FF00"});
}

TEST_CASE("read_cli rejects a strings vector with an unterminated quote", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-colour", "\"oops"};
    REQUIRE_FALSE(config.read_cli(3, argv, &extra, &keys));
}

TEST_CASE("read_cli parses a points vector in the NxM coordinate form", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--printable-area", "0x0,200x0,200x200,0x200"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    auto& points = config.opt<ConfigOptionPoints>("printable_area")->values;
    REQUIRE(points.size() == 4);
    REQUIRE_THAT(points[1].x(), Catch::Matchers::WithinAbs(200.0, 1e-9));
    REQUIRE_THAT(points[1].y(), Catch::Matchers::WithinAbs(0.0, 1e-9));
    REQUIRE_THAT(points[3].x(), Catch::Matchers::WithinAbs(0.0, 1e-9));
    REQUIRE_THAT(points[3].y(), Catch::Matchers::WithinAbs(200.0, 1e-9));
}

TEST_CASE("Forward-compatible settings import substitutes typed defaults and records changes",
          "[Config][ConfigSubstitution]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const ConfigOption *flavor_before = config.option("gcode_flavor");
    REQUIRE(flavor_before != nullptr);
    const std::string default_flavor = flavor_before->serialize();
    // Start each option away from its default so a substitution with the default is observable.
    config.set_deserialize_strict("gcode_flavor", default_flavor == "klipper" ? "reprapfirmware" : "klipper");
    REQUIRE(config.option("gcode_flavor")->serialize() != default_flavor);

    ConfigSubstitutionContext enum_context(ForwardCompatibilitySubstitutionRule::Enable);
    config.set_deserialize("gcode_flavor", "future_flavor", enum_context);
    REQUIRE(enum_context.substitutions.size() == 1);
    CHECK(enum_context.substitutions.front().old_value == "future_flavor");
    REQUIRE(enum_context.substitutions.front().new_value != nullptr);
    CHECK(enum_context.substitutions.front().new_value->serialize() == default_flavor);
    CHECK(config.option("gcode_flavor")->serialize() == default_flavor);

    config.set_deserialize_strict("gcode_comments", "0");
    ConfigSubstitutionContext bool_context(ForwardCompatibilitySubstitutionRule::EnableSilent);
    CHECK(config.set_deserialize_nothrow("gcode_comments", "on", bool_context));
    CHECK(config.opt<ConfigOptionBool>("gcode_comments")->value);
    CHECK(bool_context.substitutions.empty());

    config.set_deserialize_strict("enable_overhang_bridge_fan", "0");
    ConfigSubstitutionContext default_true_context(ForwardCompatibilitySubstitutionRule::Enable);
    config.set_deserialize("enable_overhang_bridge_fan", "future_cooling_value", default_true_context);
    CHECK(config.opt<ConfigOptionBools>("enable_overhang_bridge_fan")->values == std::vector<unsigned char>{1});
    REQUIRE(default_true_context.substitutions.size() == 1);
    CHECK(default_true_context.substitutions.front().new_value->serialize() == "1");

    config.set_deserialize_strict("filament_soluble", "1");
    ConfigSubstitutionContext default_false_context(ForwardCompatibilitySubstitutionRule::Enable);
    config.set_deserialize("filament_soluble", "future_material_value", default_false_context);
    CHECK(config.opt<ConfigOptionBools>("filament_soluble")->values == std::vector<unsigned char>{0});
    REQUIRE(default_false_context.substitutions.size() == 1);
    CHECK(default_false_context.substitutions.front().new_value->serialize() == "0");

    ConfigSubstitutionContext numeric_context(ForwardCompatibilitySubstitutionRule::Enable);
    CHECK_FALSE(config.set_deserialize_nothrow("layer_height", "not-a-number", numeric_context));
    CHECK(numeric_context.substitutions.empty());

    ConfigSubstitutionContext nil_context(ForwardCompatibilitySubstitutionRule::Enable);
    CHECK_THROWS_AS(config.set_deserialize("filament_soluble", "nil", nil_context), ConfigurationError);

    DynamicConfig no_definition;
    ConfigSubstitutionContext no_definition_context(ForwardCompatibilitySubstitutionRule::Disable);
    CHECK_THROWS_AS(no_definition.set_deserialize("some_option", "1", no_definition_context), NoDefinitionException);
}

TEST_CASE("Config substitutions order by option key and old value", "[Config][ConfigSubstitution]")
{
    ConfigOptionDef first_definition;
    first_definition.opt_key = "first_option";
    ConfigOptionDef second_definition;
    second_definition.opt_key = "second_option";

    ConfigSubstitution first;
    first.opt_def = &first_definition;
    first.old_value = "old-a";
    ConfigSubstitution same_value;
    same_value.opt_def = &first_definition;
    same_value.old_value = "old-a";
    ConfigSubstitution later_value;
    later_value.opt_def = &first_definition;
    later_value.old_value = "old-b";
    ConfigSubstitution later_option;
    later_option.opt_def = &second_definition;
    // An older value on a later key: the key orders first, then the old value.
    later_option.old_value = "old-0";

    CHECK(first == same_value);
    CHECK_FALSE(first == later_value);
    CHECK(first < later_value);
    CHECK_FALSE(later_value < first);
    CHECK(first < later_option);
    CHECK_FALSE(later_option < first);
}

// logfile is a CLI-only option, so it needs the config type whose def pulls in cli_misc_config_def.
TEST_CASE("read_cli stores the log file path as a string", "[Config]") {
    Slic3r::DynamicPrintAndCLIConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--logfile", "orca.log"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    REQUIRE(config.opt<ConfigOptionString>("logfile")->value == "orca.log");
}

TEST_CASE("read_cli accepts nil entries for a nullable vector option", "[Config]") {
    Slic3r::DynamicPrintConfig config;
    t_config_option_keys extra, keys;
    const char* argv[] = {"orca-slicer", "--filament-retraction-length", "nil,2.5"};
    REQUIRE(config.read_cli(3, argv, &extra, &keys));
    auto* opt = config.opt<ConfigOptionFloatsNullable>("filament_retraction_length");
    REQUIRE(opt != nullptr);
    REQUIRE(opt->values.size() == 2);
    REQUIRE(opt->is_nil(0));
    REQUIRE_FALSE(opt->is_nil(1));
    REQUIRE_THAT(opt->values[1], Catch::Matchers::WithinAbs(2.5, 1e-9));
}

TEST_CASE("Legacy SLA vector corrections are expanded into axis options", "[Config][ConfigLegacy]")
{
    DynamicPrintConfig config;
    config.set_key_value("relative_correction", new ConfigOptionFloats({1.1, 1.2}));
    config.set_key_value("material_correction", new ConfigOptionFloats({0.9, 0.8}));
    // An axis option that is already present is not overwritten from the legacy vector.
    config.set_key_value("material_correction_y", new ConfigOptionFloat(0.7));
    handle_legacy_sla(config);

    CHECK_THAT(config.opt_float("relative_correction_x"), Catch::Matchers::WithinAbs(1.1, 1e-9));
    CHECK_THAT(config.opt_float("relative_correction_y"), Catch::Matchers::WithinAbs(1.1, 1e-9));
    CHECK_THAT(config.opt_float("relative_correction_z"), Catch::Matchers::WithinAbs(1.2, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_x"), Catch::Matchers::WithinAbs(0.9, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_y"), Catch::Matchers::WithinAbs(0.7, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_z"), Catch::Matchers::WithinAbs(0.8, 1e-9));
}

TEST_CASE("Legacy composite thumbnail values become canonical definitions", "[Config][ConfigLegacy]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    // A size without a format takes the legacy thumbnails_format, which is not the default PNG here.
    config.set_deserialize_strict("thumbnails_format", "JPG");
    config.set("thumbnails", "16x16,32x32/PNG");
    config.handle_legacy_composite();
    CHECK(config.opt_string("thumbnails") == "16x16/JPG, 32x32/PNG");
}

TEST_CASE("Legacy composite wiping matrix detects whether custom entries exist", "[Config][ConfigLegacy]")
{
    DynamicPrintConfig defaults;
    defaults.set_key_value("wiping_volumes_matrix", new ConfigOptionFloats({0., 140., 140., 0.}));
    defaults.handle_legacy_composite();
    CHECK_FALSE(defaults.opt_bool("wiping_volumes_use_custom_matrix"));

    DynamicPrintConfig custom;
    custom.set_key_value("wiping_volumes_matrix", new ConfigOptionFloats({0., 141., 140., 0.}));
    custom.handle_legacy_composite();
    CHECK(custom.opt_bool("wiping_volumes_use_custom_matrix"));
}

// get_at() returns values.front() for an out-of-range index, so calling it on an empty vector
// option is UB. filament_id and filament_is_support are unpopulated on a CLI from-scratch slice.
TEST_CASE("get_filament_type treats empty vector options as absent", "[Config][Filament]")
{
    DynamicPrintConfig config;
    std::string displayed;

    SECTION("an empty filament_type yields no type at all")
    {
        config.set_key_value("filament_type", new ConfigOptionStrings());
        REQUIRE(config.get_filament_type(displayed, 0) == "");
    }

    SECTION("an empty filament_is_support falls back to the plain filament type")
    {
        config.set_key_value("filament_type", new ConfigOptionStrings({"PETG"}));
        config.set_key_value("filament_is_support", new ConfigOptionBools());
        REQUIRE(config.get_filament_type(displayed, 0) == "PETG");
        REQUIRE(displayed == "PETG");
    }

    SECTION("a support filament with an empty filament_id resolves from the type alone")
    {
        config.set_key_value("filament_type", new ConfigOptionStrings({"PLA"}));
        config.set_key_value("filament_is_support", new ConfigOptionBools({true}));
        config.set_key_value("filament_id", new ConfigOptionStrings());
        REQUIRE(config.get_filament_type(displayed, 0) == "PLA-S");
        REQUIRE(displayed == "Sup.PLA");
    }

    SECTION("a populated filament_id still selects the support type by id")
    {
        config.set_key_value("filament_type", new ConfigOptionStrings({"PETG"}));
        config.set_key_value("filament_is_support", new ConfigOptionBools({true}));
        config.set_key_value("filament_id", new ConfigOptionStrings({"GFS00"}));
        REQUIRE(config.get_filament_type(displayed, 0) == "PLA-S");
        REQUIRE(displayed == "Sup.PLA");
    }
}

namespace {

// min_object_distance reads exactly these three options.
DynamicPrintConfig spacing_config(PrinterTechnology tech, PrintSequence seq, double clearance_radius)
{
    DynamicPrintConfig c;
    c.set_key_value("printer_technology", new ConfigOptionEnum<PrinterTechnology>(tech));
    c.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(seq));
    c.set_key_value("extruder_clearance_radius", new ConfigOptionFloat(clearance_radius));
    return c;
}

} // namespace

TEST_CASE("min_object_distance floors object spacing per print sequence", "[Config]")
{
    struct Case
    {
        std::string       description;
        PrinterTechnology tech;
        PrintSequence     sequence;
        double            clearance_radius;
        double            expected;
    };

    auto c = GENERATE(values<Case>({
        {"sequential FFF takes a clearance radius above the floor", ptFFF, PrintSequence::ByObject, 12., 12.},
        {"sequential FFF holds the floor at the radius",            ptFFF, PrintSequence::ByObject,  6.,  6.},
        {"sequential FFF holds the floor below the radius",         ptFFF, PrintSequence::ByObject,  4.,  6.},
        {"layered FFF ignores the clearance radius",                ptFFF, PrintSequence::ByLayer,  12.,  6.},
        {"SLA is a flat 6mm",                                       ptSLA, PrintSequence::ByObject, 12.,  6.},
        {"SLA ignores the print sequence too",                      ptSLA, PrintSequence::ByLayer,  12.,  6.},
    }));

    DYNAMIC_SECTION(c.description)
    {
        CHECK_THAT(min_object_distance(spacing_config(c.tech, c.sequence, c.clearance_radius)),
                   Catch::Matchers::WithinAbs(c.expected, 1e-9));
    }
}

TEST_CASE("min_object_distance yields no floor when an FFF config lacks the options", "[Config]")
{
    // Missing options yield 0 rather than an error, so a caller gets no floor at all.
    SECTION("no clearance radius") {
        DynamicPrintConfig c;
        c.set_key_value("printer_technology", new ConfigOptionEnum<PrinterTechnology>(ptFFF));
        c.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByObject));
        CHECK_THAT(min_object_distance(c), Catch::Matchers::WithinAbs(0., 1e-9));
    }

    SECTION("no print sequence") {
        DynamicPrintConfig c;
        c.set_key_value("printer_technology", new ConfigOptionEnum<PrinterTechnology>(ptFFF));
        c.set_key_value("extruder_clearance_radius", new ConfigOptionFloat(12.));
        CHECK_THAT(min_object_distance(c), Catch::Matchers::WithinAbs(0., 1e-9));
    }

    SECTION("nothing at all") {
        CHECK_THAT(min_object_distance(DynamicPrintConfig{}), Catch::Matchers::WithinAbs(0., 1e-9));
    }

    SECTION("an unset printer technology is treated as FFF") {
        DynamicPrintConfig c;
        c.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByObject));
        c.set_key_value("extruder_clearance_radius", new ConfigOptionFloat(12.));
        CHECK_THAT(min_object_distance(c), Catch::Matchers::WithinAbs(12., 1e-9));
    }
}

namespace {

struct MigrationDefinition : ConfigDef {
    MigrationDefinition()
    {
        add("new_int", coInt)->set_default_value(new ConfigOptionInt(0));
    }
};

struct MigrationConfig : DynamicConfig {
    MigrationDefinition definition;

    const ConfigDef *def() const override { return &definition; }

protected:
    void handle_legacy(t_config_option_key &key, std::string &value) const override
    {
        if (key == "legacy_int") {
            key = "new_int";
            value = "42";
        } else if (key == "removed_int") {
            key.clear();
        }
    }
};

} // namespace

TEST_CASE("ConfigBase migration rewrites and records removed keys, then rejects unknown keys", "[Config][ConfigMigration]")
{
    MigrationConfig config;
    ConfigSubstitutionContext context(ForwardCompatibilitySubstitutionRule::Disable);

    REQUIRE(config.set_deserialize_nothrow("legacy_int", "7", context));
    REQUIRE(config.opt<ConfigOptionInt>("new_int") != nullptr);
    CHECK(config.opt<ConfigOptionInt>("new_int")->value == 42);

    REQUIRE(config.set_deserialize_nothrow("removed_int", "ignored", context));
    REQUIRE(config.set_deserialize_nothrow("removed_int", "ignored-again", context));
    CHECK(context.unrecogized_keys == std::vector<std::string>{"removed_int"});
    CHECK(context.empty());
    REQUIRE_THROWS_AS(config.set_deserialize_strict("future_int", "7"), UnknownOptionException);
}

namespace {

struct AliasContractDefinition : ConfigDef {
    AliasContractDefinition()
    {
        ConfigOptionDef *canonical = add("canonical_int", coInt);
        canonical->set_default_value(new ConfigOptionInt(0));
        canonical->aliases.emplace_back("legacy_int_alias");
    }
};

struct AliasContractConfig : DynamicConfig {
    AliasContractDefinition definition;

    const ConfigDef *def() const override { return &definition; }
};

} // namespace

TEST_CASE("Config aliases deserialize into their canonical setting",
          "[Config][ConfigMigration]")
{
    AliasContractConfig config;
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    config.set_deserialize("legacy_int_alias", "42", substitutions);

    const ConfigOptionInt *canonical = config.opt<ConfigOptionInt>("canonical_int");
    REQUIRE(canonical != nullptr);
    CHECK(canonical->value == 42);
    CHECK(config.opt<ConfigOptionInt>("legacy_int_alias") == nullptr);
    CHECK_THROWS_AS(config.set_deserialize("unknown_config_contract_key", "1", substitutions), UnknownOptionException);
    CHECK(canonical->value == 42);
}

TEST_CASE("handle_legacy maps the boolean arc fitting values to modes", "[Config]") {
    const auto [value, mode] = GENERATE(table<std::string, ArcFittingMode>({
        { "0",             ArcFittingMode::Disabled },
        { "false",         ArcFittingMode::Disabled },
        { "1",             ArcFittingMode::Enabled },
        { "true",          ArcFittingMode::Enabled },
        { "sparse_infill", ArcFittingMode::SparseInfill },
    }));
    INFO(value);
    ConfigSubstitutionContext ctxt(ForwardCompatibilitySubstitutionRule::Disable);
    DynamicPrintConfig config;
    config.set_deserialize("enable_arc_fitting", value, ctxt);
    CHECK(config.opt_enum<ArcFittingMode>("enable_arc_fitting") == mode);
}

TEST_CASE("handle_legacy migrates the adaptive TPMS keys", "[Config]") {
    ConfigSubstitutionContext ctxt(ForwardCompatibilitySubstitutionRule::Enable);
    DynamicPrintConfig config;
    config.set_deserialize("tpms_adaptive", "stepped_shells", ctxt);
    config.set_deserialize("tpms_interior_density", "12%", ctxt);
    config.set_deserialize("tpms_adaptive_gradient", "quadratic", ctxt);

    CHECK(config.opt_enum<AdaptiveInfillMode>("adaptive_infill_mode") == AdaptiveInfillMode::SteppedShells);
    CHECK(config.option<ConfigOptionPercent>("adaptive_infill_interior_density")->value == Catch::Approx(12.));
    CHECK(config.opt_enum<AdaptiveInfillGradient>("adaptive_infill_gradient") == AdaptiveInfillGradient::Quadratic);
    CHECK(ctxt.substitutions.empty());
}

TEST_CASE("normalize_fdm leaves feature filaments on Default", "[Config]") {
    DynamicPrintConfig config;
    config.set_key_value("sparse_infill_filament_id", new ConfigOptionInt(2));
    config.set_key_value("internal_solid_filament_id", new ConfigOptionInt(0));
    config.set_key_value("top_surface_filament_id", new ConfigOptionInt(3));
    config.normalize_fdm();
    CHECK(config.opt_int("internal_solid_filament_id") == 0);
    CHECK_FALSE(config.has("bottom_surface_filament_id"));
}

TEST_CASE("silent_mode is no longer saved and is dropped on load", "[Config]") {
    DynamicPrintConfig full;
    full.apply(FullPrintConfig::defaults());
    CHECK_FALSE(full.has("silent_mode"));

    // Projects saved before its removal still carry it.
    ConfigSubstitutionContext ctxt(ForwardCompatibilitySubstitutionRule::Enable);
    DynamicPrintConfig        config;
    config.set_deserialize("silent_mode", "0", ctxt);
    CHECK_FALSE(config.has("silent_mode"));
    CHECK(ctxt.unrecogized_keys == std::vector<std::string>{"silent_mode"});
}

TEST_CASE("handle_legacy migrates every IDEX/IQEX key testers already have", "[Config]") {
    // Three eras of saved profiles: the feature shipped as iXex (is_ixex + ixex_*), the clearance
    // pair was renamed to say what it measures, then the whole prefix became imex_. Driven from the
    // full era-1 key list, because the gap this test was rewritten to catch was a key the earlier
    // hand-picked version simply did not mention.
    ConfigSubstitutionContext ctxt(ForwardCompatibilitySubstitutionRule::Enable);

    DynamicPrintConfig era1;
    era1.set_deserialize("is_ixex", "1", ctxt);
    era1.set_deserialize("ixex_gantry_count", "2", ctxt);
    era1.set_deserialize("ixex_tools_per_gantry", "2", ctxt);
    era1.set_deserialize("ixex_carriage_width_x", "12.5", ctxt);
    era1.set_deserialize("ixex_carriage_width_y", "7.25", ctxt);
    era1.set_deserialize("ixex_carriage_margin", "1.5", ctxt);
    era1.set_deserialize("ixex_tool_layout", "front-right", ctxt);
    era1.set_deserialize("ixex_viz_theme", "deuteranopia", ctxt);
    era1.set_deserialize("ixex_parallel_mode", "copy", ctxt);
    era1.set_deserialize("ixex_mode_names", "\"Duplicate\";\"Mirror\"", ctxt);
    era1.set_deserialize("ixex_mode_active_tools", "\"0:P,1:C\";\"0:P,1:M\"", ctxt);
    era1.set_deserialize("ixex_mode_gcodes", "\"M118 copy\";\"M118 mirror\"", ctxt);

    // The gate first: every other value is inert without it, and a populated but disabled config is
    // worse than an empty one because it looks configured.
    REQUIRE(era1.option("is_imex") != nullptr);
    CHECK(era1.opt_bool("is_imex"));

    CHECK(era1.opt_int("imex_gantry_count") == 2);
    CHECK(era1.opt_int("imex_tools_per_gantry") == 2);
    CHECK(era1.opt_float("imex_nozzle_clearance_x") == Catch::Approx(12.5));
    CHECK(era1.opt_float("imex_nozzle_clearance_y") == Catch::Approx(7.25));
    CHECK(era1.opt_float("imex_carriage_margin") == Catch::Approx(1.5));
    CHECK(era1.opt_string("imex_parallel_mode") == "copy");

    // Both enums changed type from coString, and a forward-compatible substitution would hand back
    // a default rather than fail, so assert the value and not merely that the option exists.
    CHECK(era1.opt_enum<ImexToolLayout>("imex_tool_layout") == ImexToolLayout::FrontRight);
    CHECK(era1.opt_enum<ImexVizTheme>("imex_viz_theme") == ImexVizTheme::Deuteranopia);

    // The three lists carry escaped, semicolon-separated values - the likeliest place for a silent
    // change - so check both elements survive in order.
    CHECK(era1.opt_string("imex_mode_names", 0u) == "Duplicate");
    CHECK(era1.opt_string("imex_mode_names", 1u) == "Mirror");
    CHECK(era1.opt_string("imex_mode_active_tools", 0u) == "0:P,1:C");
    CHECK(era1.opt_string("imex_mode_gcodes", 1u) == "M118 mirror");

    // Era 2: renamed clearance keys, still under the old prefix.
    DynamicPrintConfig era2;
    era2.set_deserialize("ixex_nozzle_clearance_x", "3.5", ctxt);
    CHECK(era2.opt_float("imex_nozzle_clearance_x") == Catch::Approx(3.5));

    // Era 3 (current) is untouched by the branch.
    DynamicPrintConfig era3;
    era3.set_deserialize("imex_nozzle_clearance_x", "9.0", ctxt);
    CHECK(era3.opt_float("imex_nozzle_clearance_x") == Catch::Approx(9.0));

    // The two keys with no modern counterpart are dropped and reported, not mapped onto a key that
    // does not exist.
    ConfigSubstitutionContext obsolete_ctxt(ForwardCompatibilitySubstitutionRule::Enable);
    DynamicPrintConfig        obsolete;
    obsolete.set_deserialize("ixex_primary_col", "1", obsolete_ctxt);
    obsolete.set_deserialize("ixex_primary_row", "0", obsolete_ctxt);
    CHECK(obsolete.option("imex_primary_col") == nullptr);
    CHECK(obsolete.option("imex_primary_row") == nullptr);
    CHECK(obsolete_ctxt.unrecogized_keys.size() == 2);
}

TEST_CASE("Static print configs compare, order and hash by their option values", "[Config]")
{
    // PrintObjectConfig comes from PRINT_CONFIG_CLASS_DEFINE; PrintConfig combines MachineEnvelopeConfig
    // and GCodeConfig through PRINT_CONFIG_CLASS_DERIVED_DEFINE. Both generate hash(), operator==,
    // operator< and the option registration from the same option list. The hash inequalities use fixed
    // inputs, so they are deterministic; they check that hash() covers the changed option.
    SECTION("default-constructed configs are equal and find their options by key")
    {
        PrintObjectConfig a, b;
        REQUIRE(a == b);
        REQUIRE(a.hash() == b.hash());
        REQUIRE_FALSE(a < b);
        REQUIRE_FALSE(b < a);
        REQUIRE(a.optptr("layer_height") == &a.layer_height);
        REQUIRE(a.optptr("brim_object_gap") == &a.brim_object_gap);
    }

    SECTION("one differing option makes the configs unequal and orders them")
    {
        PrintObjectConfig a, b;
        b.layer_height.value = a.layer_height.value + 0.05;
        REQUIRE(a != b);
        REQUIRE(a.hash() != b.hash());
        REQUIRE(a < b);
        REQUIRE_FALSE(b < a);
    }

    SECTION("ordering is decided by the first option in declaration order that differs")
    {
        PrintObjectConfig a, b;
        a.brim_object_gap.value = b.brim_object_gap.value + 1.0;  // declared first
        a.layer_height.value    = b.layer_height.value - 0.05;    // declared later, points the other way
        REQUIRE(b < a);
        REQUIRE_FALSE(a < b);
    }

    SECTION("a derived config sees differences in its parents and in its own options")
    {
        PrintConfig a, b;
        REQUIRE(a == b);
        REQUIRE(a.hash() == b.hash());

        b.gcode_flavor.value = b.gcode_flavor.value == gcfMarlinLegacy ? gcfKlipper : gcfMarlinLegacy;  // GCodeConfig parent
        REQUIRE(a != b);
        REQUIRE(a.hash() != b.hash());

        PrintConfig c, d;
        d.skirt_distance.value = c.skirt_distance.value + 1.0;  // PrintConfig's own list
        REQUIRE(c != d);
        REQUIRE(c.hash() != d.hash());
        REQUIRE(c.optptr("skirt_distance") == &c.skirt_distance);
        REQUIRE(c.optptr("gcode_flavor") == &c.gcode_flavor);
    }
}

namespace {

// Keys whose values differ between two full configs, compared as text so enum names count too.
std::vector<std::string> differing_keys(const FullPrintConfig &a, const FullPrintConfig &b)
{
    std::vector<std::string> keys;
    for (const std::string &key : a.keys())
        if (a.opt_serialize(key) != b.opt_serialize(key))
            keys.push_back(key);
    return keys;
}

// Applies source to one full config member by member and to another key by key, as apply() did before
// static configs could apply themselves.
template<class Source> void check_member_apply_matches_key_apply(const Source &source)
{
    FullPrintConfig by_member;
    FullPrintConfig by_key;
    by_member.apply(source);
    by_key.apply_only(source, source.keys());
    CHECK(differing_keys(by_member, by_key).empty());
    CHECK_FALSE(differing_keys(by_member, FullPrintConfig()).empty());
}

bool is_numeric_option_type(const ConfigOptionType type)
{
    switch (type) {
    case coFloat:
    case coFloats:
    case coInt:
    case coInts:
    case coPercent:
    case coPercents:
    case coFloatOrPercent:
    case coFloatsOrPercents:
        return true;
    default:
        return false;
    }
}

bool is_integer_option_type(const ConfigOptionType type)
{
    return type == coInt || type == coInts;
}

bool is_percent_option_type(const ConfigOptionType type)
{
    return type == coPercent || type == coPercents;
}

std::string serialize_numeric_boundary(const ConfigOptionType type, const double value)
{
    std::ostringstream stream;
    if (is_integer_option_type(type))
        stream << static_cast<long long>(std::llround(value));
    else
        stream << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
    if (is_percent_option_type(type))
        stream << '%';
    return stream.str();
}

// An empty aggregate has no unambiguous serialized representation: a group
// deserializer treats empty input as one empty group, and a float vector's as one
// zero. Keep the registered cases explicit while exercising every other default below.
const std::set<std::string> expected_empty_aggregate_defaults = {"extruder_nozzle_diameter", "extruder_printable_area"};

// A value of the option's type that differs from its default, used to prove that
// deserialization really replaces the stored value. For enums, the decoded values
// it must produce.
struct Representative {
    std::string      text;
    std::vector<int> enum_values;
};

Representative representative_value(const ConfigOptionDef &def, const ConfigOption &default_option)
{
    switch (def.type) {
    case coFloat: return {"12.5", {}};
    case coFloats: return {"12.5,7.25", {}};
    case coInt: return {"7", {}};
    case coInts: return {"7,3", {}};
    case coPercent: return {"37%", {}};
    case coPercents: return {"37%,12%", {}};
    case coFloatOrPercent: return {"37%", {}};
    case coFloatsOrPercents: return {"37%,1.5", {}};
    case coString: return {"schema-roundtrip", {}};
    case coStrings: return {"schema-roundtrip;second-value", {}};
    case coPoint: return {"1,2", {}};
    case coPoints: return {"1x2,3x4", {}};
    case coPoint3: return {"1,2,3", {}};
    case coPointsGroups: return {"1x2,3x4#5x6", {}};
    case coIntsGroups: return {"1,2#3", {}};
    case coBool: return {default_option.getBool() ? "0" : "1", {}};
    case coBools: return {default_option.serialize() == "1,0" ? "0,1" : "1,0", {}};
    case coEnum:
    case coEnums: {
        // Keys whose values differ from each other and from the first default value.
        const auto *default_list = dynamic_cast<const ConfigOptionInts *>(&default_option);
        const int   default_value = default_list == nullptr ? default_option.getInt() :
                                    default_list->values.empty() ? -1 : default_list->values.front();
        Representative out;
        for (const auto &[key, value] : *def.enum_keys_map) {
            if (value == default_value || (!out.enum_values.empty() && value == out.enum_values.front()))
                continue;
            if (!out.text.empty())
                out.text += ',';
            out.text += key;
            out.enum_values.push_back(value);
            if (def.type == coEnum || out.enum_values.size() == 2)
                break;
        }
        return out;
    }
    default: return {};
    }
}

template<class T> const T &option_as(const ConfigOption &option)
{
    const T *typed = dynamic_cast<const T *>(&option);
    REQUIRE(typed != nullptr);
    return *typed;
}

// Checks every decoded field of an option deserialized from representative_value().
void check_representative_values(const ConfigOptionDef &def, const ConfigOption &option, const Representative &representative)
{
    using Catch::Matchers::WithinAbs;
    switch (def.type) {
    case coFloat: CHECK_THAT(option_as<ConfigOptionFloat>(option).value, WithinAbs(12.5, 1e-12)); break;
    case coPercent: CHECK_THAT(option_as<ConfigOptionPercent>(option).value, WithinAbs(37., 1e-12)); break;
    case coFloats:
    case coPercents: {
        const auto &values = option_as<ConfigOptionVector<double>>(option).values;
        REQUIRE(values.size() == 2);
        CHECK_THAT(values[0], WithinAbs(def.type == coFloats ? 12.5 : 37., 1e-12));
        CHECK_THAT(values[1], WithinAbs(def.type == coFloats ? 7.25 : 12., 1e-12));
        break;
    }
    case coFloatOrPercent: {
        const auto &value = option_as<ConfigOptionFloatOrPercent>(option);
        CHECK_THAT(value.value, WithinAbs(37., 1e-12));
        CHECK(value.percent);
        break;
    }
    case coFloatsOrPercents: {
        const auto &values = option_as<ConfigOptionVector<FloatOrPercent>>(option).values;
        REQUIRE(values.size() == 2);
        CHECK_THAT(values[0].value, WithinAbs(37., 1e-12));
        CHECK(values[0].percent);
        CHECK_THAT(values[1].value, WithinAbs(1.5, 1e-12));
        CHECK_FALSE(values[1].percent);
        break;
    }
    case coInt: CHECK(option_as<ConfigOptionInt>(option).value == 7); break;
    case coInts: CHECK(option_as<ConfigOptionVector<int>>(option).values == std::vector<int>{7, 3}); break;
    case coString: CHECK(option_as<ConfigOptionString>(option).value == "schema-roundtrip"); break;
    case coStrings:
        CHECK(option_as<ConfigOptionStrings>(option).values == std::vector<std::string>{"schema-roundtrip", "second-value"});
        break;
    case coPoint: CHECK(option_as<ConfigOptionPoint>(option).value == Vec2d(1., 2.)); break;
    case coPoints: CHECK(option_as<ConfigOptionPoints>(option).values == std::vector<Vec2d>{Vec2d(1., 2.), Vec2d(3., 4.)}); break;
    case coPoint3: CHECK(option_as<ConfigOptionPoint3>(option).value == Vec3d(1., 2., 3.)); break;
    case coPointsGroups: {
        const auto &groups = option_as<ConfigOptionPointsGroups>(option).values;
        REQUIRE(groups.size() == 2);
        CHECK(groups[0] == Vec2ds{Vec2d(1., 2.), Vec2d(3., 4.)});
        CHECK(groups[1] == Vec2ds{Vec2d(5., 6.)});
        break;
    }
    case coIntsGroups:
        CHECK(option_as<ConfigOptionIntsGroups>(option).values == std::vector<std::vector<int>>{{1, 2}, {3}});
        break;
    case coBool: CHECK(option_as<ConfigOptionBool>(option).value == (representative.text == "1")); break;
    case coBools:
        CHECK(option_as<ConfigOptionVector<unsigned char>>(option).values ==
              (representative.text == "1,0" ? std::vector<unsigned char>{1, 0} : std::vector<unsigned char>{0, 1}));
        break;
    case coEnum: CHECK(option.getInt() == representative.enum_values.front()); break;
    case coEnums: CHECK(option_as<ConfigOptionInts>(option).values == representative.enum_values); break;
    default: FAIL("unhandled option type " << int(def.type));
    }
}

// The decoded value and percent flag of a numeric option's first element.
std::pair<double, bool> first_numeric_value(const ConfigOption &option)
{
    switch (option.type()) {
    case coFloat:
    case coPercent: return {static_cast<const ConfigOptionFloat &>(option).value, option.type() == coPercent};
    case coFloatOrPercent: {
        const auto &value = static_cast<const ConfigOptionFloatOrPercent &>(option);
        return {value.value, value.percent};
    }
    case coFloats:
    case coPercents: return {static_cast<const ConfigOptionVector<double> &>(option).values.at(0), option.type() == coPercents};
    case coFloatsOrPercents: {
        const FloatOrPercent &value = static_cast<const ConfigOptionVector<FloatOrPercent> &>(option).values.at(0);
        return {value.value, value.percent};
    }
    case coInt: return {double(static_cast<const ConfigOptionInt &>(option).value), false};
    case coInts: return {double(static_cast<const ConfigOptionVector<int> &>(option).values.at(0)), false};
    default: return {std::numeric_limits<double>::quiet_NaN(), false};
    }
}


} // namespace

TEST_CASE("A static config applies itself onto a config of its type as a lookup by name would", "[Config]")
{
    SECTION("region config")
    {
        PrintRegionConfig region;
        region.sparse_infill_pattern.value = ipGyroid;
        region.outer_wall_speed.values     = {37.};
        region.sparse_infill_density.value = 35.;
        FullPrintConfig full;
        REQUIRE(region.apply_to(full));
        check_member_apply_matches_key_apply(region);
    }
    SECTION("object config")
    {
        PrintObjectConfig object;
        object.seam_position.value  = spRear;
        object.wall_generator.value = PerimeterGeneratorType::Arachne;
        object.support_speed.values = {33.};
        object.enable_support.value = true;
        FullPrintConfig full;
        REQUIRE(object.apply_to(full));
        check_member_apply_matches_key_apply(object);
    }
    SECTION("G-code config, whose enum lists carry their names through a keys map")
    {
        GCodeConfig gcode;
        gcode.z_hop_types.values       = {int(zhtSpiral)};
        gcode.retraction_length.values = {1.5};
        FullPrintConfig full;
        REQUIRE(gcode.apply_to(full));
        check_member_apply_matches_key_apply(gcode);
    }
}

TEST_CASE("A static config applied onto a config of another type falls back to a lookup by name", "[Config]")
{
    PrintRegionConfig region;
    region.sparse_infill_pattern.value = ipGyroid;
    DynamicPrintConfig dynamic;
    REQUIRE_FALSE(region.apply_to(dynamic));
    dynamic.apply(region);
    CHECK(dynamic.opt_serialize("sparse_infill_pattern") == "gyroid");
}

TEST_CASE("Default options of enum lists get their definition's keys map", "[Config]")
{
    size_t enum_lists = 0;
    for (const auto &[key, def] : print_config_def.options) {
        if (def.type != coEnums || !def.default_value)
            continue;
        INFO(key);
        const std::unique_ptr<ConfigOption> opt(def.create_default_option());
        CHECK(*opt == *def.default_value);
        const auto *nullable_enums = dynamic_cast<const ConfigOptionEnumsGenericNullable *>(opt.get());
        const auto *enums          = dynamic_cast<const ConfigOptionEnumsGeneric *>(opt.get());
        REQUIRE((nullable_enums != nullptr) != (enums != nullptr));
        CHECK((nullable_enums != nullptr ? nullable_enums->keys_map : enums->keys_map) == def.enum_keys_map);
        ++enum_lists;
    }
    CHECK(enum_lists > 0);
}

TEST_CASE("Every registered print option has a complete schema contract", "[Config][Schema]")
{
    // `extruder` is an object-level override whose zero value means "inherit". It is
    // intentionally represented by an empty option rather than a preset default. Any
    // newly registered option without a default should make this allowlist fail loudly.
    const std::set<std::string> expected_defaultless = {"extruder"};
    std::set<std::string>       actual_defaultless;

    for (const auto &[key, def] : print_config_def.options) {
        INFO(key);
        CHECK(def.opt_key == key);
        CHECK(def.serialization_key_ordinal > 0);

        if (def.default_value.get() == nullptr)
            actual_defaultless.insert(key);
        else
            CHECK(def.default_value->type() == def.type);

        // Every definition must be able to materialize its normal dynamic value. The
        // two grouped point/int types are static-only containers and are deliberately
        // excluded from create_empty_option()'s scalar/vector factory.
        const std::unique_ptr<ConfigOption> default_option(def.create_default_option());
        REQUIRE(default_option != nullptr);
        CHECK(default_option->type() == def.type);

        // Nullable enum lists carry their meaningful empty state in the default
        // clone (create_empty_option() intentionally has no nullable coEnums
        // branch). Keep this exception explicit so a new unsupported nullable
        // type cannot silently bypass the factory contract.
        const bool empty_factory_supported = !(def.nullable && def.type == coEnums);
        if (def.type != coPointsGroups && def.type != coIntsGroups && empty_factory_supported) {
            const std::unique_ptr<ConfigOption> empty_option(def.create_empty_option());
            REQUIRE(empty_option != nullptr);
            CHECK(empty_option->type() == def.type);
            CHECK(empty_option->nullable() == def.nullable);
        }

        if (def.type == coEnum || def.type == coEnums) {
            REQUIRE(def.enum_keys_map != nullptr);
            REQUIRE_FALSE(def.enum_values.empty());
            const std::set<std::string> unique_values(def.enum_values.begin(), def.enum_values.end());
            CHECK(unique_values.size() == def.enum_values.size());
            for (const std::string &value : def.enum_values) {
                const bool canonical = def.enum_keys_map->find(value) != def.enum_keys_map->end();
                if (!canonical) {
                    // filament_map_mode keeps the UI-only "Default" menu
                    // sentinel in enum_values even though it is not a
                    // serialized enum key. Any other missing map key is a
                    // schema drift that this inventory must report.
                    CHECK(key == "filament_map_mode");
                    CHECK(value == "Default");
                }
            }
            // enum_values is the UI-facing menu. It may intentionally omit
            // canonical aliases or firmware tokens that remain valid through
            // enum_keys_map; the round-trip test below exercises every map key.
        }
    }

    CHECK(actual_defaultless == expected_defaultless);
    CHECK(print_config_def.options.size() >= 750); // 861 today
}

TEST_CASE("Every registered option has a strict default serialization round-trip", "[Config][Schema][RoundTrip]")
{
    std::set<std::string> empty_aggregate_defaults;
    size_t                roundtripped = 0;

    for (const auto &[key, def] : print_config_def.options) {
        INFO(key);
        const std::unique_ptr<ConfigOption> source(def.create_default_option());
        REQUIRE(source != nullptr);
        const std::string serialized = source->serialize();

        if (serialized.empty() && (def.type == coPointsGroups || def.type == coIntsGroups || def.type == coFloats)) {
            empty_aggregate_defaults.insert(key);
            continue;
        }

        // Start from a different value, so a deserializer that accepts the text without
        // storing it cannot pass.
        const std::unique_ptr<ConfigOption> restored(def.create_default_option());
        REQUIRE(restored != nullptr);
        REQUIRE(restored->deserialize(representative_value(def, *source).text));
        REQUIRE(restored->serialize() != serialized);
        REQUIRE(restored->deserialize(serialized));
        // A few legacy vector defaults originate from float literals (for example 0.01f)
        // but are stored as doubles. Their decimal wire form is intentionally shorter than
        // the promoted binary value, so object equality is too strict here; every field
        // is compared through its canonical serialization instead.
        CHECK(restored->serialize() == serialized);
        ++roundtripped;
    }

    CHECK(empty_aggregate_defaults == expected_empty_aggregate_defaults);
    CHECK(roundtripped + empty_aggregate_defaults.size() == print_config_def.options.size());
    CHECK(roundtripped >= 750); // 860 registered today; a floor so the sweep cannot silently shrink
}

TEST_CASE("Registered options decode a non-default value of their type", "[Config][Schema][RoundTrip]")
{
    std::map<ConfigOptionType, size_t> decoded_by_type;

    for (const auto &[key, def] : print_config_def.options) {
        INFO(key);
        const std::unique_ptr<ConfigOption> source(def.create_default_option());
        REQUIRE(source != nullptr);
        const Representative representative = representative_value(def, *source);
        REQUIRE_FALSE(representative.text.empty());
        REQUIRE(representative.text != source->serialize());

        const std::unique_ptr<ConfigOption> restored(def.create_default_option());
        REQUIRE(restored != nullptr);
        REQUIRE(restored->deserialize(representative.text));
        check_representative_values(def, *restored, representative);
        CHECK(restored->serialize() == representative.text);
        ++decoded_by_type[def.type];
    }

    size_t decoded = 0;
    for (const auto &[type, count] : decoded_by_type)
        decoded += count;
    CHECK(decoded == print_config_def.options.size());
    CHECK(decoded_by_type.size() >= 15); // 17 option types are registered today
}

TEST_CASE("All registered enum values round-trip through their serialized form", "[Config][Schema][Enum]")
{
    size_t enum_options = 0;
    for (const auto &[key, def] : print_config_def.options) {
        if (def.type != coEnum && def.type != coEnums)
            continue;
        ++enum_options;
        REQUIRE(def.enum_keys_map != nullptr);
        // Iterate the enum key map, because enum_values can also contain a
        // UI-only menu sentinel (filament_map_mode/Default).
        for (const auto &[value, enum_value] : *def.enum_keys_map) {
            (void)enum_value;
            INFO(key << " = " << value);
            const bool empty_factory_supported = !(def.nullable && def.type == coEnums);
            const std::unique_ptr<ConfigOption> option(empty_factory_supported ?
                def.create_empty_option() : def.create_default_option());
            REQUIRE(option != nullptr);
            REQUIRE(option->deserialize(value));
            CHECK(option->serialize() == value);
        }
    }
    CHECK(enum_options >= 60); // 72 today
}

TEST_CASE("All registered boolean settings accept 0 and 1 and reject other values", "[Config][Schema][Bool]")
{
    size_t bool_options = 0;
    for (const auto &[key, def] : print_config_def.options) {
        if (def.type != coBool && def.type != coBools)
            continue;
        ++bool_options;

        INFO(key);
        const std::unique_ptr<ConfigOption> option(def.create_empty_option());
        REQUIRE(option != nullptr);
        REQUIRE(option->deserialize("0"));
        CHECK(option->serialize() == "0");
        REQUIRE(option->deserialize("1"));
        CHECK(option->serialize() == "1");
        CHECK_FALSE(option->deserialize("2"));
        CHECK_FALSE(option->deserialize("true"));

        if (def.type == coBool) {
            // A scalar boolean takes the first element of comma-separated input.
            REQUIRE(option->deserialize("1,0"));
            CHECK(option->serialize() == "1");
            REQUIRE(option->deserialize("0,1"));
            CHECK(option->serialize() == "0");
        }

        if (def.type == coBools) {
            REQUIRE(option->deserialize("0,1"));
            CHECK(option->serialize() == "0,1");
            if (def.nullable) {
                REQUIRE(option->deserialize("nil"));
                CHECK(option->serialize() == "nil");
            }
        }
    }
    CHECK(bool_options >= 140); // 164 today
}

TEST_CASE("Numeric option definitions enforce their declared finite boundaries", "[Config][Schema][Numeric]")
{
    const double float_limit = static_cast<double>(std::numeric_limits<float>::max()) / 2.;
    size_t       bounded_options = 0;

    for (const auto &[key, def] : print_config_def.options) {
        if (!is_numeric_option_type(def.type))
            continue;

        const bool has_min = static_cast<double>(def.min) > -float_limit;
        const bool has_max = static_cast<double>(def.max) < float_limit;
        if (!has_min && !has_max)
            continue;
        ++bounded_options;

        INFO(key);
        if (has_min) {
            CHECK(def.is_value_valid(def.min));
            const double delta = std::max(1., std::abs(static_cast<double>(def.min)) * 0.01);
            CHECK_FALSE(def.is_value_valid(static_cast<double>(def.min) - delta));
        }
        if (has_max) {
            CHECK(def.is_value_valid(def.max));
            const double delta = std::max(1., std::abs(static_cast<double>(def.max)) * 0.01);
            CHECK_FALSE(def.is_value_valid(static_cast<double>(def.max) + delta));
        }
    }

    CHECK(bounded_options >= 380); // 447 today
}

TEST_CASE("Registered numeric boundaries round-trip through strict serialization", "[Config][Schema][Numeric][RoundTrip]")
{
    const double float_limit = static_cast<double>(std::numeric_limits<float>::max()) / 2.;
    size_t       boundary_values = 0;

    for (const auto &[key, def] : print_config_def.options) {
        if (!is_numeric_option_type(def.type))
            continue;

        const bool has_min = static_cast<double>(def.min) > -float_limit;
        const bool has_max = static_cast<double>(def.max) < float_limit;
        const std::array<double, 2> boundaries = {
            has_min ? static_cast<double>(def.min) : std::numeric_limits<double>::quiet_NaN(),
            has_max ? static_cast<double>(def.max) : std::numeric_limits<double>::quiet_NaN(),
        };
        for (const double boundary : boundaries) {
            if (!std::isfinite(boundary))
                continue;

            INFO(key << " boundary=" << boundary);
            CHECK(def.is_value_valid(boundary));
            const std::string serialized_boundary = serialize_numeric_boundary(def.type, boundary);
            const std::unique_ptr<ConfigOption> source(def.create_default_option());
            REQUIRE(source != nullptr);
            REQUIRE(source->deserialize(serialized_boundary));
            const double expected = is_integer_option_type(def.type) ? double(std::llround(boundary)) : boundary;
            const auto [decoded, percent] = first_numeric_value(*source);
            CHECK_THAT(decoded, Catch::Matchers::WithinAbs(expected, 1e-9 * std::max(1., std::abs(expected))));
            CHECK(percent == is_percent_option_type(def.type));

            const std::string canonical = source->serialize();
            const std::unique_ptr<ConfigOption> restored(def.create_default_option());
            REQUIRE(restored != nullptr);
            REQUIRE(restored->deserialize(canonical));
            CHECK(restored->serialize() == canonical);
            // Round trip is decode -> serialize -> decode: the restored option must hold the same boundary.
            // The canonical text drops digits beyond float precision (def.min/max are floats, so
            // e.g. 0.1f widens to 0.10000000149), hence the looser relative tolerance.
            const auto [restored_value, restored_percent] = first_numeric_value(*restored);
            CHECK_THAT(restored_value, Catch::Matchers::WithinAbs(expected, 1e-6 * std::max(1., std::abs(expected))));
            CHECK(restored_percent == percent);
            ++boundary_values;
        }
    }

    CHECK(boundary_values >= 550); // 654 today
}

TEST_CASE("Static and dynamic print defaults retain named enum lists", "[Config][StaticEnumDefaults]")
{
    const auto check_named_enums = [](ConfigBase &config) {
        REQUIRE(config.opt_serialize("z_hop_types") == "Slope Lift");
        REQUIRE(config.opt_serialize("retract_lift_enforce") == "All Surfaces");

        config.set_deserialize_strict("z_hop_types", "Normal Lift,Spiral Lift");
        config.set_deserialize_strict("retract_lift_enforce", "Top and Bottom");

        const auto *z_hop = config.option<ConfigOptionEnumsGeneric>("z_hop_types");
        const auto *surfaces = config.option<ConfigOptionEnumsGeneric>("retract_lift_enforce");
        REQUIRE(z_hop != nullptr);
        REQUIRE(surfaces != nullptr);
        const std::vector<int> expected_hops{zhtNormal, zhtSpiral};
        const std::vector<int> expected_surfaces{rletTopAndBottom};
        CHECK(z_hop->values == expected_hops);
        CHECK(surfaces->values == expected_surfaces);
        CHECK(config.opt_serialize("z_hop_types") == "Normal Lift,Spiral Lift");
        CHECK(config.opt_serialize("retract_lift_enforce") == "Top and Bottom");
    };

    SECTION("Static G-code defaults")
    {
        GCodeConfig config;
        check_named_enums(config);
    }
    SECTION("Dynamic copy of full print defaults")
    {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        check_named_enums(config);
    }
}

TEST_CASE("Core FFF numeric validation rejects values below their semantic floors", "[Config][Validation]")
{
    struct Boundary {
        const char               *key;
        std::vector<const char *> invalid;
        std::vector<const char *> valid;
    };
    // validate() enforces these floors on top of the option metadata, which allows
    // the invalid values below (checked first, so the generic range check cannot be
    // what reports them). wall_loops and the shell layer counts are not listed: their
    // semantic floor is the same as their metadata minimum. Valid values sit at or just
    // above the floor and differ from the defaults, so they are really applied.
    // layer_height's "not a multiple of SCALING_FACTOR" branch is not covered: the
    // remainder of fmod() by SCALING_FACTOR is always below its 1e-4 threshold.
    const Boundary boundaries[] = {
        {"layer_height", {"0"}, {"0.05"}},
        {"initial_layer_print_height", {"0"}, {"0.05"}},
        {"filament_diameter", {"0.9", "0.999"}, {"1.0"}},
        {"nozzle_diameter", {"0.004", "0.0049"}, {"0.005"}},
        {"skirt_height", {"-1"}, {"0"}},
        {"bridge_flow", {"0"}, {"0.01"}},
        {"internal_bridge_flow", {"0"}, {"0.01"}},
        {"extruder_clearance_radius", {"0"}, {"0.1"}},
        {"extruder_clearance_height_to_rod", {"0"}, {"0.1"}},
        {"extruder_clearance_height_to_lid", {"0"}, {"0.1"}},
        {"nozzle_height", {"0"}, {"0.1"}},
        {"filament_flow_ratio", {"0"}, {"0.01"}},
    };

    for (const Boundary &boundary : boundaries) {
        DYNAMIC_SECTION(boundary.key) {
            const ConfigOptionDef *def = print_config_def.get(boundary.key);
            REQUIRE(def != nullptr);
            for (const char *value : boundary.invalid) {
                INFO("invalid " << value);
                REQUIRE(def->is_value_valid(std::stod(value)));
                DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
                config.set_deserialize_strict(boundary.key, value);
                const auto errors = config.validate();
                CHECK(errors.find(boundary.key) != errors.end());
            }
            for (const char *value : boundary.valid) {
                INFO("valid " << value);
                DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
                REQUIRE(config.opt_serialize(boundary.key) != value);
                config.set_deserialize_strict(boundary.key, value);
                const auto errors = config.validate();
                CHECK(errors.find(boundary.key) == errors.end());
            }
        }
    }
}

TEST_CASE("normalize_fdm applies spiral mode safety values and is idempotent", "[Config][NormalizeFdm]")
{
    const bool split_step = GENERATE(false, true);
    CAPTURE(split_step);
    const auto normalize = [split_step](DynamicPrintConfig &config) {
        if (split_step)
            config.normalize_fdm_1();
        else
            config.normalize_fdm(0);
    };
    const auto make_config = [](bool spiral) {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.set("spiral_mode", spiral);
        config.set("alternate_extra_wall", true);
        config.set("wall_loops", 4);
        config.set("top_shell_layers", 3);
        config.set("bottom_shell_layers", 5);
        config.set_deserialize_strict("sparse_infill_density", "20");
        config.set_deserialize_strict("retract_when_changing_layer", "1,1");
        config.option<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer", true)->values = {true, true};
        return config;
    };
    const auto check_unchanged = [](const DynamicPrintConfig &config) {
        CHECK(config.opt_bool("alternate_extra_wall"));
        CHECK(config.opt_int("wall_loops") == 4);
        CHECK(config.opt_int("top_shell_layers") == 3);
        CHECK_THAT(config.opt<ConfigOptionPercent>("sparse_infill_density")->value, Catch::Matchers::WithinAbs(20., 1e-12));
        CHECK(config.opt<ConfigOptionBools>("retract_when_changing_layer")->values == std::vector<unsigned char>{1, 1});
        CHECK(config.opt<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer")->values == std::vector<unsigned char>{1, 1});
    };

    SECTION("spiral mode forces a single hollow wall without retraction on layer change")
    {
        DynamicPrintConfig config = make_config(true);
        for (int pass = 0; pass < 2; ++pass) {
            CAPTURE(pass); // the second pass proves idempotence
            normalize(config);
            CHECK(config.opt_int("wall_loops") == 1);
            CHECK_FALSE(config.opt_bool("alternate_extra_wall"));
            CHECK(config.opt_int("top_shell_layers") == 0);
            CHECK_THAT(config.opt<ConfigOptionPercent>("sparse_infill_density")->value, Catch::Matchers::WithinAbs(0., 1e-12));
            CHECK(config.opt<ConfigOptionBools>("retract_when_changing_layer")->values == std::vector<unsigned char>{0, 0});
            CHECK(config.opt<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer")->values == std::vector<unsigned char>{0, 0});
            // Unrelated shell settings are untouched.
            CHECK(config.opt_int("bottom_shell_layers") == 5);
        }
    }

    SECTION("the same values are left alone when spiral mode is off")
    {
        DynamicPrintConfig config = make_config(false);
        normalize(config);
        check_unchanged(config);
        CHECK(config.opt_int("bottom_shell_layers") == 5);
    }
}

TEST_CASE("normalize_fdm raises resolution to the 1 micron floor and keeps larger values", "[Config][NormalizeFdm]")
{
    const bool split_step = GENERATE(false, true);
    CAPTURE(split_step);
    const std::pair<const char *, double> rows[] = {
        {"0.0001", 0.001},
        {"0.0009", 0.001},
        {"0.001",  0.001},
        {"0.0011", 0.0011},
        {"0.5",    0.5},
    };
    for (const auto &[input, expected] : rows) {
        DYNAMIC_SECTION("resolution " << input) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("resolution", input);
            REQUIRE(config.opt_serialize("resolution") == input);
            if (split_step)
                config.normalize_fdm_1();
            else
                config.normalize_fdm(0);
            CHECK_THAT(config.opt_float("resolution"), Catch::Matchers::WithinAbs(expected, 1e-12));
        }
    }
}

TEST_CASE("Project JSON migration records support and wall-order differences", "[Config][ConfigJsonMigration]")
{
    const auto [seed_existing, keep_wall_order] = GENERATE(
        table<bool, bool>({
            {false, false},
            {false, true},
            {true, false},
            {true, true},
        }));
    CAPTURE(seed_existing, keep_wall_order);

    nlohmann::json document;
    document["name"] = "project_settings";
    document["support_type"] = "hybrid(auto)";
    document["filament_settings_id"] = {"filament-a", "filament-b"};
    if (seed_existing) {
        document["different_settings_to_system"] = {"wall_sequence;outer_wall_filament_id"};
    } else {
        document["different_settings_to_system"] = nlohmann::json::array();
    }
    if (keep_wall_order)
        document["wall_infill_order"] = "infill/outer wall/inner wall";

    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream out(tmp.string());
        REQUIRE(out.is_open());
        out << document.dump();
        out.close();
        REQUIRE(out.good());
    }

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict("is_infill_first", "0");
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Disable);
    std::map<std::string, std::string> key_values;
    std::string reason;
    REQUIRE(config.load_from_json(tmp.string(), substitutions, true, key_values, reason) == 0);
    CHECK(reason.empty());
    CHECK(key_values["name"] == "project_settings");
    CHECK(substitutions.unrecogized_keys.empty());
    CHECK(config.opt_serialize("support_type") == "tree(auto)");
    CHECK(config.opt_serialize("support_style") == "tree_hybrid");
    CHECK(config.opt_bool("is_infill_first") == keep_wall_order);

    const ConfigOptionStrings *different = config.option<ConfigOptionStrings>("different_settings_to_system");
    REQUIRE(different != nullptr);

    std::vector<std::string> expected;
    if (seed_existing) {
        expected.push_back(keep_wall_order
            ? "wall_sequence;outer_wall_filament_id;support_type;support_style;is_infill_first"
            : "outer_wall_filament_id;support_type;support_style");
    } else {
        expected = {
            keep_wall_order ? "support_type;support_style;is_infill_first" : "support_type;support_style",
            "",
            "",
            "",
        };
    }
    REQUIRE(different->values.size() == expected.size());
    for (size_t index = 0; index < expected.size(); ++index)
        CHECK(different->values[index] == expected[index]);
}

namespace {

// The migrated key and value must be accepted by the current option definition.
void check_migrated_value_deserializes(const std::string &key, const std::string &value)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    CHECK_NOTHROW(config.set_deserialize_strict(key, value));
    CHECK(config.opt_serialize(key) == value);
}

} // namespace

TEST_CASE("normalize_fdm_2 disables the prime tower or independent support layers and reports what it changed", "[Config][NormalizeFdm]")
{
    struct Row {
        const char *name;
        int         num_objects;
        int         used_filaments;
        const char *print_sequence;
        const char *timelapse_type; // "1" is smooth
        bool        wrapping_detection;
        bool        mixed_filament;
        bool        start_tower;
        bool        tower;
        bool        independent_layers;
        t_config_option_keys changed;
    };
    const t_config_option_keys tower_changed = {"enable_prime_tower"};
    const t_config_option_keys layers_changed = {"independent_support_layer_height"};
    const Row rows[] = {
        {"single filament drops the tower", 1, 1, "by layer", "0", false, false, true, false, true, tower_changed},
        {"several filaments keep the tower and drop independent layers", 1, 2, "by layer", "0", false, false, true, true, false, layers_changed},
        {"a mixed filament counts as several", 1, 1, "by layer", "0", false, true, true, true, false, layers_changed},
        {"wrapping detection keeps the tower", 1, 1, "by layer", "0", true, false, true, true, false, layers_changed},
        {"smooth timelapse keeps the tower", 1, 1, "by layer", "1", false, false, true, true, false, layers_changed},
        {"several by-object objects drop the tower", 2, 2, "by object", "0", false, false, true, false, true, tower_changed},
        {"a single by-object object keeps the tower", 1, 2, "by object", "0", false, false, true, true, false, layers_changed},
        {"no tower leaves independent layers alone", 1, 2, "by layer", "0", false, false, false, false, true, {}},
        {"no used filaments changes nothing", 1, 0, "by layer", "0", false, false, true, true, true, {}},
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.name) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("enable_prime_tower", row.start_tower);
            config.set("independent_support_layer_height", true);
            config.set("enable_wrapping_detection", row.wrapping_detection);
            config.set_deserialize_strict("timelapse_type", row.timelapse_type);
            config.set_deserialize_strict("print_sequence", row.print_sequence);
            config.set_key_value("filament_is_mixed", new ConfigOptionBools({row.mixed_filament}));

            CHECK(config.normalize_fdm_2(row.num_objects, row.used_filaments) == row.changed);
            CHECK(config.opt_bool("enable_prime_tower") == row.tower);
            CHECK(config.opt_bool("independent_support_layer_height") == row.independent_layers);
            // Normalizing again has nothing left to change.
            CHECK(config.normalize_fdm_2(row.num_objects, row.used_filaments).empty());
        }
    }
}

TEST_CASE("normalize_fdm applies the used-filament prime tower policy", "[Config][NormalizeFdm]")
{
    struct Row {
        int         used_filaments;
        const char *print_sequence;
        const char *timelapse_type;
        bool        tower;
        bool        independent_layers;
    };
    const Row rows[] = {
        {1, "by layer",  "0", false, true},
        {2, "by layer",  "0", true,  false},
        {2, "by object", "0", false, true},
        {1, "by layer",  "1", true,  false},
        {0, "by layer",  "0", true,  true}, // no used filaments: the policy is skipped
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.used_filaments << " filaments, " << row.print_sequence << ", timelapse " << row.timelapse_type) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("enable_prime_tower", true);
            config.set("independent_support_layer_height", true);
            config.set_deserialize_strict("print_sequence", row.print_sequence);
            config.set_deserialize_strict("timelapse_type", row.timelapse_type);

            config.normalize_fdm(row.used_filaments);

            CHECK(config.opt_bool("enable_prime_tower") == row.tower);
            CHECK(config.opt_bool("independent_support_layer_height") == row.independent_layers);
        }
    }
}

TEST_CASE("PrintConfig legacy aliases preserve their exact key and value contract", "[Config][ConfigLegacy]")
{
    struct Migration {
        const char *old_key;
        const char *old_value;
        const char *new_key;
        const char *new_value;
    };
    const Migration migrations[] = {
        {"enable_wipe_tower", "1", "enable_prime_tower", "1"},
        {"wipe_tower_width", "42", "prime_tower_width", "42"},
        {"bridge_fan_speed", "77", "overhang_fan_speed", "77"},
        {"support_material_angle", "55", "support_angle", "55"},
        {"support_material_enforce_layers", "3", "enforce_support_layers", "3"},
        {"top_one_wall_type", "outer", "only_one_wall_top", "1"},
        {"sparse_infill_anchor", "35", "infill_anchor", "35"},
        {"chamber_temperatures", "60,65", "chamber_temperature", "60,65"},
        {"thumbnail_size", "96x96", "thumbnails", "96x96"},
        {"counterbole_hole_bridging", "partiallybridge", "counterbore_hole_bridging", "partiallybridge"},
    };

    for (const Migration &migration : migrations) {
        DYNAMIC_SECTION(migration.old_key << " -> " << migration.new_key) {
            t_config_option_key key = migration.old_key;
            std::string value       = migration.old_value;
            PrintConfigDef::handle_legacy(key, value);
            CHECK(key == migration.new_key);
            CHECK(value == migration.new_value);
            check_migrated_value_deserializes(key, value);
        }
    }
}

TEST_CASE("PrintConfig legacy enum spellings become current canonical values", "[Config][ConfigLegacy]")
{
    struct Conversion {
        const char *key;
        const char *old_value;
        const char *new_value;
    };
    const Conversion conversions[] = {
        {"support_type", "normal", "normal(manual)"},
        {"support_type", "tree", "tree(manual)"},
        {"support_type", "hybrid(auto)", "tree(auto)"},
        {"support_base_pattern", "none", "hollow"},
        {"sparse_infill_pattern", "zig-zag", "rectilinear"},
        {"top_surface_pattern", "zig-zag", "rectilinear"},
        {"filament_map_mode", "Auto", "Auto For Flush"},
        {"extruder_type", "DirectDrive", "Direct Drive"},
        {"enable_power_loss_recovery", "true", "enable"},
        {"ensure_vertical_shell_thickness", "0", "ensure_moderate"},
        {"wall_direction", "auto", "ccw"},
    };

    for (const Conversion &conversion : conversions) {
        DYNAMIC_SECTION(conversion.key << " = " << conversion.old_value) {
            t_config_option_key key = conversion.key;
            std::string value       = conversion.old_value;
            PrintConfigDef::handle_legacy(key, value);
            CHECK(key == conversion.key);
            CHECK(value == conversion.new_value);
            check_migrated_value_deserializes(key, value);
        }
    }

    SECTION("rotate_solid_infill_direction = 1 becomes a rotation template") {
        t_config_option_key key = "rotate_solid_infill_direction";
        std::string value       = "1";
        PrintConfigDef::handle_legacy(key, value);
        CHECK(key == "solid_infill_rotate_template");
        CHECK(value == "0,90");
        check_migrated_value_deserializes(key, value);
    }
}

TEST_CASE("PrintConfig legacy values that cannot be represented are discarded", "[Config][ConfigLegacy]")
{
    // Percent speeds and distances are dropped by their own guard. "scale" and "bed_size" are on the
    // obsolete list and the future key is unregistered; for those the final unknown-key check would
    // also clear them, so these rows only pin the outcome.
    const std::pair<const char *, const char *> obsolete[] = {
        {"initial_layer_speed", "50%"},
        {"outer_wall_speed", "80%"},
        {"support_object_xy_distance", "25%"},
        {"scale", "1.2"},
        {"bed_size", "220,220"},
        {"key_from_a_future_release", "1"},
    };
    for (const auto &[old_key, old_value] : obsolete) {
        DYNAMIC_SECTION(old_key) {
            t_config_option_key key = old_key;
            std::string value       = old_value;
            PrintConfigDef::handle_legacy(key, value);
            CHECK(key.empty());
        }
    }
}

TEST_CASE("PrintConfig legacy migrations normalize bed and wall-order spellings", "[Config][ConfigLegacy]")
{
    struct Row {
        const char *input_key;
        const char *input_value;
        const char *expected_key;
        const char *expected_value;
    };
    const Row rows[] = {
        {"curr_bed_type", "SuperTack Plate", "curr_bed_type", "Supertack Plate"},
        {"wall_infill_order", "inner wall/outer wall/infill", "wall_sequence", "inner wall/outer wall"},
        {"wall_infill_order", "infill/inner wall/outer wall", "wall_sequence", "inner wall/outer wall"},
        {"wall_infill_order", "outer wall/inner wall/infill", "wall_sequence", "outer wall/inner wall"},
        {"wall_infill_order", "infill/outer wall/inner wall", "wall_sequence", "outer wall/inner wall"},
        {"wall_infill_order", "inner-outer-inner wall/infill", "wall_sequence", "inner-outer-inner wall"},
        {"wall_infill_order", "legacy spelling", "wall_sequence", "legacy spelling"},
    };

    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.input_key << " = " << row.input_value) {
            t_config_option_key key = row.input_key;
            std::string value = row.input_value;
            PrintConfigDef::handle_legacy(key, value);
            CHECK(key == row.expected_key);
            CHECK(value == row.expected_value);
            // An unknown wall_infill_order spelling is passed through for wall_sequence to reject.
            if (std::string(row.input_value) != "legacy spelling")
                check_migrated_value_deserializes(key, value);
        }
    }
}

TEST_CASE("PrintConfig legacy handling leaves current keys and values unchanged", "[Config][ConfigLegacy]")
{
    // Current spellings next to the legacy ones converted above.
    const std::pair<const char *, const char *> current[] = {
        {"layer_height", "0.2"},
        {"support_type", "tree(auto)"},
        {"timelapse_type", "0"},
        {"overhang_fan_threshold", "25%"},
        {"sparse_infill_pattern", "gyroid"},
        {"curr_bed_type", "Supertack Plate"},
        {"wall_sequence", "inner wall/outer wall"},
        {"wall_direction", "cw"},
        {"filament_map_mode", "Manual"},
    };
    for (const auto &[current_key, current_value] : current) {
        DYNAMIC_SECTION(current_key << " = " << current_value) {
            t_config_option_key key = current_key;
            std::string value       = current_value;
            PrintConfigDef::handle_legacy(key, value);
            CHECK(key == current_key);
            CHECK(value == current_value);
        }
    }
}

namespace {

bool has_error(const std::map<std::string, std::string> &errors, const char *key)
{
    return errors.find(key) != errors.end();
}

// The reported message for `key`, or an empty string when validation did not flag it.
std::string error_message(const std::map<std::string, std::string> &errors, const char *key)
{
    const auto it = errors.find(key);
    return it == errors.end() ? std::string() : it->second;
}

} // namespace

namespace config_definition_contracts {

struct HelpDefinition : ConfigDef {
    using ConfigDef::add;
};

std::string help_text(const ConfigDef &definition, bool defaults = true)
{
    std::ostringstream out;
    definition.print_cli_help(out, defaults);
    return out.str();
}

void check_schema(const ConfigDef &definition,
                  std::initializer_list<std::pair<const std::string, ConfigOptionType>> expected)
{
    const std::map<std::string, ConfigOptionType> types(expected);
    REQUIRE(definition.options.size() == types.size());
    REQUIRE(definition.by_serialization_key_ordinal.size() == types.size());
    for (const auto &[key, type] : types) {
        INFO(key);
        const ConfigOptionDef *option = definition.get(key);
        REQUIRE(option != nullptr);
        CHECK(option->opt_key == key);
        CHECK(option->type == type);
        CHECK_FALSE(option->label.empty());
        REQUIRE(option->serialization_key_ordinal > 0);
        const auto entry = definition.by_serialization_key_ordinal.find(option->serialization_key_ordinal);
        REQUIRE(entry != definition.by_serialization_key_ordinal.end());
        CHECK(entry->second == option);
    }
}

TEST_CASE("CLI help expands aliases and explicit parameter labels", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    auto *option = definition.add("layer_height", coFloat);
    option->cli = "h|layer-height";
    option->cli_params = "HEIGHT";
    option->tooltip = "Set the layer thickness.";
    const std::string help = help_text(definition);
    std::istringstream tokens(help);
    std::string short_alias, short_parameter, long_alias, long_parameter;
    REQUIRE(static_cast<bool>(tokens >> short_alias >> short_parameter >> long_alias >> long_parameter));
    CHECK(short_alias == "-h");
    CHECK(short_parameter == "HEIGHT,");
    CHECK(long_alias == "--layer-height");
    CHECK(long_parameter == "HEIGHT");
    CHECK(help.find("Set the layer thickness.") != std::string::npos);
}

TEST_CASE("CLI help derives dashed option names when aliases are absent", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    definition.add("machine_start_gcode", coString)->tooltip = "Startup instructions";
    const std::string help = help_text(definition);
    CHECK(help.find("--machine-start-gcode") != std::string::npos);
    CHECK(help.find("machine_start_gcode") == std::string::npos);
}

TEST_CASE("CLI help filters hidden options and entire excluded categories", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    auto *visible = definition.add("visible", coInt);
    visible->category = "Visible category";
    auto *hidden = definition.add("hidden", coInt);
    hidden->category = visible->category;
    hidden->cli = ConfigOptionDef::nocli;
    auto *excluded = definition.add("excluded", coInt);
    excluded->category = "Excluded category";
    std::ostringstream out;
    std::ostream &returned = definition.print_cli_help(out, true, [](const ConfigOptionDef &option) {
        return option.opt_key != "excluded";
    });
    CHECK(&returned == &out);
    const std::string help = out.str();
    CHECK(help.find("Visible category:") != std::string::npos);
    CHECK(help.find("--visible") != std::string::npos);
    CHECK(help.find("--hidden") == std::string::npos);
    CHECK(help.find("Excluded category") == std::string::npos);
    CHECK(help.find("--excluded") == std::string::npos);
}

TEST_CASE("CLI help labels uncategorized options only among multiple categories", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    definition.add("uncategorized", coInt);
    CHECK(help_text(definition).find("Misc options:") == std::string::npos);
    definition.add("categorized", coInt)->category = "Printer";
    const std::string help = help_text(definition);
    CHECK(help.find("Misc options:") != std::string::npos);
    CHECK(help.find("Printer:") != std::string::npos);
    CHECK(help.find("--uncategorized") != std::string::npos);
    CHECK(help.find("--categorized") != std::string::npos);
}

TEST_CASE("CLI help includes numeric defaults and their physical units on request", "[Config][ConfigDefinition][CLIHelp]")
{
    const bool defaults = GENERATE(false, true);
    HelpDefinition definition;
    auto *option = definition.add("height", coFloat);
    option->tooltip = "Layer thickness";
    option->sidetext = "mm";
    option->set_default_value(new ConfigOptionFloat(.25));
    const std::string help = help_text(definition, defaults);
    CHECK((help.find("(mm, default: 0.25)") != std::string::npos) == defaults);
    CHECK(help.find("Layer thickness") != std::string::npos);
}

TEST_CASE("CLI help lists enumerated choices before their default", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    auto *option = definition.add("strategy", coString);
    option->enum_values = {"slow", "fast"};
    option->set_default_value(new ConfigOptionString("fast"));
    const std::string help = help_text(definition);
    CHECK(help.find("(slow, fast; default: fast)") != std::string::npos);
}

TEST_CASE("CLI help omits boolean and empty string defaults", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    definition.add("enabled", coBool)->set_default_value(new ConfigOptionBool(true));
    definition.add("empty", coString)->set_default_value(new ConfigOptionString());
    definition.add("no_default", coInt);
    const std::string help = help_text(definition);
    CHECK(help.find("--enabled") != std::string::npos);
    CHECK(help.find("--empty") != std::string::npos);
    CHECK(help.find("--no-default") != std::string::npos);
    CHECK(help.find("default:") == std::string::npos);
}

TEST_CASE("CLI help always exposes the configuration compatibility default", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    definition.add("config_compatibility", coString)->set_default_value(new ConfigOptionString("enable"));
    definition.add("ordinary", coString)->set_default_value(new ConfigOptionString("ordinary-default"));
    const std::string help = help_text(definition, false);
    CHECK(help.find("default: enable") != std::string::npos);
    CHECK(help.find("ordinary-default") == std::string::npos);
}

TEST_CASE("CLI help wraps long descriptions without dropping or reordering words", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    auto *option = definition.add("a_deliberately_long_command_line_option", coString);
    std::vector<std::string> expected;
    for (int i = 0; i < 35; ++i) {
        expected.push_back("parameter" + std::to_string(i));
        option->tooltip += expected.back() + " ";
    }
    std::istringstream lines(help_text(definition));
    std::string line;
    REQUIRE(static_cast<bool>(std::getline(lines, line)));
    CHECK(line.find("--a-deliberately-long-command-line-option") != std::string::npos);
    CHECK(line.find("parameter0") == std::string::npos);
    std::vector<std::string> actual;
    std::size_t wrapped_lines = 0;
    while (std::getline(lines, line)) {
        REQUIRE(line.size() >= 21);
        CHECK(line.substr(0, 21) == std::string(21, ' '));
        CHECK(line.size() <= 101);
        std::istringstream words(line.substr(21));
        std::string word;
        while (words >> word)
            actual.push_back(word);
        ++wrapped_lines;
    }
    CHECK(wrapped_lines > 1);
    CHECK(actual == expected);
}

TEST_CASE("CLI help leaves an empty or fully filtered definition blank", "[Config][ConfigDefinition][CLIHelp]")
{
    HelpDefinition definition;
    CHECK(help_text(definition).empty());
    definition.add("excluded", coInt)->category = "Excluded";
    std::ostringstream out;
    definition.print_cli_help(out, true, [](const ConfigOptionDef &) { return false; });
    CHECK(out.str().empty());
}

TEST_CASE("Read-only slicing placeholders expose the current numeric Z-hop", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(ReadOnlySlicingStatesConfigDef{}, {{"zhop", coFloat}});
}

TEST_CASE("Writable slicing placeholders retain vectors for per-axis and per-extruder state", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(ReadWriteSlicingStatesConfigDef{}, {
        {"position", coFloats}, {"e_retracted", coFloats}, {"e_restart_extra", coFloats}, {"e_position", coFloats}});
}

TEST_CASE("Slicing context placeholders distinguish indexes flags and names", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(OtherSlicingStatesConfigDef{}, {
        {"current_extruder", coInt}, {"current_object_idx", coInt}, {"has_wipe_tower", coBool},
        {"initial_extruder", coInt}, {"initial_tool", coInt}, {"is_extruder_used", coBools},
        {"num_extruders", coInt}, {"has_single_extruder_multi_material_priming", coBool},
        {"initial_no_support_extruder", coInt}, {"in_head_wrap_detect_zone", coBool}, {"curr_bed_type", coString},
        {"imex_mode", coString}, {"imex_mode_index", coInt}, {"imex_mode_gcode", coString}});
}

TEST_CASE("Print statistics placeholders distinguish totals from per-extruder quantities", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(PrintStatisticsConfigDef{}, {
        {"extruded_volume", coFloats}, {"total_toolchanges", coInt}, {"extruded_volume_total", coFloat},
        {"extruded_weight", coFloats}, {"extruded_weight_total", coFloat}, {"total_layer_count", coInt},
        {"normal_print_time", coString}, {"printing_filament_types", coString}, {"print_time", coString}, {"silent_print_time", coString},
        {"total_cost", coFloat}, {"total_weight", coFloat}, {"total_wipe_tower_cost", coFloat},
        {"total_wipe_tower_filament", coFloat}, {"used_filament", coFloat}, {"print_time_total_sec", coString},
        {"print_time_day", coString}, {"print_time_hour", coString}, {"print_time_minute", coString},
        {"print_time_sec", coString}, {"used_filament_length", coString}});
}

TEST_CASE("Object placeholders expose counts filenames and per-object scaling", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(ObjectsInfoConfigDef{}, {
        {"num_objects", coInt}, {"num_instances", coInt}, {"scale", coStrings},
        {"input_filename_base", coString}, {"input_filename", coString}, {"plate_name", coString}});
}

TEST_CASE("Dimension placeholders distinguish planar geometry from scalar height", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(DimensionsConfigDef{}, {
        {"first_layer_print_convex_hull", coPoints}, {"first_layer_print_min", coFloats},
        {"first_layer_print_max", coFloats}, {"first_layer_print_size", coFloats},
        {"print_bed_min", coFloats}, {"print_bed_max", coFloats}, {"print_bed_size", coFloats},
        {"first_layer_center_no_wipe_tower", coFloats}, {"first_layer_height", coFloat}});
}

TEST_CASE("Temperature placeholders distinguish per-filament values from aggregate values", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(TemperaturesConfigDef{}, {
        {"bed_temperature", coInts}, {"bed_temperature_initial_layer", coInts},
        {"bed_temperature_initial_layer_single", coInt}, {"chamber_temperature", coInts},
        {"chamber_minimal_temperature", coInts}, {"overall_chamber_temperature", coInt},
        {"first_layer_bed_temperature", coInts}, {"first_layer_temperature", coInts}});
}

TEST_CASE("Timestamp placeholders retain textual timestamps and numeric calendar fields", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(TimestampsConfigDef{}, {
        {"timestamp", coString}, {"year", coInt}, {"month", coInt}, {"day", coInt},
        {"hour", coInt}, {"minute", coInt}, {"second", coInt}});
}

TEST_CASE("Preset placeholders retain the public textual name fields", "[Config][ConfigDefinition][PlaceholderSchema]")
{
    check_schema(OtherPresetsConfigDef{}, {
        {"print_preset", coString}, {"filament_preset", coStrings},
        {"printer_preset", coString}, {"physical_printer_preset", coString}});
}

} // namespace config_definition_contracts

namespace config_footer_contracts {
using namespace Slic3r;

struct FooterDefinition : ConfigDef {
    FooterDefinition()
    {
        add("Alpha_key", coInt)->set_default_value(new ConfigOptionInt(0));
        add("text_value", coString)->set_default_value(new ConfigOptionString());
        add("decimal_value", coFloat)->set_default_value(new ConfigOptionFloat(0.));
        for (int i = 0; i < 80; ++i)
            add("option_" + std::to_string(i), coInt)->set_default_value(new ConfigOptionInt(0));
    }
};

struct FooterConfig : DynamicConfig {
    FooterDefinition definition;
    int composite_calls = 0;
    const ConfigDef *def() const override { return &definition; }
    void handle_legacy_composite() override { ++composite_calls; }
};

std::size_t load_legacy(FooterConfig &config, const std::string &data)
{
    ConfigSubstitutionContext context(ForwardCompatibilitySubstitutionRule::Disable);
    std::size_t count = 0;
    REQUIRE_NOTHROW(count = ConfigBase::load_from_gcode_string_legacy(config, data.c_str(), context));
    CHECK(context.substitutions.empty());
    return count;
}

void write_file(const ScopedTemporaryFile &file, const std::string &data)
{
    boost::nowide::ofstream out(file.string(), std::ios::binary);
    REQUIRE(out.is_open());
    out << data;
    out.close();
    REQUIRE(out.good());
}

std::string block(int count = 80)
{
    std::string data = "; CONFIG_BLOCK_START\n";
    for (int i = 0; i < count; ++i)
        data += "; option_" + std::to_string(i) + " = " + std::to_string(10 + i) + "\n";
    return data + "; CONFIG_BLOCK_END\n";
}

void check_block_values(const FooterConfig &config)
{
    REQUIRE(config.keys().size() == 80);
    for (int i = 0; i < 80; ++i) {
        const std::string key = "option_" + std::to_string(i);
        CAPTURE(key);
        const auto *value = config.opt<ConfigOptionInt>(key);
        REQUIRE(value != nullptr);
        CHECK(value->value == 10 + i);
    }
    CHECK(config.composite_calls == 1);
}

TEST_CASE("Legacy G-code config ignores a null buffer without mutating state", "[Config][ConfigFooter]")
{
    FooterConfig config;
    config.set_deserialize_strict("Alpha_key", "17");
    ConfigSubstitutionContext context(ForwardCompatibilitySubstitutionRule::Disable);
    CHECK(ConfigBase::load_from_gcode_string_legacy(config, nullptr, context) == 0);
    CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 17);
    CHECK(config.composite_calls == 0);
    CHECK(context.substitutions.empty());
}

TEST_CASE("Legacy G-code config reads a contiguous tail across line endings", "[Config][ConfigFooter]")
{
    for (const std::string ending : {"\n", "\r\n", "\r"}) {
        CAPTURE(ending);
        FooterConfig config;
        const std::string data = "G1 X10" + ending + "; Alpha_key = 42" + ending +
                                 "; decimal_value = 0.375" + ending + ending;
        CHECK(load_legacy(config, data) == 2);
        REQUIRE(config.opt<ConfigOptionInt>("Alpha_key") != nullptr);
        CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 42);
        REQUIRE(config.opt<ConfigOptionFloat>("decimal_value") != nullptr);
        CHECK_THAT(config.opt<ConfigOptionFloat>("decimal_value")->value, Catch::Matchers::WithinAbs(0.375, 1e-12));
        CHECK(config.composite_calls == 1);
    }
}

TEST_CASE("Legacy G-code config removes numbered line prefixes", "[Config][ConfigFooter]")
{
    FooterConfig config;
    CHECK(load_legacy(config, "N1 G1 X10\nN20 ; Alpha_key = 37\nN300    ; option_7 = 83\n") == 2);
    REQUIRE(config.opt<ConfigOptionInt>("Alpha_key") != nullptr);
    REQUIRE(config.opt<ConfigOptionInt>("option_7") != nullptr);
    CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 37);
    CHECK(config.opt<ConfigOptionInt>("option_7")->value == 83);
}

TEST_CASE("Legacy G-code config retains values containing equals and escaped newlines", "[Config][ConfigFooter]")
{
    FooterConfig config;
    CHECK(load_legacy(config, "G1 X0\n; text_value = first=second\\nthird\n") == 1);
    REQUIRE(config.opt<ConfigOptionString>("text_value") != nullptr);
    CHECK(config.opt<ConfigOptionString>("text_value")->value == "first=second\nthird");
}

TEST_CASE("Legacy G-code config skips unknown keys without terminating the tail", "[Config][ConfigFooter]")
{
    FooterConfig config;
    CHECK(load_legacy(config, "G1 X0\n; Alpha_key = 19\n; future_option = opaque\n; option_7 = 27\n") == 2);
    REQUIRE(config.opt<ConfigOptionInt>("Alpha_key") != nullptr);
    REQUIRE(config.opt<ConfigOptionInt>("option_7") != nullptr);
    CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 19);
    CHECK(config.opt<ConfigOptionInt>("option_7")->value == 27);
    CHECK_FALSE(config.has("future_option"));
}

TEST_CASE("Legacy G-code config stops at malformed tail records", "[Config][ConfigFooter]")
{
    for (const std::string malformed : {"G1 X7", ";Alpha_key = 9", "; 3invalid = 9", "; invalid-key = 9",
                                        "; ab = 900", "; Alpha_key= 9", "; Alpha_key =9", "; Alpha_key 9"}) {
        CAPTURE(malformed);
        FooterConfig config;
        CHECK(load_legacy(config, "G1 X0\n; Alpha_key = 19\n" + malformed + "\n; option_7 = 27\n") == 1);
        CHECK_FALSE(config.has("Alpha_key"));
        REQUIRE(config.opt<ConfigOptionInt>("option_7") != nullptr);
        CHECK(config.opt<ConfigOptionInt>("option_7")->value == 27);
        CHECK(config.composite_calls == 1);
    }
}

TEST_CASE("Legacy G-code config refuses configuration followed by motion", "[Config][ConfigFooter]")
{
    FooterConfig config;
    CHECK(load_legacy(config, "G90\n; Alpha_key = 99\n; option_7 = 27\nG1 X10\n") == 0);
    CHECK(config.keys().empty());
    CHECK(config.composite_calls == 1);
}

TEST_CASE("Commented INI config removes generated headers and comment prefixes", "[Config][ConfigFooter]")
{
    FooterConfig config;
    ConfigSubstitutions substitutions;
    REQUIRE_NOTHROW(substitutions = config.load_from_ini_string_commented(
        "  ; generated by OrcaSlicer test\r\n\n\t; Alpha_key = 51\r\n ; decimal_value = 0.125\r\n"
        "text_value = alpha=beta\n; future_option = ignored\n", ForwardCompatibilitySubstitutionRule::Disable));
    CHECK(substitutions.empty());
    REQUIRE(config.opt<ConfigOptionInt>("Alpha_key") != nullptr);
    REQUIRE(config.opt<ConfigOptionFloat>("decimal_value") != nullptr);
    REQUIRE(config.opt<ConfigOptionString>("text_value") != nullptr);
    CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 51);
    CHECK_THAT(config.opt<ConfigOptionFloat>("decimal_value")->value, Catch::Matchers::WithinAbs(0.125, 1e-12));
    CHECK(config.opt<ConfigOptionString>("text_value")->value == "alpha=beta");
    CHECK_FALSE(config.has("future_option"));
    CHECK(config.composite_calls == 1);
}

TEST_CASE("Delimited G-code config finds both accepted headers after a preamble", "[Config][ConfigFooter]")
{
    for (const std::string header : {"; OrcaSlicer test", "; generated by OrcaSlicer test", " \tN12 ; OrcaSlicer test"}) {
        CAPTURE(header);
        ScopedTemporaryFile file(".gcode");
        write_file(file, "G90\nG1 X20\n" + header + "\n" + block() + "G1 X25\n; Alpha_key = 999\n");
        FooterConfig config;
        ConfigSubstitutions substitutions;
        REQUIRE_NOTHROW(substitutions = config.load_from_gcode_file(file.string(), ForwardCompatibilitySubstitutionRule::Disable));
        CHECK(substitutions.empty());
        check_block_values(config);
        CHECK_FALSE(config.has("Alpha_key"));
    }
}

TEST_CASE("Delimited G-code config trims records and ignores malformed or unknown entries", "[Config][ConfigFooter]")
{
    ScopedTemporaryFile file(".gcode");
    std::string records = block();
    const auto insertion = records.find("; CONFIG_BLOCK_END");
    REQUIRE(insertion != std::string::npos);
    records.insert(insertion, "G1 X99\n; ignored text\n;future_option = ignored\n;\t Alpha_key \t= 61 \t\n;text_value =  padded text \t\n");
    write_file(file, "; OrcaSlicer test\n" + records);
    FooterConfig config;
    ConfigSubstitutions substitutions;
    REQUIRE_NOTHROW(substitutions = config.load_from_gcode_file(file.string(), ForwardCompatibilitySubstitutionRule::Disable));
    CHECK(substitutions.empty());
    REQUIRE(config.opt<ConfigOptionInt>("Alpha_key") != nullptr);
    CHECK(config.opt<ConfigOptionInt>("Alpha_key")->value == 61);
    REQUIRE(config.opt<ConfigOptionString>("text_value") != nullptr);
    CHECK(config.opt<ConfigOptionString>("text_value")->value == "padded text");
    CHECK(config.keys().size() == 82);
    CHECK_FALSE(config.has("future_option"));
    CHECK(config.composite_calls == 1);
}

TEST_CASE("Delimited G-code config enforces the eighty-record threshold", "[Config][ConfigFooter]")
{
    ScopedTemporaryFile file(".gcode");
    write_file(file, "; OrcaSlicer test\n" + block(79));
    FooterConfig config;
    CHECK_THROWS_WITH(config.load_from_gcode_file(file.string(), ForwardCompatibilitySubstitutionRule::Disable),
                      Catch::Matchers::ContainsSubstring("Suspiciously low number"));
    CHECK(config.composite_calls == 0);
}

TEST_CASE("Delimited G-code config reports missing headers and block delimiters", "[Config][ConfigFooter]")
{
    const std::vector<std::pair<std::string, std::string>> cases{
        {"G1 X0\n" + block(), "Not a G-code file generated by"},
        {"; OrcaSlicer test\nG1 X0\n", "CONFIG_BLOCK_START"},
        {"; OrcaSlicer test\n; CONFIG_BLOCK_START\n; Alpha_key = 3\n", "CONFIG_BLOCK_END"},
    };
    for (const auto &[data, error] : cases) {
        ScopedTemporaryFile file(".gcode");
        write_file(file, data);
        FooterConfig config;
        CHECK_THROWS_WITH(config.load_from_gcode_file(file.string(), ForwardCompatibilitySubstitutionRule::Disable),
                          Catch::Matchers::ContainsSubstring(error));
        CHECK(config.composite_calls == 0);
    }
}

} // namespace config_footer_contracts

namespace config_option_value_contracts {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

void check_point_components(const Vec2d &actual, double expected_x, double expected_y)
{
    CHECK_THAT(actual.x(), WithinAbs(expected_x, 1e-9));
    CHECK_THAT(actual.y(), WithinAbs(expected_y, 1e-9));
}

void check_values(const std::vector<double> &actual, const std::vector<double> &expected)
{
    REQUIRE(actual.size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
        CHECK_THAT(actual[i], WithinAbs(expected[i], 1e-9));
}

} // namespace

TEST_CASE("FloatOrPercent keeps absolute and percentage semantics distinct", "[Config][ConfigContracts]")
{
    const FloatOrPercent absolute(12.5, false);
    const FloatOrPercent percentage(12.5, true);

    CHECK_THAT(absolute.get_abs_value(80.), WithinAbs(12.5, 1e-9));
    CHECK_THAT(percentage.get_abs_value(80.), WithinAbs(10., 1e-9));
    CHECK(absolute != percentage);
    CHECK(absolute < percentage);
}

TEST_CASE("ConfigOptionFloatOrPercent parses and serializes both forms", "[Config][ConfigContracts]")
{
    ConfigOptionFloatOrPercent option;
    REQUIRE(option.deserialize("37.5%"));
    CHECK(option.percent);
    CHECK_THAT(option.value, WithinAbs(37.5, 1e-9));
    CHECK(option.serialize() == "37.5%");
    CHECK_THAT(option.get_abs_value(80.), WithinAbs(30., 1e-9));

    REQUIRE(option.deserialize("4.25"));
    CHECK_FALSE(option.percent);
    CHECK_THAT(option.value, WithinAbs(4.25, 1e-9));
    CHECK(option.serialize() == "4.25");
}

TEST_CASE("Nullable float-or-percent vectors preserve nil and value positions", "[Config][ConfigContracts]")
{
    ConfigOptionFloatsOrPercentsNullable option;
    REQUIRE(option.deserialize("nil,25%,3.5"));
    REQUIRE(option.values.size() == 3);
    CHECK(option.is_nil(0));
    CHECK_FALSE(option.is_nil(1));
    CHECK_FALSE(option.is_nil(2));
    CHECK(option.vserialize() == std::vector<std::string>{"nil", "25%", "3.5"});
    CHECK(option.serialize() == "nil,25%,3.5");
}

TEST_CASE("ConfigOptionPoint3 round trips comma and x separators", "[Config][ConfigContracts]")
{
    ConfigOptionPoint3 point(Vec3d(1.25, -2.5, 9.75));
    const std::string encoded = point.serialize();
    CHECK(encoded == "1.25,-2.5,9.75");

    ConfigOptionPoint3 decoded;
    REQUIRE(decoded.deserialize("1.25,-2.5,9.75"));
    CHECK_THAT(decoded.value.x(), WithinAbs(1.25, 1e-9));
    CHECK_THAT(decoded.value.y(), WithinAbs(-2.5, 1e-9));
    CHECK_THAT(decoded.value.z(), WithinAbs(9.75, 1e-9));
    ConfigOptionPoint3 x_decoded(Vec3d(7., 8., 9.));
    REQUIRE(x_decoded.deserialize("1.25x-2.5x9.75"));
    CHECK_THAT(x_decoded.value.x(), WithinAbs(1.25, 1e-9));
    CHECK_THAT(x_decoded.value.y(), WithinAbs(-2.5, 1e-9));
    CHECK_THAT(x_decoded.value.z(), WithinAbs(9.75, 1e-9));
    CHECK_FALSE(decoded.deserialize("1.25x-2.5"));
}

TEST_CASE("ConfigOptionPointsGroups preserves group and point boundaries", "[Config][ConfigContracts]")
{
    const std::vector<Vec2ds> groups{
        Vec2ds{Vec2d(1., 2.), Vec2d(3., 4.)},
        Vec2ds{Vec2d(-5., 6.)}
    };
    ConfigOptionPointsGroups source(groups);
    const std::string encoded = source.serialize();
    CHECK(encoded == "1x2,3x4#-5x6");

    ConfigOptionPointsGroups decoded;
    decoded.values = {Vec2ds{Vec2d(99., 99.)}};
    REQUIRE(decoded.deserialize(encoded));
    REQUIRE(decoded.values.size() == 2);
    REQUIRE(decoded.values[0].size() == 2);
    REQUIRE(decoded.values[1].size() == 1);
    CHECK_THAT(decoded.values[0][1].x(), WithinAbs(3., 1e-9));
    CHECK_THAT(decoded.values[0][1].y(), WithinAbs(4., 1e-9));
    CHECK_THAT(decoded.values[1][0].x(), WithinAbs(-5., 1e-9));
    CHECK(decoded.vserialize_single(0) == std::vector<std::string>{"1x2", "3x4"});
}

TEST_CASE("ConfigOptionIntsGroups deserialize appends or replaces groups and serializes per group", "[Config][ConfigContracts]")
{
    ConfigOptionIntsGroups groups({std::vector<int>{1, 2}, std::vector<int>{7}});
    CHECK(groups.serialize() == "1,2#7");
    CHECK(groups.vserialize() == std::vector<std::string>{"1,2", "7"});

    REQUIRE(groups.deserialize("9,10", true));
    REQUIRE(groups.values.size() == 3);
    CHECK(groups.values[0] == std::vector<int>{1, 2});
    CHECK(groups.values[2] == std::vector<int>{9, 10});
    CHECK(groups.vserialize_single(1) == std::vector<std::string>{"7"});
    REQUIRE(groups.deserialize("4,5", false));
    REQUIRE(groups.values.size() == 1);
    CHECK(groups.values[0] == std::vector<int>{4, 5});
}

TEST_CASE("ConfigOptionPoint3 clone and assignment retain all coordinates", "[Config][ConfigContracts]")
{
    ConfigOptionPoint3 source(Vec3d(4., 5., 6.));
    std::unique_ptr<ConfigOption> clone(source.clone());
    auto *typed = dynamic_cast<ConfigOptionPoint3 *>(clone.get());
    REQUIRE(typed != nullptr);
    CHECK(*typed == source);

    ConfigOptionPoint3 assigned;
    assigned = &source;
    CHECK_THAT((assigned.value - Vec3d(4., 5., 6.)).norm(), WithinAbs(0., 1e-9));
}

TEST_CASE("ConfigOptionPointsGroups append and clone preserve nested values", "[Config][ConfigContracts]")
{
    ConfigOptionPointsGroups source({Vec2ds{Vec2d(1., 1.)}});
    ConfigOptionPointsGroups extra({Vec2ds{Vec2d(2., 2.), Vec2d(3., 3.)}});
    source.append(&extra);
    REQUIRE(source.values.size() == 2);
    REQUIRE(source.values[0].size() == 1);
    check_point_components(source.values[0][0], 1., 1.);
    REQUIRE(source.values[1].size() == 2);
    check_point_components(source.values[1][0], 2., 2.);
    check_point_components(source.values[1][1], 3., 3.);
    std::unique_ptr<ConfigOption> clone(source.clone());
    auto *typed = dynamic_cast<ConfigOptionPointsGroups *>(clone.get());
    REQUIRE(typed != nullptr);
    CHECK(typed != &source);
    REQUIRE(typed->values.size() == 2);
    REQUIRE(typed->values[0].size() == 1);
    check_point_components(typed->values[0][0], 1., 1.);
    REQUIRE(typed->values[1].size() == 2);
    check_point_components(typed->values[1][0], 2., 2.);
    check_point_components(typed->values[1][1], 3., 3.);
}

TEST_CASE("ConfigOptionPoint preserves scalar geometry through parsing and ownership", "[Config][ConfigContracts][ConfigPoint]")
{
    ConfigOptionPoint source(Vec2d(1.25, -2.5));
    CHECK(source.serialize() == "1.25,-2.5");

    ConfigOptionPoint x_decoded(Vec2d(7., 8.));
    REQUIRE(x_decoded.deserialize("1.25x-2.5"));
    check_point_components(x_decoded.value, 1.25, -2.5);
    REQUIRE(source.deserialize(" 3.5 , 4.25 "));
    CHECK(source.serialize() == "3.5,4.25");
    CHECK_FALSE(source.deserialize("3.5x4.25x9"));
    CHECK_FALSE(source.deserialize("not-a-point"));
    REQUIRE(source.deserialize("3.5,4.25"));
    check_point_components(source.value, 3.5, 4.25);

    ConfigOptionPoint assigned;
    assigned = &source;
    CHECK(assigned == source);
    std::unique_ptr<ConfigOption> clone(source.clone());
    auto *typed_clone = dynamic_cast<ConfigOptionPoint *>(clone.get());
    REQUIRE(typed_clone != nullptr);
    CHECK(*typed_clone == source);

    ConfigOptionPoint lower(Vec2d(3.5, 4.0));
    CHECK(lower < source);
    CHECK_FALSE(source < lower);
}

TEST_CASE("ConfigOptionPoints bounds vector parsing, order, and append semantics", "[Config][ConfigContracts][ConfigPoints]")
{
    const std::vector<Vec2d> values{Vec2d(1., 2.), Vec2d(-3., 4.)};
    ConfigOptionPoints source(values);
    CHECK(source.serialize() == "1x2,-3x4");
    CHECK(source.vserialize() == std::vector<std::string>{"1x2", "-3x4"});
    CHECK_FALSE(source.is_nil(0));

    ConfigOptionPoints decoded;
    REQUIRE(decoded.deserialize("1x2,-3x4,5x6"));
    REQUIRE(decoded.values.size() == 3);
    check_point_components(decoded.values[2], 5., 6.);
    CHECK(source < decoded);
    CHECK_FALSE(decoded < source);
    // Ordering is element-wise before length: the first differing element decides.
    const ConfigOptionPoints differs({Vec2d(1., 2.), Vec2d(-3., 5.)});
    CHECK(source < differs);
    CHECK_FALSE(differs < source);
    const ConfigOptionPoints shorter_but_greater({Vec2d(2., 0.)});
    CHECK(source < shorter_but_greater);
    CHECK_FALSE(shorter_but_greater < source);

    ConfigOptionPoints assigned(3, Vec2d(9., 9.));
    assigned = &source;
    CHECK(assigned == source);
    std::unique_ptr<ConfigOption> clone(source.clone());
    auto *typed_clone = dynamic_cast<ConfigOptionPoints *>(clone.get());
    REQUIRE(typed_clone != nullptr);
    CHECK(*typed_clone == source);

    ConfigOptionPoints extra({Vec2d(8., 9.)});
    source.append(&extra);
    CHECK(source.values.size() == 3);
    CHECK(source.serialize() == "1x2,-3x4,8x9");
}

TEST_CASE("Grouped point options preserve empty group boundaries", "[Config][ConfigContracts][ConfigGrouped]")
{
    ConfigOptionPointsGroups source({Vec2ds{}, Vec2ds{Vec2d(1., 2.)}});
    CHECK(source.serialize() == "#1x2");
    CHECK(source.vserialize() == std::vector<std::string>{"", "1x2"});
    CHECK(source.vserialize_single(0).empty());
    CHECK_FALSE(source.is_nil(0));

    ConfigOptionPointsGroups decoded;
    REQUIRE(decoded.deserialize("#1x2"));
    REQUIRE(decoded.values.size() == 2);
    CHECK(decoded.values[0].empty());
    REQUIRE(decoded.values[1].size() == 1);
    check_point_components(decoded.values[1][0], 1., 2.);
}

TEST_CASE("Grouped point options keep a trailing empty group when parsing", "[Config][ConfigContracts][ConfigGrouped]")
{
    const ConfigOptionPointsGroups source({Vec2ds{Vec2d(1., 2.)}, Vec2ds{}});
    CHECK(source.serialize() == "1x2#");

    ConfigOptionPointsGroups decoded;
    REQUIRE(decoded.deserialize(source.serialize()));
    REQUIRE(decoded.values.size() == 2);
    CHECK(decoded.values[1].empty());
}

TEST_CASE("Declared point and grouped integer option types round-trip through binary archives", "[Config][ConfigContracts][ConfigArchive]")
{
    // These are valid declared ConfigOptionDef types, not registered print settings.
    ConfigOptionDef point3_definition;
    point3_definition.opt_key = "archive_point3_contract";
    point3_definition.type = coPoint3;
    ConfigOptionDef groups_definition;
    groups_definition.opt_key = "archive_int_groups_contract";
    groups_definition.type = coIntsGroups;
    CHECK(point3_definition.is_scalar());
    CHECK_FALSE(groups_definition.is_scalar());

    const ConfigOptionPoint3 point3_source(Vec3d(1.25, -2.5, 9.75));
    const ConfigOptionIntsGroups groups_source({std::vector<int>{1, 4}, std::vector<int>{9}});

    std::stringstream bytes;
    {
        cereal::BinaryOutputArchive archive(bytes);
        point3_definition.save_option_to_archive(archive, &point3_source);
        groups_definition.save_option_to_archive(archive, &groups_source);
    }

    bytes.seekg(0);
    std::unique_ptr<ConfigOption> point3_restored;
    std::unique_ptr<ConfigOption> groups_restored;
    {
        cereal::BinaryInputArchive archive(bytes);
        point3_restored.reset(point3_definition.load_option_from_archive(archive));
        groups_restored.reset(groups_definition.load_option_from_archive(archive));
    }

    REQUIRE(point3_restored != nullptr);
    CHECK(point3_restored->type() == coPoint3);
    CHECK(point3_restored->is_scalar());
    CHECK_FALSE(point3_restored->nullable());
    CHECK(*point3_restored == point3_source);
    REQUIRE(groups_restored != nullptr);
    CHECK(groups_restored->type() == coIntsGroups);
    CHECK_FALSE(groups_restored->is_scalar());
    CHECK_FALSE(groups_restored->nullable());
    const auto *restored_groups = dynamic_cast<const ConfigOptionIntsGroups *>(groups_restored.get());
    REQUIRE(restored_groups != nullptr);
    CHECK_FALSE(restored_groups->is_nil(0));
    CHECK(*groups_restored == groups_source);
}

TEST_CASE("ConfigOptionFloats appends and resizes values with explicit defaults", "[Config][ConfigContracts]")
{
    ConfigOptionFloats values({1., 2.});
    const ConfigOptionFloat appended(3.);
    values.append(&appended);
    check_values(values.values, {1., 2., 3.});
    values.resize(5);
    check_values(values.values, {1., 2., 3., 1., 1.});
    values.clear();
    ConfigOptionFloat default_value(8.);
    values.resize(2, &default_value);
    check_values(values.values, {8., 8.});
}

TEST_CASE("ConfigOptionFloats set_at overwrites one slot and set replaces the vector with a source range", "[Config][ConfigContracts]")
{
    ConfigOptionFloats destination({10., 10., 10.});
    ConfigOptionFloats source({1., 2., 3., 4.});
    destination.set_at(&source, 1, 1);
    check_values(destination.values, {10., 2., 10.});
    destination.set(&source, 2, 2);
    check_values(destination.values, {3., 4.});
}

TEST_CASE("ConfigOptionFloats nullable index assignment retains nil state", "[Config][ConfigContracts]")
{
    ConfigOptionFloatsNullable option({1., 2., 3.});
    option.set_at_to_nil(1);
    REQUIRE(option.is_nil(1));
    CHECK_FALSE(option.is_nil(0));
    CHECK(std::isnan(option.get_at(1)));
    CHECK(option.serialize() == "1,nil,3");
}

TEST_CASE("ConfigOptionString empty distinguishes empty and nonempty values", "[Config][ConfigContracts]")
{
    ConfigOptionString empty;
    ConfigOptionString populated("config");
    CHECK(empty.empty());
    CHECK_FALSE(populated.empty());
    CHECK(populated.serialize() == "config");
    REQUIRE(populated.deserialize(""));
    CHECK(populated.empty());
}

TEST_CASE("Nullable integer vectors retain nil positions and canonical serialization", "[Config][ConfigContracts][ConfigNullable]")
{
    ConfigOptionIntsNullable option({1, ConfigOptionIntsNullable::nil_value(), -2});
    CHECK(option.nullable());
    CHECK_FALSE(option.is_nil());
    CHECK_FALSE(option.is_nil(0));
    CHECK(option.is_nil(1));
    CHECK(option.serialize() == "1,nil,-2");
    CHECK(option.vserialize() == std::vector<std::string>{"1", "nil", "-2"});
    const ConfigOptionIntsNullable identical(option);
    CHECK(option == identical);
    const ConfigOptionIntsNullable higher({2, ConfigOptionIntsNullable::nil_value(), -2});
    CHECK(option < higher);

    ConfigOptionIntsNullable nilled({4, 5});
    nilled.set_at_to_nil(1);
    CHECK(nilled.is_nil(1));

    ConfigOptionIntsNullable decoded;
    REQUIRE(decoded.deserialize("nil,4"));
    REQUIRE(decoded.values.size() == 2);
    CHECK(decoded.is_nil(0));
    CHECK(decoded.values[1] == 4);
    REQUIRE(decoded.deserialize("8", true));
    CHECK(decoded.values == std::vector<int>{ConfigOptionIntsNullable::nil_value(), 4, 8});

    ConfigOptionInts non_nullable({1});
    REQUIRE_THROWS_AS(non_nullable.deserialize("nil"), ConfigurationError);
}

TEST_CASE("String settings preserve escaped scalar and delimited vector content",
          "[Config][ConfigSerialization]")
{
    const std::string scalar_value = "quote\" slash\\ carriage\r newline\n";
    ConfigOptionString scalar(scalar_value);
    const std::string scalar_serialized = scalar.serialize();
    ConfigOptionString scalar_decoded;
    REQUIRE(scalar_decoded.deserialize(scalar_serialized));
    CHECK(scalar_decoded.value == scalar_value);

    const std::vector<std::string> source_values{
        "plain", "", "semi;colon", "quote\" and slash\\", "tab\t line\n carriage\r"
    };
    ConfigOptionStrings source(source_values);
    const std::string serialized = source.serialize();
    ConfigOptionStrings decoded;
    REQUIRE(decoded.deserialize(serialized));
    CHECK(decoded.values == source_values);

    std::vector<std::string> trailing_empty;
    REQUIRE(unescape_strings_cstyle("last;", trailing_empty));
    CHECK(trailing_empty == std::vector<std::string>{"last", ""});

    std::vector<std::string> whitespace_only;
    REQUIRE(unescape_strings_cstyle(" \t", whitespace_only));
    CHECK(whitespace_only.empty());
    std::vector<std::string> quoted_then_spaces;
    REQUIRE(unescape_strings_cstyle("\"value\" \t", quoted_then_spaces));
    CHECK(quoted_then_spaces == std::vector<std::string>{"value"});

    std::vector<std::string> unterminated_quote;
    CHECK_FALSE(unescape_strings_cstyle("\"unfinished", unterminated_quote));
    std::vector<std::string> trailing_escape;
    CHECK_FALSE(unescape_strings_cstyle("\"unfinished\\", trailing_escape));
    std::vector<std::string> malformed_quoted_tail;
    CHECK_FALSE(unescape_strings_cstyle("\"value\"unexpected", malformed_quoted_tail));
    CHECK_FALSE(scalar_decoded.deserialize("dangling\\"));
}

TEST_CASE("ConfigOption vector override detection respects nil and regular slots", "[Config][ConfigVectorOverride]")
{
    ConfigOptionInts base({10, 20});
    ConfigOptionInts equal({10, 20});
    ConfigOptionInts changed({10, 21});
    ConfigOptionIntsNullable all_nil({ConfigOptionIntsNullable::nil_value(), ConfigOptionIntsNullable::nil_value()});
    ConfigOptionIntsNullable partial({ConfigOptionIntsNullable::nil_value(), 21});
    ConfigOptionIntsNullable extended({ConfigOptionIntsNullable::nil_value(), ConfigOptionIntsNullable::nil_value(), 30});

    CHECK_FALSE(base.overriden_by(&equal));
    CHECK(base.overriden_by(&changed));
    CHECK_FALSE(base.overriden_by(&all_nil));
    CHECK(base.overriden_by(&partial));
    CHECK(base.overriden_by(&extended));

    // A nullable source with concrete values overrides an empty target.
    const ConfigOptionInts empty_target;
    const ConfigOptionIntsNullable concrete({7, 8});
    CHECK(empty_target.overriden_by(&concrete));
}

TEST_CASE("ConfigOption vector overrides copy regular sources and preserve nullable defaults", "[Config][ConfigVectorOverride]")
{
    ConfigOptionInts regular_target({5, 10});
    ConfigOptionInts regular_source({6, 12});
    std::vector<int> regular_indices{0, 1};
    REQUIRE(regular_target.apply_override(&regular_source, regular_indices));
    const std::vector<int> expected_regular{6, 12};
    CHECK(regular_target.values == expected_regular);
    CHECK_FALSE(regular_target.apply_override(&regular_source, regular_indices));

    ConfigOptionInts target({10, 20, 30});
    ConfigOptionIntsNullable replacement({11, ConfigOptionIntsNullable::nil_value(), 33});
    std::vector<int> default_index{0, 2, 1};
    REQUIRE(target.apply_override(&replacement, default_index));
    const std::vector<int> expected_nullable{11, 30, 33};
    CHECK(target.values == expected_nullable);
}

TEST_CASE("Vector override into an empty target takes the nullable source values", "[Config][ConfigVectorOverride]")
{
    ConfigOptionInts empty_target;
    const ConfigOptionIntsNullable incoming({7, 8});
    std::vector<int> indices{0, 1};
    CHECK(empty_target.apply_override(&incoming, indices));
    CHECK(empty_target.values == std::vector<int>{7, 8});
}

TEST_CASE("Retraction and z-hop overrides initialize empty machine vectors from concrete filament values",
          "[Config][ConfigVectorOverride]")
{
    const std::string key = GENERATE(std::string("retraction_length"), std::string("z_hop"));
    CAPTURE(key);
    const ConfigOptionFloats old_machine;
    const ConfigOptionFloats new_machine;
    const ConfigOptionFloatsNullable incoming({0., 0.9});
    const DynamicPrintConfig full_config;
    DynamicPrintConfig overrides;
    t_config_option_keys differences;
    std::vector<int> indices{1, 0};

    compute_filament_override_value(key, &old_machine, &new_machine, &incoming,
                                    full_config, differences, overrides, indices);

    CHECK(differences == t_config_option_keys{key});
    const auto *result = dynamic_cast<const ConfigOptionFloats *>(overrides.option(key));
    REQUIRE(result != nullptr);
    check_values(result->values, {0., 0.9});
    CHECK(old_machine.empty());
    CHECK(new_machine.empty());
    check_values(incoming.values, {0., 0.9});
    CHECK(indices == std::vector<int>{1, 0});
}

TEST_CASE("Empty vector overrides preserve unresolved nil slots and empty sources",
          "[Config][ConfigVectorOverride]")
{
    const int nil_slots = GENERATE(0, 1, 2, 3);
    CAPTURE(nil_slots);
    ConfigOptionFloats target;
    ConfigOptionFloatsNullable incoming;
    if (nil_slots != 0) {
        incoming.values = {0., 0.9};
        if (nil_slots & 1)
            incoming.values[0] = ConfigOptionFloatsNullable::nil_value();
        if (nil_slots & 2)
            incoming.values[1] = ConfigOptionFloatsNullable::nil_value();
    }
    std::vector<int> indices(incoming.size(), 0);
    const auto original_indices = indices;

    CHECK_FALSE(target.apply_override(&incoming, indices));
    CHECK(target.empty());
    CHECK(indices == original_indices);
    if (nil_slots != 0) {
        REQUIRE(incoming.size() == 2);
        CHECK(incoming.is_nil(0) == bool(nil_slots & 1));
        CHECK(incoming.is_nil(1) == bool(nil_slots & 2));
    } else
        CHECK(incoming.empty());
}

TEST_CASE("Empty vector override retains type and nullable-target checks",
          "[Config][ConfigVectorOverride]")
{
    ConfigOptionInts target;
    const ConfigOptionFloatsNullable different_type({1.});
    std::vector<int> indices{0};
    CHECK_THROWS_AS(target.apply_override(&different_type, indices), ConfigurationError);
    CHECK(target.empty());

    ConfigOptionIntsNullable nullable_target;
    const ConfigOptionIntsNullable incoming({7});
    CHECK_THROWS_AS(nullable_target.apply_override(&incoming, indices), ConfigurationError);
    CHECK(nullable_target.empty());

    ConfigOptionInts existing({10, 20});
    const ConfigOptionIntsNullable empty_source;
    CHECK_FALSE(existing.apply_override(&empty_source, indices));
    CHECK(existing.values == std::vector<int>{10, 20});
}

TEST_CASE("Config option vectors collect scalar values and first vector values, and set_at grows with the first value", "[Config][ConfigContracts]")
{
    ConfigOptionFloat scalar(2.5);
    ConfigOptionFloats vector({3.5, 4.5});
    ConfigOptionFloats collected;
    const std::vector<const ConfigOption *> sources{&scalar, &vector};
    collected.set(sources);
    check_values(collected.values, {2.5, 3.5});

    ConfigOptionFloats slots({10., 20.});
    ConfigOptionFloat replacement(7.);
    slots.set_at(&replacement, 3, 0);
    check_values(slots.values, {10., 20., 10., 7.});
}

TEST_CASE("ConfigOption base accessors fail closed and equal scalars are not overridden", "[Config][ConfigContracts][ConfigBase]")
{
    ConfigOptionString text("left");
    ConfigOption &base = text;

    REQUIRE_THROWS_AS(base.getInt(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.getFloat(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.getBool(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.setInt(9), BadOptionTypeException);

    ConfigOptionInt number(3);
    ConfigOption &number_base = number;
    number_base.setInt(-7);
    CHECK(number_base.getInt() == -7);

    ConfigOptionString same("left");
    ConfigOptionString replacement("right");
    std::vector<int> default_index{0};
    CHECK_FALSE(base.overriden_by(&same));
    CHECK(base.overriden_by(&replacement));
    CHECK_FALSE(base.apply_override(&same, default_index));
    CHECK(text.value == "left");
}

TEST_CASE("Scalar apply_override reports whether the value differs and leaves the default index alone", "[Config][ConfigContracts][ConfigScalarOverride]")
{
    const std::vector<int> initial_index{7, -1};
    std::vector<int> default_index = initial_index;

    ConfigOptionString text("left");
    ConfigOptionString replacement_text("right");
    ConfigOption &text_base = text;
    CHECK(text_base.apply_override(&replacement_text, default_index));

    ConfigOptionInt number(3);
    ConfigOptionInt replacement_number(7);
    ConfigOption &number_base = number;
    CHECK(number_base.apply_override(&replacement_number, default_index));

    ConfigOptionFloat decimal(1.25);
    ConfigOptionFloat replacement_decimal(2.5);
    ConfigOption &decimal_base = decimal;
    CHECK(decimal_base.apply_override(&replacement_decimal, default_index));

    ConfigOptionBool flag(false);
    ConfigOptionBool replacement_flag(true);
    ConfigOption &flag_base = flag;
    CHECK(flag_base.apply_override(&replacement_flag, default_index));

    ConfigOptionPoint point(Vec2d(1., 2.));
    ConfigOptionPoint replacement_point(Vec2d(3., 4.));
    ConfigOption &point_base = point;
    CHECK(point_base.apply_override(&replacement_point, default_index));

    ConfigOptionFloatOrPercent absolute(12.5, false);
    // Same number, different percent flag: still a different option.
    const ConfigOptionFloatOrPercent same_value_percentage(12.5, true);
    ConfigOption &absolute_base = absolute;
    CHECK(absolute_base.apply_override(&same_value_percentage, default_index));

    CHECK(default_index == initial_index);
}

TEST_CASE("Representative scalar options copy through the virtual override setter", "[Config][ConfigContracts][ConfigScalarOverride]")
{
    std::vector<int> default_index{7, -1};

    ConfigOptionString text("left");
    const ConfigOptionString replacement_text("right");
    ConfigOption &text_base = text;
    text_base.apply_override(&replacement_text, default_index);

    ConfigOptionInt number(3);
    const ConfigOptionInt replacement_number(7);
    ConfigOption &number_base = number;
    number_base.apply_override(&replacement_number, default_index);

    ConfigOptionFloat decimal(1.25);
    const ConfigOptionFloat replacement_decimal(2.5);
    ConfigOption &decimal_base = decimal;
    decimal_base.apply_override(&replacement_decimal, default_index);

    ConfigOptionBool flag(false);
    const ConfigOptionBool replacement_flag(true);
    ConfigOption &flag_base = flag;
    flag_base.apply_override(&replacement_flag, default_index);

    ConfigOptionPoint point(Vec2d(1., 2.));
    const ConfigOptionPoint replacement_point(Vec2d(3., 4.));
    ConfigOption &point_base = point;
    point_base.apply_override(&replacement_point, default_index);

    CHECK(text.value == "right");
    CHECK(number.value == 7);
    CHECK_THAT(decimal.value, WithinAbs(2.5, 1e-12));
    CHECK(flag.value);
    CHECK_THAT(point.value.x(), WithinAbs(3., 1e-12));
    CHECK_THAT(point.value.y(), WithinAbs(4., 1e-12));
    // Once applied, the same source no longer differs from the target.
    CHECK_FALSE(text_base.apply_override(&replacement_text, default_index));
    CHECK_FALSE(number_base.apply_override(&replacement_number, default_index));
}

TEST_CASE("Derived scalar options preserve subtype state through override", "[Config][ConfigContracts][ConfigScalarOverride]")
{
    std::vector<int> default_index{3, 1};

    ConfigOptionFloatOrPercent absolute(12.5, false);
    const ConfigOptionFloatOrPercent percentage(25., true);
    ConfigOption &absolute_base = absolute;
    absolute_base.apply_override(&percentage, default_index);

    const t_config_enum_values keys{{"marlin", int(gcfMarlinLegacy)},
                                    {"reprap", int(gcfRepRapFirmware)}};
    ConfigOptionEnumGeneric generic(&keys, int(gcfMarlinLegacy));
    const ConfigOptionEnum<GCodeFlavor> specialized(gcfRepRapFirmware);
    ConfigOption &generic_base = generic;
    generic_base.apply_override(&specialized, default_index);

    // An independent source, so this row does not depend on the one above.
    const ConfigOptionEnumGeneric generic_source(&keys, int(gcfRepRapFirmware));
    ConfigOptionEnum<GCodeFlavor> specialized_target(gcfMarlinLegacy);
    ConfigOption &specialized_base = specialized_target;
    specialized_base.apply_override(&generic_source, default_index);

    CHECK_THAT(absolute.value, WithinAbs(25., 1e-12));
    CHECK(absolute.percent);
    CHECK(absolute.serialize() == "25%");
    CHECK(generic.value == int(gcfRepRapFirmware));
    CHECK(generic.keys_map == &keys);
    CHECK(generic.serialize() == "reprap");
    CHECK(specialized_target.value == gcfRepRapFirmware);
}

TEST_CASE("Scalar overrides reject incompatible types before changing state", "[Config][ConfigContracts][ConfigScalarOverride]")
{
    std::vector<int> default_index{5};
    ConfigOptionString text("left");
    const ConfigOptionInt incompatible(7);
    ConfigOption &text_base = text;

    // The rejection comes from the equality comparison the override starts with.
    REQUIRE_THROWS_AS(text_base.apply_override(&incompatible, default_index), ConfigurationError);
    CHECK(text.value == "left");
    CHECK(default_index == std::vector<int>{5});
}

} // namespace config_option_value_contracts

TEST_CASE("Bridge line width is limited by the smallest nozzle while other widths use the largest", "[Config][Validation]")
{
    struct Row {
        const char *nozzles;
        const char *bridge_width;
        bool        rejected;
    };
    const Row rows[] = {
        {"0.4",     "0.41", true},
        {"0.4",     "0.4",  false},  // exactly the nozzle diameter
        {"0.4",     "0.39", false},
        {"0.4,0.6", "0.41", true},   // below the largest nozzle but above the smallest
        {"0.4,0.6", "0.4",  false},
        {"0.4",     "100%", false},
        {"0.4,0.6", "60%",  false},  // below 100% of every extruder's own nozzle
        {"0.4,0.6", "101%", true},   // above 100% of the 0.4 mm nozzle
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION("nozzles " << row.nozzles << ", bridge " << row.bridge_width) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("nozzle_diameter", row.nozzles);
            config.set_deserialize_strict("bridge_line_width", row.bridge_width);
            const auto errors = config.validate();
            CHECK(has_error(errors, "bridge_line_width") == row.rejected);
            if (row.rejected)
                CHECK_THAT(error_message(errors, "bridge_line_width"), Catch::Matchers::ContainsSubstring("must not exceed nozzle diameter"));
        }
    }

    // Ordinary line widths are capped at MAX_LINE_WIDTH_MULTIPLIER times the largest nozzle (3.0 mm here).
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict("nozzle_diameter", "0.4,0.6");
    config.set_deserialize_strict("outer_wall_line_width", "2.9");
    CHECK_FALSE(has_error(config.validate(), "outer_wall_line_width"));
    config.set_deserialize_strict("outer_wall_line_width", "3.1");
    CHECK_THAT(error_message(config.validate(), "outer_wall_line_width"), Catch::Matchers::ContainsSubstring("too large line width"));
}

// Printing resolves a percentage against the nozzle of the extruder that prints the bridge, so a percentage of at
// most 100% never exceeds that extruder's own nozzle.
TEST_CASE("Percent bridge line width is accepted when it fits each extruder's own nozzle", "[Config][Validation]")
{
    for (const char *width : {"70%", "100%"}) {
        DYNAMIC_SECTION("bridge " << width << " with 0.4 and 0.6 mm nozzles") {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("nozzle_diameter", "0.4,0.6");
            config.set_deserialize_strict("bridge_line_width", width);
            CHECK_FALSE(has_error(config.validate(), "bridge_line_width"));
        }
    }
}

TEST_CASE("Spiral mode validation reports each incompatible process setting only for the CLI", "[Config][Validation]")
{
    struct Rule {
        const char *key;
        const char *violating;
    };
    // Every other spiral-incompatible setting is held at its compliant value, so each
    // row violates exactly one rule. wall_loops != 1 is rejected on both sides of 1.
    const Rule rules[] = {
        {"wall_loops", "0"},
        {"wall_loops", "2"},
        {"sparse_infill_density", "0.01%"},  // any positive density
        {"sparse_infill_density", "15%"},
        {"top_shell_layers", "1"},
        {"enable_support", "1"},
        {"enforce_support_layers", "1"},
    };
    const char *const keys[] = {"wall_loops", "sparse_infill_density", "top_shell_layers", "enable_support", "enforce_support_layers"};

    for (const Rule &rule : rules) {
        DYNAMIC_SECTION(rule.key << " = " << rule.violating) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("wall_loops", 1);
            config.set_deserialize_strict("sparse_infill_density", "0");
            config.set("top_shell_layers", 0);
            config.set("enable_support", false);
            config.set("enforce_support_layers", 0);
            config.set("spiral_mode", true);
            // The compliant baseline is accepted.
            for (const char *key : keys)
                CHECK_FALSE(has_error(config.validate(true), key));

            config.set_deserialize_strict(rule.key, rule.violating);
            REQUIRE(config.opt_serialize(rule.key) == rule.violating);
            const auto errors = config.validate(true);
            for (const char *key : keys)
                CHECK(has_error(errors, key) == (std::string(key) == rule.key));
            CHECK_THAT(error_message(errors, rule.key), Catch::Matchers::ContainsSubstring("spiral vase mode is enabled"));

            // Outside the CLI the settings are corrected by a dialog instead, so validate() stays silent.
            for (const char *key : keys)
                CHECK_FALSE(has_error(config.validate(false), key));

            // Without spiral mode the same values are ordinary settings.
            config.set("spiral_mode", false);
            for (const char *key : keys)
                CHECK_FALSE(has_error(config.validate(true), key));
        }
    }
}

TEST_CASE("Firmware retraction validation accepts only firmware flavors that implement it", "[Config][Validation]")
{
    // Every GCodeFlavor key. The unsupported ones are not among gcode_flavor's selectable enum
    // values, so validate() reports "gcode_flavor" for them too; only use_firmware_retraction is checked here.
    const std::pair<const char *, bool> flavors[] = {
        {"marlin", true},         {"marlin2", true},    {"klipper", true},   {"reprap", true},
        {"reprapfirmware", true}, {"repetier", true},   {"smoothie", true},  {"machinekit", true},
        {"teacup", false},        {"makerware", false}, {"sailfish", false}, {"mach3", false},
        {"no-extrusion", false},
    };
    for (const auto &[flavor, supported] : flavors) {
        DYNAMIC_SECTION(flavor) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("gcode_flavor", flavor);
            config.set_deserialize_strict("wipe", "0");

            config.set("use_firmware_retraction", true);
            const auto errors = config.validate();
            CHECK(has_error(errors, "use_firmware_retraction") == !supported);
            if (!supported)
                CHECK_THAT(error_message(errors, "use_firmware_retraction"), Catch::Matchers::ContainsSubstring("only supported by"));

            // The flavor restriction applies only while firmware retraction is requested.
            config.set("use_firmware_retraction", false);
            CHECK_FALSE(has_error(config.validate(), "use_firmware_retraction"));
        }
    }
}

TEST_CASE("Firmware retraction validation rejects wipe on any extruder", "[Config][Validation]")
{
    struct Row {
        const char *wipe;
        bool        firmware_retraction;
        bool        rejected;
    };
    const Row rows[] = {
        {"1",   true,  true},
        {"0,1", true,  true},   // only the second extruder wipes
        {"1,0", true,  true},
        {"0,0", true,  false},
        {"0",   true,  false},
        {"1,1", false, false},  // wipe alone is fine without firmware retraction
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION("wipe " << row.wipe << (row.firmware_retraction ? " with" : " without") << " firmware retraction") {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("gcode_flavor", "klipper");
            config.set_deserialize_strict("wipe", row.wipe);
            config.set("use_firmware_retraction", row.firmware_retraction);
            const auto errors = config.validate();
            CHECK(has_error(errors, "use_firmware_retraction") == row.rejected);
            if (row.rejected)
                CHECK_THAT(error_message(errors, "use_firmware_retraction"), Catch::Matchers::ContainsSubstring("not compatible with --wipe"));
        }
    }

    // When both rules are violated the flavor message is the one reported (the wipe message
    // does not replace it).
    DynamicPrintConfig both = DynamicPrintConfig::full_print_config();
    both.set_deserialize_strict("gcode_flavor", "teacup");
    both.set_deserialize_strict("wipe", "1");
    both.set("use_firmware_retraction", true);
    CHECK_THAT(error_message(both.validate(), "use_firmware_retraction"), Catch::Matchers::ContainsSubstring("only supported by"));
}

TEST_CASE("normalize_fdm backfills unset filament roles from the legacy extruder only", "[Config][NormalizeFdm]")
{
    // normalize_fdm(0) and normalize_fdm_1() share the role logic; with 0 used filaments
    // normalize_fdm skips the prime tower step.
    const bool split_step = GENERATE(false, true);
    CAPTURE(split_step);

    constexpr int no_legacy_extruder = -1;
    // Role order: sparse infill, internal solid, top surface, bottom surface, outer wall, inner wall.
    struct Row {
        const char *name;
        int         legacy_extruder;
        int         roles[6];
        int         expected[6];
    };
    const Row rows[] = {
        {"legacy extruder fills every unset role but keeps an explicit one", 2, {0, 0, 0, 0, 3, 0}, {2, 2, 2, 2, 3, 2}},
        {"legacy extruder never overrides explicit roles",                   9, {2, 3, 4, 5, 6, 7}, {2, 3, 4, 5, 6, 7}},
        {"sparse infill role leaves the unset solid roles alone",            no_legacy_extruder, {4, 0, 0, 0, 0, 0}, {4, 0, 0, 0, 0, 0}},
        {"explicit solid role is not replaced by the sparse infill role",    no_legacy_extruder, {4, 3, 0, 0, 0, 0}, {4, 3, 0, 0, 0, 0}},
        {"solid role leaves the unset top and bottom roles alone",           no_legacy_extruder, {0, 7, 0, 0, 0, 0}, {0, 7, 0, 0, 0, 0}},
        {"explicit roles are left alone without a legacy extruder",          no_legacy_extruder, {2, 3, 4, 5, 6, 7}, {2, 3, 4, 5, 6, 7}},
    };
    const char *const role_keys[6] = {"sparse_infill_filament_id", "internal_solid_filament_id", "top_surface_filament_id",
                                      "bottom_surface_filament_id", "outer_wall_filament_id", "inner_wall_filament_id"};

    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.name) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            if (row.legacy_extruder != no_legacy_extruder)
                config.option<ConfigOptionInt>("extruder", true)->value = row.legacy_extruder;
            for (size_t i = 0; i < 6; ++i)
                config.set(role_keys[i], row.roles[i]);

            if (split_step)
                config.normalize_fdm_1();
            else
                config.normalize_fdm(0);

            CHECK_FALSE(config.has("extruder"));
            for (size_t i = 0; i < 6; ++i) {
                INFO(role_keys[i]);
                CHECK(config.opt_int(role_keys[i]) == row.expected[i]);
            }
        }
    }
}

TEST_CASE("get_parameter_size scales per-extruder options by their variant counts", "[Config][ConfigVariants]")
{
    // The three variant counts differ (and none is twice another) so each option group is told apart.
    DynamicPrintConfig config;
    config.set_key_value("printer_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow"}));
    config.set_key_value("filament_extruder_variant",
                         new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"}));
    config.set_key_value("print_extruder_variant",
                         new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard", "Bowden High Flow", "Bowden Other"}));

    CHECK(config.get_parameter_size("nozzle_volume", 9) == 2);                // one value per printer variant
    CHECK(config.get_parameter_size("machine_max_acceleration_x", 9) == 4);   // two values (limit pair) per printer variant
    CHECK(config.get_parameter_size("machine_max_speed_x", 9) == 4);
    CHECK(config.get_parameter_size("filament_flow_ratio", 9) == 3);
    CHECK(config.get_parameter_size("outer_wall_speed", 9) == 5);
    CHECK(config.get_parameter_size("unknown_option", 9) == 9);               // everything else follows the extruder count

    // Without the variant lists every variant group has a single entry.
    DynamicPrintConfig bare;
    CHECK(bare.get_parameter_size("nozzle_volume", 9) == 1);
    CHECK(bare.get_parameter_size("machine_max_acceleration_x", 9) == 2);
    CHECK(bare.get_parameter_size("filament_flow_ratio", 9) == 1);
    CHECK(bare.get_parameter_size("outer_wall_speed", 9) == 1);
    CHECK(bare.get_parameter_size("unknown_option", 9) == 9);
}

TEST_CASE("set_num_filaments grows filament vectors with their first value and shrinks them", "[Config][ConfigVariants]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_key_value("filament_colour", new ConfigOptionStrings({"#112233", "#445566"}));
    config.set_key_value("filament_diameter", new ConfigOptionFloats({1.70, 1.80}));

    const auto *colours   = config.option<ConfigOptionStrings>("filament_colour");
    const auto *diameters = config.option<ConfigOptionFloats>("filament_diameter");

    SECTION("growing")
    {
        config.set_num_filaments(3);
        REQUIRE(colours->values.size() == 3);
        REQUIRE(diameters->values.size() == 3);
        // ConfigOptionVector::resize extends a non-empty vector with its first value.
        CHECK(colours->values[2] == "#112233");
        CHECK_THAT(diameters->values[2], Catch::Matchers::WithinAbs(1.70, 1e-12));
    }

    SECTION("shrinking")
    {
        config.set_num_filaments(1);
        CHECK(colours->values.size() == 1);
        CHECK(diameters->values.size() == 1);
    }
}

namespace {

// Three slots: two physical filaments and one mixed slot blending them with a gradient. Component numbers are
// 1-based slot numbers of the physical filaments, which come first.
DynamicPrintConfig valid_mixed_filament_config()
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_key_value("filament_is_mixed", new ConfigOptionBools({false, false, true}));
    config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "", "1,2"}));
    config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "", "0.5,0.5"}));
    config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false, false, true}));
    config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "0.2,0.8"}));
    config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "0,0.2|1,0.8"}));
    return config;
}

void set_strings(DynamicPrintConfig &config, const char *key, std::vector<std::string> values)
{
    config.set_key_value(key, new ConfigOptionStrings(std::move(values)));
}

void set_bools(DynamicPrintConfig &config, const char *key, std::vector<unsigned char> values)
{
    config.set_key_value(key, new ConfigOptionBools(std::move(values)));
}

} // namespace

TEST_CASE("Mixed filament parameters validate against the filament slot cardinality", "[Config][Validation][MixedFilament]")
{
    REQUIRE(valid_mixed_filament_config().validate().empty());

    struct Row {
        const char                                *name;
        std::function<void(DynamicPrintConfig &)> mutate;
        const char                                *key;      // the only key reported; nullptr when accepted
        const char                                *message;
    };
    const Row rows[] = {
        {"components for a config without a mixed slot",
         [](DynamicPrintConfig &c) { c = DynamicPrintConfig::full_print_config(); set_strings(c, "filament_mixed_components", {"1"}); },
         "filament_is_mixed", "must be set"},
        {"ratios for a config without a mixed slot",
         [](DynamicPrintConfig &c) { c = DynamicPrintConfig::full_print_config(); set_strings(c, "filament_mixed_sublayer_ratios", {"0.5"}); },
         "filament_is_mixed", "must be set"},
        {"a gradient flag for a config without a mixed slot",
         [](DynamicPrintConfig &c) { c = DynamicPrintConfig::full_print_config(); set_bools(c, "filament_mixed_gradient", {1}); },
         "filament_is_mixed", "must be set"},
        {"gradient range and curve alone do not require a mixed slot",
         [](DynamicPrintConfig &c) {
             c = DynamicPrintConfig::full_print_config();
             set_strings(c, "filament_mixed_gradient_range", {"0.2,0.8"});
             set_strings(c, "filament_mixed_gradient_curve", {"0,0.2|1,0.8"});
         },
         nullptr, nullptr},
        {"components array shorter than the slot count",
         [](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_components", {"", ""}); },
         // The missing entry also leaves slot 3 without components, reported on the same key.
         "filament_mixed_components", "array size 2 does not match filament slot count 3; slot 3: empty component list"},
        {"ratios array shorter than the slot count",
         [](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_sublayer_ratios", {"", ""}); },
         "filament_mixed_sublayer_ratios", "does not match filament slot count 3"},
        {"gradient array shorter than the slot count",
         [](DynamicPrintConfig &c) { set_bools(c, "filament_mixed_gradient", {0, 1}); },
         "filament_mixed_gradient", "does not match filament slot count 3"},
        {"gradient range array shorter than the slot count",
         [](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_gradient_range", {"", "0.2,0.8"}); },
         "filament_mixed_gradient_range", "does not match filament slot count 3"},
        {"curve array shorter than the slot count",
         [](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_gradient_curve", {"", "0,0.2|1,0.8"}); },
         "filament_mixed_gradient_curve", "does not match filament slot count 3"},
        {"longer arrays are also a mismatch",
         [](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_components", {"", "", "1,2", ""}); },
         "filament_mixed_components", "array size 4 does not match filament slot count 3"},
        {"gradient arrays are not required when no slot has a gradient",
         [](DynamicPrintConfig &c) {
             set_bools(c, "filament_mixed_gradient", {0});
             set_strings(c, "filament_mixed_gradient_range", {});
             set_strings(c, "filament_mixed_gradient_curve", {});
         },
         nullptr, nullptr},
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.name) {
            DynamicPrintConfig config = valid_mixed_filament_config();
            row.mutate(config);
            const auto errors = config.validate();
            if (row.key == nullptr) {
                CHECK(errors.empty());
            } else {
                CHECK(errors.size() == 1);
                CHECK_THAT(error_message(errors, row.key), Catch::Matchers::ContainsSubstring(row.message));
            }
        }
    }
}

TEST_CASE("Mixed filament components, ratios and gradients validate their semantics", "[Config][Validation][MixedFilament]")
{
    struct Row {
        const char                                *name;
        std::function<void(DynamicPrintConfig &)> mutate;
        const char                                *key; // the only key reported; nullptr when accepted
        const char                                *message;
    };
    // Five slots: physical 1, 4 and 5; mixed 2 and 3. Components name slot numbers up to the physical
    // filament count (3), so both mixed slots below reference another mixed slot.
    const auto mixed_over_mixed = [](DynamicPrintConfig &c) {
        set_bools(c, "filament_is_mixed", {0, 1, 1, 0, 0});
        set_strings(c, "filament_mixed_components", {"", "3,1", "1,2", "", ""});
        set_strings(c, "filament_mixed_sublayer_ratios", {"", "1,1", "1,2", "", ""});
        set_bools(c, "filament_mixed_gradient", {0, 0, 0, 0, 0});
        set_strings(c, "filament_mixed_gradient_range", {"", "", "", "", ""});
        set_strings(c, "filament_mixed_gradient_curve", {"", "", "", "", ""});
    };
    const auto components = [](const char *value) {
        return [value](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_components", {"", "", value}); };
    };
    const auto ratios = [](const char *value) {
        return [value](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_sublayer_ratios", {"", "", value}); };
    };
    const auto range = [](const char *value) {
        return [value](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_gradient_range", {"", "", value}); };
    };
    const auto curve = [](const char *value) {
        return [value](DynamicPrintConfig &c) { set_strings(c, "filament_mixed_gradient_curve", {"", "", value}); };
    };
    const Row rows[] = {
        {"two physical components are accepted", components("2,1"), nullptr, nullptr},
        {"a component past the last physical filament", components("1,4"), "filament_mixed_components", "component 4 out of range"},
        {"component zero", components("0,2"), "filament_mixed_components", "must be >= 1"},
        {"a non-numeric component", components("a,2"), "filament_mixed_components", "invalid component index"},
        {"an empty component entry", components("1,,2"), "filament_mixed_components", "empty component index"},
        {"an empty component list", components(""), "filament_mixed_components", "empty component list"},
        {"a single component", components("1"), "filament_mixed_components", "at least 2 components"},
        {"a duplicated component", components("1,1"), "filament_mixed_components", "duplicate component index 1"},
        {"a mixed slot referencing itself",
         [](DynamicPrintConfig &c) {
             set_bools(c, "filament_is_mixed", {0, 0, 1, 0});
             set_strings(c, "filament_mixed_components", {"", "", "3,1", ""});
             set_strings(c, "filament_mixed_sublayer_ratios", {"", "", "1,1", ""});
             set_bools(c, "filament_mixed_gradient", {0, 0, 0, 0});
             set_strings(c, "filament_mixed_gradient_range", {"", "", "", ""});
             set_strings(c, "filament_mixed_gradient_curve", {"", "", "", ""});
         },
         "filament_mixed_components", "cannot reference itself"},
        {"a mixed slot used as a component", mixed_over_mixed,
         "filament_mixed_components", "references a mixed filament slot"},
        {"too few ratios", ratios("0.4"), "filament_mixed_sublayer_ratios", "expected 2, got 1"},
        {"too many ratios", ratios("1,1,1"), "filament_mixed_sublayer_ratios", "expected 2, got 3"},
        {"a zero ratio", ratios("0.5,0"), "filament_mixed_sublayer_ratios", "ratio must be positive"},
        {"a negative ratio", ratios("-1,2"), "filament_mixed_sublayer_ratios", "ratio must be positive"},
        {"a tiny positive ratio is accepted", ratios("0.001,1"), nullptr, nullptr},
        {"a non-numeric ratio", ratios("x,1"), "filament_mixed_sublayer_ratios", "invalid ratio"},
        {"an empty ratio entry", ratios("1,,1"), "filament_mixed_sublayer_ratios", "empty ratio value"},
        {"an empty ratio string is accepted", ratios(""), nullptr, nullptr},
        {"a gradient over three components",
         [](DynamicPrintConfig &c) {
             set_bools(c, "filament_is_mixed", {0, 0, 0, 1});
             set_strings(c, "filament_mixed_components", {"", "", "", "1,2,3"});
             set_strings(c, "filament_mixed_sublayer_ratios", {"", "", "", "1,1,1"});
             set_bools(c, "filament_mixed_gradient", {0, 0, 0, 1});
             set_strings(c, "filament_mixed_gradient_range", {"", "", "", "0.2,0.8"});
             set_strings(c, "filament_mixed_gradient_curve", {"", "", "", "0,0.2|1,0.8"});
         },
         "filament_mixed_gradient", "exactly 2 components"},
        {"range starting at zero", range("0,0.8"), "filament_mixed_gradient_range", "must be in (0, 1)"},
        {"range ending at one", range("0.2,1"), "filament_mixed_gradient_range", "must be in (0, 1)"},
        {"range just inside the open interval is accepted", range("0.001,0.999"), nullptr, nullptr},
        {"range ending at zero", range("0.5,0"), "filament_mixed_gradient_range", "must be in (0, 1)"},
        {"range starting at one", range("1,0.5"), "filament_mixed_gradient_range", "must be in (0, 1)"},
        {"range with one value", range("0.2"), "filament_mixed_gradient_range", "two comma-separated floats"},
        {"range that is not numeric", range("a,b"), "filament_mixed_gradient_range", "two comma-separated floats"},
        {"an empty range string is accepted", range(""), nullptr, nullptr},
        {"a curve with one control point", curve("0,0.2"), "filament_mixed_gradient_curve", "at least 2 valid control points"},
        {"a curve that is not numeric", curve("a,b|c,d"), "filament_mixed_gradient_curve", "at least 2 valid control points"},
        {"control points are separated by a bar, not a semicolon", curve("0,0.2;1,0.8"), "filament_mixed_gradient_curve", "at least 2 valid control points"},
        {"a curve with tangent fields is accepted", curve("0,0.2,,|1,0.8,,"), nullptr, nullptr},
        {"an empty curve string is accepted next to a slot with a curve",
         [](DynamicPrintConfig &c) {
             // Slot 4 keeps a curve, so curves are specified and slot 3's empty curve must be skipped, not parsed.
             set_bools(c, "filament_is_mixed", {0, 0, 1, 1});
             set_strings(c, "filament_mixed_components", {"", "", "1,2", "1,2"});
             set_strings(c, "filament_mixed_sublayer_ratios", {"", "", "0.5,0.5", "1,1"});
             set_bools(c, "filament_mixed_gradient", {0, 0, 1, 1});
             set_strings(c, "filament_mixed_gradient_range", {"", "", "0.2,0.8", "0.3,0.7"});
             set_strings(c, "filament_mixed_gradient_curve", {"", "", "", "0,0.2|1,0.8"});
         },
         nullptr, nullptr},
        {"a slot without a gradient is not checked for range or curve",
         [](DynamicPrintConfig &c) {
             // Slot 3 has a valid gradient; slot 4 has none, so its malformed range and curve are ignored.
             set_bools(c, "filament_is_mixed", {0, 0, 1, 1});
             set_strings(c, "filament_mixed_components", {"", "", "1,2", "1,2"});
             set_strings(c, "filament_mixed_sublayer_ratios", {"", "", "0.5,0.5", "1,1"});
             set_bools(c, "filament_mixed_gradient", {0, 0, 1, 0});
             set_strings(c, "filament_mixed_gradient_range", {"", "", "0.2,0.8", "0,5"});
             set_strings(c, "filament_mixed_gradient_curve", {"", "", "0,0.2|1,0.8", "x"});
         },
         nullptr, nullptr},
        {"every bad mixed slot is reported on the same key",
         [](DynamicPrintConfig &c) {
             set_bools(c, "filament_is_mixed", {0, 0, 1, 1});
             set_strings(c, "filament_mixed_components", {"", "", "1", "2,2"});
             set_strings(c, "filament_mixed_sublayer_ratios", {"", "", "", "1,1"});
             set_bools(c, "filament_mixed_gradient", {0, 0, 0, 0});
             set_strings(c, "filament_mixed_gradient_range", {"", "", "", ""});
             set_strings(c, "filament_mixed_gradient_curve", {"", "", "", ""});
         },
         "filament_mixed_components", "slot 3: at least 2 components required (got 1); slot 4: duplicate component index 2"},
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.name) {
            DynamicPrintConfig config = valid_mixed_filament_config();
            row.mutate(config);
            const auto errors = config.validate();
            if (row.key == nullptr) {
                CHECK(errors.empty());
            } else {
                CHECK(errors.size() == 1);
                CHECK_THAT(error_message(errors, row.key), Catch::Matchers::ContainsSubstring(row.message));
            }
        }
    }
}

TEST_CASE("get_real_skirt_dist follows skirt, loop, line width and nozzle fallbacks", "[Config][Skirt]")
{
    struct Row {
        int                 skirt_height;
        int                 skirt_loops;
        const char         *draft_shield;
        double              distance;
        double              initial_width;
        double              line_width;
        std::vector<double> nozzle_diameters;
        double              expected;
    };
    const Row rows[] = {
        {0, 0, "disabled", 1.5, 0.6, 0.4, {0.4}, 0.0},          // no skirt at all
        {1, 0, "disabled", 1.5, 0.6, 0.4, {0.4}, 0.0},          // no loops
        {0, 2, "disabled", 1.5, 0.6, 0.4, {0.4}, 0.0},          // no height
        {1, 2, "disabled", 1.5, 0.6, 0.4, {0.4}, 2.7},          // distance + loops * initial layer width
        {1, 2, "disabled", 1.0, 0.0, 0.5, {0.4}, 2.0},          // falls back to line_width
        {1, 1, "disabled", 0.2, 0.0, 0.0, {0.45, 0.6}, 0.8},    // then to the largest nozzle
        {1, 1, "disabled", 0.1, 0.0, 0.0, {}, 0.5},             // then to 0.4 mm
        {0, 3, "enabled",  0.3, 0.7, 0.4, {0.4}, 2.4},          // a draft shield alone counts the explicit loops
    };
    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.skirt_height << " height, " << row.skirt_loops << " loops, draft " << row.draft_shield
                        << ", distance " << row.distance << ", widths " << row.initial_width << '/' << row.line_width
                        << ", " << row.nozzle_diameters.size() << " nozzles") {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("skirt_height", row.skirt_height);
            config.set("skirt_loops", row.skirt_loops);
            config.set("skirt_distance", row.distance);
            config.set_deserialize_strict("draft_shield", row.draft_shield);
            config.set("initial_layer_line_width", row.initial_width);
            config.set("line_width", row.line_width);
            config.option<ConfigOptionFloats>("nozzle_diameter")->values = row.nozzle_diameters;

            CHECK_THAT(get_real_skirt_dist(config), Catch::Matchers::WithinAbs(row.expected, 1e-5));
        }
    }
}

TEST_CASE("get_real_skirt_dist reserves no clearance for a draft shield without skirt loops", "[Config][Skirt]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set("skirt_height", 0);
    config.set("skirt_loops", 0);
    config.set("skirt_distance", 0.3);
    config.set_deserialize_strict("draft_shield", "enabled");
    config.set("initial_layer_line_width", 0.7);
    config.set("line_width", 0.4);
    config.option<ConfigOptionFloats>("nozzle_diameter")->values = {0.4};

    CHECK_THAT(get_real_skirt_dist(config), Catch::Matchers::WithinAbs(0., 1e-5));
}

TEST_CASE("AMS counts serialize sorted by id, keep empty extruders and parse back", "[Config][ExtruderInventory]")
{
    const std::vector<std::map<int, int>> source = {
        {{2, 5}, {1, 3}},
        {},
        {{4, 1}},
    };
    const auto serialized = save_extruder_ams_count_to_string(source);
    CHECK(serialized == std::vector<std::string>{"1#3|2#5", "", "4#1"});
    CHECK(get_extruder_ams_count(serialized) == source);
    CHECK(get_extruder_ams_count({}).empty());
    CHECK(save_extruder_ams_count_to_string({}).empty());
}

TEST_CASE("Nozzle inventory serializes every physical volume type by name and parses it back", "[Config][ExtruderInventory]")
{
    // Serialization follows the enum order, not the insertion order.
    const std::vector<std::map<NozzleVolumeType, int>> source = {
        {{nvtExtraHighFlow, 6}, {nvtE3DHighFlow, 5}, {nvtTPUHighFlow, 3}, {nvtHighFlow, 1}, {nvtStandard, 2}},
        {},
    };
    const auto serialized = save_extruder_nozzle_stats_to_string(source);
    CHECK(serialized == std::vector<std::string>{
        "Standard#2|High Flow#1|TPU High Flow#3|E3D High Flow#5|Extra High Flow#6", ""});
    CHECK(get_extruder_nozzle_stats(serialized) == source);
}

TEST_CASE("Nozzle inventory parsing skips tokens it cannot interpret and keeps the rest", "[Config][ExtruderInventory]")
{
    const auto parsed = get_extruder_nozzle_stats({"Standard#2|Broken|High Flow#1", "Unknown#9|E3D High Flow#3", ""});
    REQUIRE(parsed.size() == 3);
    // "Broken" has no count.
    CHECK(parsed[0] == std::map<NozzleVolumeType, int>{{nvtStandard, 2}, {nvtHighFlow, 1}});
    // "Unknown" is not a volume type name.
    CHECK(parsed[1] == std::map<NozzleVolumeType, int>{{nvtE3DHighFlow, 3}});
    CHECK(parsed[2].empty());
    CHECK(save_extruder_nozzle_stats_to_string(parsed) == std::vector<std::string>{"Standard#2|High Flow#1", "E3D High Flow#3", ""});
}

namespace {

double bed_area_mm2(const Points &points)
{
    return Polygon(points).area() * SCALING_FACTOR * SCALING_FACTOR;
}

} // namespace

TEST_CASE("get_bed_shape uses the intersection of the extruder areas only when sharing is requested", "[Config][BedShape]")
{
    const Vec2ds printable = {Vec2d(0., 0.), Vec2d(30., 0.), Vec2d(30., 16.), Vec2d(0., 16.)};
    // Two partially overlapping 20x20 extruder areas, (0,0)-(20,20) and (5,5)-(25,25), intersect in
    // (5,5)-(20,20) = 225 mm2, which is neither input (400 mm2 each). The printable area, (0,0)-(30,16) = 480 mm2, differs from both
    // extruder areas so that each call is pinned to the source it should read.
    const Vec2ds extruder_areas[] = {
        {Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.)},
        {Vec2d(5., 5.), Vec2d(25., 5.), Vec2d(25., 25.), Vec2d(5., 25.)},
    };
    const auto check_shared = [](const Points &shape) {
        CHECK_THAT(bed_area_mm2(shape), Catch::Matchers::WithinAbs(225., 1e-6));
        const BoundingBox box(shape);
        CHECK(box.min == Point(scaled(5.), scaled(5.)));
        CHECK(box.max == Point(scaled(20.), scaled(20.)));
    };

    const auto check_printable = [](const Points &shape) {
        CHECK_THAT(bed_area_mm2(shape), Catch::Matchers::WithinAbs(480., 1e-6));
        const BoundingBox box(shape);
        CHECK(box.min == Point(0, 0));
        CHECK(box.max == Point(scaled(30.), scaled(16.)));
    };

    DynamicPrintConfig dynamic;
    dynamic.set_key_value("printable_area", new ConfigOptionPoints(printable));
    dynamic.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups({extruder_areas[0], extruder_areas[1]}));
    check_shared(get_bed_shape(dynamic, true));
    check_printable(get_bed_shape(dynamic, false));
    // The dynamic-config overload shares by default.
    check_shared(get_bed_shape(dynamic));

    FullPrintConfig full;
    full.printable_area.values = printable;
    full.extruder_printable_area.values = {extruder_areas[0], extruder_areas[1]};
    check_shared(get_bed_shape(full, true));
    check_printable(get_bed_shape(full, false));
    // The static-config overload does not share by default.
    check_printable(get_bed_shape(static_cast<const PrintConfig &>(full)));

    SECTION("a single extruder area replaces the printable area when sharing")
    {
        dynamic.set_key_value("extruder_printable_area",
                              new ConfigOptionPointsGroups({Vec2ds{Vec2d(0., 0.), Vec2d(10., 0.), Vec2d(10., 10.), Vec2d(0., 10.)}}));
        CHECK_THAT(bed_area_mm2(get_bed_shape(dynamic, true)), Catch::Matchers::WithinAbs(100., 1e-6));
        check_printable(get_bed_shape(dynamic, false));
    }

    SECTION("without extruder areas the printable area is used")
    {
        dynamic.erase("extruder_printable_area");
        full.extruder_printable_area.values.clear();
        check_printable(get_bed_shape(dynamic, true));
        check_printable(get_bed_shape(full, true));
    }
}

TEST_CASE("get_bed_shape returns a counter-clockwise polygon and handles a missing bed", "[Config][BedShape]")
{
    DynamicPrintConfig config;
    // A clockwise printable area.
    config.set_key_value("printable_area", new ConfigOptionPoints({Vec2d(0., 0.), Vec2d(0., 20.), Vec2d(30., 20.), Vec2d(30., 0.)}));
    const Points shape = get_bed_shape(config, false);
    REQUIRE(shape.size() == 4);
    CHECK(Polygon(shape).is_counter_clockwise());
    CHECK_THAT(bed_area_mm2(shape), Catch::Matchers::WithinAbs(600., 1e-6));

    // Without a printable area the shape is empty, or just the configured center.
    CHECK(get_bed_shape(DynamicPrintConfig{}, false).empty());
    DynamicPrintConfig centered;
    centered.set_key_value("center", new ConfigOptionPoint(Vec2d(12.5, 7.5)));
    const Points center = get_bed_shape(centered, true);
    REQUIRE(center.size() == 1);
    CHECK(center.front() == Point(scaled(12.5), scaled(7.5)));
}

TEST_CASE("Variant vector replacement restores kept slots and takes the rest from the source", "[Config][ConfigVariantRestore]")
{
    ConfigOptionInts destination({10, 20, 30, 40});
    ConfigOptionInts source({100, 200, 300});
    // Replace the two slots at 1..2. Each new slot restores the old destination value at its index, or takes
    // the source value when the index is -1 or past the old vector.
    std::vector<int> restore_index{3, -1, 99};

    destination.set_with_restore_2(&source, restore_index, 1, 2);

    CHECK(destination.values == std::vector<int>{10, 40, 200, 300, 40});
    CHECK(source.values == std::vector<int>{100, 200, 300});
    CHECK(restore_index == std::vector<int>{3, -1, 99});
}

TEST_CASE("Variant vector replacement clamps its range and pads a short source on request", "[Config][ConfigVariantRestore]")
{
    SECTION("the requested removal is clamped at the vector end") {
        ConfigOptionInts destination({1, 2, 3});
        ConfigOptionInts source({9});
        std::vector<int> restore_index{-1};

        destination.set_with_restore_2(&source, restore_index, 2, 8);

        CHECK(destination.values == std::vector<int>{1, 2, 9});
    }

    SECTION("a start at the end of the vector appends") {
        ConfigOptionInts destination({1, 2});
        ConfigOptionInts source({9});
        std::vector<int> restore_index{-1};

        destination.set_with_restore_2(&source, restore_index, 2, 0);

        CHECK(destination.values == std::vector<int>{1, 2, 9});
    }

    SECTION("a zero-length replacement inserts without deleting the following slot") {
        ConfigOptionInts destination({1, 2});
        ConfigOptionInts source({9});
        std::vector<int> restore_index{-1};

        destination.set_with_restore_2(&source, restore_index, 1, 0);

        CHECK(destination.values == std::vector<int>{1, 9, 2});
    }

    SECTION("a short source supplies its first value for unmatched slots when asked") {
        ConfigOptionInts destination({1, 2, 3, 4, 5});
        ConfigOptionInts source({8});
        std::vector<int> restore_index{1, -1, -1};

        destination.set_with_restore_2(&source, restore_index, 1, 2, true);

        CHECK(destination.values == std::vector<int>{1, 2, 8, 8, 4, 5});
    }
}

TEST_CASE("Variant vector replacement reports an invalid start, type or restore map", "[Config][ConfigVariantRestore]")
{
    ConfigOptionInts destination({1, 2});
    ConfigOptionInts integer_source({9});
    ConfigOptionFloats float_source({9.0});
    std::vector<int> one_slot{-1};

    CHECK_THROWS_WITH(destination.set_with_restore_2(&integer_source, one_slot, 3, 0),
                      Catch::Matchers::ContainsSubstring("invalid size found"));
    CHECK_THROWS_WITH(destination.set_with_restore_2(&float_source, one_slot, 0, 0),
                      Catch::Matchers::ContainsSubstring("incompatible type"));

    std::vector<int> wrong_shape{-1, -1};
    CHECK_THROWS_WITH(destination.set_with_restore_2(&integer_source, wrong_shape, 0, 1),
                      Catch::Matchers::ContainsSubstring("invalid restore_index size"));
}

TEST_CASE("Variant vector replacement leaves a short source unchanged when padding", "[Config][ConfigVariantRestore]")
{
    ConfigOptionInts destination({1, 2, 3, 4, 5});
    ConfigOptionInts source({8});
    std::vector<int> restore_index{1, -1, -1};

    destination.set_with_restore_2(&source, restore_index, 1, 2, true);

    CHECK(source.values == std::vector<int>{8});
    CHECK(destination.values == std::vector<int>{1, 2, 8, 8, 4, 5});
    CHECK(restore_index == std::vector<int>{1, -1, -1});
}

TEST_CASE("Variant vector replacement reads const sources without changing their shape", "[Config][ConfigVariantRestore]")
{
    SECTION("a padded boolean source retains its single entry") {
        ConfigOptionBools destination({false, false});
        const ConfigOptionBools source({true});
        std::vector<int> restore_index{-1, -1};
        destination.set_with_restore_2(&source, restore_index, 0, 2, true);
        CHECK(destination.values == std::vector<unsigned char>{true, true});
        CHECK(source.values == std::vector<unsigned char>{true});
    }
    SECTION("a longer source is truncated only for the destination") {
        ConfigOptionStrings destination({"old", "tail"});
        const ConfigOptionStrings source({"first", "second", "third"});
        std::vector<int> restore_index{-1, -1};
        destination.set_with_restore_2(&source, restore_index, 0, 1, true);
        CHECK(destination.values == std::vector<std::string>{"first", "second", "tail"});
        CHECK(source.values == std::vector<std::string>{"first", "second", "third"});
    }
    SECTION("an empty source cannot supply a padding default") {
        ConfigOptionInts destination({1, 2});
        const ConfigOptionInts source;
        std::vector<int> restore_index{-1};
        CHECK_THROWS_WITH(destination.set_with_restore_2(&source, restore_index, 0, 0, true),
                          Catch::Matchers::ContainsSubstring("empty vector"));
        CHECK(source.values.empty());
    }
}


namespace {

const std::set<std::string> variant_mapping_keys{
    "print_extruder_id", "print_extruder_variant", "outer_wall_speed", "small_perimeter_speed", "enable_overhang_speed"};

void set_variant_columns(DynamicPrintConfig &config, std::vector<int> ids, std::vector<std::string> variants)
{
    config.option<ConfigOptionInts>("print_extruder_id", true)->values = std::move(ids);
    config.option<ConfigOptionStrings>("print_extruder_variant", true)->values = std::move(variants);
}

void set_speeds(DynamicPrintConfig &config, std::vector<double> values)
{
    config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = std::move(values);
}

std::vector<double> speeds(const DynamicPrintConfig &config)
{
    const auto *option = config.option<ConfigOptionFloats>("outer_wall_speed");
    REQUIRE(option != nullptr);
    return option->values;
}

void set_percent_speeds(DynamicPrintConfig &config, const std::vector<double> &values)
{
    auto &target = config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed", true)->values;
    target.clear();
    for (const double value : values)
        target.emplace_back(value, true);
}

std::vector<double> percent_speeds(const DynamicPrintConfig &config)
{
    const auto *option = config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed");
    REQUIRE(option != nullptr);
    std::vector<double> values;
    for (const FloatOrPercent &value : option->values) {
        CHECK(value.percent);
        values.push_back(value.value);
    }
    return values;
}

} // namespace

TEST_CASE("Single-to-multi copies the variant columns and caps each variant's value by the multi config", "[Config][ConfigMultiMapping]")
{
    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_variant_columns(multi, {1, 1, 2}, {"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"});
    set_variant_columns(single, {99}, {"old"});
    set_speeds(single, {100.});
    set_percent_speeds(single, {50.});
    single.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {1};
    set_speeds(multi, {80., 160., 240.});
    set_percent_speeds(multi, {40., 60., 30.});
    multi.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 0, 0};

    std::set<std::string> keys = variant_mapping_keys;
    REQUIRE(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "print_extruder_variant") == 0);
    CHECK(single.option<ConfigOptionInts>("print_extruder_id")->values == std::vector<int>({1, 1, 2}));
    CHECK(single.option<ConfigOptionStrings>("print_extruder_variant")->values ==
          std::vector<std::string>({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"}));
    // The single value is spread over the variants and capped by the multi config's value in each column.
    CHECK(speeds(single) == std::vector<double>({80., 100., 100.}));
    CHECK(percent_speeds(single) == std::vector<double>({40., 50., 30.}));
    // Bools keep the single value for every variant; the multi config only supplies the width.
    CHECK(single.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({1, 1, 1}));
}

TEST_CASE("Single-to-multi leaves settings it cannot map untouched", "[Config][ConfigMultiMapping]")
{
    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_variant_columns(multi, {1, 2}, {"A", "B"});
    set_speeds(single, {42.});
    single.option<ConfigOptionInt>("wall_loops", true)->value = 7;
    multi.option<ConfigOptionInt>("wall_loops", true)->value = 3;

    SECTION("a key missing from the multi config, a scalar key and an unknown key")
    {
        std::set<std::string> keys{"outer_wall_speed", "wall_loops", "unknown_mapping_key"};
        REQUIRE(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "print_extruder_variant") == 0);
        CHECK(speeds(single) == std::vector<double>({42.}));
        CHECK(single.option<ConfigOptionInt>("wall_loops")->value == 7);
    }

    SECTION("an unknown key does not stop the known ones")
    {
        set_speeds(multi, {30., 40.});
        std::set<std::string> keys{"unknown_mapping_key", "outer_wall_speed"};
        REQUIRE(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "print_extruder_variant") == 0);
        CHECK(speeds(single) == std::vector<double>({30., 40.}));
    }

    SECTION("a multi config without the variant column is rejected")
    {
        std::set<std::string> keys{"outer_wall_speed"};
        CHECK(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "missing_variant") == -1);
        CHECK(speeds(single) == std::vector<double>({42.}));
    }
}

TEST_CASE("Multi-to-multi keeps the smallest old value for each new variant", "[Config][ConfigMultiMapping]")
{
    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    // Old rows are matched to the target variants by variant name only: the old print_extruder_id column is never
    // read, and both old A rows (30 and 10) feed the new A row, which keeps their minimum. The same name-only rule,
    // with the same minimum, is used by update_values_from_multi_to_multi_2. New rows are matched by extruder id
    // and variant.
    set_variant_columns(old_config, {1, 1, 2}, {"A", "B", "A"});
    set_variant_columns(new_config, {1, 1, 2, 2}, {"A", "B", "A", "B"});
    set_speeds(old_config, {30., 20., 10.});
    set_speeds(new_config, {100., 200., 300., 400.});
    set_percent_speeds(old_config, {30., 20., 10.});
    set_percent_speeds(new_config, {50., 60., 70., 80.});
    old_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 1, 0};
    new_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {1, 0, 0, 0};
    std::vector<std::string> new_extruder_variants{"A", "B"};

    std::set<std::string> keys = variant_mapping_keys;
    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys, "print_extruder_id", "print_extruder_variant",
                                                         new_extruder_variants) == 0);
    CHECK(old_config.option<ConfigOptionInts>("print_extruder_id")->values == std::vector<int>({1, 1, 2, 2}));
    CHECK(old_config.option<ConfigOptionStrings>("print_extruder_variant")->values ==
          std::vector<std::string>({"A", "B", "A", "B"}));
    // New row 0 (extruder 1, A) takes the smaller of 100 and both old A values (30, 10); row 3 (extruder 2, B)
    // the smaller of 400 and the old B value 20; rows 1 and 2 have no matching extruder and keep the new values.
    CHECK(speeds(old_config) == std::vector<double>({10., 200., 300., 20.}));
    CHECK(percent_speeds(old_config) == std::vector<double>({10., 60., 70., 20.}));
    // An enabled old flag turns the matching new flag on; a disabled one leaves the new flag as it was.
    CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({1, 0, 0, 1}));
}

TEST_CASE("Multi-to-multi takes the new values where no target extruder matches", "[Config][ConfigMultiMapping]")
{
    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    // The old config has no variant X; the new config has (extruder 1, X) and (extruder 2, B).
    set_variant_columns(old_config, {1, 2}, {"A", "B"});
    set_variant_columns(new_config, {1, 2}, {"X", "B"});
    set_speeds(old_config, {22., 11.});
    set_speeds(new_config, {101., 202.});
    old_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 1};
    new_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 0};
    std::set<std::string> keys{"outer_wall_speed", "enable_overhang_speed", "unknown_mapping_key"};

    SECTION("the extruder's variant is not in the old config, so every old row is considered")
    {
        std::vector<std::string> variants{"X"};
        REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys, "print_extruder_id", "print_extruder_variant", variants) == 0);
        // The smallest of all old speeds (22, 11) beats the new 101; any enabled old flag turns the new one on.
        CHECK(speeds(old_config) == std::vector<double>({11., 202.}));
        CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({1, 0}));
    }

    SECTION("no (extruder id, variant) pair exists in the new config")
    {
        std::vector<std::string> variants{"B", "A"};
        REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys, "print_extruder_id", "print_extruder_variant", variants) == 0);
        CHECK(speeds(old_config) == std::vector<double>({101., 202.}));
        CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({0, 0}));
    }

    SECTION("there are no target extruders")
    {
        std::vector<std::string> variants;
        REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys, "print_extruder_id", "print_extruder_variant", variants) == 0);
        CHECK(speeds(old_config) == std::vector<double>({101., 202.}));
        CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({0, 0}));
    }
}

TEST_CASE("Multi-to-multi rejects a config without the identity columns", "[Config][ConfigMultiMapping]")
{
    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_speeds(old_config, {11.});
    set_speeds(new_config, {101.});
    std::vector<std::string> variants{"A"};
    std::set<std::string> keys{"outer_wall_speed"};

    CHECK(old_config.update_values_from_multi_to_multi(new_config, keys, "missing_id", "missing_variant", variants) == -1);
    CHECK(speeds(old_config) == std::vector<double>({11.}));
}

namespace config_dynamic_container_contracts {
using Catch::Matchers::WithinAbs;

namespace {

DynamicConfig dynamic_pair(double left, double right)
{
    DynamicConfig config;
    config.set_key_value("left", new ConfigOptionFloat(left));
    config.set_key_value("right", new ConfigOptionFloat(right));
    return config;
}

} // namespace

TEST_CASE("DynamicConfig equality, diff, equal, and skipped keys are coherent", "[Config][ConfigContracts]")
{
    DynamicConfig left = dynamic_pair(1., 2.);
    DynamicConfig right = dynamic_pair(1., 5.);

    CHECK_FALSE(left.equals(right));
    CHECK(left.equal(right) == t_config_option_keys{"left"});
    CHECK(left.diff(right) == t_config_option_keys{"right"});

    const auto report = left.diff_report(right);
    REQUIRE(report.is_different());
    REQUIRE(report.differences.count("right") == 1);
    const auto &difference = report.differences.at("right");
    CHECK(difference.is_different_value());
    REQUIRE(difference.left_value.has_value());
    REQUIRE(difference.right_value.has_value());
    CHECK(*difference.left_value != *difference.right_value);

    const std::set<std::string> skipped{"right"};
    CHECK(left.equals(right, &skipped));
}

TEST_CASE("DynamicConfig equals, equal and diff ignore keys present on one side only", "[Config][ConfigContracts]")
{
    DynamicConfig left = dynamic_pair(1., 2.);
    DynamicConfig right = dynamic_pair(1., 2.);
    left.set_key_value("left_only", new ConfigOptionInt(1));
    right.set_key_value("right_only", new ConfigOptionInt(2));

    CHECK(left.equals(right));
    CHECK(left.diff(right).empty());
    CHECK(left.equal(right) == t_config_option_keys{"left", "right"});

    right.opt<ConfigOptionFloat>("right")->value = 3.;
    CHECK_FALSE(left.equals(right));
    CHECK(left.diff(right) == t_config_option_keys{"right"});
}

TEST_CASE("DynamicConfig diff report distinguishes missing keys", "[Config][ConfigContracts]")
{
    DynamicConfig left;
    DynamicConfig right;
    left.set_key_value("only_left", new ConfigOptionInt(3));
    right.set_key_value("only_right", new ConfigOptionString("yes"));

    const auto report = left.diff_report(right);
    REQUIRE(report.differences.size() == 2);
    REQUIRE(report.differences.count("only_left") == 1);
    REQUIRE(report.differences.count("only_right") == 1);
    CHECK(report.differences.at("only_left").left_value == "3");
    CHECK_FALSE(report.differences.at("only_left").right_value.has_value());
    CHECK_FALSE(report.differences.at("only_right").left_value.has_value());
    CHECK(report.differences.at("only_right").right_value == "yes");
}

TEST_CASE("DynamicConfig copy constructors deep-copy the options", "[Config][ConfigContracts]")
{
    DynamicConfig original;
    original.set_key_value("count", new ConfigOptionInt(4));

    const ConfigBase &original_base = original;
    DynamicConfig copied_from_base(original_base);
    REQUIRE(copied_from_base.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(copied_from_base.opt<ConfigOptionInt>("count")->value == 4);
    copied_from_base.opt<ConfigOptionInt>("count")->value = 6;
    CHECK(original.opt<ConfigOptionInt>("count")->value == 4);

    DynamicConfig copied(original);
    REQUIRE(copied.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(copied.opt<ConfigOptionInt>("count")->value == 4);
    copied.opt<ConfigOptionInt>("count")->value = 9;
    CHECK(original.opt<ConfigOptionInt>("count")->value == 4);
    CHECK(copied_from_base.opt<ConfigOptionInt>("count")->value == 6);
}

TEST_CASE("DynamicConfig operator== compares the values of its keys", "[Config][ConfigContracts]")
{
    DynamicConfig original;
    original.set_key_value("count", new ConfigOptionInt(4));

    const DynamicConfig identical(original);
    CHECK(original == identical);

    DynamicConfig changed(original);
    changed.opt<ConfigOptionInt>("count")->value = 9;
    CHECK_FALSE(original == changed);
}

TEST_CASE("DynamicConfig += by reference adds missing keys as independent copies", "[Config][ConfigContracts]")
{
    DynamicConfig target;
    target.set_key_value("count", new ConfigOptionInt(9));
    DynamicConfig extra;
    extra.set_key_value("label", new ConfigOptionString("extra"));

    target += extra;
    REQUIRE(target.has("label"));
    CHECK(target.opt_string("label") == "extra");
    // Existing keys are still there.
    REQUIRE(target.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(target.opt<ConfigOptionInt>("count")->value == 9);
    CHECK(extra.opt_string("label") == "extra");

    extra.opt_string("label") = "changed";
    CHECK(target.opt_string("label") == "extra");
}

TEST_CASE("DynamicConfig += from an rvalue replaces existing keys, adds new ones and empties the source", "[Config][ConfigContracts]")
{
    DynamicConfig target;
    target.set_key_value("count", new ConfigOptionInt(9));
    target.set_key_value("kept", new ConfigOptionBool(true));

    DynamicConfig replacement;
    replacement.set_key_value("count", new ConfigOptionInt(17));
    replacement.set_key_value("label", new ConfigOptionString("moved"));
    target += std::move(replacement);

    CHECK(target.size() == 3);
    REQUIRE(target.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(target.opt<ConfigOptionInt>("count")->value == 17);
    CHECK(target.opt_string("label") == "moved");
    CHECK(target.opt<ConfigOptionBool>("kept")->value);
    // The header documents that the source options are cleared.
    CHECK(replacement.empty());
}

TEST_CASE("DynamicConfig move constructor takes the options of the source", "[Config][ConfigContracts]")
{
    DynamicConfig source;
    source.set_key_value("count", new ConfigOptionInt(17));
    source.set_key_value("label", new ConfigOptionString("moved"));

    DynamicConfig moved(std::move(source));
    CHECK(moved.size() == 2);
    REQUIRE(moved.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(moved.opt<ConfigOptionInt>("count")->value == 17);
    CHECK(moved.opt_string("label") == "moved");
    // The header documents that the source options are cleared.
    CHECK(source.empty());
}

TEST_CASE("DynamicConfig swap exchanges all options of both configs", "[Config][ConfigContracts]")
{
    DynamicConfig first;
    first.set_key_value("count", new ConfigOptionInt(17));
    first.set_key_value("label", new ConfigOptionString("moved"));
    DynamicConfig second;
    second.set_key_value("other", new ConfigOptionBool(true));

    first.swap(second);

    CHECK(first.size() == 1);
    CHECK(first.has("other"));
    CHECK_FALSE(first.has("count"));
    CHECK_FALSE(first.has("label"));
    CHECK(second.size() == 2);
    CHECK_FALSE(second.has("other"));
    REQUIRE(second.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(second.opt<ConfigOptionInt>("count")->value == 17);
    CHECK(second.opt_string("label") == "moved");
}

TEST_CASE("DynamicConfig erase removes one key and reports whether it existed", "[Config][ConfigContracts]")
{
    DynamicConfig config;
    config.set_key_value("count", new ConfigOptionInt(1));
    config.set_key_value("label", new ConfigOptionString("kept"));

    CHECK(config.erase("count"));
    CHECK_FALSE(config.has("count"));
    CHECK(config.has("label"));
    CHECK_FALSE(config.erase("count"));
    CHECK(config.size() == 1);
}

TEST_CASE("Adding a DynamicConfig by reference overwrites the values of existing keys", "[Config][ConfigContracts]")
{
    DynamicConfig target;
    target.set_key_value("count", new ConfigOptionInt(4));
    DynamicConfig source;
    source.set_key_value("count", new ConfigOptionInt(12));

    target += source;
    CHECK(target.opt<ConfigOptionInt>("count")->value == 12);
}

TEST_CASE("DynamicConfig lvalue addition copies values with apply and rvalue precedence", "[Config][ConfigContracts]")
{
    DynamicConfig base;
    base.set_key_value("count", new ConfigOptionInt(4));
    base.set_key_value("labels", new ConfigOptionStrings({"old"}));
    base.set_key_value("ratio", new ConfigOptionFloatOrPercent(0.3, false));
    base.set_key_value("kept", new ConfigOptionBool(true));
    DynamicConfig source;
    source.set_key_value("count", new ConfigOptionInt(12));
    source.set_key_value("labels", new ConfigOptionStrings({"first", "second"}));
    source.set_key_value("ratio", new ConfigOptionFloatOrPercent(75., true));

    const DynamicConfig source_before(source);
    DynamicConfig target(base), applied(base), moved(base), move_source(source);
    DynamicConfig &returned = (target += source);
    // All source keys already exist, so apply needs no definition for this dynamic config.
    applied.apply(source);
    moved += std::move(move_source);
    CHECK(&returned == &target);
    CHECK(target == applied);
    CHECK(target == moved);
    REQUIRE(target.opt<ConfigOptionFloatOrPercent>("ratio") != nullptr);
    CHECK_THAT(target.opt<ConfigOptionFloatOrPercent>("ratio")->value, Catch::Matchers::WithinAbs(75., 1e-9));
    CHECK(target.opt<ConfigOptionFloatOrPercent>("ratio")->percent);
    REQUIRE(target.opt<ConfigOptionStrings>("labels") != nullptr);
    CHECK(target.opt<ConfigOptionStrings>("labels")->values == std::vector<std::string>{"first", "second"});
    CHECK(move_source.empty());
    CHECK(source == source_before);
    CHECK(source.opt<ConfigOptionInt>("count")->value == 12);
    CHECK(source.opt<ConfigOptionStrings>("labels")->values == std::vector<std::string>{"first", "second"});
    CHECK(source.opt<ConfigOptionFloatOrPercent>("ratio")->percent);
    source.opt<ConfigOptionStrings>("labels")->values.front() = "changed";
    CHECK(target.opt<ConfigOptionStrings>("labels")->values.front() == "first");

    target += target;
    CHECK(target == applied);
    DynamicConfig empty;
    target += empty;
    CHECK(target == applied);
}

TEST_CASE("DynamicConfig lvalue addition preserves the source option concrete type", "[Config][ConfigContracts]")
{
    DynamicConfig target;
    target.set_key_value("modes", new ConfigOptionEnumsGeneric({1}));
    DynamicConfig source;
    source.set_key_value("modes", new ConfigOptionEnumsGenericNullable({2, 3}));
    // Both options report coEnums, but only the source's concrete type is nullable.
    target += source;
    REQUIRE(target.opt<ConfigOptionEnumsGenericNullable>("modes") != nullptr);
    CHECK(target.opt<ConfigOptionEnumsGenericNullable>("modes")->values == std::vector<int>{2, 3});
    CHECK(source.opt<ConfigOptionEnumsGenericNullable>("modes")->values == std::vector<int>{2, 3});
    CHECK(target.option("modes") != source.option("modes"));
    source.opt<ConfigOptionEnumsGenericNullable>("modes")->values.front() = 9;
    CHECK(target.opt<ConfigOptionEnumsGenericNullable>("modes")->values.front() == 2);
}

TEST_CASE("ConfigBase equality ignores missing options but reports present differences", "[Config][ConfigContracts]")
{
    DynamicConfig left;
    DynamicConfig right;
    left.set_key_value("shared", new ConfigOptionString("same"));
    left.set_key_value("left_only", new ConfigOptionInt(1));
    right.set_key_value("shared", new ConfigOptionString("same"));
    right.set_key_value("right_only", new ConfigOptionInt(2));

    const ConfigBase &left_base = left;
    const ConfigBase &right_base = right;
    CHECK(left_base.equals(right_base));
    CHECK(left_base.equal(right_base) == t_config_option_keys{"shared"});
    CHECK(left_base.diff(right_base).empty());

    right.opt_string("shared") = "changed";
    CHECK_FALSE(left_base.equals(right_base));
    CHECK(left_base.diff(right_base) == t_config_option_keys{"shared"});

    const std::set<std::string> skipped{"shared"};
    CHECK(left_base.equals(right_base, &skipped));
}

TEST_CASE("ConfigBase apply_only copies only the addressed slot of a populated vector", "[Config][ConfigContracts][ConfigApplyOnly]")
{
    DynamicPrintConfig source = DynamicPrintConfig::full_print_config();
    auto *source_plugins = source.option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(source_plugins != nullptr);
    source_plugins->values = {"alpha", "beta"};

    DynamicPrintConfig populated = DynamicPrintConfig::full_print_config();
    auto *populated_plugins = populated.option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(populated_plugins != nullptr);
    populated_plugins->values = {"left", "right"};
    populated.apply_only(source, {"slicing_pipeline_plugin#1"});
    CHECK(populated_plugins->values == std::vector<std::string>{"left", "beta"});
}

TEST_CASE("ConfigBase apply_only creates a missing vector and sets the addressed slot", "[Config][ConfigContracts][ConfigApplyOnly]")
{
    DynamicPrintConfig source = DynamicPrintConfig::full_print_config();
    auto *source_plugins = source.option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(source_plugins != nullptr);
    source_plugins->values = {"alpha", "beta"};

    // A DynamicPrintConfig made from a selected default set has no vector object yet.
    std::unique_ptr<DynamicPrintConfig> sparse(DynamicPrintConfig::new_from_defaults_keys({"layer_height"}));
    REQUIRE(sparse != nullptr);
    REQUIRE_FALSE(sparse->has("slicing_pipeline_plugin"));
    sparse->apply_only(source, {"slicing_pipeline_plugin#1"});
    const auto *materialized_plugins = sparse->option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(materialized_plugins != nullptr);
    REQUIRE(materialized_plugins->values.size() == 2);
    CHECK(materialized_plugins->values[1] == "beta");
}

TEST_CASE("DynamicConfig indexed accessors preserve regular and nullable option semantics", "[Config][ConfigContracts][ConfigAccessors]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();

    auto *regular_floats = config.option<ConfigOptionFloats>("filament_change_length_nc");
    REQUIRE(regular_floats != nullptr);
    regular_floats->values = {6., 7.};
    double &regular_value = config.opt_float("filament_change_length_nc", 1);
    regular_value = 7.5;
    CHECK_THAT(regular_floats->values[0], WithinAbs(6., 1e-12));
    CHECK_THAT(regular_floats->values[1], WithinAbs(7.5, 1e-12));

    auto *nullable_floats = config.option<ConfigOptionFloatsNullable>("filament_retract_length_nc");
    REQUIRE(nullable_floats != nullptr);
    nullable_floats->values = {ConfigOptionFloatsNullable::nil_value(), 2.5};
    double &nullable_value = config.opt_float("filament_retract_length_nc", 1);
    nullable_value = 2.75;
    CHECK_THAT(nullable_floats->values[1], WithinAbs(2.75, 1e-12));
    CHECK(std::isnan(nullable_floats->values[0]));
    CHECK(std::isnan(config.opt_float("filament_retract_length_nc", 0)));

    const DynamicPrintConfig &const_config = config;
    CHECK_THAT(const_config.opt_float("filament_change_length_nc", 0), WithinAbs(6., 1e-12));
    CHECK_THAT(const_config.opt_float("filament_change_length_nc", 1), WithinAbs(7.5, 1e-12));
    CHECK(std::isnan(const_config.opt_float("filament_retract_length_nc", 0)));
    CHECK_THAT(const_config.opt_float("filament_retract_length_nc", 1), WithinAbs(2.75, 1e-12));

    auto *regular_bools = config.option<ConfigOptionBools>("retract_when_changing_layer");
    REQUIRE(regular_bools != nullptr);
    regular_bools->values = {0, 1};
    CHECK_FALSE(const_config.opt_bool("retract_when_changing_layer", 0));
    CHECK(const_config.opt_bool("retract_when_changing_layer", 1));

    auto *nullable_bools = config.option<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer", true);
    REQUIRE(nullable_bools != nullptr);
    nullable_bools->values = {ConfigOptionBoolsNullable::nil_value(), 0, 1};
    // Concrete slots read back as stored; how a nil slot reads is deliberately not pinned.
    CHECK_FALSE(const_config.opt_bool("filament_retract_when_changing_layer", 1));
    CHECK(const_config.opt_bool("filament_retract_when_changing_layer", 2));
}

TEST_CASE("DynamicConfig indexed accessors read and write the addressed slot of each vector type", "[Config][ConfigContracts][ConfigAccessors]")
{
    DynamicConfig config;
    config.set_key_value("ratio_slots", new ConfigOptionFloatsOrPercentsNullable({FloatOrPercent(12., false), FloatOrPercent(25., true)}));
    config.set_key_value("int_slots", new ConfigOptionInts({3, 5}));
    config.set_key_value("nullable_int_slots", new ConfigOptionIntsNullable({ConfigOptionIntsNullable::nil_value(), 11}));
    config.set_key_value("enum_slots", new ConfigOptionEnumsGeneric({4, 9}));
    config.set_key_value("nullable_enum_slots", new ConfigOptionEnumsGenericNullable({ConfigOptionEnumsGenericNullable::nil_value(), 12}));
    auto *nullable_bool_slots = new ConfigOptionBoolsNullable;
    nullable_bool_slots->values = {ConfigOptionBoolsNullable::nil_value(), 0, 1};
    config.set_key_value("nullable_bool_slots", nullable_bool_slots);

    FloatOrPercent &ratio_slot = config.opt_float_or_percent_nullable("ratio_slots", 1);
    ratio_slot.value = 30.;
    ratio_slot.percent = true;
    config.opt_int("int_slots", 1) = 7;
    config.opt_int_nullable("nullable_int_slots", 1) = 13;

    const DynamicConfig &view = config;
    CHECK_THAT(view.opt_float_or_percent_nullable("ratio_slots", 0).value, WithinAbs(12., 1e-12));
    CHECK_FALSE(view.opt_float_or_percent_nullable("ratio_slots", 0).percent);
    CHECK_THAT(view.opt_float_or_percent_nullable("ratio_slots", 1).value, WithinAbs(30., 1e-12));
    CHECK(view.opt_float_or_percent_nullable("ratio_slots", 1).percent);
    CHECK(view.opt_int("int_slots", 0) == 3);
    CHECK(view.opt_int("int_slots", 1) == 7);
    CHECK(view.opt_int_nullable("nullable_int_slots", 1) == 13);
    CHECK(view.opt_int_nullable("nullable_int_slots", 0) == ConfigOptionIntsNullable::nil_value());
    CHECK(view.opt_enum("enum_slots", 0) == 4);
    CHECK(view.opt_enum("enum_slots", 1) == 9);
    CHECK(view.opt_enum_nullable("nullable_enum_slots", 1) == 12);
    CHECK(view.opt_enum_nullable("nullable_enum_slots", 0) == ConfigOptionEnumsGenericNullable::nil_value());
    CHECK_FALSE(view.opt_bool_nullable("nullable_bool_slots", 1));
    CHECK(view.opt_bool_nullable("nullable_bool_slots", 2));
}

} // namespace config_dynamic_container_contracts

namespace config_intsgroups_order_contracts {

TEST_CASE("Grouped integer settings order by the first differing group or value", "[Config][ConfigContracts][ConfigGroupOrder]")
{
    const ConfigOptionIntsGroups value({std::vector<int>{1, 9}});
    const ConfigOptionIntsGroups higher_first({std::vector<int>{2, 0}});
    CHECK(value < higher_first);
    CHECK_FALSE(higher_first < value);

    const ConfigOptionIntsGroups higher_second({std::vector<int>{1, 10}});
    CHECK(value < higher_second);
    CHECK_FALSE(higher_second < value);

    // Only the second group differs.
    const ConfigOptionIntsGroups two_low({std::vector<int>{1, 9}, std::vector<int>{5}});
    const ConfigOptionIntsGroups two_high({std::vector<int>{1, 9}, std::vector<int>{6}});
    CHECK(two_low < two_high);
    CHECK_FALSE(two_high < two_low);
}

TEST_CASE("Grouped integer settings are not less than an equal value", "[Config][ConfigContracts][ConfigGroupOrder]")
{
    const ConfigOptionIntsGroups value({std::vector<int>{1, 9}, std::vector<int>{5}});
    const ConfigOptionIntsGroups identical(value);
    const ConfigOptionIntsGroups empty;
    CHECK_FALSE(value < identical);
    CHECK_FALSE(identical < value);
    CHECK_FALSE(empty < empty);
}

// The order is lexicographic over the groups: a prefix is less than the longer sequence.
TEST_CASE("Grouped integer settings order a prefix before the longer sequence", "[Config][ConfigContracts][ConfigGroupOrder]")
{
    const ConfigOptionIntsGroups value({std::vector<int>{1, 9}});
    const ConfigOptionIntsGroups empty;
    const ConfigOptionIntsGroups longer({std::vector<int>{1, 9}, std::vector<int>{2}});
    CHECK(empty < value);
    CHECK_FALSE(value < empty);
    CHECK(value < longer);
    CHECK_FALSE(longer < value);
    // The first differing group still decides over the length.
    const ConfigOptionIntsGroups higher({std::vector<int>{2}});
    CHECK(longer < higher);
    CHECK_FALSE(higher < longer);
}

} // namespace config_intsgroups_order_contracts

namespace config_deserialization_contracts {
using Catch::Matchers::WithinAbs;

TEST_CASE("ConfigSubstitutionContext empty tracks substitution records, not unknown keys", "[Config][ConfigContracts]")
{
    ConfigSubstitutionContext context(ForwardCompatibilitySubstitutionRule::EnableSilent);
    CHECK(context.empty());
    context.unrecogized_keys.emplace_back("future_option");
    CHECK(context.empty());
    CHECK(context.unrecogized_keys == std::vector<std::string>{"future_option"});

    context.substitutions.push_back(ConfigSubstitution{nullptr, "future_value", ConfigOptionUniquePtr(new ConfigOptionInt(1))});
    CHECK_FALSE(context.empty());
}

TEST_CASE("Config resolver returns present options and throws for missing keys", "[Config][ConfigContracts]")
{
    DynamicConfig config;
    config.set_key_value("known_value", new ConfigOptionInt(17));
    const ConfigBase &resolver = config;

    const ConfigOption *known = resolver.option_throw("known_value");
    REQUIRE(known != nullptr);
    CHECK(known->type() == ConfigOptionInt::static_type());
    CHECK(known == config.option("known_value"));
    CHECK(known->serialize() == "17");
    REQUIRE_THROWS_AS(resolver.option_throw("missing_value"), UnknownOptionException);
}

TEST_CASE("Strict deserialization converts typed string-key items", "[Config][ConfigContracts]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const std::string bool_key = "gcode_comments";
    const std::string int_key = "raft_layers";
    // Both are coFloat options; the items differ in the C++ literal type they are given as.
    const std::string float_literal_key = "max_bridge_length";
    const std::string double_literal_key = "layer_height";

    config.set_deserialize_strict({
        {bool_key, true},
        {int_key, 8},
        {float_literal_key, 1.25f},
        {double_literal_key, 0.5}
    });

    const auto *bool_value = config.option<ConfigOptionBool>(bool_key);
    const auto *int_value = config.option<ConfigOptionInt>(int_key);
    const auto *float_value = config.option<ConfigOptionFloat>(float_literal_key);
    const auto *double_value = config.option<ConfigOptionFloat>(double_literal_key);
    REQUIRE(bool_value != nullptr);
    REQUIRE(int_value != nullptr);
    REQUIRE(float_value != nullptr);
    REQUIRE(double_value != nullptr);
    CHECK(bool_value->value);
    CHECK(int_value->value == 8);
    CHECK_THAT(float_value->value, WithinAbs(1.25, 1e-9));
    CHECK_THAT(double_value->value, WithinAbs(0.5, 1e-9));
}

TEST_CASE("set_deserialize_strict stores absolute and percent line widths as typed values", "[Config][ConfigContracts]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"outer_wall_line_width", "120%"},
        {"inner_wall_line_width", 0.42}
    });

    const auto *outer = config.option<ConfigOptionFloatOrPercent>("outer_wall_line_width");
    REQUIRE(outer != nullptr);
    CHECK(outer->percent);
    CHECK_THAT(outer->value, WithinAbs(120., 1e-9));
    // 120% of a base width that is neither of the stored widths.
    CHECK_THAT(config.get_abs_value("outer_wall_line_width", 0.45), WithinAbs(0.54, 1e-9));

    const auto *inner = config.option<ConfigOptionFloatOrPercent>("inner_wall_line_width");
    REQUIRE(inner != nullptr);
    CHECK_FALSE(inner->percent);
    CHECK_THAT(inner->value, WithinAbs(0.42, 1e-9));
}

TEST_CASE("Boolean substitution helpers distinguish enum-shaped and truthy values", "[Config][ConfigContracts][ConfigDeserialize]")
{
    const std::vector<std::pair<std::string, bool>> enum_cases{
        {"enabled", true}, {" On ", true}, {"off", true},
        {"yes please", false}, {"1future", false}, {"a.b", false},
        {"", false}, {std::string(64, 'a'), true}, {std::string(65, 'a'), false}
    };
    for (const auto &[value, expected] : enum_cases) {
        CAPTURE(value);
        CHECK(ConfigHelpers::looks_like_enum_value(value) == expected);
    }
    CHECK(ConfigHelpers::enum_looks_like_true_value(" ENABLED "));
    CHECK(ConfigHelpers::enum_looks_like_true_value("on"));
    CHECK_FALSE(ConfigHelpers::enum_looks_like_true_value("yes"));

    ConfigOptionBoolsNullable nullable;
    CHECK(nullable.deserialize_with_substitutions(
              "nil, ENABLED, off", false, ConfigHelpers::DeserializationSubstitution::DefaultsToFalse)
          == ConfigHelpers::DeserializationResult::Substituted);
    CHECK(nullable.values == std::vector<unsigned char>{ConfigOptionBoolsNullable::nil_value(), 1, 0});
    CHECK(nullable.serialize() == "nil,1,0");

    // An enum-shaped word that is not "on" / "enabled" takes the substitution default.
    ConfigOptionBoolsNullable defaults_to_true;
    CHECK(defaults_to_true.deserialize_with_substitutions(
              "off, 0", false, ConfigHelpers::DeserializationSubstitution::DefaultsToTrue)
          == ConfigHelpers::DeserializationResult::Substituted);
    CHECK(defaults_to_true.values == std::vector<unsigned char>{1, 0});

    // Without a substitution rule the same words are rejected.
    ConfigOptionBoolsNullable strict;
    CHECK(strict.deserialize_with_substitutions(
              "enabled", false, ConfigHelpers::DeserializationSubstitution::Disabled)
          == ConfigHelpers::DeserializationResult::Failed);
}

} // namespace config_deserialization_contracts

namespace config_nil_handling_contracts {

TEST_CASE("DynamicConfig remove_nil_options removes only fully nil vectors", "[Config][ConfigContracts]")
{
    DynamicConfig config;
    config.set_key_value("nil", new ConfigOptionFloatsNullable({ConfigOptionFloatsNullable::nil_value()}));
    config.set_key_value("all_nil", new ConfigOptionIntsNullable({ConfigOptionIntsNullable::nil_value(), ConfigOptionIntsNullable::nil_value()}));
    config.set_key_value("mixed", new ConfigOptionFloatsNullable({ConfigOptionFloatsNullable::nil_value(), 2.}));
    config.set_key_value("value", new ConfigOptionInt(7));

    const size_t removed = config.remove_nil_options();
    CHECK(removed == 2);
    CHECK_FALSE(config.has("nil"));
    CHECK_FALSE(config.has("all_nil"));
    CHECK(config.has("mixed"));
    CHECK(config.has("value"));
    CHECK(config.size() == 2);
}

TEST_CASE("DynamicPrintConfig null_nullables clears nullable values without removing options", "[Config][ConfigContracts]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    auto *speed = config.option<ConfigOptionFloatsOrPercentsNullable>("small_perimeter_speed");
    auto *retract = config.option<ConfigOptionFloatsNullable>("filament_retract_length_nc");
    auto *retract_layer = config.option<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer", true);
    REQUIRE(speed != nullptr);
    REQUIRE(retract != nullptr);
    REQUIRE(retract_layer != nullptr);
    speed->values = {FloatOrPercent(37., false), FloatOrPercent(12., true)};
    retract->values = {1.5, 2.5};
    retract_layer->values = {1, 0};
    config.option<ConfigOptionFloat>("layer_height")->value = 0.3;
    config.option<ConfigOptionBools>("retract_when_changing_layer")->values = {1, 0};

    CHECK_NOTHROW(config.null_nullables());

    for (const char *key : {"small_perimeter_speed", "filament_retract_length_nc", "filament_retract_when_changing_layer"}) {
        CAPTURE(key);
        REQUIRE(config.has(key));
        CHECK(config.option(key)->is_nil());
        CHECK(config.option(key)->serialize() == "nil");
    }
    // Options that cannot be nil keep their values.
    CHECK_THAT(config.option<ConfigOptionFloat>("layer_height")->value, Catch::Matchers::WithinAbs(0.3, 1e-9));
    CHECK(config.option<ConfigOptionBools>("retract_when_changing_layer")->values == std::vector<unsigned char>{1, 0});
}

} // namespace config_nil_handling_contracts

namespace config_environment_contracts {

namespace {

// Restores one named environment variable to its prior state (set to a value, or unset).
// Only the variables it is constructed for are restored, so it is not enough for a test that
// exports a whole print config.
struct EnvironmentRestore {
    std::string name;
    std::string old_value;
    bool had_value;

    explicit EnvironmentRestore(std::string key) : name(std::move(key))
    {
        const char *value = boost::nowide::getenv(name.c_str());
        had_value = value != nullptr;
        if (had_value)
            old_value = value;
    }

    ~EnvironmentRestore()
    {
        if (had_value)
            boost::nowide::setenv(name.c_str(), old_value.c_str(), 1);
        else
            boost::nowide::unsetenv(name.c_str());
    }
};

} // namespace

TEST_CASE("ConfigBase setenv_ exports each option as a SLIC3R_ variable with its serialized value", "[Config][ConfigContracts]")
{
    DynamicConfig config;
    config.set_key_value("layer_height", new ConfigOptionFloat(0.275));
    config.set_key_value("gcode_comments", new ConfigOptionBool(true));
    config.set_key_value("notes", new ConfigOptionString("plain text"));

    const std::vector<std::pair<const char *, const char *>> expected{
        {"SLIC3R_LAYER_HEIGHT", "0.275"},
        {"SLIC3R_GCODE_COMMENTS", "1"},
        {"SLIC3R_NOTES", "plain text"},
    };
    std::vector<std::unique_ptr<EnvironmentRestore>> restores;
    for (const auto &entry : expected) {
        restores.push_back(std::make_unique<EnvironmentRestore>(entry.first));
        REQUIRE(boost::nowide::unsetenv(entry.first) == 0);
    }

    config.setenv_();

    // The names are looked up in upper case. getenv is case-insensitive on Windows, so the
    // capitalisation itself is only enforced where environment names are case-sensitive.
    for (const auto &[name, value] : expected) {
        CAPTURE(name);
        const char *actual = boost::nowide::getenv(name);
        REQUIRE(actual != nullptr);
        CHECK(std::string(actual) == value);
    }
}

} // namespace config_environment_contracts

namespace config_static_definition_contracts {

TEST_CASE("Static print configs expose the options of their own class only", "[Config][ConfigContracts]")
{
    // layer_height is declared by PrintObjectConfig, skirt_distance by PrintConfig.
    const PrintObjectConfig object_config;
    CHECK(object_config.has("layer_height"));
    CHECK_FALSE(object_config.has("skirt_distance"));
    CHECK_FALSE(object_config.has("not_a_print_object_option"));

    const PrintConfig print_config;
    CHECK(print_config.has("skirt_distance"));
    CHECK_FALSE(print_config.has("layer_height"));

    const auto keys = object_config.keys();
    CHECK(std::find(keys.begin(), keys.end(), "layer_height") != keys.end());
    CHECK(std::find(keys.begin(), keys.end(), "skirt_distance") == keys.end());
}

TEST_CASE("Definition metadata of a static option matches its default-constructed value", "[Config][ConfigContracts]")
{
    const PrintObjectConfig object_config;
    const ConfigDef *def = object_config.def();
    REQUIRE(def != nullptr);

    const ConfigOptionDef *layer_height = def->get("layer_height");
    const ConfigOption *layer_height_value = object_config.option("layer_height");
    REQUIRE(layer_height != nullptr);
    REQUIRE(static_cast<bool>(layer_height->default_value));
    REQUIRE(layer_height_value != nullptr);
    CHECK(layer_height->type == coFloat);
    CHECK(layer_height->default_value->serialize() == "0.2");
    CHECK(layer_height_value->serialize() == "0.2");

    const ConfigOptionDef *seam = def->get("seam_position");
    const ConfigOption *seam_value = object_config.option("seam_position");
    REQUIRE(seam != nullptr);
    REQUIRE(static_cast<bool>(seam->default_value));
    REQUIRE(seam_value != nullptr);
    CHECK(seam->type == coEnum);
    CHECK(seam->default_value->serialize() == "aligned");
    CHECK(seam_value->serialize() == "aligned");
}

} // namespace config_static_definition_contracts

namespace config_getter_contracts {

TEST_CASE("ConfigBase get_abs_value resolves registered scalar values and line width inheritance", "[Config][ConfigGetter]")
{
    const bool comments_enabled = GENERATE(false, true);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigBase &base = config;

    auto *layer_height = config.option<ConfigOptionFloat>("layer_height");
    auto *slow_down_layers = config.option<ConfigOptionInt>("slow_down_layers");
    auto *gcode_comments = config.option<ConfigOptionBool>("gcode_comments");
    auto *max_detour = config.option<ConfigOptionFloatOrPercent>("max_travel_detour_distance");
    auto *seam_start = config.option<ConfigOptionFloatOrPercent>("seam_slope_start_height");
    auto *line_width = config.option<ConfigOptionFloatOrPercent>("line_width");
    auto *outer_wall_width = config.option<ConfigOptionFloatOrPercent>("outer_wall_line_width");
    auto *bridge_density = config.option<ConfigOptionPercent>("bridge_density");
    REQUIRE(layer_height != nullptr);
    REQUIRE(slow_down_layers != nullptr);
    REQUIRE(gcode_comments != nullptr);
    REQUIRE(max_detour != nullptr);
    REQUIRE(seam_start != nullptr);
    REQUIRE(line_width != nullptr);
    REQUIRE(outer_wall_width != nullptr);
    REQUIRE(bridge_density != nullptr);

    layer_height->value = 0.28;
    slow_down_layers->value = 3;
    gcode_comments->value = comments_enabled;
    max_detour->value = 2.75;
    max_detour->percent = false;
    seam_start->value = 50.;
    seam_start->percent = true;
    line_width->value = 0.48;
    line_width->percent = false;
    outer_wall_width->value = 0.;
    outer_wall_width->percent = false;
    bridge_density->value = 37.;

    CHECK_THAT(base.get_abs_value("layer_height"), Catch::Matchers::WithinAbs(0.28, 1e-12));
    CHECK_THAT(base.get_abs_value("slow_down_layers"), Catch::Matchers::WithinAbs(3., 1e-12));
    CHECK_THAT(base.get_abs_value("gcode_comments"), Catch::Matchers::WithinAbs(comments_enabled ? 1. : 0., 1e-12));
    CHECK_THAT(base.get_abs_value("max_travel_detour_distance"), Catch::Matchers::WithinAbs(2.75, 1e-12));
    // seam_slope_start_height is defined as a percentage of layer_height.
    CHECK_THAT(base.get_abs_value("seam_slope_start_height"), Catch::Matchers::WithinAbs(0.14, 1e-12));
    // A zero *_line_width value inherits line_width.
    CHECK_THAT(base.get_abs_value("outer_wall_line_width"), Catch::Matchers::WithinAbs(0.48, 1e-12));
    // bridge_density has no ratio_over base; its percentage is returned as a unit ratio.
    CHECK_THAT(base.get_abs_value("bridge_density"), Catch::Matchers::WithinAbs(0.37, 1e-12));
    REQUIRE_THROWS_AS(base.get_abs_value("not_a_registered_config_key"), std::runtime_error);
}

TEST_CASE("ConfigBase get_abs_value_at reads the requested slot of a float vector", "[Config][ConfigGetter]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    auto *nozzle_diameter = config.option<ConfigOptionFloats>("nozzle_diameter");
    REQUIRE(nozzle_diameter != nullptr);
    nozzle_diameter->values = {0.4, 0.6, 0.8};

    CHECK_THAT(config.get_abs_value_at("nozzle_diameter", 0), Catch::Matchers::WithinAbs(0.4, 1e-12));
    CHECK_THAT(config.get_abs_value_at("nozzle_diameter", 1), Catch::Matchers::WithinAbs(0.6, 1e-12));
    CHECK_THAT(config.get_abs_value_at("nozzle_diameter", 2), Catch::Matchers::WithinAbs(0.8, 1e-12));
    // A scalar option is not a valid target for the indexed getter.
    CHECK_THROWS_AS(config.get_abs_value_at("layer_height", 0), ConfigurationError);
}

TEST_CASE("ConfigBase get_abs_value_at resolves nullable travel speed slots against the matching base slot", "[Config][ConfigGetter]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    auto *travel_speed = config.option<ConfigOptionFloatsNullable>("travel_speed");
    auto *initial_layer_travel = config.option<ConfigOptionFloatsOrPercentsNullable>("initial_layer_travel_speed");
    REQUIRE(travel_speed != nullptr);
    REQUIRE(initial_layer_travel != nullptr);

    travel_speed->values = {40., 60., 80.};
    initial_layer_travel->values = {
        FloatOrPercent(50., true),
        FloatOrPercent(75., true),
        FloatOrPercent(12., false)
    };

    CHECK_THAT(config.get_abs_value_at("travel_speed", 1), Catch::Matchers::WithinAbs(60., 1e-12));
    CHECK_THAT(config.get_abs_value_at("initial_layer_travel_speed", 0), Catch::Matchers::WithinAbs(20., 1e-12));
    CHECK_THAT(config.get_abs_value_at("initial_layer_travel_speed", 1), Catch::Matchers::WithinAbs(45., 1e-12));
    CHECK_THAT(config.get_abs_value_at("initial_layer_travel_speed", 2), Catch::Matchers::WithinAbs(12., 1e-12));
}

TEST_CASE("ConfigBase get_abs_value resolves a registered coPercent ratio against layer height", "[Config][ConfigGetter][Regression]")
{
    const std::string ratio_key = GENERATE(std::string("ironing_flow"), std::string("support_ironing_flow"));
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    auto *layer_height = config.option<ConfigOptionFloat>("layer_height");
    auto *flow = config.option<ConfigOptionPercent>(ratio_key);
    REQUIRE(layer_height != nullptr);
    REQUIRE(flow != nullptr);

    layer_height->value = 0.2;
    flow->value = 50.;

    // Both registered percentage settings use layer_height as their ratio base.
    CHECK_THAT(config.get_abs_value(ratio_key), Catch::Matchers::WithinAbs(0.1, 1e-12));
}

} // namespace config_getter_contracts

TEST_CASE("set_num_filaments resizes ordinary material values and preserves other axes", "[Config][ConfigVariants]")
{
    DynamicPrintConfig config;
    config.set_key_value("filament_colour", new ConfigOptionStrings({"red", "blue"}));
    config.set_key_value("filament_diameter", new ConfigOptionFloats({1.75, 2.5}));
    config.set_key_value("filament_density", new ConfigOptionFloats({1.25, 1.5}));
    config.set_key_value("filament_cost", new ConfigOptionFloats({12., 24.}));
    config.set_key_value("filament_type", new ConfigOptionStrings({"PLA", "PETG"}));
    config.set_key_value("filament_soluble", new ConfigOptionBools({true, false}));
    config.set_key_value("filament_notes", new ConfigOptionStrings({"first", "second"}));
    config.set_key_value("retraction_length", new ConfigOptionFloats({.6, .9}));
    config.set_key_value("nozzle_diameter", new ConfigOptionFloats({.4, .6}));
    config.set_key_value("filament_retraction_length", new ConfigOptionFloatsNullable({.7, 1.1}));
    config.set_key_value("filament_retract_length_nc", new ConfigOptionFloatsNullable({10., 11.}));
    config.set_key_value("volumetric_speed_coefficients", new ConfigOptionStrings({"a", "b"}));
    config.set_key_value("filament_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Bowden Standard"}));
    config.set_key_value("filament_settings_id", new ConfigOptionStrings({"preset-a", "preset-b"}));
    config.set_key_value("filament_ids", new ConfigOptionStrings({"id-a", "id-b"}));
    config.set_key_value("filament_self_index", new ConfigOptionInts({1, 1}));
    config.set_key_value("filament_map", new ConfigOptionInts({1, 2}));
    config.set_key_value("filament_nozzle_map", new ConfigOptionInts({0, 1}));
    config.set_key_value("default_filament_profile", new ConfigOptionStrings({"default-a", "default-b"}));
    config.set_key_value("filament_dev_ams_drying_temperature", new ConfigOptionFloats({40., 50.}));
    config.set_key_value("compatible_printers", new ConfigOptionStrings({"printer-a", "printer-b"}));
    config.set_key_value("compatible_prints", new ConfigOptionStrings({"print-a", "print-b"}));
    config.set_key_value("inherits", new ConfigOptionString("parent"));
    std::map<std::string, std::string> preserved;
    for (const char *key : {"retraction_length", "nozzle_diameter", "filament_retraction_length", "filament_retract_length_nc",
                            "volumetric_speed_coefficients", "filament_extruder_variant", "filament_settings_id", "filament_ids",
                            "filament_self_index", "filament_map", "filament_nozzle_map", "default_filament_profile",
                            "compatible_printers", "compatible_prints", "filament_dev_ams_drying_temperature", "inherits"})
        preserved.emplace(key, config.opt_serialize(key));
    const auto keys = config.keys();
    const unsigned int count = GENERATE(0u, 1u, 3u);
    CAPTURE(count);
    config.set_num_filaments(count);
    CHECK(config.keys() == keys); // A sparse configuration must not acquire default keys.
    for (const char *key : {"filament_colour", "filament_diameter", "filament_density", "filament_cost",
                            "filament_type", "filament_soluble", "filament_notes"}) {
        INFO(key);
        const auto *option = dynamic_cast<const ConfigOptionVectorBase*>(config.option(key));
        REQUIRE(option != nullptr);
        REQUIRE(option->size() == count);
        const std::string name(key);
        if (name == "filament_diameter" || name == "filament_density" || name == "filament_cost")
            REQUIRE(dynamic_cast<const ConfigOptionFloats*>(option) != nullptr);
        else if (name == "filament_soluble")
            REQUIRE(dynamic_cast<const ConfigOptionBools*>(option) != nullptr);
        else
            REQUIRE(dynamic_cast<const ConfigOptionStrings*>(option) != nullptr);
    }
    for (const auto &entry : preserved) {
        INFO(entry.first);
        CHECK(config.opt_serialize(entry.first) == entry.second);
    }
    if (count != 0) {
        CHECK(config.opt_string("filament_colour", 0u) == "red");
        CHECK_THAT(config.opt_float("filament_diameter", 0), Catch::Matchers::WithinAbs(1.75, 1e-12));
        CHECK_THAT(config.opt_float("filament_density", 0), Catch::Matchers::WithinAbs(1.25, 1e-12));
        CHECK_THAT(config.opt_float("filament_cost", 0), Catch::Matchers::WithinAbs(12., 1e-12));
        CHECK(config.opt_string("filament_type", 0u) == "PLA");
        CHECK(config.opt_bool("filament_soluble", 0));
        CHECK(config.opt_string("filament_notes", 0u) == "first");
    }
    if (count == 3) {
        CHECK(config.opt_string("filament_colour", 1u) == "blue");
        CHECK_THAT(config.opt_float("filament_density", 1), Catch::Matchers::WithinAbs(1.5, 1e-12));
        CHECK_THAT(config.opt_float("filament_cost", 1), Catch::Matchers::WithinAbs(24., 1e-12));
        CHECK(config.opt_string("filament_type", 1u) == "PETG");
        CHECK_FALSE(config.opt_bool("filament_soluble", 1));
        CHECK(config.opt_string("filament_notes", 1u) == "second");
        CHECK(config.opt_string("filament_colour", 2u) == "red");
        CHECK_THAT(config.opt_float("filament_diameter", 2), Catch::Matchers::WithinAbs(1.75, 1e-12));
        CHECK_THAT(config.opt_float("filament_density", 2), Catch::Matchers::WithinAbs(1.25, 1e-12));
        CHECK_THAT(config.opt_float("filament_cost", 2), Catch::Matchers::WithinAbs(12., 1e-12));
        CHECK(config.opt_string("filament_type", 2u) == "PLA");
        CHECK(config.opt_bool("filament_soluble", 2));
        CHECK(config.opt_string("filament_notes", 2u) == "first");
    }
}

TEST_CASE("set_num_filaments uses option defaults only for present empty material vectors", "[Config][ConfigVariants]")
{
    DynamicPrintConfig absent;
    absent.set_num_filaments(3);
    CHECK(absent.keys().empty());
    DynamicPrintConfig config;
    config.set_key_value("filament_density", new ConfigOptionFloats());
    config.set_key_value("filament_type", new ConfigOptionStrings());
    config.set_key_value("filament_colour", new ConfigOptionStrings());
    config.set_key_value("pellet_flow_coefficient", new ConfigOptionFloats());
    const auto keys = config.keys();
    const auto &defaults = FullPrintConfig::defaults();
    for (unsigned int count : {2u, 0u, 1u}) {
        CAPTURE(count);
        config.set_num_filaments(count);
        CHECK(config.keys() == keys);
        for (const char *key : {"filament_density", "filament_type", "filament_colour", "pellet_flow_coefficient"}) {
            INFO(key);
            const auto *option = dynamic_cast<const ConfigOptionVectorBase*>(config.option(key));
            const auto *default_option = dynamic_cast<const ConfigOptionVectorBase*>(defaults.option(key));
            if (std::string(key) == "pellet_flow_coefficient") {
                REQUIRE(default_option == nullptr); // Exercise a dynamic-only field's definition fallback.
                const auto *definition = print_config_def.get(key);
                REQUIRE(definition != nullptr);
                default_option = dynamic_cast<const ConfigOptionVectorBase*>(definition->default_value.get());
            }
            REQUIRE(option != nullptr);
            REQUIRE(default_option != nullptr);
            REQUIRE(default_option->size() > 0);
            REQUIRE(option->size() == count);
            for (unsigned int index = 0; index < count; ++index) {
                if (std::string(key) == "filament_density" || std::string(key) == "pellet_flow_coefficient") {
                    const auto *value = dynamic_cast<const ConfigOptionFloats*>(default_option);
                    REQUIRE(value != nullptr);
                    CHECK_THAT(config.opt_float(key, index), Catch::Matchers::WithinAbs(value->values.front(), 1e-12));
                } else {
                    const auto *value = dynamic_cast<const ConfigOptionStrings*>(default_option);
                    REQUIRE(value != nullptr);
                    CHECK(config.opt_string(key, index) == value->values.front());
                }
            }
        }
    }
}

TEST_CASE("Preset normalization keeps project slots and printer variants on their own axes", "[Config][ConfigVariants]")
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_key_value("filament_colour", new ConfigOptionStrings({"red", "blue"}));
    config.set_key_value("filament_diameter", new ConfigOptionFloats({1.75}));
    config.set_key_value("filament_density", new ConfigOptionFloats({1.25, 1.5}));
    config.set_key_value("retraction_length", new ConfigOptionFloats({.6, .9}));
    config.set_key_value("filament_retract_length_nc", new ConfigOptionFloatsNullable({10., 11.}));
    config.set_key_value("volumetric_speed_coefficients", new ConfigOptionStrings({"a", "b"}));
    config.set_key_value("filament_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Bowden Standard"}));
    config.set_key_value("filament_self_index", new ConfigOptionInts({1, 1}));
    std::map<std::string, std::string> preserved;
    for (const char *key : {"filament_colour", "retraction_length", "filament_retract_length_nc",
                            "volumetric_speed_coefficients", "filament_extruder_variant", "filament_self_index"})
        preserved.emplace(key, config.opt_serialize(key));
    Preset::normalize(config);
    for (const auto &entry : preserved) {
        INFO(entry.first);
        CHECK(config.opt_serialize(entry.first) == entry.second);
    }
    const auto *density = config.opt<ConfigOptionFloats>("filament_density");
    REQUIRE(density != nullptr);
    REQUIRE(density->values.size() == 1); // The existing ordinary pass still uses diameter's width.
    CHECK_THAT(density->values.front(), Catch::Matchers::WithinAbs(1.25, 1e-12));
}

TEST_CASE("Grouped point parsing retains delimiter cardinality and empty-input compatibility", "[Config][ConfigGrouped]")
{
    const auto input = GENERATE(std::string(""), std::string("#"), std::string("##"),
                                std::string("1x2#"), std::string("#1x2#"), std::string("1x2##"));
    ConfigOptionPointsGroups decoded;
    REQUIRE(decoded.deserialize(input));
    const size_t count = input.empty() ? 0 : 1 + std::count(input.begin(), input.end(), '#');
    REQUIRE(decoded.values.size() == count);
    if (!input.empty())
        CHECK(decoded.values.back().empty());
    for (const Vec2ds &group : decoded.values)
        for (const Vec2d &point : group)
            config_option_value_contracts::check_point_components(point, 1., 2.);

    ConfigOptionPointsGroups appended({Vec2ds{Vec2d(7., 8.)}});
    REQUIRE(appended.deserialize("", true));
    REQUIRE(appended.values.size() == 1);
    config_option_value_contracts::check_point_components(appended.values.front().front(), 7., 8.);
    REQUIRE(appended.deserialize("1x2#", true));
    REQUIRE(appended.values.size() == 3);
    CHECK(appended.values.back().empty());
    config_option_value_contracts::check_point_components(appended.values[1].front(), 1., 2.);

    // The existing text encoding has no distinct representation for one empty group.
    const ConfigOptionPointsGroups singleton({Vec2ds{}});
    CHECK(singleton.serialize().empty());
    REQUIRE(decoded.deserialize(singleton.serialize()));
    CHECK(decoded.values.empty());
}

TEST_CASE("Grouped printable areas persist a terminal empty region through JSON and config strings", "[Config][ConfigGrouped]")
{
    struct PrintSchemaConfig : DynamicConfig {
        const ConfigDef *def() const override { return &print_config_def; }
    };
    const Vec2ds bed{Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.)};
    PrintSchemaConfig source;
    source.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups({bed, Vec2ds{}}));
    ScopedTemporaryFile file(".json");
    source.save_to_json(file.string(), "empty-region", "User", "1.0.0.0");
    nlohmann::json json;
    {
        boost::nowide::ifstream stream(file.string());
        REQUIRE(stream.is_open());
        stream >> json;
    }
    REQUIRE(json["extruder_printable_area"].size() == 2);
    CHECK(json["extruder_printable_area"][1] == "");
    PrintSchemaConfig reloaded;
    reloaded.load(file.string(), ForwardCompatibilitySubstitutionRule::Disable);
    const auto *areas = reloaded.opt<ConfigOptionPointsGroups>("extruder_printable_area");
    REQUIRE(areas != nullptr);
    REQUIRE(areas->values.size() == 2);
    CHECK(areas->values[1].empty());
    CHECK(areas->serialize() == source.opt_serialize("extruder_printable_area"));

    // Project export writes opt_serialize strings; exercise the config loader of that encoding.
    boost::property_tree::ptree tree;
    tree.put("extruder_printable_area", source.opt_serialize("extruder_printable_area"));
    PrintSchemaConfig from_string;
    from_string.load(tree, ForwardCompatibilitySubstitutionRule::Disable);
    const auto *loaded = from_string.opt<ConfigOptionPointsGroups>("extruder_printable_area");
    REQUIRE(loaded != nullptr);
    REQUIRE(loaded->values.size() == 2);
    CHECK(loaded->values[1].empty());
    CHECK(loaded->serialize() == areas->serialize());
}

TEST_CASE("Flush matrix extraction preserves legacy blocks and explicit nozzle blocks", "[Config][FlushMatrix]")
{
    const std::size_t nozzle = GENERATE(std::size_t(0), std::size_t(1));
    const std::vector<double> legacy{0., 280., 280., 0.};
    const auto resolved = get_flush_volumes_matrix(legacy, nozzle, 2, 2);
    REQUIRE(resolved.size() == legacy.size());
    for (std::size_t i = 0; i < legacy.size(); ++i)
        CHECK_THAT(resolved[i], Catch::Matchers::WithinAbs(legacy[i], 0.));

    // Callers without known cardinality retain the existing explicit slicing API.
    const auto unqualified = get_flush_volumes_matrix(legacy, nozzle, 2);
    REQUIRE(unqualified.size() == 2);
    for (std::size_t i = 0; i < unqualified.size(); ++i)
        CHECK_THAT(unqualified[i], Catch::Matchers::WithinAbs(legacy[nozzle * 2 + i], 0.));

    const std::vector<double> expanded{0., 100., 200., 0., 0., 300., 400., 0.};
    const auto block = get_flush_volumes_matrix(expanded, nozzle, 2, 2);
    REQUIRE(block.size() == 4);
    for (std::size_t i = 0; i < block.size(); ++i)
        CHECK_THAT(block[i], Catch::Matchers::WithinAbs(expanded[nozzle * 4 + i], 0.));

    const auto single = get_flush_volumes_matrix(legacy);
    const auto known_single = get_flush_volumes_matrix(legacy, 0, 1, 2);
    REQUIRE(single.size() == legacy.size());
    REQUIRE(known_single.size() == legacy.size());
    for (std::size_t i = 0; i < legacy.size(); ++i) {
        CHECK_THAT(single[i], Catch::Matchers::WithinAbs(legacy[i], 0.));
        CHECK_THAT(known_single[i], Catch::Matchers::WithinAbs(legacy[i], 0.));
    }
}

namespace gap_c_config_test_cases {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace testing_branch_support_test_config {
using namespace Slic3r;

namespace {

bool is_percent_option_type(const ConfigOptionType type)
{
    return type == coPercent || type == coPercents;
}

std::string representative_serialization(const ConfigOptionDef &def, const ConfigOption &option)
{
    const std::string serialized = option.serialize();
    if (!serialized.empty())
        return serialized;

    switch (def.type) {
    case coString:
        return "schema-roundtrip";
    case coStrings:
        return "schema-roundtrip;second-value";
    case coPoint:
        return "1,2";
    case coPoints:
        return "1x2,3x4";
    case coPointsGroups:
        return "1x2,3x4#5x6";
    case coIntsGroups:
        return "1,2#3";
    case coBools:
        return "0,1";
    case coFloats:
    case coInts:
    case coPercents:
    case coFloatsOrPercents:
        return is_percent_option_type(def.type) ? "0%" : "0";
    default:
        return serialized;
    }
}

} // namespace

namespace print_config_behavior_contracts {
using namespace Slic3r;

namespace {

bool has_error(const std::map<std::string, std::string> &errors, const char *key)
{
    return errors.find(key) != errors.end();
}

void require_all_false(const ConfigOptionBools *option)
{
    REQUIRE(option != nullptr);
    REQUIRE(option->values.size() == 2);
    CHECK(std::all_of(option->values.begin(), option->values.end(), [](unsigned char value) { return value == 0; }));
}

DynamicPrintConfig complete_config()
{
    DynamicPrintConfig config;
    config.apply(FullPrintConfig::defaults(), false);
    return config;
}

} // namespace




































































} // namespace print_config_behavior_contracts

namespace config_multi_mapping_contracts {
namespace {

void check_speeds(const DynamicPrintConfig &config, const std::vector<double> &expected)
{
    const auto *option = config.option<ConfigOptionFloats>("outer_wall_speed");
    REQUIRE(option != nullptr);
    REQUIRE(option->values.size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
        CHECK_THAT(option->values[i], Catch::Matchers::WithinAbs(expected[i], 1e-9));
}

const std::set<std::string> kMappingKeys{
    "print_extruder_id",
    "print_extruder_variant",
    "outer_wall_speed",
    "small_perimeter_speed",
    "enable_overhang_speed",
};

void set_variant_columns(DynamicPrintConfig &config,
                         std::vector<int> ids,
                         std::vector<std::string> variants)
{
    config.option<ConfigOptionInts>("print_extruder_id", true)->values = std::move(ids);
    config.option<ConfigOptionStrings>("print_extruder_variant", true)->values = std::move(variants);
}

void set_single_arrays(DynamicPrintConfig &config, double outer_speed, bool overhang)
{
    config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {outer_speed};
    config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {overhang};
}

void set_multi_arrays(DynamicPrintConfig &config,
                      std::vector<double> outer_speed,
                      std::vector<FloatOrPercent> small_speed,
                      std::vector<unsigned char> overhang)
{
    config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = std::move(outer_speed);
    config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed", true)->values = std::move(small_speed);
    config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = std::move(overhang);
}

} // namespace































} // namespace config_multi_mapping_contracts

namespace config_residual_contracts {
using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

void check_values(const std::vector<double> &actual, const std::vector<double> &expected)
{
    REQUIRE(actual.size() == expected.size());
    for (size_t i = 0; i < expected.size(); ++i)
        CHECK_THAT(actual[i], WithinAbs(expected[i], 1e-9));
}

struct EnvironmentRestore {
    std::string name;
    std::string old_value;
    bool had_value;

    explicit EnvironmentRestore(std::string key) : name(std::move(key))
    {
        const char *value = std::getenv(name.c_str());
        had_value = value != nullptr;
        if (had_value)
            old_value = value;
    }

    ~EnvironmentRestore()
    {
        if (had_value)
            boost::nowide::setenv(name.c_str(), old_value.c_str(), 1);
        else
            boost::nowide::unsetenv(name.c_str());
    }
};

} // namespace

} // namespace config_residual_contracts

namespace print_config_active_followup_contracts {

namespace {

double polygon_area_mm2(const Points &points)
{
    if (points.size() < 3)
        return 0.;
    double twice_area = 0.;
    for (size_t index = 0; index < points.size(); ++index) {
        const Point &a = points[index];
        const Point &b = points[(index + 1) % points.size()];
        twice_area += unscale_(a.x()) * unscale_(b.y()) - unscale_(b.x()) * unscale_(a.y());
    }
    return std::abs(twice_area) * 0.5;
}

} // namespace

} // namespace print_config_active_followup_contracts

} // namespace testing_branch_support_test_config

TEST_CASE("Config JSON loading honors grouped geometry and declared vector aliases", "[Config]")
{
    using namespace testing_branch_support_test_config;

    const std::string area_json = GENERATE(
        std::string(R"(["0x0,20x0,20x20,0x20","5x5,15x5,15x15,5x15"])"),
        std::string(R"([["0x0,20x0,20x20,0x20"],["5x5,15x5,15x15,5x15"]])"));
    ScopedTemporaryFile tmp(".json");
    {
        boost::nowide::ofstream out(tmp.string());
        REQUIRE(out.is_open());
        out << "{\"extruder_printable_area\":" << area_json
            << R"(,"perimeter_feed_rate":["37","64"]})";
        out.close();
        REQUIRE(out.good());
    }

    // Exercise ConfigBase's schema-driven JSON loader without DynamicPrintConfig's
    // print-specific legacy filtering, while retaining the registered print option types.
    struct PrintSchemaConfig : DynamicConfig {
        const ConfigDef *def() const override { return &print_config_def; }
    };
    PrintSchemaConfig config;
    const ConfigSubstitutions substitutions = config.load(
        tmp.string(), ForwardCompatibilitySubstitutionRule::Disable);
    CHECK(substitutions.empty());

    const ConfigOptionPointsGroups *areas = config.option<ConfigOptionPointsGroups>("extruder_printable_area");
    REQUIRE(areas != nullptr);
    REQUIRE(areas->values.size() == 2);
    const Vec2ds expected_areas[] = {
        { Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.) },
        { Vec2d(5., 5.), Vec2d(15., 5.), Vec2d(15., 15.), Vec2d(5., 15.) },
    };
    for (size_t group = 0; group < areas->values.size(); ++group) {
        REQUIRE(areas->values[group].size() == expected_areas[group].size());
        for (size_t point = 0; point < expected_areas[group].size(); ++point) {
            CHECK_THAT(areas->values[group][point].x(), Catch::Matchers::WithinAbs(expected_areas[group][point].x(), 1e-9));
            CHECK_THAT(areas->values[group][point].y(), Catch::Matchers::WithinAbs(expected_areas[group][point].y(), 1e-9));
        }
    }

    const ConfigOptionFloatsNullable *inner_wall_speeds = config.option<ConfigOptionFloatsNullable>("inner_wall_speed");
    REQUIRE(inner_wall_speeds != nullptr);
    REQUIRE(inner_wall_speeds->values.size() == 2);
    CHECK_THAT(inner_wall_speeds->values[0], Catch::Matchers::WithinAbs(37., 1e-9));
    CHECK_THAT(inner_wall_speeds->values[1], Catch::Matchers::WithinAbs(64., 1e-9));

}

TEST_CASE("Registered option representatives serialize and deserialize strictly", "[Config][Schema][RoundTrip]")
{
    using namespace testing_branch_support_test_config;

    size_t roundtripped = 0;

    for (const auto &[key, def] : print_config_def.options) {
        INFO(key);
        const std::unique_ptr<ConfigOption> source(def.create_default_option());
        REQUIRE(source != nullptr);
        const std::string representative = representative_serialization(def, *source);
        REQUIRE_FALSE(representative.empty());

        const std::unique_ptr<ConfigOption> restored(def.create_default_option());
        REQUIRE(restored != nullptr);
        REQUIRE(restored->deserialize(representative));
        CHECK(restored->serialize() == representative);
        ++roundtripped;
    }

    CHECK(roundtripped == print_config_def.options.size());

}

TEST_CASE("All registered boolean settings accept only the canonical serialized values", "[Config][Schema][Bool]")
{
    using namespace testing_branch_support_test_config;

    size_t bool_options = 0;
    for (const auto &[key, def] : print_config_def.options) {
        if (def.type != coBool && def.type != coBools)
            continue;
        ++bool_options;

        INFO(key);
        const std::unique_ptr<ConfigOption> option(def.create_empty_option());
        REQUIRE(option != nullptr);
        REQUIRE(option->deserialize("0"));
        CHECK(option->serialize() == "0");
        REQUIRE(option->deserialize("1"));
        CHECK(option->serialize() == "1");
        CHECK_FALSE(option->deserialize("2"));

        if (def.type == coBools) {
            REQUIRE(option->deserialize("0,1"));
            CHECK(option->serialize() == "0,1");
            if (def.nullable) {
                REQUIRE(option->deserialize("nil"));
                CHECK(option->serialize() == "nil");
            }
        }
    }
    CHECK(bool_options > 0);

}

TEST_CASE("Legacy SLA vector migration preserves explicit axis options", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config;
    config.set_key_value("relative_correction", new ConfigOptionFloats({1.1, 1.2}));
    config.set_key_value("material_correction", new ConfigOptionFloats({0.9, 0.8}));
    config.set_deserialize_strict({
        {"relative_correction_x", 1.7},
        {"material_correction_z", 1.4},
    });

    handle_legacy_sla(config);

    CHECK_THAT(config.opt_float("relative_correction_x"), Catch::Matchers::WithinAbs(1.7, 1e-9));
    CHECK_THAT(config.opt_float("relative_correction_y"), Catch::Matchers::WithinAbs(1.1, 1e-9));
    CHECK_THAT(config.opt_float("relative_correction_z"), Catch::Matchers::WithinAbs(1.2, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_x"), Catch::Matchers::WithinAbs(0.9, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_y"), Catch::Matchers::WithinAbs(0.9, 1e-9));
    CHECK_THAT(config.opt_float("material_correction_z"), Catch::Matchers::WithinAbs(1.4, 1e-9));

}

TEST_CASE("Firmware retraction validation checks flavor and wipe independently", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    const bool firmware = GENERATE(false, true);
    const bool wipe = GENERATE(false, true);
    const std::string flavor = GENERATE("teacup", "klipper");
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set("use_firmware_retraction", firmware);
    config.set_deserialize_strict("gcode_flavor", flavor);
    config.set_deserialize_strict("wipe", wipe ? "1" : "0");
    const bool incompatible = firmware && (wipe || flavor == "teacup");
    CHECK(has_error(config.validate(true), "use_firmware_retraction") == incompatible);

}

TEST_CASE("PrintConfig validation reports spiral mode's incompatible process settings", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set("spiral_mode", true);
    config.set("wall_loops", 2);
    config.set_deserialize_strict("sparse_infill_density", "15");
    config.set("top_shell_layers", 1);
    config.set("enable_support", true);
    config.set("enforce_support_layers", 1);
    const auto errors = config.validate(true);
    CHECK(has_error(errors, "wall_loops"));
    CHECK(has_error(errors, "sparse_infill_density"));
    CHECK(has_error(errors, "top_shell_layers"));
    CHECK(has_error(errors, "enable_support"));
    CHECK(has_error(errors, "enforce_support_layers"));

    config.set("wall_loops", 1);
    config.set_deserialize_strict("sparse_infill_density", "0");
    config.set("top_shell_layers", 0);
    config.set("enable_support", false);
    config.set("enforce_support_layers", 0);
    CHECK_FALSE(has_error(config.validate(true), "wall_loops"));
    CHECK_FALSE(has_error(config.validate(true), "sparse_infill_density"));
    CHECK_FALSE(has_error(config.validate(true), "top_shell_layers"));
    CHECK_FALSE(has_error(config.validate(true), "enable_support"));
    CHECK_FALSE(has_error(config.validate(true), "enforce_support_layers"));

}

TEST_CASE("PrintConfig validation applies nozzle-relative bridge width limits", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    DynamicPrintConfig too_wide = DynamicPrintConfig::full_print_config();
    too_wide.set_deserialize_strict("nozzle_diameter", "0.4");
    too_wide.set_deserialize_strict("bridge_line_width", "0.41");
    CHECK(has_error(too_wide.validate(), "bridge_line_width"));

    DynamicPrintConfig at_limit = DynamicPrintConfig::full_print_config();
    at_limit.set_deserialize_strict("nozzle_diameter", "0.4");
    at_limit.set_deserialize_strict("bridge_line_width", "0.4");
    CHECK_FALSE(has_error(at_limit.validate(), "bridge_line_width"));

}

TEST_CASE("normalize_fdm migrates a legacy extruder without overwriting explicit roles", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    DynamicPrintConfig config = complete_config();
    config.option<ConfigOptionInt>("extruder", true)->value = 2;
    config.set("outer_wall_filament_id", 3);
    config.set("inner_wall_filament_id", 0);
    config.set("sparse_infill_filament_id", 0);
    config.set("internal_solid_filament_id", 0);
    config.set("top_surface_filament_id", 0);
    config.set("bottom_surface_filament_id", 0);
    config.normalize_fdm();

    CHECK_FALSE(config.has("extruder"));
    CHECK(config.opt_int("sparse_infill_filament_id") == 2);
    CHECK(config.opt_int("outer_wall_filament_id") == 3);
    CHECK(config.opt_int("inner_wall_filament_id") == 2);
    CHECK(config.opt_int("internal_solid_filament_id") == 2);
    CHECK(config.opt_int("top_surface_filament_id") == 2);
    CHECK(config.opt_int("bottom_surface_filament_id") == 2);

}

TEST_CASE("normalize_fdm clamps spiral process values and the resolution floor", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    DynamicPrintConfig config = complete_config();
    config.set("spiral_mode", true);
    config.set("wall_loops", 4);
    config.set("top_shell_layers", 3);
    config.set_deserialize_strict("sparse_infill_density", "20");
    config.set_deserialize_strict("resolution", "0.0001");
    config.set_deserialize_strict("retract_when_changing_layer", "1,1");
    config.option<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer", true)->values = {false, false};
    config.normalize_fdm();

    CHECK(config.opt_int("wall_loops") == 1);
    CHECK(config.opt_int("top_shell_layers") == 0);
    CHECK_THAT(config.opt<ConfigOptionPercent>("sparse_infill_density")->value, Catch::Matchers::WithinAbs(0., 1e-9));
    CHECK_THAT(config.opt_float("resolution"), Catch::Matchers::WithinAbs(0.001, 1e-9));
    require_all_false(config.opt<ConfigOptionBools>("retract_when_changing_layer"));

}

TEST_CASE("normalize_fdm_2 records prime tower changes for one filament and keeps two-filament tower rules", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig one = DynamicPrintConfig::full_print_config();
    one.set("enable_prime_tower", true);
    one.set("independent_support_layer_height", true);
    const auto one_changed = one.normalize_fdm_2(1, 1);
    CHECK_FALSE(one.opt_bool("enable_prime_tower"));
    CHECK(std::find(one_changed.begin(), one_changed.end(), "enable_prime_tower") != one_changed.end());

    DynamicPrintConfig two = DynamicPrintConfig::full_print_config();
    two.set("enable_prime_tower", true);
    two.set("independent_support_layer_height", true);
    const auto two_changed = two.normalize_fdm_2(1, 2);
    CHECK(two.opt_bool("enable_prime_tower"));
    CHECK_FALSE(two.opt_bool("independent_support_layer_height"));
    CHECK(std::find(two_changed.begin(), two_changed.end(), "independent_support_layer_height") != two_changed.end());

}

TEST_CASE("get_parameter_size uses variant cardinality and stride-specific machine dimensions", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config;
    config.set_key_value("printer_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow"}));
    config.set_key_value("filament_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"}));
    config.set_key_value("print_extruder_variant", new ConfigOptionStrings({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard", "Bowden High Flow"}));

    CHECK(config.get_parameter_size("machine_max_speed_x", 9) == 4);
    CHECK(config.get_parameter_size("machine_max_acceleration_x", 9) == 4);
    CHECK(config.get_parameter_size("filament_flow_ratio", 9) == 3);
    CHECK(config.get_parameter_size("outer_wall_speed", 9) == 4);
    CHECK(config.get_parameter_size("unknown_option", 9) == 9);

}

TEST_CASE("AMS count serialization is sorted and preserves empty extruder slots", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    const std::vector<std::map<int, int>> source = {
        {{2, 5}, {1, 3}},
        {},
        {{4, 1}},
    };
    const auto serialized = save_extruder_ams_count_to_string(source);
    CHECK(serialized == std::vector<std::string>{"1#3|2#5", "", "4#1"});
    CHECK(get_extruder_ams_count(serialized) == source);

}

TEST_CASE("Nozzle statistics skip malformed tokens while retaining valid inventory", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    const auto parsed = get_extruder_nozzle_stats({"Standard#2|Broken|High Flow#1", "Unknown#9|E3D High Flow#3"});
    REQUIRE(parsed.size() == 2);
    CHECK(parsed[0].at(nvtStandard) == 2);
    CHECK(parsed[0].at(nvtHighFlow) == 1);
    CHECK(parsed[1].at(nvtE3DHighFlow) == 3);
    CHECK(parsed[1].count(nvtStandard) == 0);
    CHECK(save_extruder_nozzle_stats_to_string(parsed) == std::vector<std::string>{"Standard#2|High Flow#1", "E3D High Flow#3"});

}

TEST_CASE("PrintConfig validates mixed filament metadata cardinality", "[PrintConfigBehavior][Config]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_key_value("filament_is_mixed", new ConfigOptionBools({false, false, true}));
    config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "", "1,2"}));
    config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "", "0.5,0.5"}));
    config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false, false, true}));
    config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "0.2,0.8"}));
    config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "0,0;1,1"}));
    CHECK_FALSE(config.validate().count("filament_mixed_components"));
    CHECK_FALSE(config.validate().count("filament_mixed_sublayer_ratios"));

    config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "", "0.4"}));
    CHECK(config.validate().count("filament_mixed_sublayer_ratios"));

}

TEST_CASE("normalize_fdm_1 backfills filament roles from the legacy extruder only", "[PrintConfigBehavior][Config][NormalizeFdm1]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    SECTION("legacy extruder keeps an explicit outer-wall role")
    {
        DynamicPrintConfig config = complete_config();
        config.option<ConfigOptionInt>("extruder", true)->value = 2;
        config.set("outer_wall_filament_id", 3);
        config.set("inner_wall_filament_id", 0);
        config.set("sparse_infill_filament_id", 0);
        config.set("internal_solid_filament_id", 0);
        config.set("top_surface_filament_id", 0);
        config.set("bottom_surface_filament_id", 0);

        config.normalize_fdm_1();

        CHECK_FALSE(config.has("extruder"));
        CHECK(config.opt_int("outer_wall_filament_id") == 3);
        CHECK(config.opt_int("inner_wall_filament_id") == 2);
        CHECK(config.opt_int("sparse_infill_filament_id") == 2);
        CHECK(config.opt_int("internal_solid_filament_id") == 2);
        CHECK(config.opt_int("top_surface_filament_id") == 2);
        CHECK(config.opt_int("bottom_surface_filament_id") == 2);
    }

    SECTION("a sparse-filament override leaves the solid and surface roles unset")
    {
        DynamicPrintConfig config = complete_config();
        config.set("sparse_infill_filament_id", 4);
        config.set("internal_solid_filament_id", 0);
        config.set("top_surface_filament_id", 0);
        config.set("bottom_surface_filament_id", 0);

        config.normalize_fdm_1();

        CHECK(config.opt_int("sparse_infill_filament_id") == 4);
        CHECK(config.opt_int("internal_solid_filament_id") == 0);
        CHECK(config.opt_int("top_surface_filament_id") == 0);
        CHECK(config.opt_int("bottom_surface_filament_id") == 0);
    }

}

TEST_CASE("normalize_fdm_1 applies spiral safety normalization and is idempotent", "[PrintConfigBehavior][Config][NormalizeFdm1]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    DynamicPrintConfig config = complete_config();
    config.set("spiral_mode", true);
    config.set("alternate_extra_wall", true);
    config.set("wall_loops", 4);
    config.set("top_shell_layers", 3);
    config.set_deserialize_strict("sparse_infill_density", "20");
    config.set_deserialize_strict("resolution", "0.0001");
    config.set_deserialize_strict("retract_when_changing_layer", "1,1");
    config.option<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer", true)->values = {true, true};

    config.normalize_fdm_1();

    CHECK(config.opt_int("wall_loops") == 1);
    CHECK(config.opt_int("top_shell_layers") == 0);
    CHECK_THAT(config.opt<ConfigOptionPercent>("sparse_infill_density")->value, Catch::Matchers::WithinAbs(0., 1e-9));
    CHECK_THAT(config.opt_float("resolution"), Catch::Matchers::WithinAbs(0.001, 1e-9));
    require_all_false(config.opt<ConfigOptionBools>("retract_when_changing_layer"));
    CHECK_FALSE(config.opt_bool("alternate_extra_wall"));
    const auto *nullable_retract = config.opt<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer");
    REQUIRE(nullable_retract != nullptr);
    REQUIRE(nullable_retract->values.size() == 2);
    CHECK(nullable_retract->values[0] == 0);
    CHECK(nullable_retract->values[1] == 0);

    const int normalized_wall_loops = config.opt_int("wall_loops");
    const int normalized_top_shell_layers = config.opt_int("top_shell_layers");
    const double normalized_density = config.opt<ConfigOptionPercent>("sparse_infill_density")->value;
    const double normalized_resolution = config.opt_float("resolution");
    const auto normalized_retract = config.opt<ConfigOptionBools>("retract_when_changing_layer")->values;
    const auto normalized_nullable_retract = nullable_retract->values;
    config.normalize_fdm_1();
    CHECK(config.opt_int("wall_loops") == normalized_wall_loops);
    CHECK(config.opt_int("top_shell_layers") == normalized_top_shell_layers);
    CHECK_THAT(config.opt<ConfigOptionPercent>("sparse_infill_density")->value,
               Catch::Matchers::WithinAbs(normalized_density, 1e-12));
    CHECK_THAT(config.opt_float("resolution"), Catch::Matchers::WithinAbs(normalized_resolution, 1e-12));
    CHECK(config.opt<ConfigOptionBools>("retract_when_changing_layer")->values == normalized_retract);
    CHECK(config.opt<ConfigOptionBoolsNullable>("filament_retract_when_changing_layer")->values == normalized_nullable_retract);
    CHECK_FALSE(config.opt_bool("alternate_extra_wall"));

}

TEST_CASE("normalize_fdm_2 preserves a prime tower for a single mixed filament", "[PrintConfigBehavior][Config][NormalizeFdm2Variance]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set("enable_prime_tower", true);
    config.set("independent_support_layer_height", true);
    config.set("enable_wrapping_detection", false);
    config.set_deserialize_strict("timelapse_type", "0");
    config.set_deserialize_strict("print_sequence", "by layer");
    config.set_key_value("filament_is_mixed", new ConfigOptionBools({true}));

    const t_config_option_keys changed = config.normalize_fdm_2(1, 1);

    CHECK(config.opt_bool("enable_prime_tower"));
    CHECK_FALSE(config.opt_bool("independent_support_layer_height"));
    CHECK(changed == t_config_option_keys{"independent_support_layer_height"});
    CHECK(config.normalize_fdm_2(1, 1).empty());

}

TEST_CASE("PrintConfig validates mixed filament component and gradient semantics", "[PrintConfigBehavior][Config][MixedFilamentValidation]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_behavior_contracts;

    auto valid_mixed = [] {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.set_key_value("filament_is_mixed", new ConfigOptionBools({false, false, true}));
        config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "", "1,2"}));
        config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "", "0.5,0.5"}));
        config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false, false, true}));
        config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "0.2,0.8"}));
        config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "0,0|1,1"}));
        return config;
    };

    SECTION("a two-component gradient is accepted")
    {
        const auto errors = valid_mixed().validate();
        CHECK(errors.empty());
        CHECK_FALSE(has_error(errors, "filament_mixed_gradient"));
        CHECK_FALSE(has_error(errors, "filament_mixed_gradient_range"));
        CHECK_FALSE(has_error(errors, "filament_mixed_gradient_curve"));
    }

    SECTION("parameters without a mixed slot are rejected")
    {
        DynamicPrintConfig config = complete_config();
        config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"1"}));
        CHECK(has_error(config.validate(), "filament_is_mixed"));
    }

    SECTION("a physical component outside the available range is rejected")
    {
        DynamicPrintConfig config = valid_mixed();
        config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "", "1,3"}));
        CHECK(has_error(config.validate(), "filament_mixed_components"));
    }

    SECTION("a mixed slot cannot be used as a physical component")
    {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.set_key_value("filament_is_mixed", new ConfigOptionBools({false, true, true, false, false}));
        config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "3,1", "1,2", "", ""}));
        config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "1,1", "1,2", "", ""}));
        config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false, false, false, false, false}));
        config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "", "", ""}));
        config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "", "", ""}));
        CHECK(has_error(config.validate(), "filament_mixed_components"));
    }

    SECTION("a three-component gradient is rejected")
    {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.set_key_value("filament_is_mixed", new ConfigOptionBools({false, false, false, true}));
        config.set_key_value("filament_mixed_components", new ConfigOptionStrings({"", "", "", "1,2,3"}));
        config.set_key_value("filament_mixed_sublayer_ratios", new ConfigOptionStrings({"", "", "", "1,1,1"}));
        config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false, false, false, true}));
        config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "", "0.2,0.8"}));
        config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "", "0,0|1,1"}));
        CHECK(has_error(config.validate(), "filament_mixed_gradient"));
    }

    SECTION("gradient range must stay inside the open unit interval")
    {
        DynamicPrintConfig config = valid_mixed();
        config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({"", "", "0,0.8"}));
        CHECK(has_error(config.validate(), "filament_mixed_gradient_range"));
    }

    SECTION("gradient curve needs two valid control points")
    {
        DynamicPrintConfig config = valid_mixed();
        config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({"", "", "0,0"}));
        CHECK(has_error(config.validate(), "filament_mixed_gradient_curve"));
    }

}

TEST_CASE("Single-to-multi copies variant identity and limits numeric columns", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_variant_columns(multi, {1, 1, 2}, {"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"});
    set_variant_columns(single, {99}, {"old"});
    set_single_arrays(single, 100., true);
    single.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed", true)->values = {FloatOrPercent(50., true)};
    set_multi_arrays(multi, {80., 160., 240.},
                     {FloatOrPercent(40., false), FloatOrPercent(60., true), FloatOrPercent(30., false)},
                     {0, 1, 0});

    std::set<std::string> keys = kMappingKeys;
    REQUIRE(single.update_values_from_single_to_multi(multi, keys,
                                                       "print_extruder_id", "print_extruder_variant") == 0);
    CHECK(single.option<ConfigOptionInts>("print_extruder_id")->values == std::vector<int>({1, 1, 2}));
    CHECK(single.option<ConfigOptionStrings>("print_extruder_variant")->values ==
          std::vector<std::string>({"Direct Drive Standard", "Direct Drive High Flow", "Bowden Standard"}));
    // The source defaults cap the user's single value independently in each target column.
    check_speeds(single, {80., 100., 100.});
    const auto &small = single.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed")->values;
    REQUIRE(small.size() == 3);
    CHECK_THAT(small[0].value, Catch::Matchers::WithinAbs(40., 1e-9));
    CHECK(small[0].percent == false);
    CHECK_THAT(small[1].value, Catch::Matchers::WithinAbs(50., 1e-9));
    CHECK(small[1].percent == true);
    CHECK_THAT(small[2].value, Catch::Matchers::WithinAbs(30., 1e-9));
    CHECK(small[2].percent == false);
    // Bools retain the user's single value for every new variant; the source bool array only supplies width.
    CHECK(single.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({1, 1, 1}));

}

TEST_CASE("Single-to-multi leaves unselected and source-missing settings untouched", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_variant_columns(multi, {1, 2}, {"A", "B"});
    set_single_arrays(single, 42., false);
    single.option<ConfigOptionInt>("wall_loops", true)->value = 7;
    // Deliberately omit outer_wall_speed from the source. The variant metadata is valid,
    // but a missing source option must not erase the caller's current value.
    std::set<std::string> keys{"outer_wall_speed", "wall_loops"};

    REQUIRE(single.update_values_from_single_to_multi(multi, keys,
                                                       "print_extruder_id", "print_extruder_variant") == 0);
    check_speeds(single, {42.});
    CHECK(single.option<ConfigOptionInt>("wall_loops")->value == 7);

}

TEST_CASE("Single-to-multi rejects a missing variant option without changing values", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_single_arrays(single, 42., true);
    const auto before = single.option<ConfigOptionFloats>("outer_wall_speed", true)->values;
    std::set<std::string> keys{"outer_wall_speed"};

    CHECK(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "missing_variant") == -1);
    check_speeds(single, before);

}

TEST_CASE("Single-to-multi ignores unknown keys while applying known mappings", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig single;
    DynamicPrintConfig multi;
    set_variant_columns(multi, {1, 2}, {"A", "B"});
    set_single_arrays(single, 90., false);
    multi.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {30., 40.};
    std::set<std::string> keys{"unknown_mapping_key", "outer_wall_speed"};

    REQUIRE(single.update_values_from_single_to_multi(multi, keys, "print_extruder_id", "print_extruder_variant") == 0);
    check_speeds(single, {30., 40.});

}

TEST_CASE("Multi-to-multi remaps duplicate variants and preserves numeric minima", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_variant_columns(old_config, {1, 1, 2}, {"A", "B", "A"});
    set_variant_columns(new_config, {1, 1, 2, 2}, {"A", "B", "A", "B"});
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {10., 20., 30.};
    old_config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed", true)->values =
        {FloatOrPercent(1., false), FloatOrPercent(2., false), FloatOrPercent(3., false)};
    old_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 1, 0};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {100., 200., 300., 400.};
    new_config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed", true)->values =
        {FloatOrPercent(50., true), FloatOrPercent(60., true), FloatOrPercent(70., true), FloatOrPercent(80., true)};
    new_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 0, 0, 0};
    std::vector<std::string> new_extruder_variants{"A", "B"};

    std::set<std::string> keys = kMappingKeys;
    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                         "print_extruder_id", "print_extruder_variant",
                                                         new_extruder_variants) == 0);
    CHECK(old_config.option<ConfigOptionInts>("print_extruder_id")->values == std::vector<int>({1, 1, 2, 2}));
    CHECK(old_config.option<ConfigOptionStrings>("print_extruder_variant")->values ==
          std::vector<std::string>({"A", "B", "A", "B"}));
    check_speeds(old_config, {10., 200., 300., 20.});
    const auto &small = old_config.option<ConfigOptionFloatsOrPercents>("small_perimeter_speed")->values;
    REQUIRE(small.size() == 4);
    CHECK_THAT(small[0].value, Catch::Matchers::WithinAbs(1., 1e-9));
    CHECK_THAT(small[1].value, Catch::Matchers::WithinAbs(60., 1e-9));
    CHECK_THAT(small[2].value, Catch::Matchers::WithinAbs(70., 1e-9));
    CHECK_THAT(small[3].value, Catch::Matchers::WithinAbs(2., 1e-9));
    CHECK_FALSE(small[0].percent);
    CHECK(small[1].percent);
    CHECK(small[2].percent);
    CHECK_FALSE(small[3].percent);
    CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({0, 0, 0, 1}));

}

TEST_CASE("Multi-to-multi keeps destination values when no new extruder target matches", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_variant_columns(old_config, {1, 2}, {"A", "B"});
    set_variant_columns(new_config, {1, 2}, {"A", "B"});
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {11., 22.};
    old_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {1, 0};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {101., 202.};
    new_config.option<ConfigOptionBools>("enable_overhang_speed", true)->values = {0, 0};
    std::vector<std::string> new_extruder_variants{"C"};
    std::set<std::string> keys{"outer_wall_speed", "enable_overhang_speed"};

    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                         "print_extruder_id", "print_extruder_variant",
                                                         new_extruder_variants) == 0);
    check_speeds(old_config, {101., 202.});
    CHECK(old_config.option<ConfigOptionBools>("enable_overhang_speed")->values == std::vector<unsigned char>({0, 0}));

}

TEST_CASE("Multi-to-multi skips an unmatched target row but still copies identity arrays", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_variant_columns(old_config, {1, 2}, {"A", "B"});
    set_variant_columns(new_config, {1, 2}, {"A", "B"});
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {11., 22.};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {101., 202.};
    std::vector<std::string> new_extruder_variants{"B", "A"};
    std::set<std::string> keys{"outer_wall_speed"};

    // Neither (id=1, B) nor (id=2, A) exists in the destination row.
    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                         "print_extruder_id", "print_extruder_variant",
                                                         new_extruder_variants) == 0);
    check_speeds(old_config, {101., 202.});

}

TEST_CASE("Multi-to-multi treats unknown keys as no-ops without suppressing known keys", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_variant_columns(old_config, {1}, {"A"});
    set_variant_columns(new_config, {1}, {"A"});
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {111.};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {101.};
    std::vector<std::string> variants{"A"};
    std::set<std::string> keys{"unknown_mapping_key", "outer_wall_speed"};

    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                         "print_extruder_id", "print_extruder_variant", variants) == 0);
    check_speeds(old_config, {101.});

}

TEST_CASE("Multi-to-multi rejects absent identity columns without touching the source", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {11.};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {101.};
    std::vector<std::string> variants{"A"};
    std::set<std::string> keys{"outer_wall_speed"};

    CHECK(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                       "missing_id", "missing_variant", variants) == -1);
    check_speeds(old_config, {11.});

}

TEST_CASE("Multi-to-multi with no target extruders still copies destination arrays", "[Config][ConfigMultiMapping]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::config_multi_mapping_contracts;

    DynamicPrintConfig old_config;
    DynamicPrintConfig new_config;
    set_variant_columns(old_config, {1}, {"A"});
    set_variant_columns(new_config, {1}, {"A"});
    old_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {11.};
    new_config.option<ConfigOptionFloats>("outer_wall_speed", true)->values = {101.};
    std::vector<std::string> variants;
    std::set<std::string> keys{"outer_wall_speed"};

    REQUIRE(old_config.update_values_from_multi_to_multi(new_config, keys,
                                                         "print_extruder_id", "print_extruder_variant", variants) == 0);
    check_speeds(old_config, {101.});

}

TEST_CASE("DynamicConfig copy, move, plus, swap, and erase preserve ownership", "[Config][ConfigContracts]")
{
    using namespace testing_branch_support_test_config;

    DynamicConfig original;
    original.set_key_value("count", new ConfigOptionInt(4));

    const ConfigBase &original_base = original;
    DynamicConfig copied_from_base(original_base);
    REQUIRE(copied_from_base.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(copied_from_base.opt<ConfigOptionInt>("count")->value == 4);
    copied_from_base.opt<ConfigOptionInt>("count")->value = 6;
    CHECK(original.opt<ConfigOptionInt>("count")->value == 4);

    DynamicConfig copied(original);
    copied.opt<ConfigOptionInt>("count")->value = 9;
    CHECK(original.opt<ConfigOptionInt>("count")->value == 4);
    CHECK_FALSE(original == copied);

    // Exercise the final, all-keys-equal return path as well as the early
    // mismatch path above.  A mutation of that final return must be visible
    // to this independent equality contract.
    DynamicConfig identical(original);
    CHECK(original == identical);

    DynamicConfig extra;
    extra.set_key_value("label", new ConfigOptionString("extra"));
    extra.set_key_value("count", new ConfigOptionInt(12));
    copied += extra;
    REQUIRE(copied.has("label"));
    CHECK(copied.opt_string("label") == "extra");
    REQUIRE(copied.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(copied.opt<ConfigOptionInt>("count")->value == 12);
    CHECK(extra.opt<ConfigOptionInt>("count")->value == 12);
    extra.opt<ConfigOptionInt>("count")->value = 13;
    CHECK(copied.opt<ConfigOptionInt>("count")->value == 12);

    DynamicConfig replacement;
    replacement.set_key_value("count", new ConfigOptionInt(17));
    replacement.set_key_value("label", new ConfigOptionString("moved"));
    copied += std::move(replacement);
    CHECK(replacement.empty());
    REQUIRE(copied.opt<ConfigOptionInt>("count") != nullptr);
    CHECK(copied.opt<ConfigOptionInt>("count")->value == 17);
    CHECK(copied.opt_string("label") == "moved");

    DynamicConfig moved(std::move(copied));
    CHECK(copied.empty());
    CHECK(moved.size() == 2);
    DynamicConfig swapped;
    swapped.set_key_value("other", new ConfigOptionBool(true));
    moved.swap(swapped);
    CHECK(moved.has("other"));
    CHECK(swapped.has("count"));
    CHECK(swapped.erase("count"));
    CHECK_FALSE(swapped.erase("count"));

}

TEST_CASE("ConfigBase setenv serializes the selected option using uppercase names", "[Config][ConfigContracts]")
{
    using namespace testing_branch_support_test_config;
    using testing_branch_support_test_config::config_residual_contracts::EnvironmentRestore;

    DynamicConfig config;
    config.set_key_value("layer_height", new ConfigOptionFloat(0.275));
    EnvironmentRestore restore("SLIC3R_LAYER_HEIGHT");
    REQUIRE(boost::nowide::unsetenv("SLIC3R_LAYER_HEIGHT") == 0);

    config.setenv_();
    const char *value = boost::nowide::getenv("SLIC3R_LAYER_HEIGHT");
    REQUIRE(value != nullptr);
    CHECK(std::string(value) == config.option<ConfigOptionFloat>("layer_height")->serialize());

}

TEST_CASE("Static print config exposes only its initialized option set", "[Config][ConfigContracts]")
{
    using namespace testing_branch_support_test_config;

    PrintObjectConfig object_config;
    const auto keys = object_config.keys();
    REQUIRE_FALSE(keys.empty());
    CHECK(object_config.has("layer_height"));
    CHECK_FALSE(object_config.has("not_a_print_object_option"));
    CHECK(object_config.def() != nullptr);
    CHECK(object_config.def()->has("layer_height"));
    CHECK_FALSE(object_config.def()->options.empty());

}

TEST_CASE("Config definitions retain defaults and metadata for a static option", "[Config][ConfigContracts]")
{
    using namespace testing_branch_support_test_config;

    PrintObjectConfig object_config;
    const ConfigOptionDef *definition = object_config.def()->get("layer_height");
    REQUIRE(definition != nullptr);
    REQUIRE(static_cast<bool>(definition->default_value));
    CHECK(definition->type == coFloat);
    CHECK(definition->default_value->serialize() == object_config.option("layer_height")->serialize());
    CHECK(object_config.def()->keys().size() >= object_config.keys().size());

}

TEST_CASE("DynamicPrintConfig set_deserialize updates typed values and absolute ratios", "[Config][ConfigContracts]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"layer_height", 0.24},
        {"outer_wall_line_width", "120%"},
        {"inner_wall_line_width", 0.42}
    });
    CHECK_THAT(config.option<ConfigOptionFloat>("layer_height")->value, WithinAbs(0.24, 1e-9));
    CHECK(config.option<ConfigOptionFloatOrPercent>("outer_wall_line_width")->percent);
    CHECK_THAT(config.get_abs_value("outer_wall_line_width", 0.42), WithinAbs(0.504, 1e-9));

}

TEST_CASE("Grouped integer settings form a strict lexicographic order", "[Config][ConfigContracts][ConfigGroupOrder]")
{
    using namespace testing_branch_support_test_config;

    ConfigOptionIntsGroups value({std::vector<int>{1, 9}});
    REQUIRE_FALSE(value < value);
    const ConfigOptionIntsGroups identical(value);
    CHECK_FALSE(value < identical);
    CHECK_FALSE(identical < value);
    const ConfigOptionIntsGroups empty;
    CHECK_FALSE(empty < empty);
    CHECK(empty < value);
    CHECK_FALSE(value < empty);
    const ConfigOptionIntsGroups longer({std::vector<int>{1, 9}, std::vector<int>{2}});
    CHECK(value < longer);
    CHECK_FALSE(longer < value);
    const ConfigOptionIntsGroups higher({std::vector<int>{2, 0}});
    CHECK(value < higher);
    CHECK_FALSE(higher < value);

}

TEST_CASE("ConfigOption base accessors fail closed and scalar overrides copy values", "[Config][ConfigContracts][ConfigBase]")
{
    using namespace testing_branch_support_test_config;

    ConfigOptionString text("left");
    ConfigOption &base = text;

    REQUIRE_THROWS_AS(base.getInt(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.getFloat(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.getBool(), BadOptionTypeException);
    REQUIRE_THROWS_AS(base.setInt(9), BadOptionTypeException);

    ConfigOptionInt number(3);
    ConfigOption &number_base = number;
    number_base.setInt(-7);
    CHECK(number_base.getInt() == -7);

    ConfigOptionString same("left");
    ConfigOptionString replacement("right");
    std::vector<int> default_index{0};
    CHECK_FALSE(base.overriden_by(&same));
    CHECK(base.overriden_by(&replacement));
    REQUIRE(base.apply_override(&replacement, default_index));
    CHECK(text.value == "right");
    CHECK_FALSE(base.apply_override(&text, default_index));

}

TEST_CASE("ConfigBase apply_only materializes indexed vector slots", "[Config][ConfigContracts][ConfigApplyOnly]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig source = DynamicPrintConfig::full_print_config();
    auto *source_plugins = source.option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(source_plugins != nullptr);
    source_plugins->values = {"alpha", "beta"};

    // The ordinary vector case preserves the untouched slot while copying only #1.
    DynamicPrintConfig populated = DynamicPrintConfig::full_print_config();
    auto *populated_plugins = populated.option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(populated_plugins != nullptr);
    populated_plugins->values = {"left", "right"};
    populated.apply_only(source, {"slicing_pipeline_plugin#1"});
    CHECK(populated_plugins->values == std::vector<std::string>{"left", "beta"});

    // A DynamicPrintConfig made from a selected default set has no vector object yet;
    // the indexed route must create, seed, and then update the requested slot.
    std::unique_ptr<DynamicPrintConfig> sparse(DynamicPrintConfig::new_from_defaults_keys({"layer_height"}));
    REQUIRE(sparse != nullptr);
    REQUIRE_FALSE(sparse->has("slicing_pipeline_plugin"));
    sparse->apply_only(source, {"slicing_pipeline_plugin#1"});
    const auto *materialized_plugins = sparse->option<ConfigOptionStrings>("slicing_pipeline_plugin");
    REQUIRE(materialized_plugins != nullptr);
    REQUIRE(materialized_plugins->values.size() == 2);
    CHECK(materialized_plugins->values == std::vector<std::string>{"alpha", "beta"});

}

TEST_CASE("DynamicConfig indexed accessors address owned vector slots", "[Config][ConfigContracts][ConfigAccessors]")
{
    using namespace testing_branch_support_test_config;

    DynamicConfig config;
    config.set_key_value("ratio_slots", new ConfigOptionFloatsOrPercentsNullable({FloatOrPercent(12., false), FloatOrPercent(25., true)}));
    config.set_key_value("int_slots", new ConfigOptionInts({3, 5}));
    config.set_key_value("nullable_int_slots", new ConfigOptionIntsNullable({ConfigOptionIntsNullable::nil_value(), 11}));
    config.set_key_value("enum_slots", new ConfigOptionEnumsGeneric({4, 9}));
    config.set_key_value("nullable_enum_slots", new ConfigOptionEnumsGenericNullable({ConfigOptionEnumsGenericNullable::nil_value(), 12}));
    auto *nullable_bool_slots = new ConfigOptionBoolsNullable;
    nullable_bool_slots->values = {ConfigOptionBoolsNullable::nil_value(), 0};
    config.set_key_value("nullable_bool_slots", nullable_bool_slots);

    FloatOrPercent &ratio_slot = config.opt_float_or_percent_nullable("ratio_slots", 1);
    ratio_slot.value = 30.;
    ratio_slot.percent = true;
    config.opt_int("int_slots", 1) = 7;
    config.opt_int_nullable("nullable_int_slots", 1) = 13;

    const DynamicConfig &view = config;
    CHECK_THAT(view.opt_float_or_percent_nullable("ratio_slots", 1).value, WithinAbs(30., 1e-12));
    CHECK(view.opt_float_or_percent_nullable("ratio_slots", 1).percent);
    CHECK(view.opt_int("int_slots", 1) == 7);
    CHECK(view.opt_int_nullable("nullable_int_slots", 1) == 13);
    CHECK(view.opt_int_nullable("nullable_int_slots", 0) == ConfigOptionIntsNullable::nil_value());
    CHECK(view.opt_enum("enum_slots", 1) == 9);
    CHECK(view.opt_enum_nullable("nullable_enum_slots", 1) == 12);
    CHECK(view.opt_bool_nullable("nullable_bool_slots", 0));
    CHECK_FALSE(view.opt_bool_nullable("nullable_bool_slots", 1));

}

TEST_CASE("Prime tower normalization preserves wrapping and smooth timelapse exceptions", "[PrintConfigBehavior][Config][NormalizeFdm2Variance]")
{
    using namespace testing_branch_support_test_config;

    auto make_config = [] {
        DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
        config.set("enable_prime_tower", true);
        config.set("independent_support_layer_height", true);
        config.set("enable_wrapping_detection", false);
        config.set_deserialize_strict("filament_is_mixed", "0");
        config.set_deserialize_strict("timelapse_type", "0");
        config.set_deserialize_strict("print_sequence", "by layer");
        return config;
    };

    SECTION("wrapping detection keeps the tower but still disables independent support layers")
    {
        DynamicPrintConfig config = make_config();
        config.set("enable_wrapping_detection", true);
        const t_config_option_keys changed = config.normalize_fdm_2(1, 1);
        REQUIRE(config.opt_bool("enable_prime_tower"));
        REQUIRE_FALSE(config.opt_bool("independent_support_layer_height"));
        CHECK(changed == t_config_option_keys{"independent_support_layer_height"});

        const t_config_option_keys second = config.normalize_fdm_2(1, 1);
        CHECK(second.empty());
        CHECK(config.opt_bool("enable_prime_tower"));
        CHECK_FALSE(config.opt_bool("independent_support_layer_height"));
    }

    SECTION("smooth timelapse keeps the tower but still disables independent support layers")
    {
        DynamicPrintConfig config = make_config();
        config.set_deserialize_strict("timelapse_type", "1");
        const t_config_option_keys changed = config.normalize_fdm_2(1, 1);
        REQUIRE(config.opt_bool("enable_prime_tower"));
        REQUIRE_FALSE(config.opt_bool("independent_support_layer_height"));
        CHECK(changed == t_config_option_keys{"independent_support_layer_height"});

        const t_config_option_keys second = config.normalize_fdm_2(1, 1);
        CHECK(second.empty());
        CHECK(config.opt_bool("enable_prime_tower"));
        CHECK_FALSE(config.opt_bool("independent_support_layer_height"));
    }

    SECTION("multiple by-object objects disable the tower")
    {
        DynamicPrintConfig config = make_config();
        config.set_deserialize_strict("print_sequence", "by object");
        const t_config_option_keys changed = config.normalize_fdm_2(2, 2);
        REQUIRE_FALSE(config.opt_bool("enable_prime_tower"));
        CHECK(config.opt_bool("independent_support_layer_height"));
        CHECK(changed == t_config_option_keys{"enable_prime_tower"});

        const t_config_option_keys second = config.normalize_fdm_2(2, 2);
        CHECK(second.empty());
        CHECK_FALSE(config.opt_bool("enable_prime_tower"));
        CHECK(config.opt_bool("independent_support_layer_height"));
    }

}

TEST_CASE("normalize_fdm applies the used-filament prime-tower policy", "[PrintConfigActive][Config]")
{
    using namespace testing_branch_support_test_config;

    struct Row {
        int used_filaments;
        const char *print_sequence;
        const char *timelapse_type;
        bool prime_tower;
        bool independent_support_layer_height;
    };
    const Row rows[] = {
        {1, "by layer",  "0", false, true},
        {2, "by layer",  "0", true,  false},
        {2, "by object", "0", false, true},
        {1, "by layer",  "1", true,  false},
    };

    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.used_filaments << " filaments, " << row.print_sequence << ", timelapse " << row.timelapse_type) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("enable_prime_tower", true);
            config.set("independent_support_layer_height", true);
            config.set_deserialize_strict({
                {"print_sequence", row.print_sequence},
                {"timelapse_type", row.timelapse_type},
            });

            config.normalize_fdm(row.used_filaments);

            CHECK(config.opt_bool("enable_prime_tower") == row.prime_tower);
            CHECK(config.opt_bool("independent_support_layer_height") == row.independent_support_layer_height);
        }
    }

}

TEST_CASE("get_bed_shape uses the shared extruder intersection for dynamic and full configs", "[PrintConfigActive][Config]")
{
    using namespace testing_branch_support_test_config;
    using namespace testing_branch_support_test_config::print_config_active_followup_contracts;

    const Vec2ds printable = {
        Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.)
    };
    const Vec2ds extruder_areas[] = {
        {Vec2d(0., 0.), Vec2d(20., 0.), Vec2d(20., 20.), Vec2d(0., 20.)},
        {Vec2d(5., 0.), Vec2d(18., 0.), Vec2d(18., 20.), Vec2d(5., 20.)},
    };

    DynamicPrintConfig dynamic;
    dynamic.set_key_value("printable_area", new ConfigOptionPoints(printable));
    dynamic.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups({extruder_areas[0], extruder_areas[1]}));

    const Points dynamic_shared = get_bed_shape(dynamic, true);
    const Points dynamic_full = get_bed_shape(dynamic, false);
    REQUIRE_FALSE(dynamic_shared.empty());
    REQUIRE_FALSE(dynamic_full.empty());
    CHECK_THAT(polygon_area_mm2(dynamic_shared), Catch::Matchers::WithinAbs(260., 1e-6));
    CHECK_THAT(polygon_area_mm2(dynamic_full), Catch::Matchers::WithinAbs(400., 1e-6));

    FullPrintConfig full;
    full.printable_area.values = printable;
    full.extruder_printable_area.values = {extruder_areas[0], extruder_areas[1]};
    const Points full_shared = get_bed_shape(full, true);
    REQUIRE_FALSE(full_shared.empty());
    CHECK_THAT(polygon_area_mm2(full_shared), Catch::Matchers::WithinAbs(260., 1e-6));
    CHECK_THAT(polygon_area_mm2(get_bed_shape(full, false)), Catch::Matchers::WithinAbs(400., 1e-6));

    dynamic.erase("extruder_printable_area");
    full.extruder_printable_area.values.clear();
    CHECK_THAT(polygon_area_mm2(get_bed_shape(dynamic, true)), Catch::Matchers::WithinAbs(400., 1e-6));
    CHECK_THAT(polygon_area_mm2(get_bed_shape(full, true)), Catch::Matchers::WithinAbs(400., 1e-6));
    CHECK(get_bed_shape(DynamicPrintConfig{}, false).empty());

}

TEST_CASE("get_real_skirt_dist follows skirt, draft-shield, width, and nozzle fallbacks", "[PrintConfigActive][Config]")
{
    using namespace testing_branch_support_test_config;

    struct Row {
        int skirt_height;
        int skirt_loops;
        bool draft_shield;
        double distance;
        double initial_width;
        double line_width;
        std::vector<double> nozzle_diameters;
        double expected;
    };
    const Row rows[] = {
        {0, 0, false, 1.5, 0.6, 0.4, {0.4}, 0.0},
        {1, 2, false, 1.5, 0.6, 0.4, {0.4}, 2.7},
        {1, 2, false, 1.0, 0.0, 0.5, {0.4}, 2.0},
        {1, 1, false, 0.2, 0.0, 0.0, {0.45, 0.6}, 0.8},
        {1, 1, false, 0.1, 0.0, 0.0, {}, 0.5},
    };

    for (const Row &row : rows) {
        DYNAMIC_SECTION(row.skirt_height << " height, " << row.skirt_loops << " loops, draft " << row.draft_shield
                        << ", distance " << row.distance << ", widths " << row.initial_width << '/' << row.line_width) {
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set("skirt_height", row.skirt_height);
            config.set("skirt_loops", row.skirt_loops);
            config.set("skirt_distance", row.distance);
            config.set_deserialize_strict("draft_shield", row.draft_shield ? "enabled" : "disabled");
            config.set("initial_layer_line_width", row.initial_width);
            config.set("line_width", row.line_width);
            config.opt<ConfigOptionFloats>("nozzle_diameter")->values = row.nozzle_diameters;

            CHECK_THAT(get_real_skirt_dist(config), Catch::Matchers::WithinAbs(row.expected, 1e-6));
        }
    }

}

TEST_CASE("Variant vector replacement restores mapped slots and imports fallback values",
          "[Config][ConfigVariantRestore]")
{
    using namespace testing_branch_support_test_config;

    ConfigOptionInts destination({10, 20, 30, 40});
    ConfigOptionInts source({100, 200, 300});
    std::vector<int> restore_index{3, -1, 99};

    destination.set_with_restore_2(&source, restore_index, 1, 2);

    CHECK(destination.values == std::vector<int>{10, 40, 200, 300, 40});
    CHECK(source.values == std::vector<int>{100, 200, 300});

}

TEST_CASE("Variant vector replacement handles a short range and missing source values",
          "[Config][ConfigVariantRestore]")
{
    using namespace testing_branch_support_test_config;

    SECTION("the requested removal is clamped at the vector end") {
        ConfigOptionInts destination({1, 2, 3});
        ConfigOptionInts source({9});
        std::vector<int> restore_index{-1};

        destination.set_with_restore_2(&source, restore_index, 2, 8);

        CHECK(destination.values == std::vector<int>{1, 2, 9});
    }

    SECTION("a zero-length replacement inserts without deleting the following slot") {
        ConfigOptionInts destination({1, 2});
        ConfigOptionInts source({9});
        std::vector<int> restore_index{-1};

        destination.set_with_restore_2(&source, restore_index, 1, 0);

        CHECK(destination.values == std::vector<int>{1, 9, 2});
    }

    SECTION("a short source supplies its first value for unmatched variant slots") {
        ConfigOptionInts destination({1, 2, 3, 4, 5});
        ConfigOptionInts source({8});
        std::vector<int> restore_index{1, -1, -1};

        destination.set_with_restore_2(&source, restore_index, 1, 2, true);

        CHECK(destination.values == std::vector<int>{1, 2, 8, 8, 4, 5});
    }

}

TEST_CASE("ConfigBase scalar getters resolve registered values and line width inheritance", "[Config][ConfigGetter]")
{
    using namespace testing_branch_support_test_config;

    const bool comments_enabled = GENERATE(false, true);
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigBase &base = config;

    auto *layer_height = config.option<ConfigOptionFloat>("layer_height");
    auto *slow_down_layers = config.option<ConfigOptionInt>("slow_down_layers");
    auto *gcode_comments = config.option<ConfigOptionBool>("gcode_comments");
    auto *max_detour = config.option<ConfigOptionFloatOrPercent>("max_travel_detour_distance");
    auto *seam_start = config.option<ConfigOptionFloatOrPercent>("seam_slope_start_height");
    auto *line_width = config.option<ConfigOptionFloatOrPercent>("line_width");
    auto *outer_wall_width = config.option<ConfigOptionFloatOrPercent>("outer_wall_line_width");
    auto *bridge_density = config.option<ConfigOptionPercent>("bridge_density");
    REQUIRE(layer_height != nullptr);
    REQUIRE(slow_down_layers != nullptr);
    REQUIRE(gcode_comments != nullptr);
    REQUIRE(max_detour != nullptr);
    REQUIRE(seam_start != nullptr);
    REQUIRE(line_width != nullptr);
    REQUIRE(outer_wall_width != nullptr);
    REQUIRE(bridge_density != nullptr);

    layer_height->value = 0.2;
    slow_down_layers->value = 3;
    gcode_comments->value = comments_enabled;
    max_detour->value = 2.75;
    max_detour->percent = false;
    seam_start->value = 50.;
    seam_start->percent = true;
    line_width->value = 0.48;
    line_width->percent = false;
    outer_wall_width->value = 0.;
    outer_wall_width->percent = false;
    bridge_density->value = 37.;

    CHECK_THAT(base.get_abs_value("layer_height"), Catch::Matchers::WithinAbs(0.2, 1e-12));
    CHECK_THAT(base.get_abs_value("slow_down_layers"), Catch::Matchers::WithinAbs(3., 1e-12));
    CHECK_THAT(base.get_abs_value("gcode_comments"), Catch::Matchers::WithinAbs(comments_enabled ? 1. : 0., 1e-12));
    CHECK_THAT(base.get_abs_value("max_travel_detour_distance"), Catch::Matchers::WithinAbs(2.75, 1e-12));
    // This setting is explicitly defined as a percentage of layer_height.
    CHECK_THAT(base.get_abs_value("seam_slope_start_height"), Catch::Matchers::WithinAbs(0.1, 1e-12));
    // A zero *_line_width value inherits the separately pinned line_width value.
    CHECK_THAT(base.get_abs_value("outer_wall_line_width"), Catch::Matchers::WithinAbs(0.48, 1e-12));
    // bridge_density has no ratio_over base; its percentage is returned as a unit ratio.
    CHECK_THAT(base.get_abs_value("bridge_density"), Catch::Matchers::WithinAbs(0.37, 1e-12));
    REQUIRE_THROWS_AS(base.get_abs_value("not_a_registered_config_key"), std::runtime_error);

}

// Source case "set_num_filaments resizes filament vectors while preserving the prefix"
// was tagged [KnownBaselineDefect][!shouldfail] because the source resized only a
// subset of vectors. Main's set_num_filaments (0f45d7c918) preserves the prefix, so
// the same assertions now hold and the expected-failure tags are dropped.
TEST_CASE("set_num_filaments keeps a full config's colour and diameter prefix when growing and shrinking",
          "[PrintConfigActive][Config]")
{
    using namespace testing_branch_support_test_config;

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    auto *colours = config.opt<ConfigOptionStrings>("filament_colour");
    auto *diameters = config.opt<ConfigOptionFloats>("filament_diameter");
    REQUIRE(colours != nullptr);
    REQUIRE(diameters != nullptr);

    colours->values = {"#112233", "#445566"};
    diameters->values = {1.70, 1.80};
    config.set_num_filaments(3);

    REQUIRE(colours->values.size() == 3);
    REQUIRE(diameters->values.size() == 3);
    CHECK(colours->values[0] == "#112233");
    CHECK(colours->values[1] == "#445566");
    CHECK_THAT(diameters->values[0], Catch::Matchers::WithinAbs(1.70, 1e-12));
    CHECK_THAT(diameters->values[1], Catch::Matchers::WithinAbs(1.80, 1e-12));

    config.set_num_filaments(1);
    REQUIRE(colours->values.size() == 1);
    REQUIRE(diameters->values.size() == 1);
    CHECK(colours->values.front() == "#112233");
    CHECK_THAT(diameters->values.front(), Catch::Matchers::WithinAbs(1.70, 1e-12));

}

} // namespace gap_c_config_test_cases

TEST_CASE("Malformed legacy SLA correction vectors leave axis options unchanged",
          "[PrintConfigBehavior][Config][Regression][SLALegacyCorrectionMalformed]")
{
    const std::array<std::string, 2> correction_keys = {"relative_correction", "material_correction"};
    const std::array<std::string, 2> file_arrays = {"[]", "[\"1.25\"]"};

    for (const std::string &key : correction_keys) {
        INFO("legacy key=" << key);

        DynamicPrintConfig typed_empty;
        typed_empty.set_key_value(key, new ConfigOptionFloats(std::vector<double>{}));
        handle_legacy_sla(typed_empty);
        for (const std::string suffix : {"_x", "_y", "_z"})
            CHECK_FALSE(typed_empty.has(key + suffix));

        for (const std::string &array : file_arrays) {
            INFO("serialized array=" << array);
            ScopedTemporaryFile input(".json");
            {
                boost::nowide::ofstream out(input.string());
                REQUIRE(out.is_open());
                out << "{\"" << key << "\":" << array << "}";
                out.close();
                REQUIRE(out.good());
            }

            DynamicPrintConfig parsed;
            ConfigSubstitutionContext substitutions{ForwardCompatibilitySubstitutionRule::Disable};
            std::map<std::string, std::string> key_values;
            std::string reason;
            REQUIRE(parsed.load_from_json(input.string(), substitutions, true, key_values, reason) == 0);
            CHECK(reason.empty());
            REQUIRE(parsed.has(key));
            REQUIRE_FALSE(parsed.has(key + "_x"));
            REQUIRE_FALSE(parsed.has(key + "_y"));
            REQUIRE_FALSE(parsed.has(key + "_z"));

            const ConfigOptionFloats *legacy = parsed.opt<ConfigOptionFloats>(key);
            REQUIRE(legacy != nullptr);
            REQUIRE(legacy->values.size() == 1);
            if (array == "[]")
                CHECK_THAT(legacy->values.front(), Catch::Matchers::WithinAbs(0.0, 1e-9));
            else
                CHECK_THAT(legacy->values.front(), Catch::Matchers::WithinAbs(1.25, 1e-9));

            handle_legacy_sla(parsed);
            for (const std::string suffix : {"_x", "_y", "_z"})
                CHECK_FALSE(parsed.has(key + suffix));
        }
    }

}

TEST_CASE("Custom G-code placeholder lists are keyed by option keys", "[Config]")
{
    const auto &placeholders = custom_gcode_specific_placeholders();
    REQUIRE_FALSE(placeholders.empty());
    for (const auto &[gcode_key, keys] : placeholders) {
        INFO(gcode_key);
        CHECK(print_config_def.has(gcode_key));
    }

    // Multiline text options that aren't custom G-code; add any new one that isn't G-code here.
    const std::set<std::string> not_gcode = { "notes", "filament_notes", "printer_notes", "post_process",
                                              "adaptive_pressure_advance_model", "small_area_infill_flow_compensation_model" };
    size_t gcode_options = 0;
    for (const auto &[key, def] : print_config_def.options) {
        if (!def.multiline || not_gcode.count(key) > 0)
            continue;
        INFO(key);
        CHECK(placeholders.count(key) == 1);
        ++gcode_options;
    }
    CHECK(gcode_options == placeholders.size());
}

TEST_CASE("A disabled filament override survives the merge with a parent that sets it", "[Config][Variant]")
{
    std::set<std::string>      no_keys;
    Slic3r::DynamicPrintConfig parent;
    parent.set_deserialize_strict("filament_retract_before_wipe", "100%");
    parent.set_deserialize_strict("filament_ironing_flow", "15%");
    Slic3r::DynamicPrintConfig child;
    child.set_deserialize_strict("filament_retract_before_wipe", "nil");
    child.set_deserialize_strict("filament_ironing_flow", "nil");
    parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                              Slic3r::filament_options_with_variant, no_keys);
    CHECK(parent.opt_serialize("filament_retract_before_wipe") == "nil");
    CHECK(parent.opt_serialize("filament_ironing_flow") == "nil");
}

SCENARIO("A two-variant child's disabled override column is matched to the parent's variant by name", "[Config][Variant]")
{
    std::set<std::string> no_keys;
    GIVEN("A two-variant filament parent") {
        Slic3r::DynamicPrintConfig parent;
        parent.set_deserialize_strict("filament_extruder_variant", "Direct Drive Standard;Direct Drive High Flow");
        parent.set_deserialize_strict("filament_retract_before_wipe", "100%,100%");
        parent.set_deserialize_strict("filament_flow_ratio", "1,1");
        WHEN("the child disables the override on one variant and leaves a plain option nil on it") {
            Slic3r::DynamicPrintConfig child;
            child.set_deserialize_strict("filament_extruder_variant", "Direct Drive Standard;Direct Drive High Flow");
            child.set_deserialize_strict("filament_retract_before_wipe", "nil,100%");
            child.set_deserialize_strict("filament_flow_ratio", "nil,1.1");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("the override column is disabled while the plain option's nil column inherits") {
                CHECK(parent.opt_serialize("filament_retract_before_wipe") == "nil,100%");
                CHECK(parent.opt_serialize("filament_flow_ratio") == "1,1.1");
            }
        }
        WHEN("the child lists the same variants in the other order") {
            Slic3r::DynamicPrintConfig child;
            child.set_deserialize_strict("filament_extruder_variant", "Direct Drive High Flow;Direct Drive Standard");
            child.set_deserialize_strict("filament_retract_before_wipe", "70%,nil");
            child.set_deserialize_strict("filament_flow_ratio", "1.1,nil");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("columns are matched by variant name, the disabled one included") {
                CHECK(parent.opt_serialize("filament_retract_before_wipe") == "nil,70%");
                CHECK(parent.opt_serialize("filament_flow_ratio") == "1,1.1");
            }
        }
        WHEN("the child was saved with a single variant") {
            Slic3r::DynamicPrintConfig child;
            child.set_deserialize_strict("filament_extruder_variant", "Direct Drive Standard");
            child.set_deserialize_strict("filament_retract_before_wipe", "nil");
            parent.update_diff_values_to_child_config(child, "", "filament_extruder_variant",
                                                      Slic3r::filament_options_with_variant, no_keys);
            THEN("its one value applies to every variant of that extruder, as slicing does") {
                CHECK(parent.opt_serialize("filament_retract_before_wipe") == "nil,nil");
            }
        }
    }
}

TEST_CASE("Every listed filament override is nullable", "[Config]")
{
    std::set<std::string> overrides(Slic3r::filament_extruder_override_keys.begin(), Slic3r::filament_extruder_override_keys.end());
    overrides.insert({ "filament_retract_length_nc", "filament_ironing_flow", "filament_ironing_spacing", "filament_ironing_inset", "filament_ironing_speed" });
    for (const auto &[key, def] : Slic3r::print_config_def.options) {
        INFO(key);
        CHECK(Slic3r::is_filament_extruder_override_key(key) == (overrides.count(key) == 1));
        if (overrides.count(key) == 1)
            CHECK(def.nullable);
    }
}

TEST_CASE("Entries of a list applied by index onto an empty list are copied", "[Config][Regression]")
{
    const std::vector<std::string> ids = GENERATE(std::vector<std::string>{"GFA00"}, std::vector<std::string>{"GFA00", "GFA01"});
    DynamicPrintConfig edited;
    edited.set_key_value("filament_ids", new ConfigOptionStrings(ids));
    std::vector<std::string> keys;
    for (size_t i = 0; i < ids.size(); ++i)
        keys.push_back("filament_ids#" + std::to_string(i));

    DynamicPrintConfig saved;
    saved.set_key_value("filament_ids", new ConfigOptionStrings());
    saved.apply_only(edited, keys);
    CHECK(saved.option<ConfigOptionStrings>("filament_ids")->values == ids);
}

TEST_CASE("An empty list applied by index replaces the target list", "[Config][Regression]")
{
    DynamicPrintConfig saved;
    saved.set_key_value("filament_ids", new ConfigOptionStrings());
    DynamicPrintConfig edited;
    const bool target_has_entries = GENERATE(false, true);
    CAPTURE(target_has_entries);
    if (target_has_entries)
        edited.set_key_value("filament_ids", new ConfigOptionStrings({"GFA00"}));

    edited.apply_only(saved, {"filament_ids#0"});
    CHECK(edited.option<ConfigOptionStrings>("filament_ids")->values.empty());
}

namespace {

const Pointfs shared_area_bed = { { 0., 0. }, { 350., 0. }, { 350., 350. }, { 0., 350. } };

// A full-depth strip of the 350 mm bed from x = `left` to x = `right`.
Pointfs bed_strip(double left, double right) { return { { left, 0. }, { right, 0. }, { right, 350. }, { left, 350. } }; }

DynamicPrintConfig shared_area_config(const std::vector<Pointfs> &extruder_areas)
{
    DynamicPrintConfig config;
    config.set_key_value("printable_area", new ConfigOptionPoints(shared_area_bed));
    config.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups(extruder_areas));
    return config;
}

} // namespace

TEST_CASE("Overlapping extruder printable areas share their intersection", "[Config][BedShape]")
{
    const std::vector<Pointfs> areas  = { bed_strip(0., 200.), bed_strip(150., 350.) };
    const DynamicPrintConfig   config = shared_area_config(areas);

    const BoundingBox shared(get_shared_poly(areas, shared_area_bed).points);
    CHECK(shared.min == Point(scaled(150.), 0));
    CHECK(shared.max == Point(scaled(200.), scaled(350.)));
    // Objects are placed on that area.
    CHECK(get_bed_shape(config, true) == get_shared_poly(areas, shared_area_bed).points);
}

TEST_CASE("Extruder printable areas that do not overlap share no area", "[Config][BedShape]")
{
    const std::vector<Pointfs> areas = GENERATE(
        std::vector<Pointfs>{ bed_strip(0., 175.), bed_strip(175., 350.) },                       // touching
        std::vector<Pointfs>{ bed_strip(0., 100.), bed_strip(250., 350.) },                       // apart
        std::vector<Pointfs>{ bed_strip(0., 200.), bed_strip(150., 350.), bed_strip(300., 350.) } // only the third is apart
    );
    CHECK(get_shared_poly(areas, shared_area_bed).points.empty());
}

TEST_CASE("An extruder printable area that is not a shape does not limit the shared area", "[Config][BedShape]")
{
    const Points whole_bed = get_bed_shape(shared_area_config({}), false);
    REQUIRE(whole_bed.size() == shared_area_bed.size());

    SECTION("no areas at all")
    {
        CHECK(get_shared_poly({}, shared_area_bed).points == whole_bed);
    }
    SECTION("a lone area with too few points")
    {
        const size_t points = GENERATE(size_t(0), size_t(1), size_t(2));
        const Pointfs area(points, Vec2d(10., 10.));
        CHECK(get_shared_poly({ area }, shared_area_bed).points == whole_bed);
    }
    SECTION("such an area next to a real one leaves the real one")
    {
        const bool    malformed_first = GENERATE(false, true);
        const Pointfs left            = bed_strip(0., 200.);
        const std::vector<Pointfs> areas = malformed_first ? std::vector<Pointfs>{ Pointfs{}, left } : std::vector<Pointfs>{ left, Pointfs{} };
        const BoundingBox shared(get_shared_poly(areas, shared_area_bed).points);
        CHECK(shared.min == Point(0, 0));
        CHECK(shared.max == Point(scaled(200.), scaled(350.)));
    }
}

TEST_CASE("Objects are placed on the whole bed when the extruders share no area", "[Config][BedShape]")
{
    const DynamicPrintConfig config = shared_area_config({ bed_strip(0., 175.), bed_strip(175., 350.) });
    const Points whole_bed = get_bed_shape(config, false);
    REQUIRE(whole_bed.size() == shared_area_bed.size());

    CHECK(get_bed_shape(config, true) == whole_bed);

    PrintConfig print_config;
    print_config.apply(config, true);
    CHECK(get_bed_shape(print_config, true) == whole_bed);
}

TEST_CASE("The print speed table keeps a bed outline when the extruders share no area", "[Config][BedShape]")
{
    // The outline is the placement bed less the exclusion areas, and its first piece is read.
    DynamicPrintConfig config = shared_area_config({ bed_strip(0., 175.), bed_strip(175., 350.) });
    config.set_key_value("bed_exclude_area", new ConfigOptionPoints({ { 0., 0. }, { 20., 0. }, { 20., 20. }, { 0., 20. } }));
    PrintConfig print_config;
    print_config.apply(config, true);

    Model::setPrintSpeedTable(config, print_config);
    const BoundingBox outline(Model::getBedPolygon().points);
    CHECK(outline.min == Point(0, 0));
    CHECK(outline.max == Point(scaled(350.), scaled(350.)));
}

static ConfigOptionInts make_pem(std::vector<int> v) {
    ConfigOptionInts o;
    o.values = std::move(v);
    return o;
}

TEST_CASE("effective_physical_extruder_map - authored map wins", "[Config][PhysicalExtruderMap]") {
    // An AFC manifold on a 7-extruder machine: logical 0-3 all feed physical 0. Not derivable,
    // so it must be honoured verbatim.
    auto explicit_pem = make_pem({0, 0, 0, 0, 1, 2, 3});
    auto out = effective_physical_extruder_map(&explicit_pem, 7);
    REQUIRE(out.values == std::vector<int>{0, 0, 0, 0, 1, 2, 3});
}

TEST_CASE("effective_physical_extruder_map - a permutation is honoured", "[Config][PhysicalExtruderMap]") {
    // Shipping BBL dual-nozzle profiles author {1,0}: a slicer/firmware numbering swap, not a
    // sharing map. Deriving over it would silently renumber both extruders.
    auto explicit_pem = make_pem({1, 0});
    auto out = effective_physical_extruder_map(&explicit_pem, 2);
    REQUIRE(out.values == std::vector<int>{1, 0});
}

TEST_CASE("effective_physical_extruder_map - unauthored derives the identity", "[Config][PhysicalExtruderMap]") {
    // The PrintConfig default is a single element, which is not an authored map on a 2-extruder
    // machine. Identity is what upstream itself falls back to.
    auto default_pem = make_pem({0});
    auto out = effective_physical_extruder_map(&default_pem, 2);
    REQUIRE(out.values == std::vector<int>{0, 1});
}

TEST_CASE("effective_physical_extruder_map - result is always one entry per extruder", "[Config][PhysicalExtruderMap]") {
    // The defining property: consumers index this map by logical extruder and size their own
    // arrays from nozzle_diameter, so a shorter map is an out-of-bounds read in several of them.
    for (int n : { 1, 2, 4, 7 }) {
        DYNAMIC_SECTION("nozzle count " << n) {
            REQUIRE((int) effective_physical_extruder_map(nullptr, n).values.size() == n);
            auto stale = make_pem({0});   // wrong length: must not be mistaken for authored
            REQUIRE((int) effective_physical_extruder_map(&stale, n).values.size() == n);
        }
    }
}

TEST_CASE("effective_physical_extruder_map - degenerate nozzle count still yields a usable map", "[Config][PhysicalExtruderMap]") {
    // Never hand back an empty map: several consumers index it as a raw vector.
    REQUIRE(effective_physical_extruder_map(nullptr, 0).values == std::vector<int>{0});
}

TEST_CASE("The automatic modes start a filament on an extruder its filament_printable allows", "[Config]")
{
    PrintConfig config;
    config.nozzle_diameter.values = {0.4, 0.6};
    config.filament_map.values    = {2, 1};
    // Filament 1 may print only on the first extruder, filament 2 only on the second.
    config.filament_printable.values = {1, 2};

    SECTION("an automatic mode moves each filament to the extruder it allows") {
        config.filament_map_mode.value = fmmAutoForFlush;
        CHECK(starting_filament_map(config) == std::vector<int>{1, 2});
        CHECK_THAT(nozzle_diameter_for_filament(config, 1, true), Catch::Matchers::WithinAbs(0.4, 1e-9));
        CHECK_THAT(nozzle_diameter_for_filament(config, 2, true), Catch::Matchers::WithinAbs(0.6, 1e-9));
    }
    SECTION("Manual keeps the map") {
        config.filament_map_mode.value = fmmManual;
        CHECK(starting_filament_map(config) == std::vector<int>{2, 1});
        CHECK_THAT(nozzle_diameter_for_filament(config, 1, true), Catch::Matchers::WithinAbs(0.6, 1e-9));
    }
}

TEST_CASE("A filament moved off a barred extruder starts on one with its nozzle diameter when there is one", "[Config]")
{
    PrintConfig config;
    config.filament_map_mode.value = fmmAutoForFlush;
    config.filament_map.values     = {1};

    SECTION("an allowed extruder with the same diameter") {
        config.nozzle_diameter.values = {0.6, 0.4, 0.6, 0.6};
        // Extruders 2 to 4.
        config.filament_printable.values = {0b1110};
        CHECK(starting_extruder_for_filament(config, 1) == 3);
    }
    SECTION("none with the same diameter") {
        config.nozzle_diameter.values = {0.6, 0.4};
        // Extruder 2.
        config.filament_printable.values = {0b10};
        CHECK(starting_extruder_for_filament(config, 1) == 2);
    }
}

TEST_CASE("resize_flush_volumes_matrix keeps the pairs and nozzles the old layout had", "[Config][FlushMatrix]")
{
    DynamicPrintConfig config;
    config.option<ConfigOptionFloats>("flush_volumes_matrix", true)->values = { 0, 11, 12, 0 };
    config.option<ConfigOptionFloats>("flush_multiplier", true)->values     = { 1 };
    config.option<ConfigOptionFloats>("flush_volumes_vector", true)->values = { 100, 200, 300, 400 };
    const auto matrix = [&config] { return config.option<ConfigOptionFloats>("flush_volumes_matrix")->values; };

    SECTION("a matrix of the right size is left alone") {
        resize_flush_volumes_matrix(config, 2, 1);
        CHECK(matrix() == std::vector<double>{ 0, 11, 12, 0 });
    }
    SECTION("a matrix of the right size laid out for another nozzle count is rebuilt") {
        // One filament on four nozzles is also four values.
        config.option<ConfigOptionFloats>("flush_multiplier")->values = { 1, 1, 1, 1 };
        resize_flush_volumes_matrix(config, 2, 1);
        CHECK(matrix() == std::vector<double>{ 0, 100 + 400, 300 + 200, 0 });
        CHECK(config.option<ConfigOptionFloats>("flush_multiplier")->values == std::vector<double>{ 1 });
    }
    SECTION("a third filament keeps the first two and sums the new pairs from the vector") {
        resize_flush_volumes_matrix(config, 3, 1);
        // Row i, column j: flush from i to j is vector[2 i] + vector[2 j + 1]; the new filament copies the first.
        CHECK(matrix() == std::vector<double>{ 0, 11, 100 + 200, 12, 0, 300 + 200, 100 + 200, 100 + 400, 0 });
        CHECK(config.option<ConfigOptionFloats>("flush_volumes_vector")->values == std::vector<double>{ 100, 200, 300, 400, 100, 200 });
    }
    SECTION("a second nozzle gets its own block, seeded from the vector") {
        resize_flush_volumes_matrix(config, 2, 2);
        CHECK(matrix() == std::vector<double>{ 0, 11, 12, 0, 0, 100 + 400, 300 + 200, 0 });
        CHECK(config.option<ConfigOptionFloats>("flush_multiplier")->values == std::vector<double>{ 1, 1 });
    }
    SECTION("deleting the first filament keeps the pairs of the second") {
        config.option<ConfigOptionFloats>("flush_volumes_matrix")->values = { 0, 11, 12, 0 };
        resize_flush_volumes_matrix(config, 1, 1, 0);
        CHECK(matrix() == std::vector<double>{ 0 });
        config.option<ConfigOptionFloats>("flush_volumes_matrix")->values = { 0, 11, 13, 12, 0, 23, 31, 32, 0 };
        config.option<ConfigOptionFloats>("flush_volumes_vector")->values = { 1, 2, 3, 4, 5, 6 };
        resize_flush_volumes_matrix(config, 2, 1, 1);
        CHECK(matrix() == std::vector<double>{ 0, 13, 31, 0 });
    }
    SECTION("a matrix that is not one block per multiplier entry is read as one block for the first nozzle") {
        // Sixteen cells for four filaments, with two multiplier entries: not two 2 x 2 blocks.
        std::vector<double> four(16);
        for (size_t i = 0; i < four.size(); ++i)
            four[i] = i % 5 == 0 ? 0. : 100. + static_cast<double>(i);
        config.option<ConfigOptionFloats>("flush_volumes_matrix")->values = four;
        config.option<ConfigOptionFloats>("flush_multiplier")->values     = { 0.3, 0.3 };

        resize_flush_volumes_matrix(config, 4, 2);

        const std::vector<double> resized = matrix();
        REQUIRE(resized.size() == 32);
        CHECK(std::vector<double>(resized.begin(), resized.begin() + 16) == four);
        CHECK(config.option<ConfigOptionFloats>("flush_multiplier")->values == std::vector<double>{ 0.3, 0.3 });
    }
    SECTION("a vector with a value missing its pair ends at two values per filament") {
        const size_t filaments = GENERATE(size_t(2), size_t(3));
        config.option<ConfigOptionFloats>("flush_volumes_matrix")->values = { 0 };
        config.option<ConfigOptionFloats>("flush_volumes_vector")->values = { 100, 200, 300, 400, 500 };
        resize_flush_volumes_matrix(config, filaments, 1);
        CHECK(config.option<ConfigOptionFloats>("flush_volumes_vector")->values.size() == 2 * filaments);
        CHECK(matrix()[1] == 100 + 400);
    }
    SECTION("a matrix written for more filaments than the project has is cut to the pairs it keeps") {
        config.option<ConfigOptionFloats>("flush_volumes_matrix")->values = { 0, 123, 999, 456, 0, 999, 999, 999, 0 };
        resize_flush_volumes_matrix(config, 2, 1);
        CHECK(matrix() == std::vector<double>{ 0, 123, 456, 0 });
    }
}
