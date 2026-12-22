#include <catch2/catch_all.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Thread.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/calib.hpp"
#include "test_utils.hpp"

#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/path.hpp>
#include <boost/nowide/fstream.hpp>

#include <ios>
#include <iterator>
#include <string>
#include <utility>
#include <vector>
#include "../slic3rutils/plugin_test_utils.hpp"


#include <fstream>

#include <string>

using namespace Slic3r;

TEST_CASE("Full collision-volume previews are opt-in and retain the user's preference", "[AppConfig][ExclusionVolume]")
{
    AppConfig config;
    config.set_defaults();
    CHECK_FALSE(config.get_bool("show_collision_volumes"));

    config.set_bool("show_collision_volumes", true);
    config.set_defaults();
    CHECK(config.get_bool("show_collision_volumes"));
}

TEST_CASE("A false check-stable-only preference leaves the update channel empty", "[AppConfig]")
{
    AppConfig config;
    config.set_bool("check_stable_update_only", false);
    config.set_defaults();
    CHECK(config.update_channel().empty());
}

TEST_CASE("A true check-stable-only preference leaves the update channel empty", "[AppConfig]")
{
    AppConfig config;
    config.set_bool("check_stable_update_only", true);
    config.set_defaults();
    CHECK(config.update_channel().empty());
}

TEST_CASE("A preset update channel keeps its value over the legacy preference", "[AppConfig]")
{
    AppConfig config;
    config.set("update_channel", "stable");
    config.set_bool("check_stable_update_only", false);
    config.set_defaults();
    CHECK(config.update_channel() == "stable");
}

TEST_CASE("Fresh installs leave the update channel empty", "[AppConfig]")
{
    AppConfig config;
    config.set_defaults();
    CHECK(config.update_channel().empty());
}

TEST_CASE("A saved legacy preference does not seed the prerelease channel on load", "[AppConfig]")
{
    ScopedDataDir data_dir("legacy-update-channel");
    save_main_thread_id();
    AppConfig config;
    config.set_bool("check_stable_update_only", false);
    config.save();

    AppConfig reloaded;
    REQUIRE(reloaded.load().empty());
    CHECK(reloaded.update_channel().empty());

    reloaded.set_defaults();
    CHECK(reloaded.update_channel().empty());
}

TEST_CASE("Persistent outlines are opt-in and use white by default", "[AppConfig][Outline]")
{
    AppConfig config;
    CHECK_FALSE(config.get_bool(SETTING_OPENGL_OUTLINE_PERSISTENT));
    CHECK(config.get(SETTING_OPENGL_OUTLINE_COLOR) == "#FFFFFF");
    CHECK(config.get(SETTING_OPENGL_SELECTION_OUTLINE_COLOR) == "#FFFFFF");

    config.set_bool(SETTING_OPENGL_OUTLINE_PERSISTENT, true);
    config.set(SETTING_OPENGL_OUTLINE_COLOR, "#2468AC");
    config.set(SETTING_OPENGL_SELECTION_OUTLINE_COLOR, "#FF8000");
    config.set_defaults();
    CHECK(config.get_bool(SETTING_OPENGL_OUTLINE_PERSISTENT));
    CHECK(config.get(SETTING_OPENGL_OUTLINE_COLOR) == "#2468AC");
    CHECK(config.get(SETTING_OPENGL_SELECTION_OUTLINE_COLOR) == "#FF8000");
}

TEST_CASE("Outline preferences survive save and reload independently of selection outlining", "[AppConfig][Outline]")
{
    ScopedDataDir data_dir("outline-preferences");
    save_main_thread_id();
    AppConfig config;
    const bool persistent = GENERATE(false, true);
    const bool selected_outline = GENERATE(false, true);
    config.set_bool(SETTING_OPENGL_OUTLINE_PERSISTENT, persistent);
    config.set_bool("show_outline", selected_outline);
    config.set(SETTING_OPENGL_OUTLINE_COLOR, "#2468AC");
    config.set(SETTING_OPENGL_SELECTION_OUTLINE_COLOR, "#FF8000");
    config.save();

    AppConfig reloaded;
    REQUIRE(reloaded.load().empty());
    CHECK(reloaded.get_bool(SETTING_OPENGL_OUTLINE_PERSISTENT) == persistent);
    CHECK(reloaded.get_bool("show_outline") == selected_outline);
    CHECK(reloaded.get(SETTING_OPENGL_OUTLINE_COLOR) == "#2468AC");
    CHECK(reloaded.get(SETTING_OPENGL_SELECTION_OUTLINE_COLOR) == "#FF8000");
}

TEST_CASE("AppConfig network version helpers", "[AppConfig]") {
    AppConfig config;

    SECTION("skipped versions starts empty") {
        auto skipped = config.get_skipped_network_versions();
        REQUIRE(skipped.empty());
    }

    SECTION("add and check skipped version") {
        config.add_skipped_network_version("02.01.01.52");
        REQUIRE(config.is_network_version_skipped("02.01.01.52"));
        REQUIRE_FALSE(config.is_network_version_skipped("02.03.00.62"));
    }

    SECTION("multiple skipped versions") {
        config.add_skipped_network_version("02.01.01.52");
        config.add_skipped_network_version("02.00.02.50");

        auto skipped = config.get_skipped_network_versions();
        REQUIRE(skipped.size() == 2);
        REQUIRE(config.is_network_version_skipped("02.01.01.52"));
        REQUIRE(config.is_network_version_skipped("02.00.02.50"));
    }

    SECTION("clear skipped versions") {
        config.add_skipped_network_version("02.01.01.52");
        config.clear_skipped_network_versions();
        REQUIRE_FALSE(config.is_network_version_skipped("02.01.01.52"));
    }

    SECTION("duplicate add is idempotent") {
        config.add_skipped_network_version("02.01.01.52");
        config.add_skipped_network_version("02.01.01.52");

        auto skipped = config.get_skipped_network_versions();
        REQUIRE(skipped.size() == 1);
        REQUIRE(config.is_network_version_skipped("02.01.01.52"));
    }
}

TEST_CASE("Local machine agent replacements survive save and reload", "[AppConfig]")
{
    ScopedDataDir data_dir("local-machine");
    save_main_thread_id();
    AppConfig config;
    BBLocalMachine saved;
    saved.dev_id           = "127.0.0.1:7125";
    saved.dev_ip           = saved.dev_id;
    saved.dev_name         = "Test printer";
    saved.printer_type     = "test-model";
    saved.printer_agent_id = "orca";
    saved.access_code      = "old-key";
    saved.ca_file          = "old-ca.crt";
    config.update_local_machine(saved);
    config.save();
    REQUIRE_FALSE(config.dirty());

    BBLocalMachine replacement = saved;
    replacement.printer_agent_id = "moonraker";
    replacement.access_code = GENERATE("", "new-key", "88888888");
    replacement.ca_file     = GENERATE("", "new-ca.crt");
    config.update_local_machine(replacement);
    REQUIRE(config.dirty());
    REQUIRE(config.get_local_machines().at(saved.dev_id) == replacement);
    config.save();

    AppConfig reloaded;
    REQUIRE(reloaded.load().empty());
    REQUIRE(reloaded.get_local_machines().at(saved.dev_id) == replacement);
    REQUIRE_FALSE(reloaded.dirty());
    reloaded.update_local_machine(replacement);
    REQUIRE_FALSE(reloaded.dirty());
}

TEST_CASE("Local machines saved without an agent load as Bambu printers unless keyed by address", "[AppConfig]")
{
    ScopedDataDir data_dir("local-machine-legacy");
    save_main_thread_id();
    const std::string agent_field = GENERATE("", R"("printer_agent_id": "",)");
    AppConfig config;
    std::ofstream(config.config_path()) << R"({"local_machines": {)"
                                        << R"("01P00A000000001": {)" << agent_field << R"("dev_ip": "192.168.1.20"},)"
                                        << R"("192.168.1.30:7125": {)" << agent_field << R"("dev_ip": "192.168.1.30:7125"},)"
                                        << R"("192.168.1.31:7125": {)" << agent_field << R"("dev_ip": "192.168.1.32"},)"
                                        << R"("voron": {)" << agent_field << R"("dev_ip": "voron"},)"
                                        << R"("01P00A000000002": {"printer_agent_id": "moonraker", "dev_ip": "192.168.1.40"})"
                                        << "}}";

    REQUIRE(config.load().empty());
    const auto& machines = config.get_local_machines();
    CHECK(machines.at("01P00A000000001").printer_agent_id == "bbl");
    CHECK(machines.at("192.168.1.30:7125").printer_agent_id.empty());
    CHECK(machines.at("192.168.1.31:7125").printer_agent_id.empty());
    CHECK(machines.at("voron").printer_agent_id.empty());
    CHECK(machines.at("01P00A000000002").printer_agent_id == "moonraker");
}

TEST_CASE("Clearing local credentials preserves another agent's record", "[AppConfig]")
{
    AppConfig config;
    BBLocalMachine saved;
    saved.dev_id           = "test_dev";
    saved.printer_agent_id = GENERATE("orca", "qidi", "bbl", "");
    saved.access_code      = "saved-key";
    config.update_local_machine(saved);
    config.set_str("access_code", saved.dev_id, "legacy-key");
    config.set_str("user_access_code", saved.dev_id, "legacy-user-key");

    config.clear_local_machine_access_code(saved.dev_id, "moonraker");

    REQUIRE(config.get_local_machines().at(saved.dev_id) == saved);
    REQUIRE(config.get("access_code", saved.dev_id) == "legacy-key");
    REQUIRE(config.get("user_access_code", saved.dev_id) == "legacy-user-key");
}

TEST_CASE("Clearing local credentials changes only the owning agent's key", "[AppConfig]")
{
    ScopedDataDir data_dir("local-machine-clear");
    save_main_thread_id();
    AppConfig config;
    BBLocalMachine saved;
    saved.dev_id           = "test_dev";
    saved.dev_name         = "Test printer";
    saved.printer_agent_id = GENERATE("moonraker", "qidi");
    saved.access_code      = "saved-key";
    config.update_local_machine(saved);
    config.save();
    REQUIRE_FALSE(config.dirty());

    config.clear_local_machine_access_code(saved.dev_id, saved.printer_agent_id);
    REQUIRE(config.dirty());
    config.save();

    AppConfig reloaded;
    REQUIRE(reloaded.load().empty());
    saved.access_code.clear();
    REQUIRE(reloaded.get_local_machines().at(saved.dev_id) == saved);
    REQUIRE_FALSE(reloaded.dirty());
    reloaded.clear_local_machine_access_code(saved.dev_id, saved.printer_agent_id);
    reloaded.clear_local_machine_access_code("unknown_dev", saved.printer_agent_id);
    REQUIRE(reloaded.get_local_machines().size() == 1);
    REQUIRE_FALSE(reloaded.dirty());
}

TEST_CASE("BBL credential clearing removes legacy fallback without changing foreign records", "[AppConfig]")
{
    AppConfig config;
    BBLocalMachine saved;
    saved.dev_id           = "test_dev";
    saved.printer_agent_id = GENERATE("bbl", "", "moonraker");
    saved.access_code      = "saved-key";
    config.update_local_machine(saved);
    config.set_str("access_code", saved.dev_id, "legacy-key");
    config.set_str("user_access_code", saved.dev_id, "legacy-user-key");

    config.clear_local_machine_access_code(saved.dev_id, GENERATE("bbl", ""));

    if (saved.printer_agent_id != "moonraker")
        saved.access_code.clear();
    REQUIRE(config.get_local_machines().at(saved.dev_id) == saved);
    REQUIRE(config.get("access_code", saved.dev_id).empty());
    REQUIRE(config.get("user_access_code", saved.dev_id).empty());
}

TEST_CASE("Remembered checkbox settings retain both selections", "[AppConfig][Regression]") {
    AppConfig config;
    const bool checked = GENERATE(false, true);

    config.set("recent", "checkbox", checked ? "1" : "0");
    CHECK(config.get("recent", "checkbox") == (checked ? "1" : "0"));
}

TEST_CASE("Boolean setters retain their established encoding", "[AppConfig][Regression]") {
    AppConfig config;
    const bool value = GENERATE(false, true);

    config.set("recent", "flag", value);
    CHECK(config.get("recent", "flag") == (value ? "true" : "false"));
}

TEST_CASE("Boolean reads use only the requested section", "[AppConfig][Regression]") {
    AppConfig config;
    const bool value = GENERATE(false, true);
    config.set("recent", "flag", std::string(value ? "1" : "0"));
    config.set("app", "flag", std::string(value ? "0" : "1"));

    CHECK(config.get_bool("recent", "flag") == value);
}

TEST_CASE("AppConfig Speed Dial recent count defaults, clamps and parses", "[AppConfig]") {
    AppConfig config;

    SECTION("unset falls back to the default") {
        REQUIRE(config.get_speed_dial_recent_count() == SPEED_DIAL_RECENT_COUNT_DEFAULT);
    }

    SECTION("zero disables recents") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "0");
        REQUIRE(config.get_speed_dial_recent_count() == 0);
    }

    SECTION("a value in range is returned as-is") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "7");
        REQUIRE(config.get_speed_dial_recent_count() == 7);
    }

    SECTION("the maximum is kept") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "10");
        REQUIRE(config.get_speed_dial_recent_count() == SPEED_DIAL_RECENT_COUNT_MAX);
    }

    SECTION("values above the maximum clamp down") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "42");
        REQUIRE(config.get_speed_dial_recent_count() == SPEED_DIAL_RECENT_COUNT_MAX);
    }

    SECTION("negative values clamp up to 0") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "-3");
        REQUIRE(config.get_speed_dial_recent_count() == 0);
    }

    SECTION("garbage falls back to the default") {
        config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "abc");
        REQUIRE(config.get_speed_dial_recent_count() == SPEED_DIAL_RECENT_COUNT_DEFAULT);
    }
}

namespace {

namespace fs = boost::filesystem;

// AppConfig reads and writes through process-wide data_dir().  Keep every test
// case in a unique directory and restore the caller's directory even on a
// failed assertion.
struct ScopedAppConfigDataDir {
    const std::string previous = data_dir();
    ScopedTemporaryDir directory {"orca-appconfig-contract"};

    ScopedAppConfigDataDir()
    {
        // AppConfig::save() throws unless it runs on the main thread, as recorded
        // at application startup.  The Catch2 runner is single-threaded, so
        // recording the current thread is idempotent across test cases.
        save_main_thread_id();
        set_data_dir(directory.string());
    }
    ~ScopedAppConfigDataDir() { set_data_dir(previous); }

    const fs::path &path() const { return directory.path(); }
};

// JSON fixtures end in "\n" like the files save() writes: on Windows, load()
// expects a line (the MD5 checksum) after the closing brace.
void write_text(const fs::path &path, const std::string &text)
{
    boost::nowide::ofstream out(path.string(), std::ios::binary | std::ios::trunc);
    REQUIRE(out.good());
    out << text;
    REQUIRE(out.good());
}

std::string read_text(const fs::path &path)
{
    boost::nowide::ifstream in(path.string(), std::ios::binary);
    REQUIRE(in.good());
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

void require_mouse_device(const AppConfig &config)
{
    const auto names = config.get_mouse_device_names();
    REQUIRE(names.size() == 1);
    REQUIRE(names.front() == "Draft Space Mouse");

    double translation_speed = 0.0;
    REQUIRE(config.get_mouse_device_translation_speed(names.front(), translation_speed));
    CHECK_THAT(translation_speed, Catch::Matchers::WithinAbs(1.25, 1e-6));

    double translation_deadzone = 0.0;
    REQUIRE(config.get_mouse_device_translation_deadzone(names.front(), translation_deadzone));
    CHECK_THAT(translation_deadzone, Catch::Matchers::WithinAbs(0.15, 1e-6));

    float rotation_speed = 0.0f;
    REQUIRE(config.get_mouse_device_rotation_speed(names.front(), rotation_speed));
    CHECK_THAT(rotation_speed, Catch::Matchers::WithinAbs(2.0, 1e-6));

    bool swap_yz = false;
    REQUIRE(config.get_mouse_device_swap_yz(names.front(), swap_yz));
    REQUIRE(swap_yz);

    bool invert_x = false;
    REQUIRE(config.get_mouse_device_invert_x(names.front(), invert_x));
    REQUIRE_FALSE(invert_x);

    bool invert_y = false;
    REQUIRE(config.get_mouse_device_invert_y(names.front(), invert_y));
    REQUIRE(invert_y);
}

} // namespace

TEST_CASE("AppConfig save/load preserves typed sections and collections", "[AppConfig][AppConfigContract]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    source.set("app", "draft_scalar", "alpha=beta");
    source.set_bool("draft_boolean", true);
    source.set_recent_projects({"first.3mf", "second.3mf"});
    source.set_mouse_device("Draft Space Mouse", 1.25, 0.15f, 2.0f, 0.25f, 3.5, true, false, true, false, true, false, true);
    source.set_variant("Vendor \"Draft\"", "Model\\Draft", "0.4\\special", true);
    source.set_variant("Vendor \"Draft\"", "Model\\Draft", "0.6;\"quoted\"", true);
    source.set_printer_setting("Draft Printer", PRESET_PRINTER_NAME, "Draft Printer");
    source.set_printer_setting("Draft Printer", "curr_bed_type", "Textured PEI");
    source.set_filament_presets({"Draft PLA", "Draft PETG"});
    source.set_filament_colors({"#112233", "#445566"});

    BBLocalMachine machine;
    machine.dev_id = "draft-device-id";
    machine.dev_name = "Draft Printer";
    machine.dev_ip = "192.0.2.17";
    machine.printer_type = "draft-model";
    machine.printer_agent_id = "draft-agent";
    machine.access_code = "draft-secret";
    source.update_local_machine(machine);

    const fs::path config_path(source.config_path());
    REQUIRE(config_path.parent_path() == scoped_dir.path());
    REQUIRE_FALSE(source.exists());
    source.save();
    REQUIRE(source.exists());
    REQUIRE(fs::exists(config_path));

    AppConfig loaded;
    const std::string load_error = loaded.load();
    INFO(load_error);
    REQUIRE(load_error.empty());
    REQUIRE(loaded.get("app", "draft_scalar") == "alpha=beta");
    REQUIRE(loaded.get_bool("draft_boolean"));
    REQUIRE(loaded.get_recent_projects() == std::vector<std::string>{"first.3mf", "second.3mf"});
    require_mouse_device(loaded);
    REQUIRE(loaded.vendors() == source.vendors());
    REQUIRE(loaded.get_printer_setting("Draft Printer", "curr_bed_type") == "Textured PEI");
    REQUIRE(loaded.get_filament_presets() == std::vector<std::string>{"Draft PLA", "Draft PETG"});
    REQUIRE(loaded.get_filament_colors() == std::vector<std::string>{"#112233", "#445566"});
    REQUIRE(loaded.get_local_machines().size() == 1);
    REQUIRE(loaded.get_local_machines().at("draft-device-id") == machine);
}

TEST_CASE("AppConfig missing load is side-effect free", "[AppConfig][AppConfigContract]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig config;
    const fs::path missing = scoped_dir.path() / "missing.conf";
    config.set_loading_path(missing.string());
    config.set("app", "draft_marker", "kept");

    REQUIRE(config.load_if_exists().empty());
    // Nothing is written to the data directory (no config, lock or backup
    // file) and the in-memory state is left as it was.
    REQUIRE(fs::is_empty(scoped_dir.path()));
    REQUIRE(config.get("app", "draft_marker") == "kept");
}

TEST_CASE("AppConfig malformed input reports an error and keeps the file", "[AppConfig][AppConfigContract]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig config;
    const fs::path malformed = scoped_dir.path() / "malformed.conf";
    const std::string truncated = R"({"app":{"draft_malformed":true})" "\n";
    write_text(malformed, truncated);
    config.set_loading_path(malformed.string());

    REQUIRE_FALSE(config.load().empty());
    REQUIRE(read_text(malformed) == truncated);
    REQUIRE(config.get("app", "draft_malformed").empty());
}

TEST_CASE("AppConfig numeric defaults clamp and write back", "[AppConfig][AppConfigContract]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig config;
    const fs::path config_path(config.config_path());
    write_text(config_path,
               R"({"app":{"opengl_fps_cap":"999","plugin_pages_visible_count":"abc","speed_dial_recent_count":"-3"}})" "\n");
    REQUIRE(config.load().empty());
    REQUIRE(config.get(SETTING_OPENGL_FPS_CAP) == "240");
    REQUIRE(config.get(SETTING_PLUGIN_PAGES_VISIBLE_COUNT) == std::to_string(PLUGIN_PAGES_VISIBLE_COUNT_DEFAULT));
    REQUIRE(config.get(SETTING_SPEED_DIAL_RECENT_COUNT) == std::to_string(SPEED_DIAL_RECENT_COUNT_MIN));

    config.set(SETTING_PLUGIN_PAGES_VISIBLE_COUNT, "-7");
    config.set(SETTING_SPEED_DIAL_RECENT_COUNT, "99");
    config.set_defaults();
    REQUIRE(config.get(SETTING_PLUGIN_PAGES_VISIBLE_COUNT) == std::to_string(PLUGIN_PAGES_VISIBLE_COUNT_MIN));
    REQUIRE(config.get(SETTING_SPEED_DIAL_RECENT_COUNT) == std::to_string(SPEED_DIAL_RECENT_COUNT_MAX));
    config.save();

    AppConfig reloaded;
    REQUIRE(reloaded.load().empty());
    REQUIRE(reloaded.get(SETTING_OPENGL_FPS_CAP) == "240");
    REQUIRE(reloaded.get(SETTING_PLUGIN_PAGES_VISIBLE_COUNT) == std::to_string(PLUGIN_PAGES_VISIBLE_COUNT_MIN));
    REQUIRE(reloaded.get(SETTING_SPEED_DIAL_RECENT_COUNT) == std::to_string(SPEED_DIAL_RECENT_COUNT_MAX));
}

TEST_CASE("AppConfig Editor load migrates legacy physical printer", "[AppConfig][AppConfigContract]")
{
    ScopedAppConfigDataDir scoped_dir;
    const fs::path config_path(AppConfig().config_path());

    SECTION("an emptied extras section is dropped") {
        write_text(config_path, R"({"extras":{"physical_printer":"Legacy Draft Printer"}})" "\n");
        AppConfig config;
        REQUIRE(config.load().empty());
        REQUIRE(config.get("presets", "physical_printer") == "Legacy Draft Printer");
        REQUIRE_FALSE(config.has_section("extras"));
    }

    SECTION("other extras keys are kept") {
        write_text(config_path, R"({"extras":{"physical_printer":"Legacy Draft Printer","draft_extra":"kept"}})" "\n");
        AppConfig config;
        REQUIRE(config.load().empty());
        REQUIRE(config.get("presets", "physical_printer") == "Legacy Draft Printer");
        REQUIRE(config.get("extras", "physical_printer").empty());
        REQUIRE(config.get("extras", "draft_extra") == "kept");
    }
}

namespace appconfig_extended_contracts {

namespace {

void require_close(float actual, float expected)
{
    CHECK_THAT(actual, Catch::Matchers::WithinAbs(expected, 1e-5));
}

void require_calibration(const PrinterCaliInfo &actual, const PrinterCaliInfo &expected)
{
    REQUIRE(actual.dev_id == expected.dev_id);
    REQUIRE(actual.cali_finished == expected.cali_finished);
    require_close(actual.cache_flow_ratio, expected.cache_flow_ratio);
    REQUIRE(actual.cache_flow_rate_calibration_type == expected.cache_flow_rate_calibration_type);
    REQUIRE(actual.selected_presets.size() == expected.selected_presets.size());
    REQUIRE(actual.selected_presets.size() == 1);

    const CaliPresetInfo &actual_preset = actual.selected_presets.front();
    const CaliPresetInfo &expected_preset = expected.selected_presets.front();
    REQUIRE(actual_preset.tray_id == expected_preset.tray_id);
    REQUIRE(actual_preset.extruder_id == expected_preset.extruder_id);
    REQUIRE(actual_preset.nozzle_volume_type == expected_preset.nozzle_volume_type);
    REQUIRE(actual_preset.bed_type == expected_preset.bed_type);
    require_close(actual_preset.nozzle_diameter, expected_preset.nozzle_diameter);
    REQUIRE(actual_preset.nozzle_pos_id == expected_preset.nozzle_pos_id);
    REQUIRE(actual_preset.nozzle_sn == expected_preset.nozzle_sn);
    REQUIRE(actual_preset.filament_id == expected_preset.filament_id);
    REQUIRE(actual_preset.setting_id == expected_preset.setting_id);
    REQUIRE(actual_preset.name == expected_preset.name);
}

} // namespace

TEST_CASE("calibration records survive save and load", "[AppConfig][AppConfigExtended]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;

    PrinterCaliInfo initial;
    initial.dev_id = "calibration-device";
    initial.cali_finished = false;
    initial.cache_flow_ratio = 0.987f;
    initial.cache_flow_rate_calibration_type = FINE_CALIBRATION;

    CaliPresetInfo preset;
    preset.tray_id = 7;
    preset.extruder_id = 1;
    preset.nozzle_volume_type = nvtHighFlow;
    preset.bed_type = btPEI;
    preset.nozzle_diameter = 0.6f;
    preset.nozzle_pos_id = 2;
    preset.nozzle_sn = "nozzle\\SN-7";
    preset.filament_id = "filament\\id";
    preset.setting_id = "setting-7";
    preset.name = "Calibration preset 7";
    initial.selected_presets.push_back(preset);

    source.save_printer_cali_infos(initial);
    REQUIRE(source.get_printer_cali_infos().size() == 1);

    // An update for the same device replaces the cached results in place; the
    // finished flag only changes when the caller asks for it.
    PrinterCaliInfo update = initial;
    update.cali_finished = true;
    update.cache_flow_ratio = 1.023f;
    update.selected_presets.front().name = "Calibration preset 7 updated";
    source.save_printer_cali_infos(update, false);
    REQUIRE(source.get_printer_cali_infos().size() == 1);
    REQUIRE(source.get_printer_cali_infos().front().cali_finished == false);
    require_close(source.get_printer_cali_infos().front().cache_flow_ratio, 1.023f);
    REQUIRE(source.get_printer_cali_infos().front().selected_presets.front().name == "Calibration preset 7 updated");
    source.save_printer_cali_infos(update, true);
    REQUIRE(source.get_printer_cali_infos().front().cali_finished);

    source.save();
    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get_printer_cali_infos().size() == 1);
    require_calibration(loaded.get_printer_cali_infos().front(), update);
}

TEST_CASE("printer snapshots remain separated by machine", "[AppConfig][AppConfigExtended]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    source.set_printer_setting("Printer A", PRESET_PRINTER_NAME, "Printer A");
    source.set_printer_setting("Printer A", PRESET_PRINT_NAME, "Quality A");
    source.set_printer_setting("Printer A", "curr_bed_type", "Engineering Plate");
    source.set_printer_setting("Printer B", PRESET_PRINTER_NAME, "Printer B");
    source.set_printer_setting("Printer B", PRESET_PRINT_NAME, "Quality B");
    source.set_printer_setting("Printer B", "curr_bed_type", "Textured PEI");

    source.save();
    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.has_printer_settings("Printer A"));
    REQUIRE(loaded.has_printer_settings("Printer B"));
    REQUIRE(loaded.get_printer_setting("Printer A", PRESET_PRINT_NAME) == "Quality A");
    REQUIRE(loaded.get_printer_setting("Printer A", "curr_bed_type") == "Engineering Plate");
    REQUIRE(loaded.get_printer_setting("Printer B", PRESET_PRINT_NAME) == "Quality B");
    REQUIRE(loaded.get_printer_setting("Printer B", "curr_bed_type") == "Textured PEI");
}

TEST_CASE("vendor records filter empty models and preserve escaped variants", "[AppConfig][AppConfigExtended]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;

    AppConfig::VendorMap vendors;
    vendors["Skipped Vendor"]["Skipped Model"] = {};
    vendors["Mixed Vendor"]["Empty Model"] = {};
    vendors["Mixed Vendor"]["Model\\with\\slashes"] = {"0.4\\draft", "0.6;quoted"};
    source.set_vendors(vendors);
    source.save();

    // Empty models and vendors with no enabled variant are not written at all.
    const std::string saved = read_text(fs::path(source.config_path()));
    REQUIRE(saved.find("Skipped Vendor") == std::string::npos);
    REQUIRE(saved.find("Empty Model") == std::string::npos);

    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    const AppConfig::VendorMap expected {{"Mixed Vendor", {{"Model\\with\\slashes", {"0.4\\draft", "0.6;quoted"}}}}};
    REQUIRE(loaded.vendors() == expected);
}

TEST_CASE("cloud and skipped-version collections persist their public invariants", "[AppConfig][AppConfigExtended]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    source.set_cloud_providers({"bambu", "custom"});
    source.add_cloud_provider("custom");
    source.add_cloud_provider("new-provider");
    source.remove_cloud_provider("bambu");
    source.remove_cloud_provider("orca");
    source.add_skipped_network_version("02.01.01.52");
    source.add_skipped_network_version("02.03.00.62");
    source.add_skipped_network_version("02.01.01.52");

    source.save();
    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get_cloud_providers() == std::vector<std::string>{"orca", "custom", "new-provider"});
    REQUIRE(loaded.has_cloud_provider("orca"));
    REQUIRE(loaded.has_cloud_provider("custom"));
    REQUIRE_FALSE(loaded.has_cloud_provider("bambu"));
    REQUIRE(loaded.get_skipped_network_versions() == std::vector<std::string>{"02.01.01.52", "02.03.00.62"});

    loaded.clear_skipped_network_versions();
    loaded.remove_cloud_provider("custom");
    loaded.save();
    AppConfig cleared;
    REQUIRE(cleared.load().empty());
    REQUIRE(cleared.get_skipped_network_versions().empty());
    REQUIRE(cleared.get_cloud_providers() == std::vector<std::string>{"orca", "new-provider"});
}

TEST_CASE("reset_selections removes persisted selection keys only", "[AppConfig][AppConfigExtended]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    source.set("presets", PRESET_PRINT_NAME, "Quality");
    source.set("presets", PRESET_FILAMENT_NAME, "PLA");
    source.set("presets", PRESET_PRINTER_NAME, "Printer A");
    source.set("presets", "sla_print", "SLA Quality");
    source.set("presets", "sla_material", "SLA Resin");
    source.set("presets", "physical_printer", "Printer A / LAN");
    source.set("presets", "keep_this", "retained");

    source.reset_selections();
    REQUIRE(source.get("presets", PRESET_PRINT_NAME).empty());
    REQUIRE(source.get("presets", PRESET_FILAMENT_NAME).empty());
    REQUIRE(source.get("presets", PRESET_PRINTER_NAME).empty());
    REQUIRE(source.get("presets", "sla_print").empty());
    REQUIRE(source.get("presets", "sla_material").empty());
    REQUIRE(source.get("presets", "physical_printer").empty());
    REQUIRE(source.get("presets", "keep_this") == "retained");

    source.save();
    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get("presets", "keep_this") == "retained");
    REQUIRE(loaded.get("presets", PRESET_PRINTER_NAME).empty());
}


} // namespace appconfig_extended_contracts

TEST_CASE("Directory history excludes the shapes gallery and persists export fallbacks",
          "[AppConfig][AppConfigPreferences]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    const std::string settings = (scoped_dir.path() / "settings").string();
    const std::string models = (scoped_dir.path() / "models").string();
    const std::string exports = (scoped_dir.path() / "exports").string();
    const std::string backups = (scoped_dir.path() / "backups").string();
    const std::string gallery = custom_shapes_dir();

    REQUIRE(source.get_last_dir().empty());
    REQUIRE(source.get_last_backup_dir().empty());
    REQUIRE(source.get_last_output_dir(exports) == exports);
    source.update_config_dir(settings);
    REQUIRE(source.get_last_dir() == settings);
    source.update_skein_dir(models);
    REQUIRE(source.get_last_dir() == models);
    source.update_skein_dir(gallery);
    REQUIRE(source.get_last_dir() == models);
    REQUIRE(source.get("recent", "last_opened_folder") == models);
    REQUIRE(source.get("recent", "settings_folder") == settings);
    REQUIRE(source.get_last_output_dir(gallery) == models);

    source.set("recent", "last_opened_folder", std::string());
    REQUIRE(source.get_last_dir() == settings);
    REQUIRE(source.get_last_output_dir(gallery) == settings);
    source.update_last_output_dir(exports);
    REQUIRE(source.get_last_output_dir(gallery) == exports);
    REQUIRE(source.get_last_output_dir(models, true) == exports);

    // Updating the backup directory saves all pending preferences immediately.
    source.update_last_backup_dir(backups);
    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get_last_dir() == settings);
    REQUIRE(loaded.get_last_output_dir(models) == exports);
    REQUIRE(loaded.get_last_backup_dir() == backups);
}

TEST_CASE("Copied vendor selections remain independent of their source",
          "[AppConfig][AppConfigPreferences]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    source.set_variant("Vendor A", "Model A", "0.4", true);
    source.set_variant("Vendor A", "Model A", "0.6", true);
    source.set_variant("Vendor B", "Model B", "0.8", true);
    const AppConfig::VendorMap expected = source.vendors();

    AppConfig copied;
    copied.set_variant("Old Vendor", "Old Model", "0.2", true);
    copied.set_vendors(source);
    source.set_variant("Vendor A", "Model A", "0.4", false);
    source.set_variant("Vendor B", "Model B", "1.0", true);
    REQUIRE(copied.vendors() == expected);
    REQUIRE_FALSE(source.vendors() == expected);
    copied.save();

    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.vendors() == expected);
    REQUIRE_FALSE(loaded.get_variant("Old Vendor", "Old Model", "0.2"));
}

TEST_CASE("Custom palette updates retain color order after reload",
          "[AppConfig][AppConfigPreferences]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    REQUIRE(source.get_custom_color_from_config().empty());
    source.save_custom_color_to_config({});
    REQUIRE(source.get_custom_color_from_config().empty());

    const std::vector<std::string> initial {"#112233", "#AABBCC"};
    // A full palette, as the colour dialogs write it (16 entries), so entries
    // past the tenth must still come back in insertion order.
    std::vector<std::string> updated;
    for (const char digit : std::string("0123456789ABCDEF"))
        updated.push_back(std::string("#0000") + digit + "0");
    source.save_custom_color_to_config(initial);
    REQUIRE(source.get_custom_color_from_config() == initial);
    source.save_custom_color_to_config(updated);
    REQUIRE(source.get_custom_color_from_config() == updated);
    source.save();

    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get_custom_color_from_config() == updated);
}

TEST_CASE("Nozzle volume preferences update one printer without changing another",
          "[AppConfig][AppConfigPreferences]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig source;
    REQUIRE(source.get_nozzle_volume_types_from_config("Printer A").empty());
    source.save_nozzle_volume_types_to_config("Printer A", "0;1");
    source.save_nozzle_volume_types_to_config("Printer B", "1;0;1");
    source.save_nozzle_volume_types_to_config("Printer A", "1;1");
    REQUIRE(source.get_nozzle_volume_types_from_config("Printer A") == "1;1");
    REQUIRE(source.get_nozzle_volume_types_from_config("Printer B") == "1;0;1");
    REQUIRE(source.get_nozzle_volume_types_from_config("Unknown Printer").empty());
    source.save();

    AppConfig loaded;
    REQUIRE(loaded.load().empty());
    REQUIRE(loaded.get_nozzle_volume_types_from_config("Printer A") == "1;1");
    REQUIRE(loaded.get_nozzle_volume_types_from_config("Printer B") == "1;0;1");
    REQUIRE(loaded.get_nozzle_volume_types_from_config("Unknown Printer").empty());
}

TEST_CASE("AppConfig normalizes language codes", "[AppConfig][AppConfigPreferences][AppConfigLanguage]")
{
    AppConfig config;
    const auto [language, expected] = GENERATE(
        std::make_pair(std::string("zh_CN"), std::string("zh-cn")),
        std::make_pair(std::string("en_US"), std::string("en")),
        std::make_pair(std::string("x"), std::string("x")),
        std::make_pair(std::string(), std::string()));
    config.set("language", language);
    REQUIRE(config.get_language_code() == expected);
}

TEST_CASE("AppConfig uses the stable HMS host", "[AppConfig][AppConfigPreferences]")
{
    AppConfig config;
    const std::string environment = GENERATE(std::string(ENV_DEV_HOST), std::string(ENV_QAT_HOST),
                                             std::string(ENV_PRE_HOST), std::string(ENV_PRODUCT_HOST));
    config.set("iot_environment", environment);
    REQUIRE(config.get_hms_host() == "e.bambulab.com");
}

TEST_CASE("AppConfig gates stealth mode on setup completion", "[AppConfig][AppConfigPreferences][AppConfigStealth]")
{
    AppConfig config;
    config.set_bool("stealth_mode", false);
    REQUIRE(config.get_stealth_mode());

    config.set("firstguide", "finish", true);
    REQUIRE_FALSE(config.get_stealth_mode());

    config.set_bool("stealth_mode", true);
    REQUIRE(config.get_stealth_mode());
}

TEST_CASE("AppConfig reads login panel visibility", "[AppConfig][AppConfigPreferences]")
{
    AppConfig config;
    const bool hidden = GENERATE(false, true);
    config.set_bool("hide_login_side_panel", hidden);
    REQUIRE(config.get_hide_login_side_panel() == hidden);
}

TEST_CASE("AppConfig maps region names to country codes", "[AppConfig][AppConfigPreferences][AppConfigRegion]")
{
    AppConfig config;
    const auto [region, country] = GENERATE(
        std::make_pair(std::string("CHN"), std::string("CN")),
        std::make_pair(std::string("China"), std::string("CN")),
        std::make_pair(std::string("USA"), std::string("US")),
        std::make_pair(std::string("Asia-Pacific"), std::string("Others")),
        std::make_pair(std::string("Europe"), std::string("US")),
        std::make_pair(std::string("North America"), std::string("US")),
        std::make_pair(std::string("Unknown"), std::string("Others")),
        std::make_pair(std::string(), std::string("Others")));
    config.set("region", region);
    REQUIRE(config.get_region() == region);
    REQUIRE(config.get_country_code() == country);
}

TEST_CASE("AppConfig identifies engineering environments", "[AppConfig][AppConfigPreferences]")
{
    AppConfig config;
    const auto [environment, engineering] = GENERATE(
        std::make_pair(std::string(ENV_DEV_HOST), true),
        std::make_pair(std::string(ENV_QAT_HOST), true),
        std::make_pair(std::string(ENV_PRE_HOST), true),
        std::make_pair(std::string(ENV_PRODUCT_HOST), false),
        std::make_pair(std::string("unknown"), false));
    config.set("iot_environment", environment);
    REQUIRE(config.is_engineering_region() == engineering);
}

TEST_CASE("AppConfig round-trips network update state", "[AppConfig][AppConfigPreferences]")
{
    AppConfig config;
    REQUIRE(config.get_network_plugin_version().empty());
    config.set_network_plugin_version("02.01.03.04");
    REQUIRE(config.get_network_plugin_version() == "02.01.03.04");

    const bool prompts_disabled = GENERATE(false, true);
    config.set_network_update_prompt_disabled(prompts_disabled);
    REQUIRE(config.is_network_update_prompt_disabled() == prompts_disabled);

    config.set_remind_network_update_later(true);
    REQUIRE(config.should_remind_network_update_later());
    config.clear_remind_network_update_later();
    REQUIRE_FALSE(config.should_remind_network_update_later());
}

TEST_CASE("AppConfig resolves endpoint overrides", "[AppConfig][AppConfigPreferences]")
{
    AppConfig config;
    REQUIRE(config.version_check_url() == "https://check-version.orcaslicer.com/latest");
    REQUIRE(config.profile_update_url() == "https://check-version.orcaslicer.com/profile");

    config.set("version_check_url", "https://example.invalid/version");
    config.set("orca_updater_url", "https://example.invalid/profile");
    REQUIRE(config.version_check_url() == "https://example.invalid/version");
    REQUIRE(config.profile_update_url() == "https://example.invalid/profile");
}

TEST_CASE("AppConfig resolves endpoint overrides and config existence", "[AppConfig][AppConfigPreferences]")
{
    ScopedAppConfigDataDir scoped_dir;
    AppConfig config;

    REQUIRE_FALSE(config.exists());
    REQUIRE(config.version_check_url() == "https://check-version.orcaslicer.com/latest");
    REQUIRE(config.profile_update_url() == "https://check-version.orcaslicer.com/profile");

    config.set("version_check_url", "https://example.invalid/version");
    config.set("orca_updater_url", "https://example.invalid/profile");
    REQUIRE(config.version_check_url() == "https://example.invalid/version");
    REQUIRE(config.profile_update_url() == "https://example.invalid/profile");

    config.save();
    REQUIRE(config.exists());
}

TEST_CASE("Favorite sparse infill patterns start with common patterns and keep their order", "[AppConfig]")
{
    AppConfig config;
    CHECK_FALSE(config.get_favorite_sparse_infill_patterns().empty());
    for (const std::string& pattern : config.get_favorite_sparse_infill_patterns())
        CHECK(print_config_def.get("sparse_infill_pattern")->has_enum_value(pattern));
    config.set_favorite_sparse_infill_patterns({"gyroid", "tpmsd", "lightning"});
    CHECK(config.get_favorite_sparse_infill_patterns() == std::vector<std::string>{"gyroid", "tpmsd", "lightning"});
    config.set_favorite_sparse_infill_patterns({});
    CHECK(config.get_favorite_sparse_infill_patterns().empty());
}

TEST_CASE("peek_bool reads an app boolean from a saved configuration without loading it", "[AppConfig]")
{
    ScopedDataDir data_dir("peek-bool");
    save_main_thread_id();
    AppConfig config;
    config.set_bool("prefer_discrete_gpu", true);
    config.save();
    const std::string dir = data_dir.dir.string();

    CHECK(AppConfig::peek_bool(dir, "prefer_discrete_gpu"));
    CHECK_FALSE(AppConfig::peek_bool(dir, "no_such_key"));

    config.set_bool("prefer_discrete_gpu", false);
    config.save();
    CHECK_FALSE(AppConfig::peek_bool(dir, "prefer_discrete_gpu"));
}

TEST_CASE("peek_bool accepts the legacy spellings and tolerates a bad or missing file", "[AppConfig]")
{
    ScopedTemporaryDir tmp("orca-peek-bool");
    // Each case gets its own data dir holding an editor configuration with the given text.
    const auto write = [&tmp](const std::string &name, const std::string &text) {
        const std::string dir = (tmp.path() / name).string();
        boost::filesystem::create_directory(dir);
        std::ofstream(AppConfig::config_path(dir, AppConfig::EAppMode::Editor)) << text;
        return dir;
    };

    CHECK(AppConfig::peek_bool(write("one", R"({"app":{"k":"1"}})"), "k"));
    CHECK(AppConfig::peek_bool(write("true", R"({"app":{"k":"true"}})"), "k"));
    CHECK_FALSE(AppConfig::peek_bool(write("zero", R"({"app":{"k":"0"}})"), "k"));
    CHECK_FALSE(AppConfig::peek_bool(write("noapp", R"({"k":true})"), "k"));
    CHECK_FALSE(AppConfig::peek_bool(write("broken", "{not json"), "k"));
    CHECK_FALSE(AppConfig::peek_bool((tmp.path() / "missing").string(), "k"));
}

TEST_CASE("A configuration without the checksum line loads", "[AppConfig][Regression]")
{
    ScopedDataDir data_dir("no-checksum");
    // A person or a tool editing the file drops the checksum line, often with the newline after the closing brace.
    const std::string ending = GENERATE("", "\n");
    std::ofstream(AppConfig::config_path(data_dir.dir.string(), AppConfig::EAppMode::Editor), std::ios::binary)
        << R"({"app":{"k":"v"}})" << ending;

    AppConfig config;
    REQUIRE(config.load().empty());
    CHECK(config.get("k") == "v");
}

#ifdef _WIN32
// Only Windows saves the checksum line, and a backup to restore a corrupted configuration from.
TEST_CASE("A corrupted configuration is restored from a backup whose checksum matches", "[AppConfig]")
{
    ScopedDataDir data_dir("restore-backup");
    save_main_thread_id();
    AppConfig saved;
    saved.set("k", "v");
    saved.save();
    std::ofstream(saved.config_path(), std::ios::binary) << "{not json";

    AppConfig config;
    REQUIRE(config.load().empty());
    CHECK(config.get("k") == "v");
}

TEST_CASE("A backup without the checksum line is not restored", "[AppConfig][Regression]")
{
    ScopedDataDir data_dir("unverified-backup");
    const std::string path = AppConfig::config_path(data_dir.dir.string(), AppConfig::EAppMode::Editor);
    std::ofstream(path, std::ios::binary) << "{not json";
    const std::string ending = GENERATE("", "\n");
    std::ofstream(path + ".bak", std::ios::binary) << R"({"app":{"k":"v"}})" << ending;

    AppConfig config;
    CHECK_FALSE(config.load().empty());
    CHECK(config.get("k").empty());
}
#endif

TEST_CASE("AppConfig keeps only the preview drag modes it knows", "[AppConfig]") {
    AppConfig config;
    const std::string key = "preview_reduced_detail_mode";

    SECTION("a missing value becomes off") {
        config.set_defaults();
        REQUIRE(config.get(key) == "off");
    }

    SECTION("a known mode is kept") {
        const std::string mode = GENERATE("off", "solid", "shell");
        config.set(key, mode);
        config.set_defaults();
        REQUIRE(config.get(key) == mode);
    }

    SECTION("an unknown mode falls back to off") {
        const std::string mode = GENERATE("layers", "outer_walls", "");
        config.set(key, mode);
        config.set_defaults();
        REQUIRE(config.get(key) == "off");
    }
}

TEST_CASE("Signing in releases the pre-wizard stealth default", "[AppConfig]") {
    AppConfig config;
    CHECK(config.get_stealth_mode());

    config.set_cloud_logged_in(true);
    CHECK_FALSE(config.get_stealth_mode());
}

TEST_CASE("The Stealth mode setting stays on after sign-in", "[AppConfig]") {
    AppConfig config;
    config.set("app", "stealth_mode", true);
    config.set_cloud_logged_in(true);

    CHECK(config.get_stealth_mode());
}
