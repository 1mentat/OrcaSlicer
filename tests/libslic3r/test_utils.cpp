#include <boost/filesystem/path.hpp>
#include <boost/filesystem/directory.hpp>
#include <boost/filesystem/operations.hpp>
#include <boost/filesystem/file_status.hpp>
#include <catch2/catch_all.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_message.hpp>
#include "libslic3r/Exception.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r_version.h"

#include "test_utils.hpp"

#include <boost/filesystem.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <ios>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <system_error>
#include <tuple>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>      // open
#include <unistd.h>     // getuid, close
#endif

using namespace Slic3r;

TEST_CASE("per_user_temp_dir composes a per-user temp root", "[utils]") {
    const std::string base = "/tmp";

    SECTION("an empty id returns base unchanged") {
        REQUIRE(per_user_temp_dir(base, "") == base);
    }
    SECTION("a non-empty id is appended at the top level") {
        REQUIRE(per_user_temp_dir(base, "1000") == base + "/orcaslicer_1000");
    }
    SECTION("distinct ids produce distinct roots") {
        REQUIRE(per_user_temp_dir(base, "1000") != per_user_temp_dir(base, "1001"));
    }
}

TEST_CASE("per_user_temp_id follows the platform contract", "[utils]") {
    const std::string id = per_user_temp_id();

    SECTION("stable across calls") {
        REQUIRE(per_user_temp_id() == id);
    }
#ifdef _WIN32
    SECTION("empty on Windows (its temp dir is already per-user)") {
        REQUIRE(id.empty());
    }
#else
    SECTION("the current uid on Linux/macOS") {
        REQUIRE_FALSE(id.empty());
        REQUIRE(id == std::to_string(static_cast<unsigned long>(::getuid())));
    }
#endif
}

// The end-to-end contract callers depend on: the temp root is left alone on
// Windows and isolated per user on Linux/macOS.
TEST_CASE("per-user temp root is unchanged on Windows, isolated elsewhere", "[utils]") {
    const std::string base = "/tmp";
    const std::string root = per_user_temp_dir(base, per_user_temp_id());
#ifdef _WIN32
    REQUIRE(root == base);
#else
    REQUIRE(root != base);
    REQUIRE_THAT(root, Catch::Matchers::StartsWith(base + "/orcaslicer_"));
#endif
}

TEST_CASE("write_file_atomically replaces the target and leaves no temporary file", "[utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "preset.json";

    REQUIRE_FALSE(write_file_atomically(target.string(), "first"));
    REQUIRE_FALSE(write_file_atomically(target.string(), "second"));

    std::string content;
    load_string_file(target, content);
    REQUIRE(content == "second");
    size_t entries = 0;
    for (auto &entry : boost::filesystem::directory_iterator(dir.path())) {
        (void) entry;
        ++entries;
    }
    REQUIRE(entries == 1);
}

TEST_CASE("write_file_atomically reports a missing directory and writes nothing", "[utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "missing" / "preset.json";

    const std::error_code ec = write_file_atomically(target.string(), "x");
    REQUIRE(ec == std::errc::no_such_file_or_directory);
    REQUIRE_FALSE(boost::filesystem::exists(target));
}

#ifndef _WIN32
// The read-only bit on a directory stops file creation only on POSIX.
TEST_CASE("write_file_atomically writes in place when no temporary can be created beside an existing target", "[utils]") {
    if (::geteuid() == 0)
        SKIP("a read-only directory does not stop root");
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "preset.json";
    REQUIRE_FALSE(write_file_atomically(target.string(), "first"));
    boost::filesystem::permissions(dir.path(), boost::filesystem::owner_read | boost::filesystem::owner_exe);

    const std::error_code replaced = write_file_atomically(target.string(), "second");
    const std::error_code created  = write_file_atomically((dir.path() / "new.json").string(), "x");
    // Restored before any assertion, so a failure never leaves an unremovable directory behind.
    boost::filesystem::permissions(dir.path(), boost::filesystem::owner_all);

    REQUIRE_FALSE(replaced);
    REQUIRE(created == std::errc::permission_denied);
    std::string content;
    load_string_file(target, content);
    REQUIRE(content == "second");
}
#endif

TEST_CASE("write_file_atomically keeps bytes intact in binary mode", "[utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "blob.bin";
    const std::string bytes("a\r\nb\0c", 6);

    REQUIRE_FALSE(write_file_atomically(target.string(), bytes, /*binary=*/true));
    REQUIRE(boost::filesystem::file_size(target) == bytes.size());
}

#ifndef _WIN32
TEST_CASE("write_file_atomically writes through a symlink and keeps the target's permissions", "[utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path real = dir.path() / "real.json";
    const boost::filesystem::path link = dir.path() / "link.json";
    REQUIRE_FALSE(write_file_atomically(real.string(), "first"));
    boost::filesystem::permissions(real, boost::filesystem::owner_read | boost::filesystem::owner_write);
    boost::filesystem::create_symlink(real, link);

    REQUIRE_FALSE(write_file_atomically(link.string(), "second"));

    REQUIRE(boost::filesystem::is_symlink(boost::filesystem::symlink_status(link)));
    std::string content;
    load_string_file(real, content);
    REQUIRE(content == "second");

    REQUIRE_FALSE(write_file_atomically(real.string(), "third"));
    const auto perms = boost::filesystem::status(real).permissions() & boost::filesystem::all_all;
    REQUIRE(perms == (boost::filesystem::owner_read | boost::filesystem::owner_write));
}
#endif

TEST_CASE("write_file_atomically survives two threads writing one target", "[utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "shared.json";
    const std::string a(20000, 'a'), b(20000, 'b');

    std::thread other([&] {
        for (int i = 0; i < 50; ++i)
            write_file_atomically(target.string(), a);
    });
    for (int i = 0; i < 50; ++i)
        write_file_atomically(target.string(), b);
    other.join();

    std::string content;
    load_string_file(target, content);
    const bool whole = content == a || content == b;
    REQUIRE(whole);
    // No temporary may be left; a scanner on Windows may briefly hold the old
    // file under another name, so only the temporaries are counted.
    size_t temporaries = 0;
    for (auto &entry : boost::filesystem::directory_iterator(dir.path()))
        if (entry.path().extension() == ".tmp")
            ++temporaries;
    REQUIRE(temporaries == 0);
}

TEST_CASE("copy_file reports the OS error when the destination cannot be written", "[utils]") {
    ScopedTemporaryFile source(".txt");
    {
        std::ofstream ofs(source.string(), std::ios::binary);
        ofs << "orca";
    }
    REQUIRE(boost::filesystem::exists(source.path()));

    // A directory that was never created, so the copy fails on every platform.
    const boost::filesystem::path destination = source.path().parent_path() / "orca-missing-dir" / "copy.txt";
    REQUIRE_FALSE(boost::filesystem::exists(destination.parent_path()));

    std::string error_message;
    REQUIRE(copy_file(source.string(), destination.string(), error_message) == FAIL_COPY_FILE);
    REQUIRE_FALSE(error_message.empty());

#ifdef _WIN32
    // The Windows branch formats GetLastError() itself. Writing that as
    // "Error: " + errCode adds an integer to a string literal, which indexes into the
    // literal instead of appending and runs off its end for any code above 7.
    const std::string prefix = "Error: ";
    REQUIRE(error_message.rfind(prefix, 0) == 0);

    const std::string code = error_message.substr(prefix.size());
    REQUIRE_FALSE(code.empty());
    REQUIRE(std::all_of(code.begin(), code.end(), [](unsigned char c) { return std::isdigit(c) != 0; }));
#endif // _WIN32
}

TEST_CASE("A resolved input path still names the same file after the working directory changes", "[utils]") {
    ScopedTemporaryFile model(".3mf");
    { std::ofstream out(model.string()); out << "3mf"; }
    const std::string name = model.path().filename().string();

    // Resolve the bare name from the directory holding the file, then move away from it. The guard
    // restores the directory the test started in, wherever this leaves it.
    ScopedWorkingDirectory cwd(model.path().parent_path());
    const std::string resolved = resolve_cli_input_path(name);
    boost::filesystem::current_path(boost::filesystem::path(TEST_DATA_DIR));

    REQUIRE(boost::filesystem::exists(resolved));
    REQUIRE(boost::filesystem::equivalent(resolved, model.path()));
    // Control: the bare name finds nothing from here, so resolving it this late would have failed.
    REQUIRE_FALSE(boost::filesystem::exists(name));
}

TEST_CASE("resolve_cli_input_path completes a relative path against the working directory", "[utils]") {
    ScopedWorkingDirectory cwd(boost::filesystem::temp_directory_path());
    // Read back rather than reusing temp_directory_path(): changing to it resolves any symlink.
    const boost::filesystem::path here = boost::filesystem::current_path();

    SECTION("a bare name") {
        REQUIRE(resolve_cli_input_path("model.3mf") == (here / "model.3mf").make_preferred().string());
    }
    SECTION("a ./ prefix is dropped") {
        REQUIRE(resolve_cli_input_path("./model.3mf") == (here / "model.3mf").make_preferred().string());
    }
    SECTION("a ../ traversal is collapsed") {
        REQUIRE(resolve_cli_input_path("../model.3mf") == (here.parent_path() / "model.3mf").make_preferred().string());
    }
}

TEST_CASE("resolve_cli_input_path leaves inputs that must not be completed unchanged", "[utils]") {
    SECTION("an absolute path") {
        const boost::filesystem::path absolute = (boost::filesystem::temp_directory_path() / "model.3mf").make_preferred();
        REQUIRE(resolve_cli_input_path(absolute.string()) == absolute.string());
    }
#ifdef _WIN32
    // Every absolute form Windows accepts opens today, so each must come back byte for byte:
    // normalizing them would rewrite the forward slashes and rebuild the \\?\ and UNC prefixes.
    SECTION("an absolute Windows path of any form") {
        for (const std::string absolute : {R"(C:\models\model.3mf)",
                                           R"(C:/models/model.3mf)",
                                           R"(\\server\share\model.3mf)",
                                           R"(\\?\C:\models\model.3mf)"})
            REQUIRE(resolve_cli_input_path(absolute) == absolute);
    }
#endif
    // These are downloaded rather than opened, and completing one would produce a path, not a URL.
    SECTION("a custom open protocol URL") {
        for (const std::string url : {"orcaslicer://open/?file=https://example.com/model.3mf",
                                      "prusaslicer://open/?file=https://example.com/model.3mf",
                                      "bambustudio://open/?file=https://example.com/model.3mf",
                                      "cura://open/?file=https://example.com/model.3mf"})
            REQUIRE(resolve_cli_input_path(url) == url);
    }
    SECTION("an empty argument") {
        REQUIRE(resolve_cli_input_path("").empty());
    }
}

TEST_CASE("sanitize_file_basename keeps only a plain file name from an untrusted name", "[Utils]") {
    const std::string unicode = "\xe6\xa8\xa1\xe5\x9e\x8b \xc3\xa9t\xc3\xa9.3mf"; // UTF-8 CJK and accented Latin
    const auto [input, expected] = GENERATE_COPY(table<std::string, std::string>({
        {"normal.3mf", "normal.3mf"},
        {"../../x.3mf", "x.3mf"},
        {"..\\..\\x.3mf", "x.3mf"},
        {"C:\\x.3mf", "x.3mf"},
        {"C:x.3mf", "C_x.3mf"},
        {"/etc/x", "x"},
        {"a/b\\c.gcode", "c.gcode"},
        {"x:stream", "x_stream"}, // no NTFS alternate data stream
        {"x.", "x."},
        {".3mf", ".3mf"},
        {unicode, unicode},
    }));
    CAPTURE(input);
    CHECK(sanitize_file_basename(input) == expected);
}

TEST_CASE("sanitize_file_basename rejects names that do not name a file", "[Utils]") {
    const std::string input = GENERATE(as<std::string>{}, "", ".", "..", "../..", "dir/", "..\\", " ", ". .", "...");
    CAPTURE(input);
    CHECK(sanitize_file_basename(input).empty());
}

namespace {
void touch(const boost::filesystem::path &path) { std::ofstream(path.string()) << "existing"; }
std::string file_contents(const boost::filesystem::path &path)
{
    std::ifstream file(path.string(), std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
}
} // namespace

TEST_CASE("find_unused_filename keeps a name nothing uses", "[Utils]") {
    ScopedTemporaryDir dir;
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), "model.3mf", {}, name));
    CHECK(name == "model.3mf");
}

TEST_CASE("find_unused_filename versions a name an existing file uses", "[Utils]") {
    ScopedTemporaryDir dir;
    touch(dir.path() / "model.3mf");
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), "model.3mf", {}, name));
    CHECK(name == "model(1).3mf");
}

TEST_CASE("find_unused_filename versions a name that maps onto an existing file once sanitized", "[Utils]") {
    ScopedTemporaryDir dir;
    touch(dir.path() / "my_model.3mf");
    const std::string input = GENERATE(as<std::string>{}, "my?model.3mf", "my:model.3mf", "my*model.3mf");
    CAPTURE(input);
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), input, {}, name));
    CHECK(name == "my_model(1).3mf");
    CHECK(file_contents(dir.path() / "my_model.3mf") == "existing");
}

TEST_CASE("find_unused_filename treats the marker of another download as used", "[Utils]") {
    ScopedTemporaryDir dir;
    touch(download_marker_path(dir.path(), "model.3mf"));
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), "model.3mf", {}, name));
    CHECK(name == "model(1).3mf");
}

TEST_CASE("find_unused_filename ignores the marker of the download asking", "[Utils]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path own_marker = download_marker_path(dir.path(), "model.3mf");
    touch(own_marker);
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), "model.3mf", own_marker, name));
    CHECK(name == "model.3mf");
}

TEST_CASE("find_unused_filename gives up after 999 versions", "[Utils]") {
    ScopedTemporaryDir dir;
    touch(dir.path() / "model.3mf");
    for (int version = 1; version < 999; ++version)
        touch(dir.path() / ("model(" + std::to_string(version) + ").3mf"));
    std::string name;
    REQUIRE(find_unused_filename(dir.path(), "model.3mf", {}, name));
    CHECK(name == "model(999).3mf");

    touch(dir.path() / name);
    REQUIRE_FALSE(find_unused_filename(dir.path(), "model.3mf", {}, name));
    CHECK(name == "model(999).3mf");
}

TEST_CASE("is_path_within_root accepts a root given with a trailing separator", "[utils]") {
    ScopedTemporaryDir tmp;
    const std::string root = tmp.path().string();
    const std::string with_separator = GENERATE_COPY(root + "/", root + std::string(1, static_cast<char>(boost::filesystem::path::preferred_separator)));

    CAPTURE(with_separator);
    CHECK(is_path_within_root("vendor.json", with_separator));
    CHECK(is_path_within_root("vendor/machine/printer.json", with_separator));
    CHECK_FALSE(is_path_within_root("../vendor.json", with_separator));
}

TEST_CASE("is_path_within_root treats Windows-specific name forms the same on every platform", "[utils]") {
    ScopedTemporaryDir tmp;

    SECTION("names ending in dots or spaces stay inside the root") {
        const std::string name = GENERATE(std::string("name."), std::string("name "), std::string("dir./file.json"), std::string("dir /file.json"));
        CAPTURE(name);
        CHECK(is_path_within_root(name, tmp.path()));
    }
    SECTION("drive-relative names are rejected") {
        const std::string name = GENERATE(std::string("C:x"), std::string("c:x/y.json"), std::string("C:"));
        CAPTURE(name);
        CHECK_FALSE(is_path_within_root(name, tmp.path()));
    }
}

TEST_CASE("is_path_within_root rejects a name with an embedded NUL", "[utils]") {
    ScopedTemporaryDir tmp;
    // The filesystem calls stop at the NUL, so they would act on a different path than the one checked.
    const std::string name = GENERATE(std::string("..\0", 3), std::string("..\0x/file.json", 14), std::string("sub/..\0x", 8),
                                      std::string("file.json\0", 10), std::string("\0file.json", 10));
    CAPTURE(name.size());
    CHECK_FALSE(is_path_within_root(name, tmp.path()));
}

TEST_CASE("is_symlink_target_within_root accepts relative targets that stay inside the root", "[utils]") {
    ScopedTemporaryDir tmp;
    const auto [link, target] = GENERATE(std::make_pair(std::string("Versions/Current"), std::string("A")),
                                         std::make_pair(std::string("Foo.framework/Foo"), std::string("Versions/Current/Foo")),
                                         std::make_pair(std::string("libfoo.so"), std::string("libfoo.so.1")),
                                         std::make_pair(std::string("a/b/link"), std::string("c/d")));
    CAPTURE(link, target);
    CHECK(is_symlink_target_within_root(link, target, tmp.path()));
}

TEST_CASE("is_symlink_target_within_root rejects absolute targets and targets that climb out", "[utils]") {
    ScopedTemporaryDir tmp;
    const std::string outside = (tmp.path().parent_path() / "outside").generic_string();
    const auto [link, target] = GENERATE_COPY(std::make_pair(std::string("sub/link"), outside),
                                              std::make_pair(std::string("sub/link"), std::string("/etc/passwd")),
                                              std::make_pair(std::string("sub/link"), std::string("\\outside")),
                                              std::make_pair(std::string("sub/link"), std::string("C:/outside")),
                                              std::make_pair(std::string("sub/link"), std::string("C:outside")),
                                              std::make_pair(std::string("sub/link"), std::string("")),
                                              std::make_pair(std::string("link"), std::string("..")),
                                              std::make_pair(std::string("link"), std::string("../outside")),
                                              std::make_pair(std::string("sub/link"), std::string("../../outside")),
                                              std::make_pair(std::string("sub/link"), std::string("x/../../../outside")),
                                              std::make_pair(std::string("sub/link"), std::string("..\\..\\outside")),
                                              // symlink() stops at the NUL, so this target would be created as "..".
                                              std::make_pair(std::string("link"), std::string("..\0", 3)));
    CAPTURE(link, target);
    CHECK_FALSE(is_symlink_target_within_root(link, target, tmp.path()));
}

#ifndef _WIN32
TEST_CASE("is_symlink_target_within_root rejects a target that passes through a symlink leading out", "[utils]") {
    ScopedTemporaryDir tmp;
    const boost::filesystem::path root    = tmp.path() / "root";
    const boost::filesystem::path outside = tmp.path() / "outside";
    boost::filesystem::create_directories(root);
    boost::filesystem::create_directories(outside);
    boost::filesystem::create_symlink(outside, root / "out");

    CHECK_FALSE(is_symlink_target_within_root("link", "out/lib.so", root));
    CHECK(is_symlink_target_within_root("link", "in/lib.so", root));
}
#endif

TEST_CASE("is_absolute_path_within_root accepts only entries inside the root", "[utils]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir outer;
    const fs::path root = outer.path() / "Auxiliaries";
    fs::create_directories(root / "Others");
    const fs::path inside = root / "Others" / "note.txt";
    const fs::path outside = outer.path() / "secret.txt";
    std::ofstream(inside.string()) << "inside";
    std::ofstream(outside.string()) << "outside";

    SECTION("a file inside the root") {
        REQUIRE(is_absolute_path_within_root(inside, root));
    }
    SECTION("a path inside the root whose file does not exist yet") {
        REQUIRE(is_absolute_path_within_root(root / "Others" / "missing.txt", root));
    }
    SECTION("the root itself") {
        REQUIRE_FALSE(is_absolute_path_within_root(root, root));
    }
    SECTION("a parent-directory escape spelled under the root") {
        REQUIRE_FALSE(is_absolute_path_within_root(root / "Others" / ".." / ".." / "secret.txt", root));
    }
    SECTION("an absolute path elsewhere") {
        REQUIRE_FALSE(is_absolute_path_within_root(outside, root));
    }
    SECTION("a sibling directory sharing the root's name as a prefix") {
        const fs::path sibling = outer.path() / "Auxiliaries2" / "note.txt";
        REQUIRE_FALSE(is_absolute_path_within_root(sibling, root));
    }
    SECTION("a relative path") {
        REQUIRE_FALSE(is_absolute_path_within_root(fs::path("Others") / "note.txt", root));
    }
    SECTION("an empty path") {
        REQUIRE_FALSE(is_absolute_path_within_root(fs::path(), root));
    }
#ifndef _WIN32
    // Creating symlinks on Windows needs elevated rights or developer mode.
    SECTION("a symlink inside the root that points outside") {
        const fs::path link = root / "Others" / "link.txt";
        fs::create_symlink(outside, link);
        REQUIRE_FALSE(is_absolute_path_within_root(link, root));
    }
#endif
}

TEST_CASE("is_safe_to_open_file_name accepts plain documents, images and models", "[utils]") {
    const std::string safe = GENERATE(as<std::string>{},
        "Manual.pdf", "BOM.xlsx", "BOM.csv", "guide.docx", "notes.txt", "README.md", "photo.JPG", "render.png",
        "assembly.step", "part.stl", "project.3mf", "drawing.dxf", "build.mp4", "setup.exe.pdf", ".pdf");
    INFO(safe);
    CHECK(is_safe_to_open_file_name(safe));
}

TEST_CASE("is_safe_to_open_file_name rejects programs and anything it does not know", "[utils]") {
    const std::string unsafe = GENERATE(as<std::string>{},
        "setup.exe", "SETUP.EXE", "Manual.pdf.exe", "run.bat", "shortcut.lnk", "site.url", "script.ps1", "help.chm",
        "tool.jar", "script.py", "Install.command", "install.sh", "launcher.desktop", "Printer.AppImage",
        // Documents that can carry macros or scripts.
        "BOM.xls", "BOM.xlsm", "guide.doc", "guide.docm", "sheet.ods", "page.html", "logo.svg", "bundle.zip",
        // No extension, an unknown one, or a name the desktop would read differently.
        "readme", "pdf", "data.xyz", "", "...", "Manual.pdf.", "Manual.pdf ", "setup.exe:note.txt", "dir.pdf/readme");
    INFO(unsafe);
    CHECK_FALSE(is_safe_to_open_file_name(unsafe));
}

TEST_CASE("ascii_iequals compares ASCII letters regardless of case", "[Utils]") {
    CHECK(ascii_iequals("set_velocity_limit", "SET_VELOCITY_LIMIT"));
    CHECK(ascii_iequals("G28", "g28"));
    CHECK(ascii_iequals("", ""));
    CHECK_FALSE(ascii_iequals("G28", "G29"));
    CHECK_FALSE(ascii_iequals("G2", "G28"));
    CHECK_FALSE(ascii_iequals("G28", "G2"));
    // Non-letters 0x20 apart are not equal.
    CHECK_FALSE(ascii_iequals("[", "{"));
    CHECK_FALSE(ascii_iequals("@", "`"));
}

namespace {
// Checks one-based layers 1..last against the layers a pattern must select.
void check_layer_pattern(const std::string &pattern, const std::set<int> &one_based, int last = 20)
{
    for (int n = 1; n <= last; ++n) {
        INFO("pattern=" << pattern << ", layer=" << n);
        CHECK(check_layer_id_pattern(pattern, n - 1) == (one_based.count(n) != 0));
    }
}
} // namespace

TEST_CASE("Layer patterns use one-based interval starts and repeat bounded spans", "[utils]") {
    check_layer_pattern("5", {5, 10, 15, 20});
    check_layer_pattern("5#2", {5, 6, 10, 11, 15, 16, 20});
    check_layer_pattern("5#", {5, 10, 15, 20});
    check_layer_pattern("1", {1, 2, 3, 4, 5}, 5);
    check_layer_pattern("3#5", {3, 4, 5, 6, 7, 8, 9, 10}, 10);
}

TEST_CASE("Layer patterns strip whitespace and surrounding quote forms", "[utils]") {
    for (const std::string &p : {" 5 # 2 ", "\t\"5#2\"\r\n", "' 5 # 2 '"})
        check_layer_pattern(p, {5, 6, 10, 11, 15, 16, 20});
    check_layer_pattern("\"1, 7, 9\"", {1, 7, 9});
}

TEST_CASE("Layer lists keep independent ranges and do not repeat their entries", "[utils]") {
    check_layer_pattern("1,7,9", {1, 7, 9});
    check_layer_pattern("5,9#2,18", {5, 9, 10, 18});
    check_layer_pattern(",,3#,7#3,,12,", {3, 7, 8, 9, 12});
}

TEST_CASE("Layer lists ignore malformed entries without losing subsequent valid ranges", "[utils]") {
    check_layer_pattern("bad,3,0#2,-1#2,5#0,6#-1,8#2,9999999999999999999999", {3, 8, 9});
    check_layer_pattern("bad,#2,5#bad", {});
}

TEST_CASE("Layer patterns reject empty, negative, nonnumeric and nonpositive intervals", "[utils]") {
    for (const std::string &p : {"", " ", "\"\"", "''", "bad", "#2", "5#bad", "0", "-2", "2#0", "2#-1", "9999999999999999999999"})
        check_layer_pattern(p, {});
    CHECK_FALSE(check_layer_id_pattern("1", -1));
}

TEST_CASE("UTF8 stepping spans ASCII and complete modern multibyte characters", "[utils]") {
    const std::string s = "A\xc3\xa9\xe6\xa8\xa1\xf0\x9f\x90\x8bZ";
    const std::vector<std::pair<size_t, size_t>> rows{{0, 1}, {1, 2}, {3, 3}, {6, 4}, {10, 1}};
    for (const auto &[pos, len] : rows) {
        CHECK(get_utf8_sequence_length(s, pos) == len);
        CHECK(get_utf8_sequence_length(s.data() + pos, s.size() - pos) == len);
    }
}

TEST_CASE("UTF8 stepping clamps truncated sequences to available bytes", "[utils]") {
    for (const auto &[lead, width] : std::vector<std::pair<unsigned char, size_t>>{{0xc3, 2}, {0xe6, 3}, {0xf0, 4}, {0xf8, 5}, {0xfc, 6}}) {
        // This helper measures byte spans, including legacy five/six-byte headers; it is not a Unicode validator.
        std::string s(width, char(0x80));
        s[0] = char(lead);
        for (size_t available = 1; available <= width; ++available) {
            CAPTURE(lead, width, available);
            CHECK(get_utf8_sequence_length(s.data(), available) == available);
        }
    }
}

TEST_CASE("UTF8 stepping from a continuation byte stops before a new character", "[utils]") {
    const std::string ascii_end  = "\x80\xbf\x81Z";
    const std::string header_end = "\x80\xbf\xc3\xa9";
    CHECK(get_utf8_sequence_length(ascii_end, 0) == 3);
    CHECK(get_utf8_sequence_length(ascii_end.data(), 2) == 2);
    CHECK(get_utf8_sequence_length(header_end, 0) == 2);
    CHECK(get_utf8_sequence_length("\xfe", 1) == 1);
    CHECK(get_utf8_sequence_length("\xff", 1) == 1);
}

TEST_CASE("Power of two overloads preserve bounded integral boundaries", "[utils]") {
    CHECK(next_highest_power_of_2(static_cast<uint16_t>(0)) == static_cast<uint16_t>(1));
    CHECK(next_highest_power_of_2(static_cast<uint16_t>(3)) == static_cast<uint16_t>(4));
    CHECK(next_highest_power_of_2(static_cast<uint16_t>(255)) == static_cast<uint16_t>(256));
    CHECK(next_highest_power_of_2(static_cast<uint32_t>(0)) == static_cast<uint32_t>(1));
    CHECK(next_highest_power_of_2(static_cast<uint32_t>(3)) == static_cast<uint32_t>(4));
    CHECK(next_highest_power_of_2(static_cast<uint32_t>(1025)) == static_cast<uint32_t>(2048));
}

TEST_CASE("Round up divide handles exact and partial bounded quotients", "[utils]") {
    CHECK(round_up_divide<long long>(0, 3) == 0);
    CHECK(round_up_divide<long long>(1, 3) == 1);
    CHECK(round_up_divide<long long>(3, 3) == 1);
    CHECK(round_up_divide<long long>(4, 3) == 2);
}

TEST_CASE("MD5 file fingerprints match standard vectors across the 64 KiB read boundary", "[utils]") {
    ScopedTemporaryDir d;
    std::string file = (d.path() / "data").string(), digest;
    for (const auto &[data, expected] :
         std::vector<std::pair<std::string, std::string>>{{"", "D41D8CD98F00B204E9800998ECF8427E"},
                                                          {"abc", "900150983CD24FB0D6963F7D28E17F72"},
                                                          {std::string(65537, 'a'), "B3C6FC238E908636E53AABD5AD830CF7"}}) {
        std::ofstream(file, std::ios::binary) << data;
        REQUIRE(bbl_calc_md5(file, digest));
        CHECK(digest == expected);
    }
}

TEST_CASE("Character filtering removes only requested characters", "[utils]") {
    CHECK(filter_characters("a-b_c!", "-_") == "abc!");
    CHECK(filter_characters("stable", "") == "stable");
}

namespace {
void write_bytes(const boost::filesystem::path &path, const std::string &bytes)
{
    std::ofstream out(path.string(), std::ios::binary);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    REQUIRE(out.good());
}
} // namespace

TEST_CASE("File verification distinguishes absent inputs, length differences and changed bytes", "[utils]") {
    ScopedTemporaryDir d;
    const auto a = d.path() / "a", b = d.path() / "b";
    CHECK(check_copy(a.string(), b.string()) == FAIL_CHECK_ORIGIN_NOT_OPENED);
    write_bytes(a, "abc");
    CHECK(check_copy(a.string(), b.string()) == FAIL_CHECK_TARGET_NOT_OPENED);
    write_bytes(b, "ab");
    CHECK(check_copy(a.string(), b.string()) == FAIL_FILES_DIFFERENT);
    write_bytes(b, "abd");
    CHECK(check_copy(a.string(), b.string()) == FAIL_FILES_DIFFERENT);
    write_bytes(b, "abc");
    CHECK(check_copy(a.string(), b.string()) == SUCCESS);
    write_bytes(a, "");
    write_bytes(b, "");
    CHECK(check_copy(a.string(), b.string()) == SUCCESS);
}

TEST_CASE("File verification detects changes after its first eight MiB chunk", "[utils]") {
    ScopedTemporaryDir d;
    const auto a = d.path() / "a", b = d.path() / "b";
    std::string data(8 * 1024 * 1024 + 17, 'x');
    data.front() = 'A';
    data.back()  = 'Z';
    write_bytes(a, data);
    write_bytes(b, data);
    CHECK(check_copy(a.string(), b.string()) == SUCCESS);
    data.back() = 'Y';
    write_bytes(b, data);
    CHECK(check_copy(a.string(), b.string()) == FAIL_FILES_DIFFERENT);
}

TEST_CASE("Verified copies preserve binary bytes and replace an existing destination", "[utils]") {
    ScopedTemporaryDir d;
    const auto a = d.path() / "a", b = d.path() / "b";
    const std::string data("x\0y\r\nz", 6);
    write_bytes(a, data);
    write_bytes(b, "obsolete");
    std::string error;
    CHECK(copy_file(a.string(), b.string(), error, true) == SUCCESS);
    CHECK(file_contents(b) == data);
#ifndef _WIN32
    // Off Windows the copy goes through a temporary file beside the destination; none may remain.
    CHECK_FALSE(boost::filesystem::exists(b.string() + ".tmp"));
#endif
}

TEST_CASE("Framework copying recurses through directories and overwrites ordinary files", "[utils]") {
    ScopedTemporaryDir d;
    const auto src = d.path() / "src", dst = d.path() / "dst";
    boost::filesystem::create_directories(src / "sub");
    boost::filesystem::create_directories(dst);
    write_bytes(src / "top", "top");
    write_bytes(src / "sub" / "child", "nested");
    write_bytes(dst / "top", "old");
    REQUIRE(copy_framework(src.string(), dst.string()));
    CHECK(file_contents(dst / "top") == "top");
    CHECK(file_contents(dst / "sub" / "child") == "nested");
    CHECK_FALSE(copy_framework((src / "top").string(), (d.path() / "bad").string()));
    write_bytes(d.path() / "blocked", "file");
    CHECK_FALSE(copy_framework(src.string(), (d.path() / "blocked").string()));
}

#ifndef _WIN32
TEST_CASE("Framework copying preserves relative symlink targets", "[utils]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir d;
    const auto src = d.path() / "src", dst = d.path() / "dst";
    fs::create_directories(src / "Versions" / "A");
    write_bytes(src / "Versions" / "A" / "binary", "payload");
    fs::create_symlink("A", src / "Versions" / "Current");
    REQUIRE(copy_framework(src.string(), dst.string()));
    CHECK(fs::is_symlink(fs::symlink_status(dst / "Versions" / "Current")));
    CHECK(fs::read_symlink(dst / "Versions" / "Current").string() == "A");
    CHECK(file_contents(dst / "Versions" / "Current" / "binary") == "payload");
}
#endif

TEST_CASE("Framework copying propagates a failure from a nested directory", "[utils]") {
    ScopedTemporaryDir d;
    const auto src = d.path() / "src", dst = d.path() / "dst";
    boost::filesystem::create_directories(src / "nested");
    boost::filesystem::create_directories(dst);
    write_bytes(src / "nested" / "payload", "source");
    write_bytes(dst / "nested", "occupied by a file");
    CHECK_FALSE(copy_framework(src.string(), dst.string()));
    CHECK(file_contents(dst / "nested") == "occupied by a file");
}

TEST_CASE("Recursive directory copies exclude selected filenames and distinguish replacement from merge", "[utils]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir d;
    const auto src = d.path() / "src", dst = d.path() / "dst";
    fs::create_directories(src / "sub");
    fs::create_directories(dst / "sub");
    write_bytes(src / "keep.json", "new");
    write_bytes(src / "ignore.png", "image");
    write_bytes(src / "sub" / "child", "child");
    write_bytes(dst / "stale", "stale");
    write_bytes(dst / "sub" / "old", "old");
    copy_directory_recursively(src, dst, [](const std::string &name) { return name == "ignore.png"; }, true);
    CHECK(file_contents(dst / "keep.json") == "new");
    CHECK(file_contents(dst / "sub" / "child") == "child");
    CHECK(fs::exists(dst / "stale"));
    CHECK(fs::exists(dst / "sub" / "old"));
    CHECK_FALSE(fs::exists(dst / "ignore.png"));
    copy_directory_recursively(src, dst, {}, false);
    CHECK_FALSE(fs::exists(dst / "stale"));
    CHECK_FALSE(fs::exists(dst / "sub" / "old"));
    CHECK(file_contents(dst / "ignore.png") == "image");
}

TEST_CASE("Recursive directory copying throws when a directory occupies a file's destination", "[utils][UtilsIOContracts]") {
    ScopedTemporaryDir d;
    const auto src = d.path() / "src", dst = d.path() / "dst";
    boost::filesystem::create_directories(src);
    boost::filesystem::create_directories(dst / "file.txt" / "occupied");
    write_bytes(src / "file.txt", "payload");
    CHECK_THROWS_AS(copy_directory_recursively(src, dst, {}, true), CriticalException);
}

TEST_CASE("ScopeGuard move construction transfers the callback to the new guard", "[utils][UtilsContracts]") {
    size_t calls = 0;
    {
        std::optional<ScopeGuard> source(std::in_place, [&calls] { ++calls; });
        ScopeGuard moved(std::move(*source));
        source.reset();
        // The moved-from guard gave its callback away, so destroying it runs nothing.
        CHECK(calls == 0);
    }
    CHECK(calls == 1);
}

TEST_CASE("Move assigning into a default ScopeGuard transfers the callback", "[utils][UtilsContracts]") {
    size_t calls = 0;
    {
        ScopeGuard guard;
        std::optional<ScopeGuard> source(std::in_place, [&calls] { ++calls; });
        guard = std::move(*source);
        source.reset();
        CHECK(calls == 0);
    }
    CHECK(calls == 1);
}

TEST_CASE("ScopeGuard move assignment replaces the destination callback without running it", "[utils][UtilsContracts]") {
    size_t calls = 0;
    {
        ScopeGuard destination([&calls] { calls += 10; });
        std::optional<ScopeGuard> source(std::in_place, [&calls] { ++calls; });
        destination = std::move(*source);
        CHECK(calls == 0);
        source.reset();
        CHECK(calls == 0);
    }
    CHECK(calls == 1);
}

TEST_CASE("ScopeGuard reset suppresses the callback", "[utils]") {
    size_t calls = 0;
    {
        ScopeGuard guard([&calls] { ++calls; });
        guard.reset();
    }
    CHECK(calls == 0);
}

TEST_CASE("File classification checks case-insensitive extensions and regular-file type", "[utils]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir d;
    for (const std::string &name : {"settings.INI", "cache.IdX", "shape.STL"})
        touch(d.path() / name);
    fs::create_directories(d.path() / "folder.ini");
    CHECK(is_ini_file(fs::directory_entry(d.path() / "settings.INI")));
    CHECK_FALSE(is_ini_file(fs::directory_entry(d.path() / "cache.IdX")));
    CHECK_FALSE(is_ini_file(fs::directory_entry(d.path() / "folder.ini")));
    CHECK(is_idx_file(fs::directory_entry(d.path() / "cache.IdX")));
    CHECK_FALSE(is_idx_file(fs::directory_entry(d.path() / "settings.INI")));
    CHECK(is_gallery_file(fs::directory_entry(d.path() / "shape.STL"), ".stl"));
    CHECK_FALSE(is_gallery_file(fs::directory_entry(d.path() / "folder.ini"), ".ini"));
    CHECK(is_gallery_file(std::string("nested/shape.STL"), ".stl"));
    CHECK_FALSE(is_gallery_file(std::string("shape.stl.backup"), ".stl"));
    CHECK(is_img_file("image.PNG"));
    CHECK(is_img_file("image.SvG"));
    CHECK_FALSE(is_img_file("image.svg.json"));
}

TEST_CASE("Configured resource directories resolve against the roots they were given", "[utils][UtilsIOContracts]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir d;
    ScopeGuard restore([var = var_dir(), resources = resources_dir(), temp = temporary_dir(), local = localization_dir(),
                        shapes = sys_shapes_dir(), gcodes = custom_gcodes_dir(), data = data_dir()] {
        set_var_dir(var);
        set_resources_dir(resources);
        set_temporary_dir(temp);
        set_local_dir(local);
        set_sys_shapes_dir(shapes);
        set_custom_gcodes_dir(gcodes);
        set_data_dir(data);
    });
    const fs::path root = d.path();
    set_var_dir((root / "var").string());
    set_resources_dir((root / "res").string());
    set_data_dir((root / "data" / "nested").string());
    set_local_dir((root / "locale").string());
    set_sys_shapes_dir((root / "shapes").string());
    set_custom_gcodes_dir((root / "gcodes").string());
    set_temporary_dir((root / "temp").string());

    CHECK(var_dir() == (root / "var").string());
    CHECK(resources_dir() == (root / "res").string());
    CHECK(data_dir() == (root / "data" / "nested").string());
    CHECK(localization_dir() == (root / "locale").string());
    CHECK(sys_shapes_dir() == (root / "shapes").string());
    CHECK(custom_gcodes_dir() == (root / "gcodes").string());
    CHECK(temporary_dir() == (root / "temp").string());
    // set_data_dir creates a missing data directory, including its parents.
    CHECK(fs::is_directory(root / "data" / "nested"));

    // var() resolves a missing file against the var directory and passes an existing path through.
    CHECK(var("missing.png") == (root / "var" / "missing.png").make_preferred().string());
    const fs::path existing = root / "existing.png";
    touch(existing);
    CHECK(var(existing.string()) == existing.string());

    CHECK(custom_shapes_dir() == (root / "data" / "nested" / "shapes").string());
    CHECK(handy_models_dir() == (root / "res" / "handy_models").string());
    CHECK(is_shapes_dir((root / "shapes").string()));
    CHECK(is_shapes_dir((root / "data" / "nested" / "shapes").string()));
    CHECK(is_shapes_dir((root / "res" / "handy_models").string()));
    CHECK_FALSE(is_shapes_dir((root / "unrelated").string()));
    CHECK_FALSE(is_shapes_dir((root / "data" / "nested").string()));
}

TEST_CASE("Perl-compatible path helpers split a path into parent, file name, stem and final extension", "[utils][UtilsIOContracts]") {
    const auto p = boost::filesystem::path("models") / "nested" / "part.v2.3mf";
    const auto s = p.string();
    CHECK(PerlUtils::path_to_filename(s.c_str()) == "part.v2.3mf");
    CHECK(PerlUtils::path_to_stem(s.c_str()) == "part.v2");
    CHECK(PerlUtils::path_to_extension(s.c_str()) == ".3mf");
    CHECK(PerlUtils::path_to_parent_path(s.c_str()) == (boost::filesystem::path("models") / "nested").string());
}

TEST_CASE("Removing an installed vendor removes its profile, cache and presets but no other vendor's", "[utils][VendorInstall]") {
    namespace fs = boost::filesystem;
    ScopedTemporaryDir temporary;
    ScopeGuard restore_data_dir([old = data_dir()] { set_data_dir(old); });
    set_data_dir(temporary.path().string());

    const fs::path system = temporary.path() / PRESET_SYSTEM_DIR;
    fs::create_directories(system / "Acme" / "machine");
    fs::create_directories(system / "Other" / "machine");
    touch(system / "Acme.json");
    touch(system / "Acme.opc");
    touch(system / "Acme" / "machine" / "printer.json");
    // Neighbours: another vendor, and one whose name starts with the removed vendor's.
    touch(system / "Other.json");
    touch(system / "Other.opc");
    touch(system / "Other" / "machine" / "printer.json");
    touch(system / "AcmeLabs.json");

    remove_installed_vendor("Acme");

    CHECK_FALSE(fs::exists(system / "Acme.json"));
    CHECK_FALSE(fs::exists(system / "Acme.opc"));
    CHECK_FALSE(fs::exists(system / "Acme"));
    CHECK(file_contents(system / "Other.json") == "existing");
    CHECK(fs::is_regular_file(system / "Other.opc"));
    CHECK(fs::is_regular_file(system / "Other" / "machine" / "printer.json"));
    CHECK(fs::is_regular_file(system / "AcmeLabs.json"));
}

// Sizes beyond a 32-bit size_t are skipped where size_t cannot hold them.
TEST_CASE("Decimal memory formatting rounds MB and preserves comma groups", "[utils]") {
    const std::vector<std::pair<std::uint64_t, std::string>>
        rows{{0, "0MB"},       {499999, "0MB"},      {500000, "1MB"},        {1499999, "1MB"},
             {1500000, "2MB"}, {999499999, "999MB"}, {999500000, "1,000MB"}, {1002003000000ULL, "1,002,003MB"}};
    for (const auto &[n, s] : rows) {
        if (n > std::numeric_limits<size_t>::max())
            continue;
        CAPTURE(n);
        CHECK(format_memsize_MB(static_cast<size_t>(n)) == s);
    }
}

TEST_CASE("Binary memory formatting switches units at powers of 1024", "[utils]") {
    const std::vector<std::tuple<std::uint64_t, unsigned, std::string>> rows{
        {0, 1, "0 bytes"},
        {1023, 1, "1023 bytes"},
        {1024, 1, "1024 bytes (1.0KB)"},
        {1048576, 1, "1048576 bytes (1.0MB)"},
        {1073741824ULL, 1, "1073741824 bytes (1.0GB)"},
        {1099511627776ULL, 1, "1099511627776 bytes (1.0TB)"},
        {1536, 2, "1536 bytes (1.50KB)"},
        {1572864, 0, "1572864 bytes (2MB)"},
        {1610612736ULL, 2, "1610612736 bytes (1.50GB)"},
        {1649267441664ULL, 3, "1649267441664 bytes (1.500TB)"}};
    for (const auto &[n, decimals, s] : rows) {
        if (n > std::numeric_limits<size_t>::max())
            continue;
        CAPTURE(n, decimals);
        CHECK(format_memsize(static_cast<size_t>(n), decimals) == s);
    }
}

TEST_CASE("Short time formatting drops seconds and rounds to the minute once hours are shown", "[utils][UtilsContracts]") {
    // Under an hour the seconds stay and nothing is rounded.
    CHECK(short_time("0s") == "0s");
    CHECK(short_time("0.5s") == "<1s");
    CHECK(short_time("45s") == "45s");
    CHECK(short_time("12m 30s") == "12m30s");
    CHECK(short_time("59m 59s") == "59m59s");
    // With hours or days the seconds are dropped, rounding half a minute up.
    CHECK(short_time("1h 29m 29s") == "1h29m");
    CHECK(short_time("1h 29m 30s") == "1h30m");
    CHECK(short_time("1d 2h 3m 29s") == "1d2h3m");
    CHECK(short_time("1d 2h 3m 30s") == "1d2h4m");
    // The rounding carries into hours and days.
    CHECK(short_time("1h 59m 30s") == "2h0m");
    CHECK(short_time("23h 59m 30s") == "1d0h0m");
}

TEST_CASE("Second-resolution time formatters show day, hour, minute and second units", "[utils][UtilsContracts]") {
    const CNumericLocalesSetter numeric_locale;
    CHECK(get_time_dhms(0.f) == "0.000000s");
    CHECK(get_time_dhms(61.f) == "1m 1s");
    CHECK(get_time_dhms(3661.f) == "1h 1m 1s");
    CHECK(get_time_dhms(86400.f) == "1d 0h 0m 0s");
    CHECK(get_bbl_time_dhms(0.f) == "0s");
    CHECK(get_bbl_time_dhms(61.f) == "1m1s");
    CHECK(get_bbl_time_dhms(3661.f) == "1h1m1s");
    CHECK(get_bbl_time_dhms(86400.f) == "1d0h0m0s");
}

TEST_CASE("Minute-resolution and clock formatters show the units the time needs", "[utils]") {
    CHECK(get_time_dhm(0.f) == "0m");
    CHECK(get_time_dhm(60.f) == "1m");
    CHECK(get_time_dhm(3600.f) == "1h 0m");
    CHECK(get_time_dhm(86400.f) == "1d 0h 0m");
    CHECK(get_time_hms(0.f) == "00:00:00");
    CHECK(get_time_hms(3661.f) == "01:01:01");
}

TEST_CASE("BBL monitor and remaining time formatters use compact units", "[utils]") {
    CHECK(get_bbl_monitor_time_dhm(0.f) == "0m");
    CHECK(get_bbl_monitor_time_dhm(60.f) == "1m");
    CHECK(get_bbl_monitor_time_dhm(3600.f) == "1h0m");
    CHECK(get_bbl_monitor_time_dhm(-60.f).empty());
    CHECK(get_bbl_remain_time_dhms(61.f) == "1m1s");
    CHECK(get_bbl_remain_time_dhms(3661.f) == "1h1m1s");
    CHECK(get_bbl_remain_time_dhms(86400.f) == "1d0h0m0s");
}

TEST_CASE("Logging level names map the supported severities both ways", "[utils]") {
    const std::array<std::string, 6> names{"fatal", "error", "warning", "info", "debug", "trace"};
    for (unsigned i = 0; i < names.size(); ++i) {
        CHECK(level_string_to_boost(names[i]) == i);
        CHECK(get_string_logging_level(i) == names[i]);
    }
    CHECK(get_string_logging_level(99) == "error");
}

TEST_CASE("Published model links accept the canonical site roots over http and https", "[utils]") {
    CHECK(is_printables_link("https://printables.com"));
    CHECK(is_printables_link("HTTP://PRINTABLES.COM"));
    CHECK_FALSE(is_printables_link("https://printables.com/model/1"));
    CHECK(is_makerworld_link("https://makerworld.com"));
    CHECK(is_makerworld_link("http://makerworld.com"));
    CHECK(is_thingiverse_link("https://www.thingiverse.com"));
    CHECK_FALSE(is_thingiverse_link("https://thingiverse.com"));
    CHECK_FALSE(is_printables_link("ftp://printables.com"));
    CHECK_FALSE(is_makerworld_link("https://example.com"));
    CHECK_FALSE(is_thingiverse_link("https://makerworld.com"));
}

namespace utils_contracts {
TEST_CASE("Published model links accept only their canonical URL forms", "[Utils][UtilsContracts]")
{
    CHECK(is_printables_link("https://printables.com"));
    CHECK(is_printables_link("HTTP://PRINTABLES.COM"));
    CHECK_FALSE(is_printables_link("https://printables.com/model/1"));
    CHECK(is_makerworld_link("https://makerworld.com"));
    // Adapted: the source asserted CHECK_FALSE(is_makerworld_link("https://makerworld.com/model/1")) when only the bare
    // site root matched. Main (85b3335002, Utils.hpp:323-335) classifies the HTTP(S) origin and accepts resource paths;
    // alternate hosts stay rejected (see "MakerWorld links reject alternate authorities and malformed HTTP origins").
    // Every other assertion is the source's, unchanged.
    CHECK(is_makerworld_link("https://makerworld.com/model/1"));
    CHECK(is_thingiverse_link("https://www.thingiverse.com"));
    CHECK_FALSE(is_thingiverse_link("https://thingiverse.com"));
}
} // namespace utils_contracts


TEST_CASE("is_printables_link matches the dot in its host name literally", "[utils]") {
    CHECK_FALSE(is_printables_link("https://printablesXcom"));
}

TEST_CASE("is_makerworld_link matches the dot in its host name literally", "[utils]") {
    CHECK_FALSE(is_makerworld_link("https://makerworldXcom"));
}

TEST_CASE("is_thingiverse_link matches the dots in its host name literally", "[utils]") {
    CHECK_FALSE(is_thingiverse_link("https://wwwXthingiverse.com"));
    CHECK_FALSE(is_thingiverse_link("https://www.thingiverseXcom"));
}

TEST_CASE("is_makerworld_link accepts a MakerWorld model URL, not only the site root", "[utils]") {
    CHECK(is_makerworld_link("https://makerworld.com/en/models/12345"));
}

TEST_CASE("MakerWorld links retain their exact HTTP origin across resource suffixes", "[utils]") {
    const std::vector<std::string> urls{
        "https://makerworld.com", "http://makerworld.com/", "HTTP://MAKERWORLD.COM/en/models/12345",
        "https://makerworld.com/en/models/12345?from=app#profileId-67", "https://makerworld.com?from=app",
        "https://makerworld.com/#profile", "https://makerworld.com/en/@user", "https://makerworld.com/api/file.3mf?name=My%20File"};
    for (const auto& url : urls) {
        CAPTURE(url);
        CHECK(is_makerworld_link(url));
    }
}

TEST_CASE("MakerWorld links reject alternate authorities and malformed HTTP origins", "[utils]") {
    const std::vector<std::string> urls{
        "", "makerworld.com/en/models/12345", "//makerworld.com/en/models/12345", "ftp://makerworld.com/x",
        "https://makerworldXcom/x", "https://makerworld.com.evil/x", "https://evil.example/makerworld.com",
        "https://makerworld.com@evil.example/x", "https://user@makerworld.com/x", "https://www.makerworld.com/x",
        "https://makerworld.com.cn/x", "https://makerworld.bblmw.com/x", "https://makerworld.com:443/x",
        "https://makerworld.com./x", "https://makerworld%2ecom/x", "https://makerworld.com%40evil.example/x",
        "https://makerworld.com\\@evil.example/x", "https://makerworld.com/x\\y", " https://makerworld.com/x",
        "https://makerworld.com/x ", "https://makerworld.com/line\nfeed", "https://makerworld.com/\tfile",
        std::string("https://makerworld.com") + '\0' + "/file", std::string("https://makerworld.com/") + char(0x7f),
        "orcaslicer://open?file=https://makerworld.com/en/models/12345"};
    for (const auto& url : urls) {
        CAPTURE(url);
        CHECK_FALSE(is_makerworld_link(url));
    }
}

TEST_CASE("write_file_atomically rejects a directory target and preserves its contents", "[Utils][UtilsIOContracts][UtilsAtomicTarget]") {
    ScopedTemporaryDir dir;
    const boost::filesystem::path target = dir.path() / "preset.json";
    boost::filesystem::create_directory(target);
    const boost::filesystem::path existing = target / "keep.json";
    std::ofstream(existing.string()) << "keep";

    std::string content;
    load_string_file(existing, content);
    REQUIRE(content == "keep");

    const std::error_code ec = write_file_atomically(target.string(), "replacement");
    REQUIRE(static_cast<bool>(ec));
    REQUIRE(boost::filesystem::is_directory(target));
    load_string_file(existing, content);
    CHECK(content == "keep");
}

TEST_CASE("Memory diagnostics can be forced when verbose logging is disabled", "[Utils][UtilsLoggingContracts]")
{
    const unsigned previous_level = get_logging_level();
    ScopeGuard restore_level([previous_level] { set_logging_level(previous_level); });
    set_logging_level(2); // warning suppresses informational memory diagnostics.

    CHECK(log_memory_info(false).empty());
    const std::string forced = log_memory_info(true);
    CHECK_FALSE(forced.empty());
#ifndef WIN32
    CHECK(forced.find("Peak memory usage:") != std::string::npos);
#endif
}

TEST_CASE("extended_path turns a Windows path into its long-path form", "[Utils]") {
#ifdef _WIN32
    namespace fs = boost::filesystem;

    SECTION("a normal absolute drive path is prefixed") {
        CHECK(extended_path(fs::path(R"(C:\models\model.3mf)")).wstring() == LR"(\\?\C:\models\model.3mf)");
    }
    SECTION("separators are made native") {
        CHECK(extended_path(fs::path("C:/models/model.3mf")).wstring() == LR"(\\?\C:\models\model.3mf)");
    }
    SECTION("dot segments are collapsed before prefixing") {
        // The "\\?\" prefix disables Win32 normalisation, so "." and ".." must be gone beforehand.
        CHECK(extended_path(fs::path(R"(C:\models\..\model.3mf)")).wstring() == LR"(\\?\C:\model.3mf)");
    }
    SECTION("a trailing separator is dropped, not turned into a dot element") {
        CHECK(extended_path(fs::path(R"(C:\models\)")).wstring() == LR"(\\?\C:\models)");
    }
    SECTION("a UNC path becomes an extended UNC path") {
        CHECK(extended_path(fs::path(R"(\\server\share\model.3mf)")).wstring() == LR"(\\?\UNC\server\share\model.3mf)");
    }
    SECTION("an already extended path is returned unchanged") {
        const fs::path extended(R"(\\?\C:\models\model.3mf)");
        CHECK(extended_path(extended) == extended);
    }
    SECTION("a device path is returned unchanged") {
        const fs::path device(R"(\\.\C:\models\model.3mf)");
        CHECK(extended_path(device) == device);
    }
    SECTION("a bare device path without a root directory is returned unchanged") {
        // Not "absolute" by Boost's rules, so it must be recognized before absolutizing.
        const fs::path device(R"(\\.\PhysicalDrive0)");
        CHECK(extended_path(device) == device);
    }
    SECTION("a relative path is completed against the working directory") {
        const fs::path result = extended_path(fs::path("model.3mf"));
        CHECK(result.wstring().rfind(L"\\\\?\\", 0) == 0);
        CHECK(result.filename() == fs::path("model.3mf"));
    }
#else
    SECTION("non-Windows returns the path unchanged") {
        const boost::filesystem::path p = boost::filesystem::temp_directory_path() / "model.3mf";
        CHECK(extended_path(p) == p);
    }
#endif
}

#ifndef _WIN32
TEST_CASE("xdg_config_dir follows XDG_CONFIG_HOME and falls back to ~/.config", "[utils]") {
    {
        ScopedEnvVar xdg("XDG_CONFIG_HOME", "/tmp/xdg-test");
        CHECK(Slic3r::xdg_config_dir("OrcaSlicer") == "/tmp/xdg-test/OrcaSlicer");
    }
    {
        ScopedEnvVar xdg("XDG_CONFIG_HOME", "");
        ScopedEnvVar home("HOME", "/tmp/home-test");
        CHECK(Slic3r::xdg_config_dir("OrcaSlicer") == "/tmp/home-test/.config/OrcaSlicer");
    }
}

TEST_CASE("is_running_in_flatpak ignores an inherited FLATPAK_ID", "[utils]") {
    if (boost::filesystem::exists("/.flatpak-info"))
        SKIP("running inside a Flatpak sandbox");
    ScopedEnvVar id("FLATPAK_ID", "com.orcaslicer.OrcaSlicer");
    CHECK_FALSE(Slic3r::is_running_in_flatpak());
}

namespace {
// An XDG_RUNTIME_DIR holding a wayland-0 entry, with WAYLAND_SOCKET unset.
struct WaylandRuntimeDir
{
    ScopedTemporaryDir dir;
    ScopedEnvVar       runtime_dir{"XDG_RUNTIME_DIR", dir.string()};
    ScopedEnvVar       socket_fd{"WAYLAND_SOCKET", std::nullopt};
    WaylandRuntimeDir() { std::ofstream((dir.path() / "wayland-0").string()).close(); }
};
} // namespace

TEST_CASE("wayland_socket_available falls back to wayland-0 when WAYLAND_DISPLAY is unset", "[utils]") {
    WaylandRuntimeDir runtime;
    ScopedEnvVar      display("WAYLAND_DISPLAY", std::nullopt);
    CHECK(Slic3r::wayland_socket_available());
}

TEST_CASE("wayland_socket_available looks up WAYLAND_DISPLAY under XDG_RUNTIME_DIR", "[utils]") {
    WaylandRuntimeDir runtime;
    {
        ScopedEnvVar display("WAYLAND_DISPLAY", "wayland-0");
        CHECK(Slic3r::wayland_socket_available());
    }
    {
        ScopedEnvVar display("WAYLAND_DISPLAY", "wayland-1");
        CHECK_FALSE(Slic3r::wayland_socket_available());
    }
}

TEST_CASE("wayland_socket_available finds no socket for an empty WAYLAND_DISPLAY", "[utils]") {
    WaylandRuntimeDir runtime;
    ScopedEnvVar      display("WAYLAND_DISPLAY", "");
    CHECK_FALSE(Slic3r::wayland_socket_available());
}

TEST_CASE("wayland_socket_available takes an absolute WAYLAND_DISPLAY without XDG_RUNTIME_DIR", "[utils]") {
    WaylandRuntimeDir runtime;
    ScopedEnvVar      display("WAYLAND_DISPLAY", (runtime.dir.path() / "wayland-0").string());
    ScopedEnvVar      no_runtime_dir("XDG_RUNTIME_DIR", std::nullopt);
    CHECK(Slic3r::wayland_socket_available());
}

TEST_CASE("wayland_socket_available needs an absolute XDG_RUNTIME_DIR for a relative name", "[utils]") {
    WaylandRuntimeDir runtime;
    ScopedEnvVar      display("WAYLAND_DISPLAY", "wayland-0");
    ScopedEnvVar      relative_runtime_dir("XDG_RUNTIME_DIR", "run/user");
    CHECK_FALSE(Slic3r::wayland_socket_available());
}

TEST_CASE("wayland_socket_available uses WAYLAND_SOCKET instead of the socket file when it is set", "[utils]") {
    WaylandRuntimeDir runtime;
    ScopedEnvVar      display("WAYLAND_DISPLAY", "wayland-0");
    {
        ScopedEnvVar socket_fd("WAYLAND_SOCKET", "not-a-number");
        CHECK_FALSE(Slic3r::wayland_socket_available());
    }
    const int fd = ::open((runtime.dir.path() / "wayland-0").string().c_str(), O_RDONLY);
    REQUIRE(fd != -1);
    {
        ScopedEnvVar socket_fd("WAYLAND_SOCKET", std::to_string(fd));
        CHECK(Slic3r::wayland_socket_available());
    }
    ::close(fd);
    {
        ScopedEnvVar socket_fd("WAYLAND_SOCKET", std::to_string(fd));
        CHECK_FALSE(Slic3r::wayland_socket_available());
    }
}
#endif

#ifdef __linux__
TEST_CASE("default_data_dir is the XDG config dir without a portable data_dir folder", "[utils]") {
    ScopedEnvVar xdg("XDG_CONFIG_HOME", "/tmp/xdg-test");
    // A data_dir folder next to the test binary would make it a portable install; none is expected.
    CHECK(Slic3r::default_data_dir() == "/tmp/xdg-test/" SLIC3R_APP_KEY);
}
#endif

namespace {
struct ScopedLoggingLevel
{
    const unsigned int level = get_logging_level();
    ~ScopedLoggingLevel()
    {
        set_command_line_logging_level(std::nullopt);
        set_logging_level(level);
    }
};
} // namespace

TEST_CASE("the command line log level outranks the fallback a caller passes", "[Utils]") {
    ScopedLoggingLevel restore;

    SECTION("no --debug given, so each caller keeps its own default") {
        CHECK(command_line_logging_level(3) == 3);
        CHECK(command_line_logging_level(0) == 0);
    }
    SECTION("--debug given, so the fallback is ignored and the level applied") {
        // 5 is above the level set_logging_level() clamps pre-release builds to, so it comes back unchanged.
        set_command_line_logging_level(5);
        CHECK(command_line_logging_level(3) == 5);
        CHECK(get_logging_level() == 5);
    }
    SECTION("--debug 0 is a level that was asked for, not an absent flag") {
        set_command_line_logging_level(0);
        CHECK(command_line_logging_level(3) == 0);
    }
    SECTION("an empty level forgets what the command line asked for") {
        set_command_line_logging_level(5);
        set_command_line_logging_level(std::nullopt);
        CHECK(command_line_logging_level(3) == 3);
    }
}
