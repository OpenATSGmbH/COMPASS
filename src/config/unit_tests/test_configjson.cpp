/*
 * This file is part of OpenATS COMPASS.
 *
 * COMPASS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * COMPASS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with COMPASS. If not, see <http://www.gnu.org/licenses/>.
 */

#include "catch.hpp"

#include "configjson.h"
#include "configuration.h"
#include "config_paths.h"

#include "json.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>

namespace fs = std::filesystem;
using nlohmann::json;

namespace
{

/**
 * Points CURRENT_CONF_DIRECTORY to a fresh temp dir, restores it and removes the dir on destruction.
 */
class TempConfDir
{
public:
    explicit TempConfDir(const std::string& name)
    :   dir_         (fs::temp_directory_path() / ("compass_test_configjson_" + name))
    ,   org_conf_dir_(CURRENT_CONF_DIRECTORY)
    {
        fs::remove_all(dir_);
        fs::create_directories(dir_);

        CURRENT_CONF_DIRECTORY = dir_.generic_string() + "/";
    }

    ~TempConfDir()
    {
        CURRENT_CONF_DIRECTORY = org_conf_dir_;

        std::error_code ec;
        fs::remove_all(dir_, ec);
    }

    const fs::path& dir() const { return dir_; }

private:
    fs::path    dir_;
    std::string org_conf_dir_;
};

/**
*/
json readJSON(const fs::path& path)
{
    std::ifstream file(path);
    return json::parse(file);
}

/**
*/
void writeJSON(const fs::path& path, const json& j)
{
    std::ofstream file(path);
    file << j.dump(4);
}

/**
*/
json makeEntry(const std::string& class_name,
               const std::string& instance_name,
               int value)
{
    json j;
    j[ Configuration::CLASS_NAME_KEY    ] = class_name;
    j[ Configuration::INSTANCE_NAME_KEY ] = instance_name;
    j[ Configuration::ParameterSection  ][ "value" ] = value;

    return j;
}

/**
*/
std::set<std::string> jsonFiles(const fs::path& dir)
{
    std::set<std::string> names;

    for (const auto& file : fs::directory_iterator(dir))
    {
        if (file.is_regular_file() && file.path().extension() == ".json")
            names.insert(file.path().filename().string());
    }

    return names;
}

/**
 * Requires that both dirs hold the same json files with the same content.
 */
void requireSameJSONFiles(const fs::path& expected_dir, const fs::path& actual_dir)
{
    const auto expected_files = jsonFiles(expected_dir);

    REQUIRE(jsonFiles(actual_dir) == expected_files);

    for (const auto& name : expected_files)
    {
        INFO("file " << name);
        REQUIRE(readJSON(actual_dir / name) == readJSON(expected_dir / name));
    }
}

} // namespace

TEST_CASE("ConfigJSON: loading and saving the default configuration leaves it unchanged", "[config][configjson]")
{
    // the source path of the build, or COMPASS_SOURCE_DIR (e.g. tests of a cross build)
    const char* source_dir_env = std::getenv("COMPASS_SOURCE_DIR");
    const fs::path org_dir     = fs::path(source_dir_env ? source_dir_env : COMPASS_SOURCE_DIR) / "conf" / "default";

    REQUIRE(fs::exists(org_dir / "client.json"));

    TempConfDir conf_dir("default");
    fs::copy(org_dir, conf_dir.dir(), fs::copy_options::recursive);

    // roots as listed by the main configuration file (as in ConfigurationManager::init)
    const json client = readJSON(conf_dir.dir() / "client.json");

    for (const auto& root_file : client.at(ConfigJSON::SubConfigFileSection))
    {
        ConfigJSON root(root_file.get<std::string>());
        root.save();
    }

    requireSameJSONFiles(org_dir, conf_dir.dir());
}

TEST_CASE("ConfigJSON: file-backed entry below two inline levels", "[config][configjson]")
{
    TempConfDir conf_dir("nested_inline");

    // root (file) -> A (inline) -> B (inline) -> C (own file)
    json c = makeEntry("C", "C0", 3);

    json b = makeEntry("B", "B0", 2);
    b[ ConfigJSON::SubConfigFileSection ] = json::array({ "c.json" });

    json a = makeEntry("A", "A0", 1);
    a[ Configuration::SubConfigSection ] = json::array({ b });

    json root = makeEntry("Root", "Root0", 0);
    root[ Configuration::SubConfigSection ] = json::array({ a });

    writeJSON(conf_dir.dir() / "root.json", root);
    writeJSON(conf_dir.dir() / "c.json", c);

    {
        ConfigJSON cfg("root.json");

        // the file content is inlined after loading
        const auto& loaded_b = cfg.json()[ Configuration::SubConfigSection ][ 0 ][ Configuration::SubConfigSection ][ 0 ];
        REQUIRE(!loaded_b.contains(ConfigJSON::SubConfigFileSection));
        REQUIRE(loaded_b[ Configuration::SubConfigSection ][ 0 ] == c);

        cfg.save();
    }

    REQUIRE(jsonFiles(conf_dir.dir()) == std::set<std::string>({ "root.json", "c.json" }));
    REQUIRE(readJSON(conf_dir.dir() / "root.json") == root);
    REQUIRE(readJSON(conf_dir.dir() / "c.json") == c);
}

TEST_CASE("ConfigJSON: saving runtime changes", "[config][configjson]")
{
    TempConfDir conf_dir("runtime_changes");

    // root (file) -> X, Y (own files)
    json x = makeEntry("X", "X0", 1);
    json y = makeEntry("Y", "Y0", 2);

    json root = makeEntry("Root", "Root0", 0);
    root[ ConfigJSON::SubConfigFileSection ] = json::array({ "x.json", "y.json" });

    writeJSON(conf_dir.dir() / "root.json", root);
    writeJSON(conf_dir.dir() / "x.json", x);
    writeJSON(conf_dir.dir() / "y.json", y);

    const json z = makeEntry("Z", "Z0", 3);

    {
        ConfigJSON cfg("root.json");

        // change X, remove Y, add Z
        auto& children = cfg.json()[ Configuration::SubConfigSection ];

        for (auto it = children.begin(); it != children.end(); )
        {
            const auto& instance_name = Configuration::getInstanceName(*it);

            if (instance_name == "X0")
            {
                (*it)[ Configuration::ParameterSection ][ "value" ] = 10;
                ++it;
            }
            else if (instance_name == "Y0")
            {
                it = children.erase(it);
            }
            else
            {
                ++it;
            }
        }

        children.push_back(z);

        cfg.save();
    }

    // changed file-backed child => its own file
    json x_changed = x;
    x_changed[ Configuration::ParameterSection ][ "value" ] = 10;
    REQUIRE(readJSON(conf_dir.dir() / "x.json") == x_changed);

    // removed child => no longer referenced, its file is left untouched
    // new child => inline in its parent
    json root_changed = makeEntry("Root", "Root0", 0);
    root_changed[ ConfigJSON::SubConfigFileSection ] = json::array({ "x.json" });
    root_changed[ Configuration::SubConfigSection  ] = json::array({ z });

    REQUIRE(readJSON(conf_dir.dir() / "root.json") == root_changed);
    REQUIRE(readJSON(conf_dir.dir() / "y.json") == y);
}
