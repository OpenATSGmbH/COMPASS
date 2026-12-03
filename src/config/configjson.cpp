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

#include "configjson.h"
#include "config_paths.h"
#include "configuration.h"
#include "logger.h"
#include "stringconv.h"
#include "traced_assert.h"

#include <filesystem>
#include <fstream>

using namespace nlohmann;
using namespace Utils;

const std::string ConfigJSON::SubConfigFileSection = "sub_config_files";

// Key used in the legacy object-format sub_config_files entries (read-only, never written)
static const std::string SCF_LEGACY_PATH_KEY = "path";

ConfigJSON::ConfigJSON(const std::string& conf_filename)
    : filename_(conf_filename)
    , save_path_(CURRENT_CONF_DIRECTORY + conf_filename)
    , file_backed_(true)
{
    logdbg << "loading '" << save_path_ << "'";

    loadFromPath(save_path_);
}

ConfigJSON::ConfigJSON(nlohmann::json& json)
    : json_ptr_(&json)
{
}

ConfigJSON::ConfigJSON(const std::string& abs_path, FromFileTag)
    : save_path_(abs_path)
    , file_backed_(true)
{
    logdbg << "loading '" << abs_path << "'";

    loadFromPath(abs_path);
}

ConfigJSON ConfigJSON::fromFile(const std::string& abs_path)
{
    return ConfigJSON(abs_path, FromFileTag{});
}

ConfigJSON::ConfigJSON(ConfigJSON&& other) noexcept
    : owned_json_(std::move(other.owned_json_))
    , json_ptr_(other.json_ptr_ == &other.owned_json_ ? &owned_json_ : other.json_ptr_)
    , filename_(std::move(other.filename_))
    , save_path_(std::move(other.save_path_))
    , file_backed_(other.file_backed_)
    , sub_config_files_(std::move(other.sub_config_files_))
{
}

void ConfigJSON::loadFromPath(const std::string& path)
{
    if (!std::filesystem::exists(path))
        throw std::runtime_error("ConfigJSON: loadFromPath: file '" + path + "' does not exist");

    std::ifstream file(path, std::ifstream::in);

    try
    {
        owned_json_ = json::parse(file);
        traced_assert(owned_json_.is_object());
    }
    catch (json::exception& e)
    {
        logerr << "could not parse file '" << path << "'";
        throw;
    }

    json_ptr_ = &owned_json_;

    // Log top-level keys for debugging
    logdbg << "loaded '" << path << "' top-level keys: [";
    for (auto& [key, _] : owned_json_.items())
        logdbg << " " << key;
    logdbg << " ]";

    // Convert old nested sub_configs format to array before resolving file refs
    Configuration::convertSubConfigsFormat(owned_json_);

    resolveSubConfigFiles(owned_json_, sub_config_files_);

    logdbg << "'" << path << "' load complete"
           << " has_sub_configs " << owned_json_.contains(Configuration::SubConfigSection)
           << " has_sub_config_files " << owned_json_.contains(ConfigJSON::SubConfigFileSection);
}

void ConfigJSON::resolveSubConfigFiles(nlohmann::json& json,
                                       std::vector<SubConfigFile>& file_info)
{
    // First, recurse into existing inline sub_configs entries that may have their own sub_config_files
    if (json.contains(Configuration::SubConfigSection) && json[Configuration::SubConfigSection].is_array())
    {
        for (auto& entry : json[Configuration::SubConfigSection])
        {
            if (entry.is_object())
            {
                std::vector<SubConfigFile> nested_info;
                resolveSubConfigFiles(entry, nested_info);

                if (!nested_info.empty())
                {
                    // Track as inline parent with file-backed children (empty filename = inline)
                    SubConfigFile scf;
                    scf.class_name    = Configuration::getClassName(entry);
                    scf.instance_name = Configuration::getInstanceName(entry);
                    scf.filename    = "";
                    scf.children    = std::move(nested_info);
                    file_info.push_back(std::move(scf));
                }
            }
        }
    }

    // Then resolve sub_config_files at this level
    if (!json.contains(ConfigJSON::SubConfigFileSection))
        return;

    auto& scf_array = json[ConfigJSON::SubConfigFileSection];
    traced_assert(scf_array.is_array());

    logdbg << "resolving " << scf_array.size() << " sub_config_file entries";

    for (auto& entry : scf_array)
    {
        // New format: plain path string.  Legacy format: object with a "path" key.
        std::string path;
        if (entry.is_string())
        {
            path = entry.get<std::string>();
        }
        else if (entry.is_object())
        {
            traced_assert(entry.contains(SCF_LEGACY_PATH_KEY));
            path = entry.at(SCF_LEGACY_PATH_KEY).get<std::string>();
        }
        else
        {
            throw std::runtime_error("sub_config_files entry must be a string path or a legacy object");
        }

        traced_assert(!path.empty());

        // Load the referenced file
        std::string file_path = CURRENT_CONF_DIRECTORY + path;
        if (!std::filesystem::exists(file_path))
            throw std::runtime_error("ConfigJSON: file '" + file_path + "' does not exist");

        std::ifstream file(file_path, std::ifstream::in);
        nlohmann::json child_json;

        try
        {
            child_json = nlohmann::json::parse(file);
            traced_assert(child_json.is_object());
        }
        catch (json::exception& e)
        {
            logerr << "could not parse sub-config file '" << file_path << "'";
            throw;
        }

        // Convert old nested sub_configs format in the loaded child
        Configuration::convertSubConfigsFormat(child_json);

        // class_name and instance_name come from the file itself - no override needed
        auto class_name    = Configuration::getClassName(child_json);
        auto instance_name = Configuration::getInstanceName(child_json);

        traced_assert(!class_name.empty() && !instance_name.empty());

        logdbg << "resolving sub_config_file: class '" << class_name
               << "' instance '" << instance_name << "' path '" << path << "'";

        // Build file info entry
        SubConfigFile scf;
        scf.class_name    = class_name;
        scf.instance_name = instance_name;
        scf.filename    = path;

        // Recursively resolve sub_config_files within the loaded child
        resolveSubConfigFiles(child_json, scf.children);

        if (!json.contains(Configuration::SubConfigSection))
            json[Configuration::SubConfigSection] = nlohmann::json::array();

        json[Configuration::SubConfigSection].push_back(std::move(child_json));

        file_info.push_back(std::move(scf));

        logdbg << "resolved sub_config_file: class '" << class_name
               << "' instance '" << instance_name << "' from '" << path << "'";
    }

    // Remove the sub_config_files array (now resolved into sub_configs)
    json.erase(ConfigJSON::SubConfigFileSection);

    // Log final sub_configs count
    if (json.contains(Configuration::SubConfigSection))
        logdbg << "after resolving: sub_configs array has "
               << json[Configuration::SubConfigSection].size() << " entries";
}

void ConfigJSON::save() const
{
    if (!file_backed_ || save_path_.empty())
    {
        logdbg << "save: skipping, file_backed " << file_backed_
               << " save_path '" << save_path_ << "'";
        return;
    }

    loginf << "save: saving to '" << save_path_ << "'"
           << " num sub files " << sub_config_files_.size();

    try
    {
        saveToFile(*json_ptr_, save_path_, sub_config_files_);
    }
    catch (const std::exception& e)
    {
        logerr << "save: failed saving to '" << save_path_ << "': " << e.what();
        throw;
    }
}

// Builds the json written for the given node and writes its file-backed descendants to their own files.
// Children without file info have no file-backed descendants (see resolveSubConfigFiles) => written inline as they are.
nlohmann::json ConfigJSON::buildNode(const nlohmann::json& node,
                                     const std::vector<SubConfigFile>& file_info)
{
    nlohmann::json output;

    // all keys except the sub-configs, which are rebuilt below
    for (const auto& [key, value] : node.items())
    {
        if (key == Configuration::SubConfigSection || key == ConfigJSON::SubConfigFileSection)
            continue;

        output[key] = value;
    }

    if (!node.contains(Configuration::SubConfigSection) || !node.at(Configuration::SubConfigSection).is_array())
        return output;

    std::map<std::pair<std::string, std::string>, const SubConfigFile*> file_backed;
    for (const auto& scf : file_info)
        file_backed[{scf.class_name, scf.instance_name}] = &scf;

    for (const auto& child : node.at(Configuration::SubConfigSection))
    {
        auto it = file_backed.find({Configuration::getClassName(child), Configuration::getInstanceName(child)});

        if (it == file_backed.end())                // inline without file-backed descendants
        {
            output[Configuration::SubConfigSection].push_back(child);
        }
        else if (it->second->filename.empty())      // inline with file-backed descendants
        {
            output[Configuration::SubConfigSection].push_back(buildNode(child, it->second->children));
        }
        else                                        // file-backed
        {
            saveToFile(child, CURRENT_CONF_DIRECTORY + it->second->filename, it->second->children);
            output[ConfigJSON::SubConfigFileSection].push_back(it->second->filename);
        }
    }

    return output;
}

void ConfigJSON::saveToFile(const nlohmann::json& json,
                            const std::string& file_path,
                            const std::vector<SubConfigFile>& file_info)
{
    logdbg << "saving to '" << file_path << "'";

    // writes the file-backed descendants first
    const nlohmann::json output = buildNode(json, file_info);

    std::ofstream file(file_path);
    if (!file.is_open())
    {
        logerr << "failed to open file for writing: '" << file_path << "'";
        throw std::runtime_error("ConfigJSON::saveToFile: failed to open '" + file_path + "'");
    }

    file << output.dump(4);
}
