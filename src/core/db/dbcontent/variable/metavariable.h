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

#pragma once

#include "configurable.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/variable/variable.h"

#include "json.hpp"

namespace dbContent
{

class MetaVariable : public Configurable
{
public:
    MetaVariable(nlohmann::json& config, DBContentManager* parent);
    virtual ~MetaVariable();

    bool hasVariables() const { return variables_.size() > 0; }
    PropertyDataType dataType() const;
    const std::string& dataTypeString() const;
    Variable::Representation representation();

    bool existsIn(const std::string& dbcontent_name);
    Variable& getFor(const std::string& dbcontent_name);
    std::string getNameFor(const std::string& dbcontent_name);
    void set(Variable& var);

    void removeVariable(const std::string& dbcontent_name);
    /// @brief Sets sub-variable name for DBContent
    void addVariable(const std::string& dbcontent_name, const std::string& dbcontvariable_name);
    /// @brief Sets the given variable as sub-variable for its DBContent
    void addVariable(Variable& var);

    const std::map<std::string, Variable&>& variables() { return variables_; }
    bool uses(const Variable& variable);

    std::string name() const;
    void name(const std::string& name);

    const std::string& description() const { return description_; }
    void description(const std::string& description) { description_ = description; }

    /// the variable per content with its origin, as lines or as html table
    std::string content(bool html = false) const;
    /// name, short name, description, data type and the content
    std::string info(bool html = false) const;

    /// the short name of the members when they agree, else empty
    std::string shortName() const;
    bool hasShortName() const { return shortName().size(); }
    /// name shown in the GUI: the name when it fits into max_chars, else the short name,
    /// 0 means no limit. Never an item, never a marker
    std::string displayName(unsigned int max_chars = 0) const;

    const std::string& group() const { return group_; }
    void group(const std::string& group) { group_ = group; }

    //    std::string getMinString() const;
    //    std::string getMaxString() const;
    //    std::string getMinStringRepresentation() const;
    //    std::string getMaxStringRepresentation() const;

    bool hasDBContent() const;

    DBContentManager& dbContentManager() { return object_manager_; }

protected:
    std::string name_;
    std::string description_; // optional in the config
    std::string group_;

    nlohmann::json dbcont_variables_; // dbcont name -> var name

    DBContentManager& object_manager_;

    std::map<std::string, Variable&> variables_; // dbcont name -> var

    void checkSubVariables();
};

}
