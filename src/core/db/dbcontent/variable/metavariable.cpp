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

//#include <boost/algorithm/string.hpp>

#include "dbcontent/variable/metavariable.h"

#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/variable/variable.h"
#include "stringconv.h"

#include <boost/algorithm/string/replace.hpp>

using namespace std;
using Utils::String::escapeHtml;

namespace dbContent
{

MetaVariable::MetaVariable(nlohmann::json& config, DBContentManager* parent)
    : Configurable(config, parent),
      object_manager_(*parent)
{
    registerParameter("name", &name_, std::string());
    registerParameter("description", &description_, std::string());
    registerParameter("group", &group_, std::string());
    registerParameter("dbcont_variables", &dbcont_variables_, nlohmann::json::object());

    traced_assert(name_.size() > 0);

    createSubConfigurables();

    logdbg << "name " << name_;
    for (auto it = dbcont_variables_.begin(); it != dbcont_variables_.end(); ++it)
    {
        const std::string& dbcontent_name = it.key();
        const std::string& dbcontvar_name = it.value();

        logdbg << "dbcontent " << dbcontent_name << ": variable name '" << dbcontvar_name << "'";

        if (!object_manager_.existsDBContent(dbcontent_name))
        {
            logerr << "name " << name_ << " dbcontvariable definition " << instanceName()
                   << " has unknown dbcont, ignoring";
            continue;
        }

        if (!object_manager_.dbContent(dbcontent_name).hasVariable(dbcontvar_name))
        {
            logerr << "name " << name_ << " dbcontvariable definition " << instanceName()
                   << " has unknown dbcont variable, ignoring";
            continue;
        }

        if (variables_.find(dbcontent_name) != variables_.end())
        {
            logerr << "name " << name_ << " dbcontvariable definition " << instanceName()
                   << " has already defined dbcont, ignoring";
            continue;
        }

        traced_assert(object_manager_.existsDBContent(dbcontent_name));
        traced_assert(object_manager_.dbContent(dbcontent_name).hasVariable(dbcontvar_name));
        traced_assert(variables_.find(dbcontent_name) == variables_.end());

        variables_.insert(std::pair<std::string, Variable&>(
            dbcontent_name, object_manager_.dbContent(dbcontent_name).variable(dbcontvar_name)));
    }

    checkSubVariables();
}

MetaVariable::~MetaVariable()
{
    variables_.clear();
}

bool MetaVariable::existsIn(const std::string& dbcontent_name)
{
    return variables_.count(dbcontent_name) > 0;
}

Variable& MetaVariable::getFor(const std::string& dbcontent_name)
{
    traced_assert(existsIn(dbcontent_name));
    return variables_.at(dbcontent_name);
}

std::string MetaVariable::getNameFor(const std::string& dbcontent_name)
{
    traced_assert(existsIn(dbcontent_name));
    return variables_.at(dbcontent_name).name();
}

void MetaVariable::set(Variable& var)
{
    string dbcontent_name = var.dbContent().name();

    loginf << name_ << ": dbcont " << dbcontent_name << " name " << var.name();

    if (existsIn(dbcontent_name))
        removeVariable(dbcontent_name);

    addVariable(var);
}

void MetaVariable::removeVariable(const std::string& dbcontent_name)
{
    loginf << name_ << ": dbcont " << dbcontent_name;
    traced_assert(existsIn(dbcontent_name));
    
    dbcont_variables_.erase(dbcontent_name);
    variables_.erase(dbcontent_name);
}

void MetaVariable::addVariable(const std::string& dbcontent_name, const std::string& dbcontvariable_name)
{
    traced_assert(object_manager_.existsDBContent(dbcontent_name));
    traced_assert(object_manager_.dbContent(dbcontent_name).hasVariable(dbcontvariable_name));

    addVariable(object_manager_.dbContent(dbcontent_name).variable(dbcontvariable_name));
}

void MetaVariable::addVariable(Variable& var)
{
    const std::string dbcontent_name = var.dbContent().name();

    loginf << name_ << ": dbcont " << dbcontent_name << " varname " << var.name();

    traced_assert(!existsIn(dbcontent_name));

    // both maps, the names are written back to the config
    dbcont_variables_[dbcontent_name] = var.name();
    variables_.insert(std::pair<std::string, Variable&>(dbcontent_name, var));
}

bool MetaVariable::uses(const Variable& variable)
{
    for (auto& var_it : variables_)
        if (var_it.second == variable)
            return true;

    return false;
}

std::string MetaVariable::name() const { return name_; }

void MetaVariable::name(const std::string& name) { name_ = name; }

std::string MetaVariable::content(bool html) const
{
    std::ostringstream ss;

    if (!html)
    {
        for (const auto& var_it : variables_)
            ss << var_it.first << ": " << var_it.second.name() << " " << var_it.second.originInfo() << endl;

        return ss.str();
    }

    if (!hasVariables())
        return "";

    // no borders, right padding => space between the columns
    const std::string td = "<td style=\"padding-right: 12px;\">";

    ss << "<table cellspacing=\"0\" cellpadding=\"1\">"
       << "<tr>" << td << "<b>DBContent</b></td>" << td << "<b>Variable</b></td>" << td << "<b>Origin</b></td></tr>";

    for (const auto& var_it : variables_)
        ss << "<tr>" << td << escapeHtml(var_it.first) << "</td>" << td << escapeHtml(var_it.second.name())
           << "</td>" << td << escapeHtml(var_it.second.originInfo()) << "</td></tr>";

    ss << "</table>";

    return ss.str();
}

std::string MetaVariable::info(bool html) const
{
    std::ostringstream ss;

    const std::string data_type = hasVariables() ? dataTypeString() : std::string();

    if (!html)
    {
        ss << "Name: '" << name_ << "'" << endl;

        if (hasShortName())
            ss << "Short Name: " << shortName() << endl;

        ss << "Data Type: " << data_type << endl;
        ss << "Description: " << description_ << endl;
        ss << content(false);

        return ss.str();
    }

    auto addRow = [ & ] (const std::string& label, const std::string& value)
    {
        std::string html_value = escapeHtml(value);
        boost::replace_all(html_value, "\n", "<br>");

        ss << "<tr><td valign=\"top\" style=\"padding-right: 8px;\"><b>" << label << ":</b></td><td>"
           << html_value << "</td></tr>";
    };

    // starts with a tag => shown as rich text in tooltips, borderless table => aligned values
    ss << "<table cellspacing=\"0\" cellpadding=\"1\">";

    addRow("Name", name_);

    if (hasShortName())
        addRow("Short Name", shortName());

    addRow("Data Type", data_type);
    addRow("Description", description_);

    // empty row => spacing before the variables table
    if (hasVariables())
        ss << "<tr><td>&nbsp;</td></tr>";

    ss << "</table>";

    ss << content(true);

    return ss.str();
}

std::string MetaVariable::shortName() const
{
    std::string short_name;

    for (const auto& var_it : variables_)
    {
        if (!var_it.second.hasShortName())
            continue;

        if (short_name.empty())
            short_name = var_it.second.shortName();
        else if (short_name != var_it.second.shortName())
            return "";
    }

    return short_name;
}

std::string MetaVariable::displayName(unsigned int max_chars) const
{
    if (!max_chars || name_.size() <= max_chars || !hasShortName())
        return name_;

    return shortName();
}

PropertyDataType MetaVariable::dataType() const
{
    traced_assert(hasVariables());

    //checked in checkSubVariables

    return variables_.begin()->second.dataType();
}

const std::string& MetaVariable::dataTypeString() const
{
    traced_assert(hasVariables());
    return Property::asString(dataType());
}

Variable::Representation MetaVariable::representation()
{
    traced_assert(hasVariables());

    //checked in checkSubVariables

    return variables_.begin()->second.representation();
}

//std::string MetaVariable::getMinString() const
//{
//    std::string value_string;

//    for (auto variable_it : variables_)
//    {
//        if (value_string.size() == 0)
//            value_string = variable_it.second.getMinString();
//        else
//            value_string = variable_it.second.getSmallerValueString(
//                value_string, variable_it.second.getMinString());
//    }
//    // traced_assert(value_string.size());
//    return value_string;
//}

//std::string MetaVariable::getMaxString() const
//{
//    std::string value_string;

//    for (auto variable_it : variables_)
//    {
//        if (value_string.size() == 0)
//            value_string = variable_it.second.getMaxString();
//        else
//            value_string = variable_it.second.getLargerValueString(
//                value_string, variable_it.second.getMaxString());
//    }
//    // traced_assert(value_string.size());
//    return value_string;
//}

//std::string MetaVariable::getMinStringRepresentation() const
//{
//    traced_assert(variables_.size());
//    return variables_.begin()->second.getRepresentationStringFromValue(getMinString());
//}

//std::string MetaVariable::getMaxStringRepresentation() const
//{
//    traced_assert(variables_.size());
//    return variables_.begin()->second.getRepresentationStringFromValue(getMaxString());
//}

bool MetaVariable::hasDBContent() const
{
    for (auto& variable_it : variables_)
    {
        if (variable_it.second.hasDBContent())
            return true;
    }

    return false;
}

void MetaVariable::checkSubVariables()
{
    if (hasVariables())
    {
        PropertyDataType data_type = variables_.begin()->second.dataType();

        for (auto& variable_it : variables_)
        {
            if (variable_it.second.dataType() != data_type)
            {
                logerr << "meta var " << name_
                       << " has different data types in sub variables ("
                       << Property::asString(data_type) << ", " << variable_it.second.dataTypeString() << ")";
                throw std::runtime_error("Conflicting data types in metavariable '" + name_ + "' (" +
                                         Property::asString(data_type) + " =/= " + variable_it.second.dataTypeString() + ")");
            }
        }

        string rep_str = variables_.begin()->second.representationString();

        for (auto& variable_it : variables_)
        {
            if (variable_it.second.representationString() != rep_str)
            {
                logerr << "meta var " << name_
                       << " has different representations in sub variables ("
                       << rep_str << ", " << variable_it.second.representationString() << ")";
                throw std::runtime_error("Conflicting representations in metavariable '" + name_ + "' (" +
                                         rep_str + " =/= " + variable_it.second.representationString() + ")");
            }
        }
    }
}

}
