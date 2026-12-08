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

#include "dbfiltercondition.h"
#include "dbfilter.h"
#include "idbvariableresolver.h"
#include "stringconv.h"
#include "timeconv.h"
#include "global.h"
#include "logger.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QWidget>
#include <QApplication>
#include <QStyle>

#include <boost/algorithm/string/join.hpp>
#include <boost/algorithm/string/replace.hpp>

#include "traced_assert.h"

#include <algorithm>
#include <cctype>
#include <regex>
#include <sstream>
#include <stdexcept>

using namespace Utils;
using namespace std;

namespace
{

const std::string not_null_value = "NOT NULL"; // value of IS / IS NOT besides NULL

std::string upperTrimmed(const std::string& value)
{
    std::string str = String::trim(value);
    std::transform(str.begin(), str.end(), str.begin(), [] (unsigned char c) { return std::toupper(c); });
    return str;
}

/// the typed NULL token, case-insensitive (user manual, custom filters)
bool isNullToken(const std::string& value)
{
    return upperTrimmed(value) == filter_op::null_value;
}

bool isListOperator(const std::string& op)
{
    return op == filter_op::in || op == filter_op::not_in;
}

bool isNullOperator(const std::string& op)
{
    return op == filter_op::is || op == filter_op::is_not;
}

const std::vector<std::string>& allOperators()
{
    static const std::vector<std::string> ops {
        filter_op::equal, filter_op::not_equal, filter_op::greater, filter_op::greater_equal,
        filter_op::less, filter_op::less_equal, filter_op::between, filter_op::in, filter_op::not_in,
        filter_op::like, filter_op::not_like, filter_op::is, filter_op::is_not };

    return ops;
}

/**
 * Returns one (already converted) value as SQL literal for the data type. Throws
 * std::invalid_argument with a message for the user if the value does not fit the type, so
 * no invalid SQL is generated.
 */
std::string sqlLiteral(PropertyDataType data_type, std::string value_str)
{
    static const std::regex number_regex(R"([+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?)");
    static const std::regex integer_regex(R"([+-]?\d+)");
    static const std::regex time_regex(R"(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}(\.\d{1,6})?)");

    switch (data_type)
    {
        case PropertyDataType::STRING:
        {
            boost::replace_all(value_str, "'", "''");
            return "'" + value_str + "'";
        }
        case PropertyDataType::JSON:
            throw std::invalid_argument("a JSON variable can only be checked with IS or IS NOT");
        case PropertyDataType::TIMESTAMP:
        {
            // stored as milliseconds since the epoch, see Utils::Time::toLong()
            if (std::regex_match(value_str, integer_regex))
                return value_str;

            if (std::regex_match(value_str, time_regex))
            {
                bool ok = false;
                auto timestamp = Time::fromString(value_str, &ok);

                if (ok && !timestamp.is_not_a_date_time())
                    return std::to_string(Time::toLong(timestamp));
            }

            throw std::invalid_argument("'" + value_str + "' is not a time, expected YYYY-MM-DD HH:MM:SS.sss");
        }
        case PropertyDataType::BOOL:
        {
            std::string upper = upperTrimmed(value_str);

            if (upper == "0" || upper == "1")
                return upper;
            if (upper == "TRUE" || upper == "FALSE")
                return upper == "TRUE" ? "1" : "0";

            throw std::invalid_argument("'" + value_str + "' is not a boolean value, expected 0, 1, true or false");
        }
        default: // numeric types
        {
            if (!std::regex_match(value_str, number_regex))
                throw std::invalid_argument("'" + value_str + "' is not a number");

            return value_str;
        }
    }
}

}

DBFilterCondition::DBFilterCondition(nlohmann::json& config, DBFilter* parent)
    : Configurable(config, parent),
      var_resolver_(parent->variableResolver()),
      filter_parent_(parent)
{
    registerParameter("operator", &operator_, std::string(">"));
    registerParameter("absolute_value", &absolute_value_, false);

    registerParameter("variable_dbcontent_name", &variable_dbcontent_name_, std::string());
    registerParameter("variable_name", &variable_name_, std::string());

    registerParameter("display_instance_name", &display_instance_name_, false);

    registerParameter("reset_value", &reset_value_, std::string(""));
    registerParameter("value", &value_, std::string());
    registerParameter("value2", &value2_, std::string());
    registerParameter("include_null", &include_null_, false);

    logdbg << "start" << instanceName() << " value " << value_
           << " usable " << usable_ << " invalid " << value_invalid_;

    if (display_instance_name_)
        base_label_text_ = instanceName() + " " + operator_;
    else
        base_label_text_ = variable_name_ + " " + operator_;

    label_ = new QLabel();
    label_->setText(tr((label_prefix_ + base_label_text_).c_str()));

    edit_ = new QLineEdit(tr(value_.c_str()));
    edit_->setObjectName("filter_condition_" + QString::fromStdString(instanceName()));
    edit_->setMaxLength(16*1024*1024);
    connect(edit_, SIGNAL(textChanged(QString)), this, SLOT(valueChanged()));

    if (!usable_)
    {
        label_->setDisabled(true);
        edit_->setDisabled(true);
    }
}

DBFilterCondition::~DBFilterCondition() = default;

void DBFilterCondition::invert()
{
    // TODO
    // op_and_=!op_and_;
}

/**
 * Returns if variable_ exists in DBContent of type
 */
bool DBFilterCondition::filters(const std::string& dbcontent_name)
{
    traced_assert(usable_);

    return hasVariable(dbcontent_name);
}

FilterClause DBFilterCondition::getClause(const std::string& dbcontent_name)
{
    traced_assert(usable_);
    traced_assert(hasVariable(dbcontent_name));

    return sqlFor(var_resolver_, dbcontent_name, variable_name_, variable_dbcontent_name_,
                  operator_, value_, value2_, include_null_, absolute_value_);
}

FilterClause DBFilterCondition::sqlFor(
    IDBVariableResolver& resolver, const std::string& dbcontent_name,
    const std::string& variable_name, const std::string& variable_dbcontent_name,
    const std::string& op, const std::string& value, const std::string& value2,
    bool include_null, bool absolute_value, bool value_is_representation)
{
    FilterClause clause;

    // variable not resolvable for this content -> no constraint (mirrors the config path's
    // cond->filters() skip), so callers may pass meta variables blindly per content
    if (!variableResolvable(resolver, dbcontent_name, variable_name, variable_dbcontent_name))
        return clause;

    std::string variable_prefix;
    std::string variable_suffix;

    if (absolute_value)
    {
        variable_prefix = "ABS(";
        variable_suffix = ")";
    }

    std::string db_item_str = resolver.variableDBTableName(
                                  dbcontent_name, variable_name, variable_dbcontent_name)
                              + "."
                              + resolver.variableDBColumnName(
                                  dbcontent_name, variable_name, variable_dbcontent_name);

    std::string col_expr = variable_prefix + db_item_str + variable_suffix;

    if (isNullOperator(op))
    {
        // value NULL or NOT NULL, see the operator table of the user manual
        std::string null_value = upperTrimmed(value);

        if (null_value != filter_op::null_value && null_value != not_null_value)
            throw std::invalid_argument("only NULL or NOT NULL is possible with '" + op + "'");

        bool not_null = (null_value == not_null_value) != (op == filter_op::is_not);

        clause.sql = col_expr + " " + (not_null ? "IS NOT NULL" : filter_op::is_null);
    }
    else
    {
        string val_str;
        bool null_contained;

        tie(val_str, null_contained) = transformValue(
            resolver, dbcontent_name, variable_name, variable_dbcontent_name, op, value,
            value_is_representation);

        bool needs_null_or = null_contained || include_null;
        bool is_between = (op == filter_op::between);
        bool has_main_condition = false;

        std::stringstream ss;

        if (needs_null_or)
            ss << "(";

        if (is_between)
        {
            std::string val2_str;
            bool null2;
            tie(val2_str, null2) = transformValue(
                resolver, dbcontent_name, variable_name, variable_dbcontent_name, op, value2,
                value_is_representation);
            ss << col_expr << " " << filter_op::between << " " << val_str
               << " " << filter_op::logic_and << " " << val2_str;
            has_main_condition = true;
        }
        else if (null_contained && val_str.size())
        {
            ss << col_expr << " " << op << val_str;
            has_main_condition = true;
        }
        else if (!null_contained)
        {
            ss << col_expr << " " << op << val_str;
            has_main_condition = true;
        }

        if (needs_null_or)
        {
            if (has_main_condition)
                ss << " " << filter_op::logic_or << " ";
            ss << col_expr << " " << filter_op::is_null << ")";
        }

        clause.sql = ss.str();
    }

    // a plain column is read directly. A Report Variable lives in a joined Report Table and the
    // join is generated from the read set (SQLGenerator::getReportTableJoinClause), so it is
    // a required var
    if (resolver.reportVariableExistsIn(variable_name, variable_dbcontent_name, dbcontent_name))
        resolver.addVariableToReadSet(dbcontent_name, variable_name, variable_dbcontent_name,
                                      clause.required_vars);

    return clause;
}

std::string DBFilterCondition::getConditionString(const std::string& dbcontent_name, dbContent::VariableSet& read_set, bool& first,
                                                   const std::string& logic_op)
{
    logdbg << "dbcont_name " << dbcontent_name << " first " << first;

    // the same condition as getClause(), joined to the previous conditions
    FilterClause clause = getClause(dbcontent_name);

    if (clause.empty())
        return "";

    std::string condition;

    if (!first)
        condition = " " + logic_op + " ";

    first = false;

    condition += clause.sql;

    loginf << instanceName() << ": '" << condition << "'";

    return condition;
}

void DBFilterCondition::valueChanged()
{
    logdbg;
    traced_assert(usable_);
    traced_assert(edit_);

    std::string new_value = edit_->text().toStdString();

    value_invalid_ = checkValueInvalid(new_value);

    if (!value_invalid_ && value_ != new_value)
    {
        value_ = new_value;
    }

    loginf << "value '" << value_ << "' invalid "
           << value_invalid_;

    updateValueStyle();
}

void DBFilterCondition::updateValueStyle()
{
    traced_assert(edit_);

    // the typed value, else the stored one (e.g. from the configuration)
    std::string reason = value_invalid_ ? value_error_ : invalidReason();

    edit_->setStyleSheet(reason.size() ? LINE_EDIT_INVALID_STYLE : "");
    edit_->setToolTip(QString::fromStdString(reason));
}

std::string DBFilterCondition::getVariableName() const
{
    return variable_name_;
}

void DBFilterCondition::setVariableName(const std::string& variable_name)
{
    loginf << "name '" << variable_name << "'";

    if (variable_name != variable_name_)
    {
        variable_name_ = variable_name;

        reset();
    }
}

bool DBFilterCondition::hasVariable(const std::string& dbcontent_name)
{
    return variableResolvable(var_resolver_, dbcontent_name, variable_name_,
                              variable_dbcontent_name_);
}

bool DBFilterCondition::variableResolvable(
    IDBVariableResolver& resolver, const std::string& dbcontent_name,
    const std::string& variable_name, const std::string& variable_dbcontent_name)
{
    if (variable_dbcontent_name == META_OBJECT_NAME)
    {
        if (!resolver.existsMetaVariable(variable_name))
            return false;

        return resolver.metaVariableExistsIn(variable_name, dbcontent_name);
    }
    else if (resolver.reportVariableExistsIn(variable_name, variable_dbcontent_name, dbcontent_name))
    {
        //a Report Variable is joined onto the host data content, so the names differ
        return true;
    }
    else
    {
        if (dbcontent_name != variable_dbcontent_name)
            return false;

        if (!resolver.existsDBContent(variable_dbcontent_name))
            return false;

        return resolver.dbContentHasVariable(variable_dbcontent_name, variable_name);
    }
}


void DBFilterCondition::update()
{
    if (display_instance_name_)
        base_label_text_ = instanceName() + " " + operator_;
    else
        base_label_text_ = variable_name_ + " " + operator_;

    label_->setText(tr((label_prefix_ + base_label_text_).c_str()));
    edit_->setText(tr(value_.c_str()));
}

void DBFilterCondition::setLabelPrefix(const std::string& prefix)
{
    label_prefix_ = prefix;
    label_->setText(tr((label_prefix_ + base_label_text_).c_str()));
}

void DBFilterCondition::setValue(const std::string& value)
{
    logdbg << "len " << value.size();

    value_ = value;

    update();
}

void DBFilterCondition::reset()
{
    traced_assert(usable_);

    std::string value;

    value = reset_value_;

    value_ = value;
    value_invalid_ = checkValueInvalid(value_);

    loginf << "value '" << value_ << " invalid " << value_invalid_;

    update();
}

bool DBFilterCondition::getDisplayInstanceId() const
{
    return display_instance_name_;
}

bool DBFilterCondition::checkValueInvalid(const std::string& new_value)
{
    traced_assert(usable_);

    value_error_ = valueError(var_resolver_, variable_name_, variable_dbcontent_name_,
                              operator_, new_value, value2_);

    if (value_error_.size())
        loginf << instanceName() << ": value '" << new_value << "' invalid: " << value_error_;

    return value_error_.size();
}

std::string DBFilterCondition::invalidReason()
{
    if (value_invalid_)
        return "entered value invalid: " + value_error_;

    // the stored value, e.g. from the configuration, is checked on use: the variables of the
    // database are only known once it is open
    return valueError(var_resolver_, variable_name_, variable_dbcontent_name_,
                      operator_, value_, value2_);
}

std::string DBFilterCondition::valueError(
    IDBVariableResolver& resolver, const std::string& variable_name,
    const std::string& variable_dbcontent_name, const std::string& op,
    const std::string& value, const std::string& value2)
{
    const auto& ops = allOperators();

    if (std::find(ops.begin(), ops.end(), op) == ops.end())
        return "unknown operator '" + op + "'";

    // the data contents the variable restricts, the value is checked for each of them
    std::vector<std::string> dbcontent_names;

    if (variable_dbcontent_name == META_OBJECT_NAME)
    {
        if (!resolver.existsMetaVariable(variable_name))
            return "variable '" + variable_name + "' not available";

        dbcontent_names = resolver.metaVariableDBContentNames(variable_name);
    }
    else
    {
        // a Report Variable is named by its report, its values are checked for its host data contents
        dbcontent_names = resolver.reportVariableDBContentNames(variable_name, variable_dbcontent_name);

        if (dbcontent_names.empty())
        {
            // e.g. a Report Variable of a report that is not in the database
            if (!variableResolvable(resolver, variable_dbcontent_name, variable_name, variable_dbcontent_name))
                return "variable '" + variable_name + "' of '" + variable_dbcontent_name + "' not available";

            dbcontent_names.push_back(variable_dbcontent_name);
        }
    }

    if (isNullOperator(op))
    {
        std::string null_value = upperTrimmed(value);

        if (null_value != filter_op::null_value && null_value != not_null_value)
            return "only NULL or NOT NULL is possible with '" + op + "'";

        return "";
    }

    if (String::trim(value).empty())
        return "a value is needed";

    if (op == filter_op::between)
    {
        if (String::trim(value2).empty())
            return "a Max value is needed";

        if (isNullToken(value) || isNullToken(value2))
            return "NULL is not possible with BETWEEN";
    }

    for (const auto& dbcontent_name : dbcontent_names)
    {
        try
        {
            transformValue(resolver, dbcontent_name, variable_name, variable_dbcontent_name, op, value);

            if (op == filter_op::between)
                transformValue(resolver, dbcontent_name, variable_name, variable_dbcontent_name, op, value2);
        }
        catch (const std::exception& e)
        {
            return e.what();
        }
    }

    return "";
}

std::pair<std::string, bool> DBFilterCondition::getTransformedValue(
    const std::string& untransformed_value, const std::string& dbcontent_name)
{
    return transformValue(var_resolver_, dbcontent_name, variable_name_, variable_dbcontent_name_,
                          operator_, untransformed_value);
}

std::pair<std::string, bool> DBFilterCondition::transformValue(
    IDBVariableResolver& resolver, const std::string& dbcontent_name,
    const std::string& variable_name, const std::string& variable_dbcontent_name,
    const std::string& op, const std::string& untransformed_value,
    bool value_is_representation)
{
    if (isNullOperator(op))
        throw std::invalid_argument("'" + op + "' takes NULL or NOT NULL, no value");

    std::vector<std::string> value_strings;

    if (isListOperator(op))
        value_strings = String::split(untransformed_value, ',');
    else
        value_strings.push_back(untransformed_value);

    auto data_type = resolver.variableDataType(dbcontent_name, variable_name, variable_dbcontent_name);

    bool null_set = false;
    std::vector<std::string> transformed_value_strings;

    for (const auto& value_it : value_strings)
    {
        std::string value_str = String::trim(value_it);

        if (value_str.empty())
            continue;

        if (isNullToken(value_str)) // NULL token, added as IS NULL
        {
            null_set = true;
            continue;
        }

        // a list as single value, e.g. '!=' with '20,21': only IN and NOT IN take lists, and
        // the representation conversions would read only a part of it
        if (!isListOperator(op) && data_type != PropertyDataType::STRING
            && value_str.find(',') != std::string::npos)
        {
            std::string hint = (op == filter_op::equal || op == filter_op::not_equal)
                               ? ", use IN or NOT IN for a list of values" : "";

            throw std::invalid_argument("only one value is possible with '" + op + "'" + hint);
        }

        if (value_is_representation && resolver.variableHasNonStandardRepresentation(
                dbcontent_name, variable_name, variable_dbcontent_name))
            value_str = resolver.variableValueFromRepresentation(
                dbcontent_name, variable_name, variable_dbcontent_name, value_str);

        // throws if the value does not fit the data type, checkValueInvalid() rejects it then
        transformed_value_strings.push_back(sqlLiteral(data_type, value_str));
    }

    if (transformed_value_strings.empty() && !null_set)
        throw std::invalid_argument("a value is needed");

    std::string value_str;

    if (transformed_value_strings.size()) // can be empty if only NULL
    {
        if (!isListOperator(op))
        {
            traced_assert(transformed_value_strings.size() == 1);
            value_str = transformed_value_strings.at(0);
        }
        else
            value_str = "(" + boost::algorithm::join(transformed_value_strings, ",") + ")";
    }

    return {value_str, null_set};
}

