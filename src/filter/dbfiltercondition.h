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

#include <QObject>
#include "traced_assert.h"

#include "configurable.h"
#include "filterclause.h"

class IDBVariableResolver;
class DBFilter;

namespace dbContent
{
class VariableSet;
}


/**
 * One condition of a DBFilter (variable, operator, value), data only.
 * - the filter widget shows label and value, typed values come back through setInputValue()
 * - changes made on the data side (reset, view point, setValue) are reported by changedSignal()
 */
class DBFilterCondition : public QObject, public Configurable
{
    Q_OBJECT

signals:
    void changedSignal(); // label or value changed on the data side, the widget re-reads them

public:
    DBFilterCondition(nlohmann::json& config, DBFilter* parent);
    virtual ~DBFilterCondition();

    void invert();
    bool filters(const std::string& dbcontent_name);
    std::string getConditionString(const std::string& dbcontent_name, dbContent::VariableSet& read_set, bool& first,
                                   const std::string& logic_op = "AND");

    // The condition's WHERE fragment (no leading AND/OR join - the combiner joins), with the
    // referenced variables returned as required_vars instead of mutating a read set.
    FilterClause getClause(const std::string& dbcontent_name);

    // Stateless leaf renderer: one (variable, operator, value) condition -> WHERE fragment.
    // getClause delegates to this; any caller can build a generic condition clause from it.
    static FilterClause sqlFor(IDBVariableResolver& resolver,
                               const std::string& dbcontent_name,
                               const std::string& variable_name,
                               const std::string& variable_dbcontent_name,
                               const std::string& op,
                               const std::string& value,
                               const std::string& value2      = "",
                               bool include_null              = false,
                               bool absolute_value            = false,
                               // filter-UI values are display representations ("L1", a data
                               // source name, octal Mode 3/A); callers holding stored values
                               // (raw ids, longs) must pass false
                               bool value_is_representation   = true);

    void update();

    std::string getVariableName() const;
    void setVariableName(const std::string& variable_name);

    const std::string& getVariableDBContentName() const { return variable_dbcontent_name_; }

    bool hasVariable(const std::string& dbcontent_name);
    // whether the variable resolves for the content (meta or content-specific); the applicability
    // check shared by hasVariable()/filters() and the sqlFor() guard
    static bool variableResolvable(IDBVariableResolver& resolver,
                                   const std::string& dbcontent_name,
                                   const std::string& variable_name,
                                   const std::string& variable_dbcontent_name);

    bool getAbsoluteValue() { return absolute_value_; }
    void setAbsoluteValue(bool abs) { absolute_value_ = abs; }

    std::string getOperator() { return operator_; }
    void setOperator(std::string operator_val) { operator_ = operator_val; }

    std::string getValue() { return value_; }
    void setValue(const std::string& value);
    bool setInputValue(const std::string& value);

    std::string getValue2() { return value2_; }
    void setValue2(const std::string& value) { value2_ = value; }

    bool getIncludeNull() { return include_null_; }
    void setIncludeNull(bool include_null) { include_null_ = include_null; }

    std::string getResetValue() { return reset_value_; }
    void setResetValue(std::string reset_value) { reset_value_ = reset_value; }

    void reset();

    /// whether the condition is skipped: the entered value was rejected, or the stored value
    /// (e.g. from the configuration) does not fit the operator and the variable
    bool valueInvalid() { return !invalidReason().empty(); }
    /// why the condition is skipped, empty if it is valid
    std::string invalidReason();
    /// reason the last entered value was rejected, empty if it was accepted
    const std::string& lastValueError() const { return value_error_; }

    /// Checks a value (value2 for BETWEEN) for the operator and the variable: a single value or a
    /// comma-separated list (IN, NOT IN), values that fit the data type of the variable in all its
    /// data contents, NULL or NOT NULL for IS and IS NOT. Returns the reason for the user if the
    /// value is invalid, empty otherwise.
    static std::string valueError(IDBVariableResolver& resolver,
                                  const std::string& variable_name,
                                  const std::string& variable_dbcontent_name,
                                  const std::string& op,
                                  const std::string& value,
                                  const std::string& value2 = "");
    bool usable() const { return usable_; }

    bool getDisplayInstanceId() const;

    const std::string& labelPrefix() const { return label_prefix_; }
    void setLabelPrefix(const std::string& prefix);
    std::string labelText() const { return label_prefix_ + base_label_text_; }

private:
    IDBVariableResolver& var_resolver_;

    DBFilter* filter_parent_{nullptr};
    std::string operator_;
    bool absolute_value_{false};
    std::string value_;
    std::string value2_; // second value for BETWEEN operator
    std::string reset_value_;
    std::string variable_dbcontent_name_;
    std::string variable_name_;
    bool display_instance_name_ {false};
    bool include_null_{false};

    bool usable_{true};
    bool value_invalid_{false}; // the entered value was rejected, see checkValueInvalid()
    std::string value_error_;   // reason of the last rejection

    std::string label_prefix_; // "AND " or "OR " - set by widget
    std::string base_label_text_; // e.g. "altitude >"

    // transformed val, null contained
    std::pair<std::string, bool> getTransformedValue(const std::string& untransformed_value,
                                                     const std::string& dbcontent_name);
    // stateless value transform (IN-split, NULL token, representation, string quoting)
    static std::pair<std::string, bool> transformValue(
        IDBVariableResolver& resolver, const std::string& dbcontent_name,
        const std::string& variable_name, const std::string& variable_dbcontent_name,
        const std::string& op, const std::string& untransformed_value,
        bool value_is_representation = true);
    bool checkValueInvalid(const std::string& new_value);
};
