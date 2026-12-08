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

#include "dbfilter.h"
#include "dbfilterwidget.h"
#include "dbfiltercondition.h"
#include "dbfilterwidget.h"
#include "filtermanager.h"
#include "idbvariableresolver.h"
#include "logger.h"
#include "timeofdayfilterwidget.h"

#include <QVBoxLayout>

#include <boost/algorithm/string.hpp>
#include <boost/regex.hpp>


using namespace nlohmann;

// DBFilter::DBFilter(const std::string& class_name, const std::string& instance_name,
//                    Configurable* parent, bool is_generic)
//     : Configurable(class_name, instance_name, parent) ...

DBFilter::DBFilter(nlohmann::json& config, bool is_generic,
                   FilterManager* parent, IDBVariableResolver& var_resolver)
    : Configurable(config, parent),
      filter_manager_(parent),
      var_resolver_(var_resolver)
{
    registerParameter("name", &name_, instanceName());
    registerParameter("is_custom", &is_custom_, false);

    registerParameter("active", &active_, false);
    registerParameter("visible", &visible_, false);

    registerParameter("widget_visible", &widget_visible_, true);
    registerParameter("condition_logic", &condition_logic_, filter_op::logic_and);

    if (className().compare("DBFilter") == 0)  // else do it in subclass
        createSubConfigurables();
}

DBFilter::~DBFilter()
{
    logdbg << "instance_name " << instanceName();

    widget_ = nullptr;
    conditions_.clear();
}

void DBFilter::setActive(bool active)
{
    //    if (active_ && !active)
    //        FilterManager::getInstance().setChanged();

    traced_assert(!unusable_);

    active_ = active;

    if (widget_)
        widget_->update();
}

bool DBFilter::getActive() { return active_ && !disabled_; }

bool DBFilter::getVisible() { return visible_; }
void DBFilter::setVisible(bool visible)
{
    traced_assert(!unusable_);

    visible_ = visible;
}

void DBFilter::setName(const std::string& name)
{
    traced_assert(!unusable_);

    name_ = name;

    if (widget_)
        widget_->update();
}

void DBFilter::conditionLogic(const std::string& logic)
{
    traced_assert(logic == filter_op::logic_and || logic == filter_op::logic_or);
    condition_logic_ = logic;
}

bool DBFilter::filters(const std::string& dbcont_name)
{
    if (unusable_)
        return false;

    bool ret = false;

    for (unsigned int cnt = 0; cnt < conditions_.size(); cnt++)
    {
        ret |= conditions_.at(cnt)->filters(dbcont_name);
    }

    logdbg << "dbcont " << dbcont_name << " " << ret;

    return ret;
}


//  If active, returns concatenated condition strings from all sub-conditions and sub-filters, else
//  returns empty string.
std::string DBFilter::getConditionString(
    const std::string& dbcontent_name, dbContent::VariableSet& read_set, bool& first)
{
    traced_assert(!unusable_);

    std::stringstream ss;

    if (active_)
    {
        bool use_or = (condition_logic_ == filter_op::logic_or);

        // for OR mode, collect conditions internally with a local first flag,
        // then wrap in parens and AND-join with outer query
        bool local_first = true;

        for (unsigned int cnt = 0; cnt < conditions_.size(); cnt++)
        {
            std::string invalid_reason = conditions_.at(cnt)->invalidReason();

            if (invalid_reason.size())
            {
                logwrn << "DBFilter " << instanceName() << ": condition "
                       << conditions_.at(cnt)->instanceName() << " skipped, " << invalid_reason;
                continue;
            }

            if (!conditions_.at(cnt)->filters(dbcontent_name))
                continue;

            if (use_or)
            {
                std::string text =
                    conditions_.at(cnt)->getConditionString(dbcontent_name, read_set, local_first, filter_op::logic_or);
                ss << text;
            }
            else
            {
                std::string text =
                    conditions_.at(cnt)->getConditionString(dbcontent_name, read_set, first);
                ss << text;
            }
        }

        // for OR mode, wrap in parens and join with outer AND chain
        if (use_or && !local_first) // local_first==false means we added at least one condition
        {
            std::string or_block = ss.str();
            ss.str("");

            if (!first)
                ss << " " << filter_op::logic_and << " ";
            first = false;

            ss << "(" << or_block << ")";
        }
    }

    loginf << instanceName() << ": dbcont " << dbcontent_name
           << " here '" << ss.str() << "' first " << first;

    return ss.str();
}

/**
 * Condition-list clause: combine the active, applicable conditions' clauses with the
 * filter's logic (AND flat, OR parenthesised). Mirrors getConditionString with first=true.
 */
FilterClause DBFilter::getClause(const std::string& dbcontent_name)
{
    traced_assert(!unusable_);

    FilterClause clause;

    if (!active_)
        return clause;

    std::vector<FilterClause> parts;

    for (const auto& cond : conditions_)
    {
        std::string invalid_reason = cond->invalidReason();

        if (invalid_reason.size())
        {
            logwrn << "DBFilter " << instanceName() << ": condition "
                   << cond->instanceName() << " skipped, " << invalid_reason;
            continue;
        }

        if (!cond->filters(dbcontent_name))
            continue;

        parts.push_back(cond->getClause(dbcontent_name));
    }

    return (condition_logic_ == filter_op::logic_or) ? combineOr(parts) : combineAnd(parts);
}

GenerateResult DBFilter::generateSubConfigurable_impl(nlohmann::json& child_json)
{
    const auto& class_name = Configuration::getClassName(child_json);

    logdbg << "start" << className() << " instance " << instanceName();

    if (class_name == "DBFilterCondition")
    {
        logdbg << "generating condition";
        conditions_.emplace_back(std::unique_ptr<DBFilterCondition>(new DBFilterCondition(child_json, this)));
        DBFilterCondition* condition = conditions_.back().get();

        unusable_ = unusable_ | !condition->usable();

        if (widget_)
        {
            if (unusable_)  // bit of a hack. think about order of generation.
            {
                widget_->collapse();
                widget_->setDisabled(true);
            }
            else
                widget_->updateChildWidget();
        }
    }
    else
        return GenerateResult::Unknown;

    return GenerateResult::Generated;
}

DBFilterWidget* DBFilter::createWidget()
{
    if (name_ == "Time of Day")
        return new TimeOfDayFilterWidget(*this);

    return new DBFilterWidget(*this);
}

/**
 * Calls reset on all sub-conditions or sub-filters, sets changed_ flag.
 */
void DBFilter::reset()
{
    if (unusable_)
        return;

    for (unsigned int cnt = 0; cnt < conditions_.size(); cnt++)
    {
        conditions_.at(cnt)->reset();
    }
}

void DBFilter::clearConditions()
{
    conditions_.clear();
}

void DBFilter::deleteCondition(DBFilterCondition* condition)
{
    auto it = std::find_if(conditions_.begin(), conditions_.end(),
        [condition](const std::unique_ptr<DBFilterCondition>& ptr) { return ptr.get() == condition; });

    traced_assert(it != conditions_.end());
    conditions_.erase(it);
}

DBFilterWidget* DBFilter::widget()
{
    if (!widget_)
    {
        widget_.reset(createWidget());

        //a filter marked unusable before its widget existed
        if (unusable_)
        {
            widget_->collapse();
            widget_->setDisabled(true);
        }
    }

    traced_assert(widget_);
    return widget_.get();
}

void DBFilter::saveViewPointConditions (nlohmann::json& filters)
{
    traced_assert(!filters.contains(name_));
    filters[name_] = json::object();
    json& filter = filters.at(name_);

    for (auto& cond_it : conditions_)
    {
        traced_assert(!filter.contains(cond_it->instanceName()));
        filter[cond_it->instanceName()] = cond_it->getValue();
    }
}

void DBFilter::loadViewPointConditions (const nlohmann::json& filters)
{
    traced_assert(filters.is_object());
    traced_assert(filters.contains(name_));
    const nlohmann::json& filter = filters.at(name_);
    traced_assert(filter.is_object());

    // clear previous conditions
    for (auto& cond_it : conditions_)
        cond_it->setValue("");

    for (auto& cond_it : filter.get<json::object_t>())
    {
        std::string cond_name = cond_it.first;
        logdbg << "cond_name '"
               << cond_name << "' value '" << cond_it.second.dump() << "'";

        traced_assert(cond_it.second.is_string());
        std::string value = cond_it.second;

        auto it = find_if(conditions_.begin(), conditions_.end(),
                          [cond_name] (const std::unique_ptr<DBFilterCondition>& c) { return c->instanceName() == cond_name; } );

        if (it == conditions_.end())
            logerr << name_ << ": cond_name '" << cond_name << "' not found";
        else
            (*it)->setValue(value);
    }
}

void DBFilter::setUnusable(bool unusable)
{
    if (unusable_ == unusable)
        return;

    unusable_ = unusable;

    if (!widget_)
        return;

    if (unusable_)
    {
        widget_->collapse();
        widget_->setDisabled(true);
    }
    else
    {
        widget_->setDisabled(disabled_);
        widget_->expand();
        widget_->update();
    }
}

void DBFilter::updateToAppMode (AppMode app_mode)
{
    if (app_mode == AppMode::LiveRunning)
        disabled_ = !activeInLiveMode();
    else
        disabled_ = false;

    widget_->setDisabled(disabled_ || unusable_);

    if (widget_)
        widget_->update();
}

bool DBFilter::activeInLiveMode()
{
    return false;
}

std::vector<unsigned int> DBFilter::filterBuffer(const std::string& dbcontent_name, std::shared_ptr<Buffer> buffer)
{
    traced_assert(activeInLiveMode()); // re-implement in sub-class
    return std::vector<unsigned int>();
}

bool DBFilter::widgetVisible() const
{
    return widget_visible_;
}

void DBFilter::widgetVisible(bool widget_expanded)
{
    widget_visible_ = widget_expanded;
}
