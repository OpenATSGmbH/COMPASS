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

#include "compass_filter_export.h"

#include "configurable.h"
#include "ifilterprovider.h"
#include "imanager.h"
#include "appmode.h"
#include "dbfilter.h"
#include "dbcontentmanagervariableresolver.h"

#include <QObject>

#include <map>
#include <string>
#include <vector>
#include <memory>

class DataSourcesFilter;
class DBContentManager;
class DBInterface;
namespace context { class DBContextManager; }
class ViewableDataConfig;
class Buffer;

namespace dbContent {

class Variable;
class VariableSet;

}

class COMPASS_FILTER_API FilterManager : public QObject, public Configurable, public IFilterProvider, public IManager
{
    Q_OBJECT
signals:
    void changedFiltersSignal();

    // for the filter widgets
    void filterChangedSignal(DBFilter* filter, DBFilter::Change change);
    void useFiltersChangedSignal();
    void databaseOpenedSignal();
    void databaseClosedSignal();

public slots:

    void databaseOpenedSlot();
    void databaseClosedSlot();
    void dataSourcesChangedSlot();
    /// sector layers or the active context changed, refreshes the Sectors filter
    void sectorsChangedSlot();

    void appModeSwitchSlot (AppMode app_mode_previous, AppMode app_mode_current);

    //void deleteFilterSlot(DBFilter* filter);

    void unshowViewPointSlot (const ViewableDataConfig* vp);
    void showViewPointSlot (const ViewableDataConfig* vp);

public:
    // FilterManager(const std::string& class_name, const std::string& instance_name, COMPASS* compass);
    FilterManager(nlohmann::json& config,
                  Configurable& parent,
                  DBContentManager& dbcont_man);
    virtual ~FilterManager();

    // peers, set by the composition root after all managers were created
    void setManagers(context::DBContextManager& ctx_man,
                     DBInterface& db_interface);
    bool checkWired() const override;

    bool useFilters() const override;
    void useFilters(bool useFilters);

    std::string getSQLCondition(const std::string& dbcontent_name, dbContent::VariableSet& read_set);

    // combined WHERE fragment for all active view filters applying to a DBContent, with the
    // referenced vars as required_vars. Replaces getSQLCondition (no read-set side effect).
    FilterClause viewClause(const std::string& dbcontent_name) override;

    unsigned int getNumFilters();
    DBFilter* getFilter(unsigned int index);
    const std::vector<std::unique_ptr<DBFilter>>& filters() { return filters_; }

    bool hasFilter (const std::string& name);
    DBFilter* getFilter (const std::string& name);

    void deleteFilter(const std::string& name);

    // resets all filters
    void reset();

    void filterChanged(DBFilter& filter, DBFilter::Change change); // emits filterChangedSignal

    void sortFilters();

    void setConfigInViewPoint (nlohmann::json& data);
    void disableAllFilters ();

    void filterBuffers(std::map<std::string, std::shared_ptr<Buffer>>& data) override;

    void resetToStartupConfiguration();

    DBContentManager& dbContentManager() { return dbcontent_man_; }
    context::DBContextManager& dbContextManager();
    DBInterface& dbInterface();

    IDBVariableResolver& variableResolver() { return var_resolver_; }

protected:
    virtual GenerateResult generateSubConfigurable_impl(nlohmann::json& child_json) override;

    DBContentManager&                dbcontent_man_;
    DBContentManagerVariableResolver var_resolver_;

    // peers, set by the composition root
    context::DBContextManager* ctx_man_      = nullptr;
    DBInterface*               db_interface_ = nullptr;

    // database id, resets if changed
    std::string db_id_;
    bool use_filters_{false};

    std::vector<std::unique_ptr<DBFilter>> filters_;

    virtual void checkSubConfigurables();

    void loadNoData();

    bool checkDBContent (const std::string& dbcontent_name); // returns true if ok
};
