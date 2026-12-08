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

#include "filtermanager.h"

#include "dbfilter.h"
#include "dbfiltercondition.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataengine.h"
#include "db_context_manager.h"
#include "filtermanagerwidget.h"
#include "logger.h"
#include "viewabledataconfig.h"
#include "viewpointkeys.h"
#include "utnfilter.h"
#include "adsbqualityfilter.h"
#include "acadfilter.h"
#include "acidfilter.h"
#include "mode3afilter.h"
#include "modecfilter.h"
#include "primaryonlyfilter.h"
#include "timestampfilter.h"
#include "trackertracknumberfilter.h"
#include "reftrajaccuracyfilter.h"
#include "mlatrufilter.h"
#include "excludedtimewindowsfilter.h"
#include "sectorsfilter.h"

#include "json.hpp"

using namespace std;
using namespace nlohmann;

// FilterManager::FilterManager(const std::string& class_name, const std::string& instance_name,
//                              COMPASS* compass)
//     : Configurable(class_name, instance_name, compass, "filter.json") ...

FilterManager::FilterManager(nlohmann::json& config,
                             Configurable& parent,
                             DBContentManager& dbcont_man)
    : Configurable(config, &parent),
      dbcontent_man_(dbcont_man),
      var_resolver_(dbcontent_man_)
{
    logdbg;

    registerParameter("use_filters", &use_filters_, false);
    registerParameter("db_id", &db_id_, std::string());

    createSubConfigurables();

    sortFilters();
}

/**
 * Sets the peer managers, called by the composition root right after all managers were created.
 */
void FilterManager::setManagers(context::DBContextManager& ctx_man,
                                DBInterface& db_interface)
{
    ctx_man_      = &ctx_man;
    db_interface_ = &db_interface;
}

/**
 */
bool FilterManager::checkWired() const
{
    return ctx_man_ && db_interface_;
}

context::DBContextManager& FilterManager::dbContextManager()
{
    traced_assert(ctx_man_);
    return *ctx_man_;
}

/**
 */
DBInterface& FilterManager::dbInterface()
{
    traced_assert(db_interface_);
    return *db_interface_;
}

FilterManager::~FilterManager()
{
    filters_.clear();

    if (widget_)
    {
        delete widget_;
        widget_ = nullptr;
    }
}

bool FilterManager::useFilters() const
{
    return use_filters_;
}

void FilterManager::useFilters(bool use_filters)
{
    use_filters_ = use_filters;
    loginf << "use " << use_filters_;

    if (widget_)
        widget_->updateUseFilters();
}

GenerateResult FilterManager::generateSubConfigurable_impl(nlohmann::json& child_json)
{
    const auto& class_name = Configuration::getClassName(child_json);
    const auto& instance_name = Configuration::getInstanceName(child_json);

    if (hasSubConfigurable(class_name, instance_name))
    {
        logerr << "filter " << instance_name
               << " already present";
        return GenerateResult::Skipped;
    }

    logdbg << "filter class_name " << class_name << " instance_name " << instance_name;

    if (class_name == "DBFilter")
    {
        DBFilter* filter = new DBFilter(child_json, true, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "ADSBQualityFilter")
    {
        ADSBQualityFilter* filter = new ADSBQualityFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "ACADFilter")
    {
        ACADFilter* filter = new ACADFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "ACIDFilter")
    {
        ACIDFilter* filter = new ACIDFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "Mode3AFilter")
    {
        Mode3AFilter* filter = new Mode3AFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "ModeCFilter")
    {
        ModeCFilter* filter = new ModeCFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "TimestampFilter")
    {
        TimestampFilter* filter = new TimestampFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "TrackerTrackNumberFilter")
    {
        TrackerTrackNumberFilter* filter = new TrackerTrackNumberFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "UTNFilter")
    {
        UTNFilter* filter = new UTNFilter(child_json, this, var_resolver_);

        filters_.emplace_back(filter);
    }
    else if (class_name == "PrimaryOnlyFilter")
    {
        PrimaryOnlyFilter* filter = new PrimaryOnlyFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "RefTrajAccuracyFilter")
    {
        RefTrajAccuracyFilter* filter = new RefTrajAccuracyFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "MLATRUFilter")
    {
        MLATRUFilter* filter = new MLATRUFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "SectorsFilter")
    {
        SectorsFilter* filter = new SectorsFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else if (class_name == "ExcludedTimeWindowsFilter")
    {
        ExcludedTimeWindowsFilter* filter = new ExcludedTimeWindowsFilter(child_json, this, var_resolver_);
        filters_.emplace_back(filter);
    }
    else
        return GenerateResult::Unknown;

    return GenerateResult::Generated;
}

bool FilterManager::checkDBContent (const std::string& dbcontent_name)
{
    if (!dbcontent_man_.existsDBContent(dbcontent_name))
    {
        loginf << "failed because of non-existing dbcontbject '" << dbcontent_name << "'";
        return false;
    }

    DBContent& object = dbcontent_man_.dbContent(dbcontent_name);

    if (!object.existsInDB())
    {
        loginf << "failed because of empty dbcontbject '" << dbcontent_name << "'";
        return false;
    }

    return true;
}

void FilterManager::checkSubConfigurables()
{
    auto ensureFilter = [this](const std::string& classid)
    {
        if (std::find_if(filters_.begin(), filters_.end(),
                         [&classid](const unique_ptr<DBFilter>& x) { return x->className() == classid;}) == filters_.end())
        {
            auto& child_json = addNewSubConfiguration(classid, classid+"0");
            createSubConfigurable(child_json);
        }
    };

    ensureFilter("UTNFilter");
    ensureFilter("TimestampFilter");
    ensureFilter("TrackerTrackNumberFilter");
    ensureFilter("RefTrajAccuracyFilter");
    ensureFilter("MLATRUFilter");
    ensureFilter("ExcludedTimeWindowsFilter");
    ensureFilter("SectorsFilter");
}

std::string FilterManager::getSQLCondition(const std::string& dbcontent_name, dbContent::VariableSet& read_set)
{
    traced_assert(dbcontent_man_.dbContent(dbcontent_name).loadable());

    std::stringstream ss;

    bool first = true;
    std::string condition_str;

    for (auto& filter : filters_)
    {
        logdbg << "filter " << filter->instanceName() << " active "
               << filter->getActive() << " filters " << dbcontent_name << " "
               << filter->filters(dbcontent_name);

        if (filter->getActive() && filter->filters(dbcontent_name))
        {
            condition_str = filter->getConditionString(dbcontent_name, read_set, first);

            logdbg << "filter " << filter->instanceName()
                   << " condition '" << condition_str << "'";

            ss << condition_str;
        }
    }

    loginf << "name " << dbcontent_name << " '" << ss.str() << "'";
    return ss.str();
}

FilterClause FilterManager::viewClause(const std::string& dbcontent_name)
{
    traced_assert(dbcontent_man_.dbContent(dbcontent_name).loadable());

    std::vector<FilterClause> parts;

    for (auto& filter : filters_)
    {
        if (filter->getActive() && filter->filters(dbcontent_name))
            parts.push_back(filter->getClause(dbcontent_name));
    }

    return combineAnd(parts);
}

unsigned int FilterManager::getNumFilters() { return filters_.size(); }

DBFilter* FilterManager::getFilter(unsigned int index)
{
    traced_assert(index < filters_.size());

    return filters_.at(index).get();
}

bool FilterManager::hasFilter (const std::string& name)
{
    auto it = find_if(filters_.begin(), filters_.end(), [name] (const unique_ptr<DBFilter>& f)
    { return f->getName() == name; } );

    return it != filters_.end();
}

DBFilter* FilterManager::getFilter (const std::string& name)
{
    auto it = find_if(filters_.begin(), filters_.end(), [name] (const unique_ptr<DBFilter>& f)
    { return f->getName() == name; } );

    traced_assert(it != filters_.end());

    return it->get();
}

void FilterManager::deleteFilter(const std::string& name)
{
    auto it = std::find_if(filters_.begin(), filters_.end(), 
        [&name](const std::unique_ptr<DBFilter>& f) { return f->getName() == name; });

    traced_assert(it != filters_.end());
    filters_.erase(it);
}

void FilterManager::sortFilters()
{
    std::sort(filters_.begin(), filters_.end(),
        [](const std::unique_ptr<DBFilter>& a, const std::unique_ptr<DBFilter>& b) {
            return a->getName() < b->getName();
        });
}


void FilterManager::reset()
{
    for (unsigned int cnt = 0; cnt < filters_.size(); cnt++)
    {
        if (!filters_.at(cnt)->unusable())
            filters_.at(cnt)->reset();
    }
}

//void FilterManager::deleteFilterSlot(DBFilter* filter)
//{
//    auto it = find(filters_.begin(), filters_.end(), filter);
//    if (it == filters_.end())
//        throw std::runtime_error("FilterManager: deleteFilter: called with unknown filter");
//    else
//    {
//        filters_.erase(it);
//    }

//    emit changedFiltersSignal();
//}

void FilterManager::unshowViewPointSlot (const ViewableDataConfig* vp)
{
    loginf;
    traced_assert(vp);
}

void FilterManager::showViewPointSlot (const ViewableDataConfig* vp)
{
    loginf;
    traced_assert(vp);

    const json* load_data = view_point_load::loadData(vp->data());

    if (load_data)
    {
        std::string error = view_point_load::checkLoadData(*load_data);

        if (!error.empty())
        {
            logerr << "view point data not loaded: " << error;
            load_data = nullptr;
        }
    }

    if (!load_data)
    {
        logdbg << "load no data";

        loadNoData();
        return;
    }

    auto& ctx_man = dbContextManager();

    const json& data_source_types = load_data->at(ViewPointKeys::VP_DS_TYPES_KEY);

    if (data_source_types.is_array())
    {
        std::set<std::string> ds_types = data_source_types.get<std::set<std::string>>();

        logdbg << "load " << ds_types.size() << " ds_types";

        ctx_man.setLoadOnlyDSTypes(ds_types);
    }
    else
    {
        logdbg << "load all ds_types";

        ctx_man.setLoadDSTypes(true);
    }

    if (load_data->contains(ViewPointKeys::VP_SELECTED_RECNUMS_KEY))
    {
        auto& selected = load_data->at(ViewPointKeys::VP_SELECTED_RECNUMS_KEY);
        traced_assert(selected.is_array());
        std::vector<std::uint64_t> vec = selected.get<std::vector<std::uint64_t>>();

        dbcontent_man_.storeSelectedRecNums(vec);
    }

    const json& data_sources = load_data->at(ViewPointKeys::VP_DS_KEY);

    if (!data_sources.is_string())
    {
        std::map<unsigned int, std::set<unsigned int>> ds_ids
                = data_sources.get<std::map<unsigned int, std::set<unsigned int>>>(); // ds_id + line strs

        logdbg << "load " << ds_ids.size() << " ds_ids";

        ctx_man.setLoadOnlyDataSources(ds_ids);
    }
    else
    {
        logdbg << "load all ds_ids";

        ctx_man.setLoadDataSources(true);
        ctx_man.setLoadAllDataSourceLines();
    }

    // add filters
    use_filters_ = load_data->contains(ViewPointKeys::VP_FILTERS_KEY);

    disableAllFilters();

    if (use_filters_)
    {
        const json& filters = load_data->at(ViewPointKeys::VP_FILTERS_KEY);

        logdbg << "filter data '" << filters.dump(4) << "'";

        traced_assert(filters.is_object());

        for (auto& fil_it : filters.get<json::object_t>())
        {
            std::string filter_name = fil_it.first;

            auto it = find_if(filters_.begin(), filters_.end(),
                              [filter_name] (const unique_ptr<DBFilter>& f) { return f->getName() == filter_name; } );

            if (it == filters_.end())
            {
                logerr << "filter '" << filter_name << "' not found";
                continue;
            }

            if ((*it)->unusable())
            {
                logwrn << "filter '" << filter_name << "' is unusable, view point conditions ignored";
                continue;
            }

            (*it)->setActive(true);
            (*it)->loadViewPointConditions(filters);
        }
    }

    if (widget_)
        widget_->updateUseFilters();
}

void FilterManager::loadNoData()
{
    // no data source types loads nothing, the data source selection of the user stays unchanged
    dbContextManager().setLoadOnlyDSTypes({});

    use_filters_ = false;
    disableAllFilters();

    if (widget_)
        widget_->updateUseFilters();
}

void FilterManager::setConfigInViewPoint (nlohmann::json& data)
{
    loginf;

    auto& ctx_man = dbContextManager();

    json& load_data = data[ViewPointKeys::VP_LOAD_DATA_KEY];
    load_data = json::object();

    if (ctx_man.dsTypeFiltered())
        load_data[ViewPointKeys::VP_DS_TYPES_KEY] = ctx_man.wantedDSTypes();
    else
        load_data[ViewPointKeys::VP_DS_TYPES_KEY] = ViewPointKeys::VP_LOAD_ALL;

    if (ctx_man.loadDataSourcesFiltered())
        load_data[ViewPointKeys::VP_DS_KEY] = ctx_man.getLoadDataSources();
    else
        load_data[ViewPointKeys::VP_DS_KEY] = ViewPointKeys::VP_LOAD_ALL;

    // add filters
    if (use_filters_)
    {
        load_data[ViewPointKeys::VP_FILTERS_KEY] = json::object();
        json& filters = load_data.at(ViewPointKeys::VP_FILTERS_KEY);

        for (auto& fil_it : filters_)
        {
            if (fil_it->getActive())
                fil_it->saveViewPointConditions(filters);
        }

        loginf << "filters: '" << filters.dump(4) << "'";
    }
}

FilterManagerWidget* FilterManager::widget()
{
    if (!widget_)
    {
        widget_ = new FilterManagerWidget(*this);
        connect(this, &FilterManager::changedFiltersSignal, widget_, &FilterManagerWidget::updateFilters);
    }

    traced_assert(widget_);
    return widget_;
}

void FilterManager::databaseOpenedSlot()
{
    loginf;

    if (widget_)
        widget_->setDisabled(false);

    traced_assert(hasFilter("Timestamp"));

    if (dbcontent_man_.dataEngine().hasMinMaxTimestamp())
    {
        auto minmax_ts = dbcontent_man_.dataEngine().minMaxTimestamp();

        TimestampFilter* ts_filter = dynamic_cast<TimestampFilter*>(getFilter("Timestamp"));
        traced_assert(ts_filter);
        ts_filter->fitToTimeRange(minmax_ts.first, minmax_ts.second);

        if (hasFilter("Excluded Time Windows"))
        {
            ExcludedTimeWindowsFilter* etw_filter =
                dynamic_cast<ExcludedTimeWindowsFilter*>(getFilter("Excluded Time Windows"));
            traced_assert(etw_filter);
            etw_filter->updateMinMaxTimestamp(minmax_ts.first, minmax_ts.second);
        }
    }
    else
    {
        getFilter("Timestamp")->reset();
    }

    if (hasFilter("Time of Day"))
        getFilter("Time of Day")->widget()->update();

    // the stored condition values are checked against the variables of the database
    for (auto& filter : filters_)
        if (!filter->unusable())
            for (auto& condition : filter->getConditions())
                condition->updateValueStyle();

    //the context of the database is active now, drop sector layers of a previous context
    if (hasFilter("Sectors"))
    {
        SectorsFilter* sectors_filter = dynamic_cast<SectorsFilter*>(getFilter("Sectors"));
        traced_assert(sectors_filter);

        bool was_unusable = sectors_filter->unusable();
        sectors_filter->removeLayersNotInContext();

        if (was_unusable != sectors_filter->unusable())
            emit changedFiltersSignal();
    }
}

void FilterManager::databaseClosedSlot()
{
    loginf;

    if (widget_)
        widget_->setDisabled(true);
}

void FilterManager::sectorsChangedSlot()
{
    loginf;

    if (!hasFilter("Sectors"))
        return;

    SectorsFilter* filter = dynamic_cast<SectorsFilter*>(getFilter("Sectors"));
    traced_assert(filter);

    //only the layers of the active context count, drop all others
    bool was_unusable = filter->unusable();
    unsigned int num_removed = filter->removeLayersNotInContext();

    if (num_removed || was_unusable != filter->unusable())
        emit changedFiltersSignal();
}

void FilterManager::dataSourcesChangedSlot()
{
    loginf;

    auto& ctx_man = dbContextManager();

    if (!ctx_man.hasActiveContext())
        return;

    if (hasFilter("Tracker Track Number"))
    {
        TrackerTrackNumberFilter* filter = dynamic_cast<TrackerTrackNumberFilter*>(getFilter("Tracker Track Number"));
        traced_assert(filter);

        // build tracker lines map: ds_id -> line_id -> count
        std::map<unsigned int, std::map<unsigned int, unsigned int>> tracker_lines;
        std::map<unsigned int, std::string> ds_names;
        for (const auto& [ds_id, ds] : ctx_man.activeContext().dataSources())
        {
            if (ds.dsType() != "Tracker")
                continue;

            // aggregate inserted line counts across all dbcontents
            std::map<unsigned int, unsigned int> line_counts;
            // TODO: need a method to get aggregate numInsertedPerLine across all dbcontents
            // for now use individual dbcontent queries
            for (const auto& dbcont : std::vector<std::string>{"CAT001", "CAT048", "CAT062"})
            {
                auto per_line = ctx_man.numInsertedPerLine(ds.id(), dbcont);
                for (const auto& [line, cnt] : per_line)
                    line_counts[line] += cnt;
            }

            if (line_counts.empty())
                continue;

            tracker_lines[ds.id()] = line_counts;
            ds_names[ds.id()] = ds.name();
        }
        filter->updateTrackerDataSources(tracker_lines, ds_names);
    }

    if (hasFilter("MLAT RUs"))
    {
        MLATRUFilter* filter = dynamic_cast<MLATRUFilter*>(getFilter("MLAT RUs"));
        traced_assert(filter);

        // build MLAT RU lookup: ds_id -> ru_name -> {ru_indexes}
        std::map<unsigned int, std::map<std::string, std::vector<unsigned int>>> mlat_ru_lookup;
        std::set<std::string> known_ru_names;

        for (const auto& [ds_id, ds] : ctx_man.activeContext().dataSources())
        {
            if (ds.dsType() == "MLAT" && ds.hasRemoteUnits())
            {
                // build mlatRUNames equivalent from context::DataSource info
                std::map<std::string, std::vector<unsigned int>> ru_names;
                const auto& info = ds.info();
                if (info.contains("remote_units"))
                {
                    for (auto& [key, val] : info.at("remote_units").items())
                    {
                        unsigned int idx = std::stoi(key);
                        std::string name = ds.remoteUnitName(idx);
                        ru_names[name].push_back(idx);
                    }
                }

                mlat_ru_lookup[ds.id()] = ru_names;
                for (const auto& pair : ru_names)
                    known_ru_names.insert(pair.first);
            }
        }
        filter->updateMLATDataSources(mlat_ru_lookup);
        filter->updateMLATKnownRUNames(known_ru_names);

        if (filter->widget())
            filter->widget()->update();
    }
}

void FilterManager::appModeSwitchSlot (AppMode app_mode_previous, AppMode app_mode_current)
{
    loginf;

    for (auto& fil_it : filters_)
        fil_it->updateToAppMode(app_mode_current);
}

//void FilterManager::startedSlot()
//{
//    loginf;
//    createSubConfigurables();

//    std::string tmpstr = COMPASS::instance().interface().connection().identifier();
//    replace(tmpstr.begin(), tmpstr.end(), ' ', '_');

//    if (db_id_.compare(tmpstr) != 0)
//    {
//        loginf << "different db id, resetting filters";
//        reset();
//        db_id_ = tmpstr;
//    }

//    emit changedFiltersSignal();

//    if (widget_)
//        widget_->databaseOpenedSlot();
//}

void FilterManager::disableAllFilters ()
{
    for (auto& fil_it : filters_)
        if (!fil_it->unusable())
            fil_it->setActive(false);
}

void FilterManager::filterBuffers(std::map<std::string, std::shared_ptr<Buffer>>& data)
{
    loginf;

    vector<unsigned int> indexes_to_remove;

    for (auto& buf_it : data)
    {
        for (auto& fil_it : filters_)
        {
            if (fil_it->getActive())
            {
                indexes_to_remove = fil_it->filterBuffer(buf_it.first, buf_it.second);
                buf_it.second->removeIndexes(indexes_to_remove);
            }
        }
    }
}

void FilterManager::resetToStartupConfiguration()
{
    loginf;

    disableAllFilters();

    useFilters(false);
}


