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

#include "radarplotpositioncalculatortask.h"
#include "logmodel.h"
#include "buffer.h"
#include "dbinterface.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataengine.h"
#include "dbcontent/loadoperation.h"
#include "dbcontent/variable/variable.h"
#include "dbcontent/variable/variableset.h"
#include "logger.h"
#include "projection.h"
#include "projectionmanager.h"
#include "stringconv.h"
#include "taskmanager.h"
#include "viewmanager.h"
#include "db_context_manager.h"
#include "appui.h"

#include <QCoreApplication>

using namespace std;
using namespace Utils;
using namespace dbContent;

RadarPlotPositionCalculatorTask::RadarPlotPositionCalculatorTask(nlohmann::json& config,
                                                                 TaskManager* parent)
    : Task(*parent),
      Configurable(config, parent),
      dbcontent_man_(parent->dbContentManager())
{
    tooltip_ =
            "Allows calculation of Radar plot position information based on the defined data sources.";

    qRegisterMetaType<std::shared_ptr<Buffer>>("std::shared_ptr<Buffer>");
}

RadarPlotPositionCalculatorTask::~RadarPlotPositionCalculatorTask() {}

ProjectionManager& RadarPlotPositionCalculatorTask::projectionManager()
{
    return manager().projectionManager();
}

bool RadarPlotPositionCalculatorTask::canRun()
{
    DBContentManager& dbcont_man = dbcontent_man_;

    if (!dbcont_man.existsDBContent("CAT001")
            && !dbcont_man.existsDBContent("CAT010")
            && !dbcont_man.existsDBContent("CAT048"))
        return false;

    if (!dbcont_man.dbContent("CAT001").loadable()
            && !dbcont_man.dbContent("CAT010").loadable()
            && !dbcont_man.dbContent("CAT048").loadable())
        return false;

    auto& ctx_man = manager().dbContextManager();

    bool found_radar_with_data = false;
    for (const auto& [ds_id, ds] : ctx_man.activeContext().dataSources())
    {
        if (ds.dsType() == "Radar" && ctx_man.hasNumInserted(ds.id()))
        {
            found_radar_with_data = true;
            break;
        }
    }

    return found_radar_with_data;
}

void RadarPlotPositionCalculatorTask::run()
{
    loginf;

    traced_assert(canRun());

    start_time_ = boost::posix_time::microsec_clock::local_time();

    manager().logStore().logInfo("Radar Plot Position Calculation")
        << "started";

    // set up projections
    ProjectionManager& proj_man = manager().projectionManager();

    traced_assert(proj_man.hasCurrentProjection());
    Projection& projection = proj_man.currentProjection();
    projection.clearCoordinateSystems(); // to rebuild from data sources
    projection.addAllCoordinateSystems();

    DBContentManager& dbcontent_man = dbcontent_man_;

    dbcontent_done_.clear();

    calculating_ = true;
    done_ = false;
    busy_.reset(new BusyScope(manager().appState()));

    ProgressSettings status_settings;
    status_settings.style = ProgressSettings::Style::WaitBox;
    status_settings.title = "Calculating Radar Plot Positions";
    status_settings.text  = "Loading object data";

    status_.reset(new ProgressScope(manager().appState(), status_settings));

    if (status_->hasUI())
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

    std::set<std::string> targets;
    for (auto& dbcont_it : dbcontent_man)
    {
        if (dbcont_it.first != "CAT001" && dbcont_it.first != "CAT010" && dbcont_it.first != "CAT048")
            continue;

        if (!dbcont_it.second->hasData())
            continue;

        targets.insert(dbcont_it.first);
    }

    LoadRequest req;
    req.dbcontents_            = targets;
    req.apply_datasrc_filters_ = false;
    req.apply_view_filters_    = false;
    req.read_set_ = [this](const std::string& name) { return getReadSetFor(name); };

    // isolated batch load: the operation is filled by the engine and read in
    // loadingDoneSlot; the view dataset is never touched
    load_op_ = std::make_shared<LoadOperation>(dbcontent_man, req);
    connect(load_op_.get(), &LoadOperation::finishedSignal,
            this, &RadarPlotPositionCalculatorTask::loadingDoneSlot);
    dbcontent_man.dataEngine().load(load_op_);
}

void RadarPlotPositionCalculatorTask::loadingDoneSlot()
{
    loginf << "starting calculation";

    DBContentManager& dbcontent_man = dbcontent_man_;

    // @TODO: op state unchecked - a Failed/Cancelled load calculates on partial data
    data_ = load_op_->buffers();
    load_op_ = nullptr; // release the isolated operation

    ProjectionManager& proj_man = manager().projectionManager();

    std::pair<unsigned int, std::map<std::string, std::shared_ptr<Buffer>>> result_buffers =
            proj_man.doUpdateRadarPlotPositionCalculations (data_);

    unsigned int transformation_errors = result_buffers.first;
    std::map<std::string, std::shared_ptr<Buffer>> update_buffers = result_buffers.second;

    unsigned int buffers_size = 0;

    for (auto& buf_it : update_buffers)
        buffers_size += buf_it.second->size();

    traced_assert(status_);
    status_.reset();

    manager().logStore().logInfo("Radar Plot Position Calculation")
        << transformation_errors << " transformation errors";

    if (transformation_errors)
    {
        busy_.reset(); // no wait cursor during the question and the writing

        bool insert = true;

        if (insert_decision_ && allowUserInteractions())
        {
            insert = insert_decision_(transformation_errors, buffers_size);
        }
        else
        {
            logwrn << transformation_errors << " coordinates skipped with transformation errors, inserting the "
                   << buffers_size << " correctly projected ones";
        }

        if (!insert)
        {
            loginf << "aborted by user because of "
                      "transformation errors";

            manager().logStore().logInfo("Radar Plot Position Calculation") << "save declined";

            return;
        }
    }

    if (buffers_size)
    {
        ProgressSettings status_settings;
        status_settings.style = ProgressSettings::Style::WaitBox;
        status_settings.title = "Calculating Radar Plot Positions";
        status_settings.text  = "Writing object data";

        status_.reset(new ProgressScope(manager().appState(), status_settings));

        logdbg << "writing size " << buffers_size;

        for (auto& buf_it : update_buffers)
        {
            DBContent& dbcontent = dbcontent_man.dbContent(buf_it.first);

            dbcontent.updateData(dbcontent_man.metaGetVariable(
                                     buf_it.first, dbcontent_vars::meta_var_rec_num_), buf_it.second);

            connect(&dbcontent, &DBContent::updateDoneSignal, this, &RadarPlotPositionCalculatorTask::updateDoneSlot);
        }
    }

    loginf << "end";
}

void RadarPlotPositionCalculatorTask::updateDoneSlot(DBContent& db_content)
{
    loginf;

    disconnect(&db_content, &DBContent::updateDoneSignal,
               this, &RadarPlotPositionCalculatorTask::updateDoneSlot);

    traced_assert(data_.count(db_content.name()));

    traced_assert(!dbcontent_done_.count(db_content.name()));
    dbcontent_done_.insert(db_content.name());

    if (dbcontent_done_.size() == data_.size())
    {
        loginf << "fully done";

        data_.clear();

        traced_assert(status_);
        status_.reset();

        stop_time_ = boost::posix_time::microsec_clock::local_time();
        boost::posix_time::time_duration time_diff = stop_time_ - start_time_;
        std::string elapsed_time_str =
                String::timeStringFromDouble(time_diff.total_milliseconds() / 1000.0, false);

        done_ = true;

        busy_.reset();

        manager().logStore().logInfo("Radar Plot Position Calculation")
            << "finished after "
            << String::timeStringFromDouble(time_diff.total_milliseconds() / 1000.0, false);

        // the UI confirms the writing (MainWindow::radarPlotPositionsDoneSlot)
        emit doneSignal();
    }
    else
        loginf << "not yet done";
}


bool RadarPlotPositionCalculatorTask::isCalculating() { return calculating_; }

dbContent::VariableSet RadarPlotPositionCalculatorTask::getReadSetFor(const std::string& dbcontent_name)
{
    DBContentManager& dbcontent_man = dbcontent_man_;

    VariableSet read_set;

    traced_assert(dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_rec_num_));
    read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_rec_num_));

    traced_assert(dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_ds_id_));
    read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_ds_id_));

    traced_assert(dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_mc_));
    read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_mc_));

    traced_assert(dbcontent_man.canGetVariable(dbcontent_name, dbcontent_vars::var_radar_range_));
    read_set.add(dbcontent_man.getVariable(dbcontent_name, dbcontent_vars::var_radar_range_));

    traced_assert(dbcontent_man.canGetVariable(dbcontent_name, dbcontent_vars::var_radar_azimuth_));
    read_set.add(dbcontent_man.getVariable(dbcontent_name, dbcontent_vars::var_radar_azimuth_));

    traced_assert(dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_mc_));
    read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_mc_));

    // optionals
    if (dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_acad_))
        read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_acad_));

    if (dbcontent_man.metaCanGetVariable(dbcontent_name, dbcontent_vars::meta_var_m3a_))
        read_set.add(dbcontent_man.metaGetVariable(dbcontent_name, dbcontent_vars::meta_var_m3a_));

    return read_set;
}

