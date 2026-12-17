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
#include "task.h"
#include "dbcontent/variable/variableset.h"

#include <QObject>

#include "boost/date_time/posix_time/posix_time.hpp"

#include <functional>
#include <memory>
#include <set>

class Buffer;
class DBContent;
class DBContentManager;
class ProjectionManager;

class TaskManager;
class UpdateBufferDBJob;
class LoadOperation;

namespace dbContent {
class Variable;
}

class ProgressScope;
class BusyScope;

class RadarPlotPositionCalculatorTask : public Task, public Configurable
{
    Q_OBJECT

public slots:
    void loadingDoneSlot();

    void updateDoneSlot(DBContent& db_content);

public:
    RadarPlotPositionCalculatorTask(nlohmann::json& config, TaskManager* parent);
    virtual ~RadarPlotPositionCalculatorTask();

    ProjectionManager& projectionManager();

    bool isCalculating();

    virtual bool canRun() override;
    virtual void run() override;

    // decision of the UI host whether to insert despite transformation errors (asked only with user interaction)
    typedef std::function<bool(unsigned int transformation_errors,
                               size_t num_projected)> InsertDecision;

    void setInsertDecision(const InsertDecision& decision) { insert_decision_ = decision; }

protected:
    DBContentManager& dbcontent_man_;

    boost::posix_time::ptime start_time_;
    boost::posix_time::ptime stop_time_;

    bool calculating_{false};

    std::shared_ptr<LoadOperation> load_op_; // isolated batch load, released after harvest
    std::map<std::string, std::shared_ptr<Buffer>> data_;
    std::set<std::string> dbcontent_done_;

    std::unique_ptr<ProgressScope> status_; // status display of the current phase (loading, writing)
    std::unique_ptr<BusyScope>     busy_;   // wait cursor of the run

    InsertDecision insert_decision_; // not set = insert the correctly projected data

    dbContent::VariableSet getReadSetFor(const std::string& dbcontent_name);
};

