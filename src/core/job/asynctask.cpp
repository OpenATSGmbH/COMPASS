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

#include "asynctask.h"
#include "logger.h"

#include <QCoreApplication>

#include <future>
#include "traced_assert.h"

/************************************************************************************
 * AsyncTask
 ************************************************************************************/

/**
*/
AsyncTask::AsyncTask()
:   task_progress_wrapper_(&task_progress_)
{
    connect(&task_progress_wrapper_, &AsyncTaskProgressWrapper::progressChanged, this, &AsyncTask::stateChanged, Qt::ConnectionType::QueuedConnection);
}

/**
*/
AsyncTask::~AsyncTask() = default;

/**
*/
void AsyncTask::setState(AsyncTaskState::State state)
{
    task_state_.state = state;
    emit stateChanged();
}

/**
*/
void AsyncTask::setError(const std::string& error)
{
    task_state_.error = error;
    setState(AsyncTaskState::State::Error);
}

/**
*/
void AsyncTask::run()
{
    task_state_.reset();

    setState(AsyncTaskState::State::Running);

    Result result;
    
    try
    {
        result = run_impl(task_state_, task_progress_wrapper_);
    }
    catch(const std::exception& e)
    {
        result = Result::failed(e.what());
    }
    catch(...)
    {
        result = Result::failed("Unknown error");
    }
    
    //task has been aborted?
    if (task_state_.isAborting())
    {
        setState(AsyncTaskState::State::Aborted);
        return;
    }

    //task failed?
    if (!result.ok())
    {
        setError(result.error());
        return;
    }

    //finish any unfinished progress (for optics)
    if (task_progress_.progress() > 0 && !task_progress_.isFinished())
        task_progress_wrapper_.setFinished(true);

    setState(AsyncTaskState::State::Done);
}

/**
*/
void AsyncTask::abort()
{
    setState(AsyncTaskState::State::Aborting);
}

/**
*/
bool AsyncTask::runAsync()
{
    //start async task
    auto result = std::async(std::launch::async, 
        [ this ] ()
        {
            try
            {
                this->run();
                return this->taskState().isDone();
            }
            catch (const std::exception& e)
            {
                logerr << "exception '" << e.what() << "'";
                throw e;
            }
        });

    while (result.wait_for(std::chrono::milliseconds(10)) != std::future_status::ready)
        QCoreApplication::processEvents();

    return result.get();
}

/************************************************************************************
 * AsyncFuncTask
 ************************************************************************************/

/**
*/
AsyncFuncTask::AsyncFuncTask(const Func& func,
                             const QString& title,
                             const QString& default_message,
                             bool can_abort) 
:   func_           (func           )
,   title_          (title          )
,   default_message_(default_message)
,   can_abort_      (can_abort      )
{
}

/**
*/
AsyncFuncTask::~AsyncFuncTask() = default;

/**
*/
bool AsyncFuncTask::canAbort() const
{
    return can_abort_;
}

/**
*/
QString AsyncFuncTask::title() const
{
    return title_;
}

/**
*/
QString AsyncFuncTask::defaultMessage() const
{
    return default_message_;
}

/**
*/
Result AsyncFuncTask::run_impl(const AsyncTaskState& state,
                               AsyncTaskProgressWrapper& progress)
{
    if (!func_)
        throw std::runtime_error("No func to execute in async task");

    return func_(state, progress);
}

