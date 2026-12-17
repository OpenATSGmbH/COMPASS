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

#include "loadcontroller.h"
#include "viewmanager.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataengine.h"
#include "dbcontent/dbcontentdataset.h"
#include "dbcontent/loadoperation.h"
#include "appui.h"
#include "logger.h"

/**
 */
LoadController::LoadController(ViewManager& view_manager,
                               QObject* parent)
    : QObject(parent), view_manager_(view_manager)
{
}

/**
 */
LoadController::~LoadController() = default;

/**
 * Announce the progress + wait cursor for the running load. Idempotent: any prior cycle is
 * ended first (a superseded load), so exactly one progress display is up and the cursor is balanced.
 */
void LoadController::begin(const LoadOperation& op)
{
    end(/*drain=*/false); // no pumping here: begin runs inside the op's startedSignal

    op_ = &op;

    busy_.reset(new BusyScope(view_manager_.appState()));

    value_         = 0.0;
    progress_text_ = "Loading data...";
    load_total_    = static_cast<unsigned int>(
        view_manager_.dbContentManager().dataEngine().resolveTargetSet(op.spec()).size());
    view_total_    = 0;

    // advance the load phase directly off the op (un-guarded, once per content) - not via
    // ViewManager's deferrable sourceDataChangedSlot, which could re-run and corrupt the bar
    op_conn_ = connect(&op, &DBContentDataSet::dataChangedSignal,
                       this, &LoadController::opDataChangedSlot);

    // tie the UX to the op itself: an abandoned op (source swapped away) never reaches
    // ViewManager's end(), since its signals are disconnected there
    op_fin_conn_ = connect(&op, &LoadOperation::finishedSignal,
                           this, &LoadController::opFinishedSlot);

    if (load_total_ == 0)
        return; // nothing to load: wait cursor only

    if (dialogs_suppressed_)
        return; // report export: the modal export dialog covers the busy state

    progress_active_ = true;

    emit loadProgressStartedSignal();
}

/**
 * Per non-empty content arrival (direct off the op): advance the load phase (0..50).
 * The denominator counts target contents, the numerator only those returning rows, so the
 * phase can end below 50 (beginViewPhase then jumps there) - cosmetic.
 * @TODO: drive this off an engine progress signal counting finished contents; that also
 * retires the resolveTargetSet recompute in begin().
 */
void LoadController::opDataChangedSlot(const std::vector<std::string>& names, bool /*reset*/, bool /*last*/)
{
    if (names.empty() || !progress_active_ || load_total_ == 0)
        return;

    value_ += 50.0 / static_cast<double>(load_total_);
    if (value_ > 50.0)
        value_ = 50.0;

    emit loadProgressChangedSignal();
}

/**
 */
void LoadController::beginViewPhase(unsigned int num_views)
{
    if (!progress_active_)
        return;

    view_total_ = num_views;

    if (num_views == 0)
        value_ = 100.0; // no views: jump to 100, leave the label
    else
    {
        value_         = 50.0;
        progress_text_ = "Updating views...";
    }

    emit loadProgressChangedSignal();
}

/**
 */
void LoadController::advanceViewPhase()
{
    if (!progress_active_ || view_total_ == 0)
        return;

    value_ += 50.0 / static_cast<double>(view_total_);
    if (value_ > 100.0)
        value_ = 100.0;

    emit loadProgressChangedSignal();
}

/**
 * The op reached a terminal state. If it is still the displayed source - including a load the
 * user cancelled - ViewManager drives the completion path (view point, view phase, end()), so
 * the UX must stay up for it. Only an abandoned op ends here: its source was swapped away, its
 * signals to ViewManager are disconnected, and nothing else would ever close the display. No
 * drain, since this runs inside the op's own emit.
 */
void LoadController::opFinishedSlot()
{
    if (op_ && view_manager_.currentSource().get() != op_)
        end(/*drain=*/false);
}

/**
 */
void LoadController::beginViewProcessing()
{
    // a load cycle's own display already covers the busy state, also while it drains on its end
    if (op_ || progress_active_ || progress_ending_ || view_processing_active_)
        return;

    if (dialogs_suppressed_)
        return; // report export: the modal export dialog covers the busy state

    view_processing_active_ = true;

    emit viewProcessingStartedSignal();
}

/**
 */
void LoadController::endViewProcessing()
{
    if (!view_processing_active_)
        return;

    view_processing_active_ = false;

    emit viewProcessingDoneSignal();
}

/**
 */
void LoadController::end(bool drain)
{
    // the wait cursor of the ending cycle, restored on return: a load starting inside the
    // drain pump of the done signal below sets its own busy_, which must stay
    std::unique_ptr<BusyScope> busy = std::move(busy_);

    // a lingering interactive busy display is superseded by the load cycle's own ux
    endViewProcessing();

    op_ = nullptr;

    if (op_conn_)
    {
        disconnect(op_conn_);
        op_conn_ = {};
    }

    if (op_fin_conn_)
    {
        disconnect(op_fin_conn_);
        op_fin_conn_ = {};
    }

    if (progress_active_)
    {
        progress_active_ = false;

        // restored, not reset: a load starting and ending inside the drain pump ends nested
        const bool was_ending = progress_ending_;
        progress_ending_ = true;

        emit loadProgressDoneSignal(drain);

        progress_ending_ = was_ending;
    }
}

/**
 */
void LoadController::cancelLoad()
{
    view_manager_.dbContentManager().dataEngine().cancelLoad();
}
