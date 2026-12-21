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

#include "catch.hpp"

#include "appui.h"
#include "appuitask.h"
#include "asynctask.h"
#include "appstate.h"

#include <string>
#include <vector>

namespace
{

/**
 * Records the calls of the helpers, answers questions with a fixed answer.
 */
class RecordingAppUI : public IAppUI
{
public:
    bool runTask(AsyncTask& task, bool auto_close) override final
    {
        calls.push_back("runTask");
        return task.runAsync();
    }

    unsigned int progressBegin(const ProgressSettings& settings) override final
    {
        calls.push_back("begin " + settings.title);
        return 7;
    }

    void progressSetValue(unsigned int id, int value) override final
    {
        calls.push_back("value " + std::to_string(id) + " " + std::to_string(value));
    }

    void progressSetText(unsigned int id, const std::string& text) override final
    {
        calls.push_back("text " + std::to_string(id) + " " + text);
    }

    bool progressCancelRequested(unsigned int id) const override final
    {
        return cancel_requested;
    }

    void progressEnd(unsigned int id,
                     ProgressSettings::CloseMode close_mode,
                     const std::string& text) override final
    {
        calls.push_back(std::string("end ") + std::to_string(id) +
                        (close_mode == ProgressSettings::CloseMode::WaitForUser ? " wait" : " auto"));
    }

    bool askYesNo(const std::string& title,
                  const std::string& text,
                  bool default_answer) override final
    {
        calls.push_back("ask " + title);
        return answer;
    }

    void busy(bool on) override final
    {
        calls.push_back(on ? "busy on" : "busy off");
    }

    std::vector<std::string> calls;
    bool                     answer           = true;
    bool                     cancel_requested = false;
};

}

TEST_CASE("app_ui helpers without installed UI", "[core][appui]")
{
    AppState app_state;

    REQUIRE(app_state.appUI() == nullptr);

    SECTION("runTask runs the task")
    {
        bool executed = false;

        auto execute = [ & ] (const AsyncTaskState&, AsyncTaskProgressWrapper&)
        {
            executed = true;
            return Result::succeeded();
        };

        AsyncFuncTask task(execute, "Test", "Testing", false);

        CHECK(app_ui::runTask(app_state, task));
        CHECK(executed);
        CHECK(task.taskState().isDone());
    }

    SECTION("runTask reports a failed task")
    {
        auto fail = [ & ] (const AsyncTaskState&, AsyncTaskProgressWrapper&) { return Result::failed("broken"); };

        AsyncFuncTask task(fail, "Test", "Testing", false);

        CHECK(!app_ui::runTask(app_state, task));
        CHECK(task.taskState().isError());
    }

    SECTION("askYesNo returns the default answer")
    {
        CHECK(app_ui::askYesNo(app_state, "Question", "Continue?", true));
        CHECK(!app_ui::askYesNo(app_state, "Question", "Continue?", false));
    }

    SECTION("ProgressScope and BusyScope do nothing visible")
    {
        ProgressSettings settings;
        settings.title = "Progress";
        settings.steps = 10;

        ProgressScope scope(app_state, settings);

        CHECK(!scope.hasUI());

        for (int i = 0; i <= 10; ++i)
            scope.setValue(i);

        scope.setText("text");

        CHECK(!scope.cancelRequested());

        scope.finish();

        BusyScope busy(app_state);
    }
}

TEST_CASE("app_ui helpers with installed UI", "[core][appui]")
{
    AppState       app_state;
    RecordingAppUI ui;

    app_state.setAppUI(&ui);

    SECTION("runTask goes through the UI")
    {
        auto succeed = [ & ] (const AsyncTaskState&, AsyncTaskProgressWrapper&) { return Result::succeeded(); };

        AsyncFuncTask task(succeed, "Test", "Testing", false);

        CHECK(app_ui::runTask(app_state, task));
        REQUIRE(ui.calls.size() == 1);
        CHECK(ui.calls[ 0 ] == "runTask");
    }

    SECTION("askYesNo asks only while user interactions are allowed")
    {
        ui.answer = false;

        CHECK(!app_ui::askYesNo(app_state, "Question", "Continue?", true));
        CHECK(ui.calls == std::vector<std::string>{ "ask Question" });

        app_state.allowUserInteractions(false);

        CHECK(app_ui::askYesNo(app_state, "Question", "Continue?", true));
        CHECK(ui.calls.size() == 1);
    }

    SECTION("ProgressScope forwards and ends once")
    {
        ProgressSettings settings;
        settings.title = "Progress";
        settings.steps = 2;

        {
            ProgressScope scope(app_state, settings);

            CHECK(scope.hasUI());

            scope.setValue(1);
            scope.setText("half");

            ui.cancel_requested = true;
            CHECK(scope.cancelRequested());

            scope.finish(ProgressSettings::CloseMode::WaitForUser, "done");
        }

        CHECK(ui.calls == std::vector<std::string>{ "begin Progress", "value 7 1", "text 7 half", "end 7 wait" });
    }

    SECTION("ProgressScope ends on destruction")
    {
        ProgressSettings settings;
        settings.title = "Progress";

        {
            ProgressScope scope(app_state, settings);
        }

        CHECK(ui.calls == std::vector<std::string>{ "begin Progress", "end 7 auto" });
    }

    SECTION("BusyScope switches the cursor on and off")
    {
        {
            BusyScope busy(app_state);
        }

        CHECK(ui.calls == std::vector<std::string>{ "busy on", "busy off" });
    }

    app_state.setAppUI(nullptr);
}
