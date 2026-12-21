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
#include "taskresult.h"
#include "itaskprovider.h"
#include "report/report.h"
#include "report/section.h"
#include "report/sectioncontenttable.h"

#include "json.hpp"

#include <stdexcept>

using namespace ResultReport;

namespace
{
    /**
     * Task provider of a result that is not stored and not shown. Each use of it is an error:
     * the rows of a table are read and exported without managers and without a widget.
     */
    class NoTaskProvider : public ITaskProvider
    {
    public:
        AppState& appState() override { unexpected(); }
        DBInterface& dbInterface() override { unexpected(); }
        DBContentManager& dbContentManager() override { unexpected(); }
        LicenseManager& licenseManager() override { unexpected(); }
        ViewManager& viewManager() override { unexpected(); }

        void beginTaskResultWriting(const std::string&, task::TaskResultType, bool) override { unexpected(); }
        bool hasCurrentResult() const override { unexpected(); }
        std::shared_ptr<TaskResult>& currentResult() override { unexpected(); }
        std::shared_ptr<ResultReport::Report>& currentReport() override { unexpected(); }
        void endTaskResultWriting(bool, bool) override { unexpected(); }

        std::shared_ptr<TaskResult> result(const std::string&) const override { unexpected(); }
        bool hasResult(const std::string&) const override { unexpected(); }
        std::shared_ptr<TaskResult> createResult(unsigned int, task::TaskResultType) override { unexpected(); }

        void resultHeaderChanged(const TaskResult&) override { unexpected(); }
        void resultContentChanged(const TaskResult&) override { unexpected(); }

        void setViewableDataConfig(const nlohmann::json::object_t&, bool, bool) override { unexpected(); }
        void unsetViewableDataConfig() override { unexpected(); }

        std::shared_ptr<ResultReport::SectionContent> loadContent(ResultReport::Section*, unsigned int, bool) const override { unexpected(); }
        ResultT<nlohmann::json> loadResultContent(unsigned int) const override { unexpected(); }

        void storeBackupSection() override { unexpected(); }
        void restoreBackupSection() override { unexpected(); }

        void selectResultID(const std::string&, bool) override { unexpected(); }

    private:
        [[noreturn]] static void unexpected() { throw std::logic_error("unexpected use of the task provider"); }
    };

    struct ReportWithSection
    {
        ReportWithSection() : result(1, provider), section(result.report()->getSection("Tables")) {}

        NoTaskProvider         provider;
        TaskResult             result;
        ResultReport::Section& section;
    };

    /// names (first column) of the rows as exported, in export order
    std::vector<std::string> exportedNames(const SectionContentTable& table)
    {
        std::vector<std::string> names;

        for (unsigned int row = 0; row < table.numProxyRows(); ++row)
            names.push_back(table.exportProxyContent(row, ReportExportMode::CSV).at(0).get<std::string>());

        return names;
    }
}

TEST_CASE("Report table export follows the table's sorting and filter, without a widget", "[report_table]")
{
    ReportWithSection rws;

    SECTION("sortable table: sorted by its sort column, unused rows hidden until shown")
    {
        auto& table = rws.section.addTable("Sorted", 2, { "Name", "Value" }, true, 1, Qt::DescendingOrder);

        table.addRow({ "a", 1 });
        table.addRow({ "b", 3 }, SectionContentViewable(), "Tables:Other", "", QVariant(), CellStyleInactive);
        table.addRow({ "c", 2 });

        CHECK(!table.showUnused());
        CHECK(exportedNames(table) == std::vector<std::string>{ "c", "a" });

        table.showUnused(true);

        CHECK(exportedNames(table) == std::vector<std::string>{ "b", "c", "a" });

        //references map the shown row to the table row
        CHECK(table.hasReference(0));
        CHECK(table.reference(0) == "Tables:Other");
        CHECK(!table.hasReference(1));
    }

    SECTION("CSV text of the shown rows, in the shown order")
    {
        auto& table = rws.section.addTable("Csv", 2, { "Name", "Value" }, true, 1, Qt::DescendingOrder);

        table.addRow({ "a", 1 });
        table.addRow({ "b;x", 3 }, SectionContentViewable(), "", "", QVariant(), CellStyleInactive);
        table.addRow({ "c", 2 });

        CHECK(table.csvText() == "Name;Value\nc;2\na;1\n");
        CHECK(table.rowCSV(1, false) == "a;1\n");
        CHECK(table.rowCSV(0, true) == "Name;Value\nc;2\n");

        table.showUnused(true);

        //quoted: the value contains the separator
        CHECK(table.rowCSV(0, false) == "\"b;x\";3\n");
    }

    SECTION("callbacks: plain and with a file, in name order")
    {
        auto& table = rws.section.addTable("Callbacks", 1, { "Name" });

        int         plain_calls = 0;
        std::string file_path;

        table.registerCallBack("B Plain", [ & ] () { ++plain_calls; });
        table.registerFileCallBack("A File", { "CSV Files (*.csv)", "csv" },
                                   [ & ] (const std::string& path)
                                   {
                                       file_path = path;
                                       return Result::failed("write failed");
                                   });

        CHECK(table.callBackNames() == std::vector<std::string>{ "A File", "B Plain" });

        REQUIRE(table.callBackFileRequest("A File"));
        CHECK(table.callBackFileRequest("A File")->suffix == "csv");
        CHECK(!table.callBackFileRequest("B Plain"));

        table.executeCallback("B Plain");
        CHECK(plain_calls == 1);

        auto res = table.executeFileCallback("A File", "/tmp/out.csv");
        CHECK(file_path == "/tmp/out.csv");
        CHECK(!res.ok());
        CHECK(res.error() == "write failed");
    }

    SECTION("config: sorting, show unused and column groups written and restored by the table itself")
    {
        auto& table = rws.section.addTable("Config", 2, { "Name", "Value" }, true, 1, Qt::DescendingOrder);

        table.setColumnGroup("Values", { 1 }, true);

        table.addRow({ "a", 1 });
        table.addRow({ "b", 3 }, SectionContentViewable(), "", "", QVariant(), CellStyleInactive);
        table.addRow({ "c", 2 });

        //state as a user would leave it: sorted by name, unused shown, value column hidden
        table.proxyModel()->sort(0, Qt::AscendingOrder);
        table.showUnused(true);
        table.enableColumnGroup("Values", false);

        const auto config = table.jsonConfig();

        //back to other states
        table.proxyModel()->sort(1, Qt::DescendingOrder);
        table.showUnused(false);
        table.enableColumnGroup("Values", true);

        CHECK(exportedNames(table) == std::vector<std::string>{ "c", "a" });

        REQUIRE(table.configure(config));

        CHECK(table.showUnused());
        CHECK(!table.columnGroupEnabled("Values"));
        CHECK(table.proxyModel()->sortColumn() == 0);
        CHECK(exportedNames(table) == std::vector<std::string>{ "a", "b", "c" });
    }

    SECTION("unsortable table: rows in insertion order")
    {
        auto& table = rws.section.addTable("Unsorted", 2, { "Name", "Value" }, false);

        table.addRow({ "a", 1 });
        table.addRow({ "b", 3 });
        table.addRow({ "c", 2 });

        CHECK(exportedNames(table) == std::vector<std::string>{ "a", "b", "c" });
    }
}
