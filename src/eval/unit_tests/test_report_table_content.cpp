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

#include "results/reporttablecontent.h"
#include "results/base/detailcode.h"

#include "buffer.h"
#include "reporttable.h"
#include "json.hpp"

#include <QPointF>

#include <algorithm>
#include <vector>

namespace DetailCode = EvaluationRequirementResult::DetailCode;

namespace
{

ReportTableDefinition definition()
{
    auto def = ReportTableDefinition::record("test_table", "Test", { "CAT062" });
    def.addColumn("check_passed", PropertyDataType::BOOL, "Check Passed");
    def.addColumn("pos_inside", PropertyDataType::BOOL, "Position Inside");
    def.addColumn("ref_exists", PropertyDataType::BOOL, "Reference Exists");
    def.addColumn(ReportTableDefinition::DetailCodeColumnName, PropertyDataType::UINT, "Detail Code");

    DetailCode::addCommonTexts(def);
    DetailCode::addTypeText(def, DetailCode::typeBit(1), "Type reason");

    return def;
}

/// one row with the given flags, none = null
struct Row
{
    boost::optional<bool>         check_passed;
    boost::optional<bool>         pos_inside;
    boost::optional<bool>         ref_exists;
    boost::optional<unsigned int> code;
};

std::string comment(const Row& r)
{
    const auto def = definition();
    Buffer buffer(def.propertyList());

    // a set value creates the row, so the buffer has one row in any case
    buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(0, 1);

    if (r.check_passed) buffer.get<bool>("check_passed").set(0, *r.check_passed);
    if (r.pos_inside)   buffer.get<bool>("pos_inside").set(0, *r.pos_inside);
    if (r.ref_exists)   buffer.get<bool>("ref_exists").set(0, *r.ref_exists);
    if (r.code)         buffer.get<unsigned int>(ReportTableDefinition::DetailCodeColumnName).set(0, *r.code);

    return ReportTableContent::rowComment(def, buffer, 0);
}

} // namespace

TEST_CASE("ReportTableContent rowComment with detail codes", "[report_table_content]")
{
    SECTION("no code: the flag texts as before")
    {
        CHECK(comment({ false, {}, {}, {} }) == "Check failed");
        CHECK(comment({ {}, false, {}, {} }) == "Outside sector");
        CHECK(comment({ {}, {}, false, {} }) == "No reference data");
        CHECK(comment({ true, true, true, {} }) == "");
    }

    SECTION("the code texts come first")
    {
        CHECK(comment({ {}, true, true, DetailCode::RefInaccurate }) == "Inaccurate reference position");
        CHECK(comment({ false, true, true, DetailCode::typeBit(1) }) == "Type reason, Check failed");
    }

    SECTION("a flag text the code already says is left out")
    {
        CHECK(comment({ {}, {}, false, DetailCode::NoRefData }) == "No reference data");
        CHECK(comment({ {}, {}, false, DetailCode::NoRefPosition }) == "No reference position");
        CHECK(comment({ {}, {}, false, DetailCode::NoRefSpeed }) == "No reference speed");
    }

    SECTION("without a reference the outside flag is left out, the position was not checked")
    {
        CHECK(comment({ {}, false, false, DetailCode::NoRefData }) == "No reference data");
        CHECK(comment({ {}, false, {}, DetailCode::NoRefPosition }) == "No reference position");
        CHECK(comment({ {}, false, false, {} }) == "No reference data"); // ref_exists column, no bit
    }

    SECTION("a code of 0 gives no text")
    {
        CHECK(comment({ true, true, true, 0u }) == "");
    }

    SECTION("the code column is not shown as a column of the details table")
    {
        const auto headers = ReportTableContent::detailsTableHeaders(definition());

        CHECK(std::find(headers.begin(), headers.end(), "Detail Code") == headers.end());
        CHECK(headers.back() == ReportTableContent::ColumnCommentHeader);
    }
}

namespace
{

/// comment of a gap row with the missed amount, the column unit as the detection counting mode sets it
std::string gapComment(const std::string& unit, double missed)
{
    auto def = ReportTableDefinition::record("gap_table", "Gaps", { "RefTraj" });
    def.addColumn("missed_updates", PropertyDataType::DOUBLE, "Missed", "", "", unit);

    Buffer buffer(def.propertyList());
    buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(0, 1);
    buffer.get<double>("missed_updates").set(0, missed);

    return ReportTableContent::rowComment(def, buffer, 0);
}

} // namespace

TEST_CASE("ReportTableContent rowComment of gap rows per counting mode", "[report_table_content]")
{
    CHECK(gapComment("", 3.0) == "3.00 missed updates");       // update interval counting
    CHECK(gapComment("Second", 12.5) == "12.50 s missed");     // time ratio mode
    CHECK(gapComment("Gap", 1.0) == "");                       // gap count mode: the row is the gap
    CHECK(gapComment("", 0.0) == "");                          // no miss
}

/*
 * Map colors of the stored rows against the report result. The map (Target Errors Overview,
 * Geographic View) judges the stored rows with ReportTableContent::rowIsOk(), the report counts
 * the details with the detailIsOk() of the result families. Both use the one rule
 * ReportTableDefinition::checkPassedIsOk() for check_passed. Until 2026-12-08 rowIsOk() read
 * check_passed as "ok" also for the reversed requirements (PFTR, PRI PFTR, PFP, PFD): the map
 * showed all good reports red and the false target reports green.
 */
namespace
{

typedef EvaluationAnnotations::ArrayType ArrayType;

/// a measured row: test position north of the reference by error_m, its check flag
struct MeasuredRow
{
    double                error_m;
    boost::optional<bool> check_passed;
};

const double RefLat = 44.8;
const double RefLon = 20.3;
const double MetersPerDegLat = 111170.0;

ReportTableDefinition measuredDefinition(bool check_passed_ok)
{
    auto def = ReportTableDefinition::record("measured", "Measured", { "CAT020" });
    def.addColumn(ReportTableContent::ColumnTstLatitude,  PropertyDataType::DOUBLE, "Latitude");
    def.addColumn(ReportTableContent::ColumnTstLongitude, PropertyDataType::DOUBLE, "Longitude");
    def.addColumn(ReportTableContent::ColumnRefLatitude,  PropertyDataType::DOUBLE, "Reference Latitude");
    def.addColumn(ReportTableContent::ColumnRefLongitude, PropertyDataType::DOUBLE, "Reference Longitude");
    def.addColumn("distance_m",   PropertyDataType::DOUBLE, "Distance");
    def.addColumn("check_passed", PropertyDataType::BOOL,   "Check Passed");
    def.check_passed_ok = check_passed_ok;
    return def;
}

Buffer measuredBuffer(const ReportTableDefinition& def, const std::vector<MeasuredRow>& rows)
{
    Buffer buffer(def.propertyList());

    for (unsigned int r = 0; r < rows.size(); ++r)
    {
        buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(r, 0);
        buffer.get<double>(ReportTableContent::ColumnTstLatitude).set(r, RefLat + rows[ r ].error_m / MetersPerDegLat);
        buffer.get<double>(ReportTableContent::ColumnTstLongitude).set(r, RefLon + 0.001 * r);
        buffer.get<double>(ReportTableContent::ColumnRefLatitude).set(r, RefLat);
        buffer.get<double>(ReportTableContent::ColumnRefLongitude).set(r, RefLon + 0.001 * r);
        buffer.get<double>("distance_m").set(r, rows[ r ].error_m);
        if (rows[ r ].check_passed)
            buffer.get<bool>("check_passed").set(r, *rows[ r ].check_passed);
    }

    return buffer;
}

unsigned int numIssueRows(const ReportTableDefinition& def, const Buffer& buffer)
{
    unsigned int n = 0;
    for (unsigned int r = 0; r < buffer.size(); ++r)
        if (!ReportTableContent::rowIsOk(def, buffer, r))
            ++n;
    return n;
}

/// numbers of points and lines of one annotation array of the overview
std::pair<size_t, size_t> annotationCounts(nlohmann::json& annotations, ArrayType type)
{
    return { EvaluationAnnotations::pointCoordinates(annotations, type).size(),
             EvaluationAnnotations::lineCoordinates(annotations, type).size() / 2 };
}

} // namespace

TEST_CASE("ReportTableContent rowIsOk judges check_passed by the table", "[report_table_content]")
{
    // accuracy requirements (HPA, RPA, TCA, SPD, ...): the failed check is the issue,
    // false target report requirements (PFTR, PRI PFTR, PFP, PFD): the passed check is the issue
    for (bool check_passed_ok : { true, false })
    {
        DYNAMIC_SECTION("check_passed_ok " << check_passed_ok)
        {
            const auto def = measuredDefinition(check_passed_ok);
            const auto buffer = measuredBuffer(def, { { 1.0, true }, { 2.0, false }, { 3.0, boost::none } });

            CHECK(ReportTableContent::rowIsOk(def, buffer, 0) == check_passed_ok);
            CHECK(ReportTableContent::rowIsOk(def, buffer, 1) == !check_passed_ok);
            CHECK(ReportTableContent::rowIsOk(def, buffer, 2)); // no comparison: not an issue

            // the comment names the issue rows only
            CHECK((ReportTableContent::rowComment(def, buffer, 0) == "Check failed") == !check_passed_ok);
            CHECK((ReportTableContent::rowComment(def, buffer, 1) == "Check failed") ==  check_passed_ok);
            CHECK(ReportTableContent::rowComment(def, buffer, 2) == "");
        }
    }
}

TEST_CASE("ReportTableContent map of a false target report requirement", "[report_table_content]")
{
    // PFTR as in the SMATSA ED-117A test drive: the check is "distance > 50 m", it passes for
    // the false target report only. Report result: 1 false target report of 6
    const auto def = measuredDefinition(false);
    const auto buffer = measuredBuffer(def, { { 0.7, false }, { 6.9, false }, { 3.0, false },
                                              { 122.1, true }, { 2.0, false }, { 1.0, false } });

    const unsigned int report_issues = 1;
    REQUIRE(numIssueRows(def, buffer) == report_issues);

    auto annotations = nlohmann::json::array();
    ReportTableContent::createOverviewAnnotations(annotations, def, buffer);

    SECTION("the false target report is the only error, test and reference position with the offset line")
    {
        CHECK(annotationCounts(annotations, ArrayType::TypeError) == std::make_pair(size_t(2 * report_issues), size_t(report_issues)));
    }

    SECTION("the good target reports are ok, without offset lines")
    {
        CHECK(annotationCounts(annotations, ArrayType::TypeOk) == std::make_pair(size_t(2 * (6 - report_issues)), size_t(0)));
    }

    SECTION("the error bounds hold only the false target report")
    {
        const auto bounds = ReportTableContent::failedRowBounds(def, buffer);
        const double false_lat = RefLat + 122.1 / MetersPerDegLat;

        // x latitude, y longitude
        CHECK(bounds.contains(QPointF(false_lat, RefLon + 0.003)));
        CHECK(!bounds.contains(QPointF(RefLat, RefLon)));
    }
}

TEST_CASE("ReportTableContent map of an accuracy requirement", "[report_table_content]")
{
    // HPA: the check is "distance <= 7.5 m", 2 of 5 fail
    const auto def = measuredDefinition(true);
    const auto buffer = measuredBuffer(def, { { 1.0, true }, { 12.0, false }, { 3.0, true },
                                              { 9.0, false }, { 2.0, true } });

    const unsigned int report_issues = 2;
    REQUIRE(numIssueRows(def, buffer) == report_issues);

    auto annotations = nlohmann::json::array();
    ReportTableContent::createOverviewAnnotations(annotations, def, buffer);

    CHECK(annotationCounts(annotations, ArrayType::TypeError) == std::make_pair(size_t(2 * report_issues), size_t(report_issues)));
    CHECK(annotationCounts(annotations, ArrayType::TypeOk)    == std::make_pair(size_t(2 * (5 - report_issues)), size_t(0)));
}

TEST_CASE("ReportTableContent rowIsOk for the flags of each requirement family", "[report_table_content]")
{
    // column, value of an issue row, value of a good row, families writing it
    struct Flag
    {
        std::string name;
        bool        issue_value;
        std::string families;
    };

    const std::vector<Flag> flags =
    {
        { "ok",         false, "false, present and generic results" },
        { "correct",    false, "correct results" },
        { "is_dubious", true,  "dubious results" },
        { "extra",      true,  "extra data and extra track" },
    };

    for (const auto& flag : flags)
    {
        DYNAMIC_SECTION(flag.name << " (" << flag.families << ")")
        {
            auto def = ReportTableDefinition::record("flags", "Flags", { "CAT020" });
            def.addColumn(flag.name, PropertyDataType::BOOL, flag.name);

            Buffer buffer(def.propertyList());
            buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(0, 0);
            buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(1, 0);
            buffer.get<unsigned int>(ReportTableDefinition::UTNColumnName).set(2, 0);
            buffer.get<bool>(flag.name).set(0, flag.issue_value);
            buffer.get<bool>(flag.name).set(1, !flag.issue_value);

            CHECK(!ReportTableContent::rowIsOk(def, buffer, 0));
            CHECK( ReportTableContent::rowIsOk(def, buffer, 1));
            CHECK( ReportTableContent::rowIsOk(def, buffer, 2)); // null: not judged

            // check_passed_ok concerns check_passed only
            def.check_passed_ok = false;
            CHECK(!ReportTableContent::rowIsOk(def, buffer, 0));
            CHECK( ReportTableContent::rowIsOk(def, buffer, 1));
        }
    }

    SECTION("missed_updates (detection and interval results)")
    {
        auto def = ReportTableDefinition::record("gaps", "Gaps", { "RefTraj" });
        def.addColumn("missed_updates", PropertyDataType::DOUBLE, "Missed Updates");

        Buffer buffer(def.propertyList());
        buffer.get<double>("missed_updates").set(0, 2.0);
        buffer.get<double>("missed_updates").set(1, 0.0);

        CHECK(!ReportTableContent::rowIsOk(def, buffer, 0));
        CHECK( ReportTableContent::rowIsOk(def, buffer, 1));
    }
}
