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

// The views adapt their configuration to the opened database: a Report Variable of a report the
// database does not hold is removed from the Table View columns (VariableOrderedSet) and from the
// label fields (LabelGenerator).

#include "catch.hpp"

#include "appstate.h"
#include "configurable.h"
#include "configuration.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/label/labelgenerator.h"
#include "dbcontent/variable/reportvariable.h"
#include "dbcontent/variable/variableorderedset.h"
#include "reporttable.h"
#include "rtcommand/rtcommand_registry.h"

#include "json.hpp"

#include <fstream>
#include <memory>
#include <string>
#include <vector>

using nlohmann::json;

namespace
{

const std::string ReportName     = "Test Report";
const std::string PresentVar     = ReportName + ": Value";
const std::string MissingReport  = "Removed Report";
const std::string MissingVar     = MissingReport + ": Value";
const std::string HostDBContent  = "CAT048";
const std::string DataVar        = "Mode 3/A Code";
const std::string BestId         = "Best available Identification";

class Root : public Configurable
{
public:
    Root(json& cfg) : Configurable(cfg, nullptr) {}
};

json makeConfig(const std::string& class_name, const std::string& instance_name)
{
    json cfg;
    cfg[ Configuration::CLASS_NAME_KEY    ] = class_name;
    cfg[ Configuration::INSTANCE_NAME_KEY ] = instance_name;
    cfg[ "parameters" ] = json::object();

    return cfg;
}

/**
 * The DB content configuration of the repository, with the sub configuration files inlined.
 */
json dbContentConfig()
{
    const std::string dir = std::string(COMPASS_SOURCE_DIR) + "/conf/default/";

    std::ifstream in(dir + "db_content.json");
    json cfg = json::parse(in);

    for (const auto& file : cfg.at("sub_config_files"))
    {
        std::ifstream sub_in(dir + file.get<std::string>());
        cfg[ "sub_configs" ].push_back(json::parse(sub_in));
    }

    cfg.erase("sub_config_files");

    return cfg;
}

/**
 * A DB content manager with one Report holding the Report Variable PresentVar on CAT048.
 */
struct Fixture
{
    Fixture()
    :   root_cfg   (makeConfig("Root", "Root0"))
    ,   dbcont_cfg (dbContentConfig())
    ,   root       (root_cfg)
    ,   dbcont_man (new DBContentManager(dbcont_cfg, root, app_state))
    {
        auto def = ReportTableDefinition::record("test_table", "Test", { HostDBContent });
        def.addColumn("value", PropertyDataType::DOUBLE, "Value");

        std::vector<std::unique_ptr<dbContent::ReportContent>> contents;
        contents.emplace_back(new dbContent::ReportContent(ReportName, 1, { ReportTableInfo(def) }));

        dbcont_man->setReportContents(std::move(contents));
    }

    ~Fixture()
    {
        dbcont_man.reset();

        // the manager registers its runtime commands, as CompassRoot::shutdown() the next one may again
        rtcommand::RTCommandRegistry::instance().clear();
    }

    json                              root_cfg;
    json                              dbcont_cfg;
    AppState                          app_state;
    Root                              root;
    std::unique_ptr<DBContentManager> dbcont_man;
};

} // namespace

TEST_CASE("VariableOrderedSet removes the variables the database does not hold", "[unavailable_variables]")
{
    Fixture f;

    REQUIRE(f.dbcont_man->existsReportContent(ReportName));
    REQUIRE(f.dbcont_man->reportContent(ReportName).hasVariable(PresentVar));
    REQUIRE(f.dbcont_man->existsDBContent(HostDBContent));
    REQUIRE(f.dbcont_man->dbContent(HostDBContent).hasVariable(DataVar));

    json set_cfg = makeConfig("VariableOrderedSet", "Set0");
    set_cfg[ "parameters" ][ "variable_definitions" ] = json::array({
        json::array({ "Meta", "Timestamp" }),
        json::array({ HostDBContent, DataVar }),
        json::array({ ReportName, PresentVar }),
        json::array({ MissingReport, MissingVar }),                // report not in the database
        json::array({ ReportName, ReportName + ": Not There" })    // report there, variable not
    });

    dbContent::VariableOrderedSet set(set_cfg, *f.dbcont_man, &f.root);

    // a content the database does not hold is kept by the constructor, no report is known then
    REQUIRE(set.getSize() == 5);

    int changed_signals = 0;
    QObject::connect(&set, &dbContent::VariableOrderedSet::setChangedSignal, [ & ] () { ++changed_signals; });

    set.removeUnavailableVariables();

    using Def = std::pair<std::string, std::string>;
    std::vector<Def> expected { { "Meta", "Timestamp" }, { HostDBContent, DataVar }, { ReportName, PresentVar } };

    CHECK(set.definitions() == expected);
    CHECK(changed_signals == 1);

    SECTION("a second call changes nothing and signals nothing")
    {
        set.removeUnavailableVariables();

        CHECK(set.definitions() == expected);
        CHECK(changed_signals == 1);
    }
}

TEST_CASE("LabelGenerator clears the label fields of variables the database does not hold", "[unavailable_variables]")
{
    Fixture f;

    dbContent::LabelGenerator generator(*f.dbcont_man);
    generator.checkLabelConfig();   // default fields for all DB contents

    json& label_cfg = generator.config().label_config_;
    REQUIRE(label_cfg.contains(HostDBContent));

    label_cfg[ HostDBContent ][ "0" ] = BestId;
    label_cfg[ HostDBContent ][ "3" ] = DataVar;
    label_cfg[ HostDBContent ][ "6" ] = "";
    label_cfg[ HostDBContent ][ "7" ] = PresentVar;
    label_cfg[ HostDBContent ][ "8" ] = MissingVar;

    // a DB content the configuration knows but the manager does not, its fields are kept
    label_cfg[ "CAT999" ] = json::object({ { "8", MissingVar } });

    int changed_signals = 0;
    QObject::connect(&generator, &dbContent::LabelGenerator::labelConfigChanged, [ & ] () { ++changed_signals; });

    generator.removeUnavailableLabelVariables();

    const json label_cfg_after = generator.labelConfig();   // a copy
    const json& fields = label_cfg_after.at(HostDBContent);

    CHECK(fields.at("0") == BestId);
    CHECK(fields.at("3") == DataVar);
    CHECK(fields.at("6") == "");
    CHECK(fields.at("7") == PresentVar);
    CHECK(fields.at("8") == "");
    CHECK(generator.labelConfig().at("CAT999").at("8") == MissingVar);
    CHECK(changed_signals == 1);

    SECTION("a second call changes nothing and signals nothing")
    {
        generator.removeUnavailableLabelVariables();

        CHECK(generator.labelConfig().at(HostDBContent).at("7") == PresentVar);
        CHECK(changed_signals == 1);
    }
}
