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

/**
 * Values of custom filter conditions per operator and data type: a single value, a list for
 * IN / NOT IN, two values for BETWEEN, NULL or NOT NULL for IS / IS NOT. An invalid value is
 * rejected by DBFilterCondition::valueError(), a condition created with one (configuration,
 * view point) is skipped when the SQL is generated, it never throws.
 */

#include "catch.hpp"
#include "mock_variable_resolver.h"
#include "dbfilter.h"
#include "dbfiltercondition.h"
#include "dbcontent/variable/variableset.h"

#include <string>
#include <vector>

using namespace dbContent;

namespace
{
    const std::string Content = "CAT021";

    // one variable per data type
    MockVariableResolver createTypeMock()
    {
        MockVariableResolver mock;

        mock.addDirectVariable(Content, Property("ECAT", PropertyDataType::UCHAR), "ecat");
        mock.addDirectVariable(Content, Property("Track Number", PropertyDataType::UINT), "track_num");
        mock.addDirectVariable(Content, Property("Altitude", PropertyDataType::DOUBLE), "alt");
        mock.addDirectVariable(Content, Property("Callsign", PropertyDataType::STRING), "callsign");
        mock.addDirectVariable(Content, Property("Ground Bit", PropertyDataType::BOOL), "gbs");
        mock.addDirectVariable(Content, Property("Time", PropertyDataType::TIMESTAMP), "ts");
        mock.addDirectVariable(Content, Property("Info", PropertyDataType::JSON), "info");

        return mock;
    }

    std::string error(MockVariableResolver& mock, const std::string& var, const std::string& op,
                      const std::string& value, const std::string& value2 = "")
    {
        return DBFilterCondition::valueError(mock, var, Content, op, value, value2);
    }

    bool valid(MockVariableResolver& mock, const std::string& var, const std::string& op,
               const std::string& value, const std::string& value2 = "")
    {
        std::string reason = error(mock, var, op, value, value2);
        INFO(var << " " << op << " '" << value << "' '" << value2 << "': " << reason);
        return reason.empty();
    }

    std::string sql(MockVariableResolver& mock, const std::string& var, const std::string& op,
                    const std::string& value, const std::string& value2 = "")
    {
        return DBFilterCondition::sqlFor(mock, Content, var, Content, op, value, value2).sql;
    }

    nlohmann::json filterConfig(const std::string& var, const std::string& op,
                                const std::string& value, const std::string& value2 = "")
    {
        auto cfg = makeFilterConfig("DBFilter", "ValueFilter", {
            {"active", true},
            {"is_custom", true},
            {"name", "ValueFilter"}
        });

        cfg["sub_configs"] = nlohmann::json::array({
            {
                {"class_name", "DBFilterCondition"},
                {"instance_name", "ValueFilterCondition0"},
                {"parameters", {
                    {"absolute_value", false},
                    {"operator", op},
                    {"value", value},
                    {"value2", value2},
                    {"variable_dbcontent_name", Content},
                    {"variable_name", var}
                }}
            }
        });

        return cfg;
    }
}

TEST_CASE("Filter condition values: numeric single value operators", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    for (const std::string op : { "=", "!=", ">", ">=", "<", "<=" })
    {
        CHECK(valid(mock, "ECAT", op, "20"));
        CHECK(valid(mock, "ECAT", op, " 20 "));
        CHECK(valid(mock, "Altitude", op, "-1.5e3"));
        CHECK(valid(mock, "Altitude", op, ".5"));

        CHECK_FALSE(valid(mock, "ECAT", op, "20,21"));      // the reported crash with '!='
        CHECK_FALSE(valid(mock, "ECAT", op, "\"20,21\""));
        CHECK_FALSE(valid(mock, "ECAT", op, "\"20\""));
        CHECK_FALSE(valid(mock, "ECAT", op, "20a"));
        CHECK_FALSE(valid(mock, "ECAT", op, "abc"));
        CHECK_FALSE(valid(mock, "ECAT", op, "nan"));
        CHECK_FALSE(valid(mock, "ECAT", op, "0x14"));
        CHECK_FALSE(valid(mock, "ECAT", op, ""));
        CHECK_FALSE(valid(mock, "ECAT", op, "   "));
    }

    // the reason names the list operators for '=' and '!='
    CHECK(error(mock, "ECAT", "!=", "20,21").find("IN or NOT IN") != std::string::npos);

    CHECK(sql(mock, "ECAT", "!=", "20") == "CAT021.ecat !=20");
}

TEST_CASE("Filter condition values: list operators", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    for (const std::string op : { "IN", "NOT IN" })
    {
        CHECK(valid(mock, "ECAT", op, "20"));
        CHECK(valid(mock, "ECAT", op, "20,21"));
        CHECK(valid(mock, "ECAT", op, " 20 , 21 "));
        CHECK(valid(mock, "ECAT", op, "20,,21"));
        CHECK(valid(mock, "ECAT", op, "20,NULL"));
        CHECK(valid(mock, "ECAT", op, "20, null"));
        CHECK(valid(mock, "ECAT", op, "NULL"));
        CHECK(valid(mock, "Callsign", op, "AUA1,DLH2"));

        CHECK_FALSE(valid(mock, "ECAT", op, "20,x"));
        CHECK_FALSE(valid(mock, "ECAT", op, "\"20,21\""));
        CHECK_FALSE(valid(mock, "ECAT", op, ","));
        CHECK_FALSE(valid(mock, "ECAT", op, " , "));
        CHECK_FALSE(valid(mock, "ECAT", op, ""));
    }

    CHECK(sql(mock, "ECAT", "NOT IN", "20, 21") == "CAT021.ecat NOT IN(20,21)");
    CHECK(sql(mock, "ECAT", "IN", "20,null") == "(CAT021.ecat IN(20) OR CAT021.ecat IS NULL)");
    CHECK(sql(mock, "Callsign", "IN", "AUA1,O'X") == "CAT021.callsign IN('AUA1','O''X')");
}

TEST_CASE("Filter condition values: BETWEEN", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    CHECK(valid(mock, "Altitude", "BETWEEN", "100", "200.5"));
    CHECK(valid(mock, "Time", "BETWEEN", "2026-11-28 10:00:00.000", "2026-11-28 11:00:00"));

    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "100", ""));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "", "200"));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "100", "x"));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "x", "200"));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "100,150", "200"));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "NULL", "200"));
    CHECK_FALSE(valid(mock, "Altitude", "BETWEEN", "100", "null"));

    CHECK(sql(mock, "Altitude", "BETWEEN", "100", "200") == "CAT021.alt BETWEEN 100 AND 200");
}

TEST_CASE("Filter condition values: IS and IS NOT", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    for (const std::string op : { "IS", "IS NOT" })
    {
        for (const std::string var : { "ECAT", "Callsign", "Ground Bit", "Time", "Info" })
        {
            CHECK(valid(mock, var, op, "NULL"));
            CHECK(valid(mock, var, op, "NOT NULL"));
            CHECK(valid(mock, var, op, "not null"));

            CHECK_FALSE(valid(mock, var, op, "20"));
            CHECK_FALSE(valid(mock, var, op, ""));
        }
    }

    // a numeric variable with IS NOT NULL threw before
    CHECK(sql(mock, "ECAT", "IS", "NULL") == "CAT021.ecat IS NULL");
    CHECK(sql(mock, "ECAT", "IS", "NOT NULL") == "CAT021.ecat IS NOT NULL");
    CHECK(sql(mock, "ECAT", "IS NOT", "NULL") == "CAT021.ecat IS NOT NULL");
    CHECK(sql(mock, "ECAT", "IS NOT", "NOT NULL") == "CAT021.ecat IS NULL");
}

TEST_CASE("Filter condition values: data types", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    SECTION("string")
    {
        CHECK(valid(mock, "Callsign", "=", "AUA1"));
        CHECK(valid(mock, "Callsign", "=", "A,B"));     // one string with a comma
        CHECK(valid(mock, "Callsign", "LIKE", "%AUA%"));
        CHECK(valid(mock, "Callsign", "NOT LIKE", "AUA_"));

        CHECK(sql(mock, "Callsign", "=", "A,B") == "CAT021.callsign ='A,B'");
    }

    SECTION("boolean")
    {
        for (const std::string value : { "0", "1", "true", "FALSE" })
            CHECK(valid(mock, "Ground Bit", "=", value));

        CHECK_FALSE(valid(mock, "Ground Bit", "=", "2"));
        CHECK_FALSE(valid(mock, "Ground Bit", "=", "yes"));
        CHECK(valid(mock, "Ground Bit", "IN", "0,true"));

        CHECK(sql(mock, "Ground Bit", "=", "true") == "CAT021.gbs =1");
    }

    SECTION("timestamp")
    {
        CHECK(valid(mock, "Time", ">", "2026-11-28 10:00:00"));
        CHECK(valid(mock, "Time", ">", "2026-11-28 10:00:00.123"));
        CHECK(valid(mock, "Time", ">", "1796736852084"));   // milliseconds since the epoch

        CHECK_FALSE(valid(mock, "Time", ">", "2026-11-28"));
        CHECK_FALSE(valid(mock, "Time", ">", "10:00:00"));
        CHECK_FALSE(valid(mock, "Time", ">", "2026-11-28 10:00:00 x"));

        // stored as milliseconds, the time is converted
        std::string clause = sql(mock, "Time", ">", "2026-11-28 10:00:00");
        CHECK(clause.find("CAT021.ts >") == 0);
        CHECK(clause.find("2026") == std::string::npos);
        CHECK(clause.find(":") == std::string::npos);
    }

    SECTION("json")
    {
        CHECK_FALSE(valid(mock, "Info", "=", "{}"));
        CHECK_FALSE(valid(mock, "Info", "IN", "1,2"));
    }

    SECTION("NULL token, case-insensitive")
    {
        CHECK(valid(mock, "ECAT", "=", "null"));
        CHECK(sql(mock, "ECAT", "=", "Null") == "(CAT021.ecat IS NULL)");
    }

    SECTION("unknown operator or variable")
    {
        CHECK_FALSE(valid(mock, "ECAT", "<>", "20"));
        CHECK_FALSE(valid(mock, "Missing", "=", "20"));
    }
}

TEST_CASE("Filter condition created with an invalid value is skipped", "[filter][condition][values]")
{
    // e.g. from the configuration or an older version, never checked while typing
    auto mock = createTypeMock();

    struct Case { std::string var, op, value, value2; };

    std::vector<Case> cases {
        { "ECAT",       "!=",      "20,21",     ""  },  // the reported crash
        { "ECAT",       "=",       "\"20,21\"", ""  },
        { "ECAT",       "IN",      "20,x",      ""  },
        { "ECAT",       "IN",      ",",         ""  },
        { "Altitude",   "BETWEEN", "100",       "x" },
        { "Altitude",   "BETWEEN", "100",       ""  },
        { "ECAT",       "IS NOT",  "20",        ""  },
        { "Time",       ">",       "yesterday", ""  },
        { "Ground Bit", "=",       "yes",       ""  },
        { "Info",       "=",       "{}",        ""  },
    };

    for (const auto& c : cases)
    {
        INFO(c.var << " " << c.op << " '" << c.value << "' '" << c.value2 << "'");

        auto cfg = filterConfig(c.var, c.op, c.value, c.value2);
        DBFilter filter(cfg, true, nullptr, mock);

        REQUIRE(filter.getNumConditions() == 1);
        auto* cond = filter.getConditions().at(0).get();

        CHECK(cond->valueInvalid());
        CHECK_FALSE(cond->invalidReason().empty());

        VariableSet read_set;
        bool first = true;
        std::string condition;

        REQUIRE_NOTHROW(condition = filter.getConditionString(Content, read_set, first));
        CHECK(condition.empty());

        FilterClause clause;
        REQUIRE_NOTHROW(clause = filter.getClause(Content));
        CHECK(clause.empty());
    }
}

TEST_CASE("Filter condition created with a valid value is used", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    auto cfg = filterConfig("ECAT", "NOT IN", "20,21");
    DBFilter filter(cfg, true, nullptr, mock);

    auto* cond = filter.getConditions().at(0).get();
    CHECK_FALSE(cond->valueInvalid());

    VariableSet read_set;
    bool first = true;
    CHECK(filter.getConditionString(Content, read_set, first) == "CAT021.ecat NOT IN(20,21)");
    CHECK(filter.getClause(Content).sql == "CAT021.ecat NOT IN(20,21)");
}

TEST_CASE("Filter condition rejects an invalid value in its field", "[filter][condition][values]")
{
    auto mock = createTypeMock();

    auto cfg = filterConfig("ECAT", "!=", "20");
    DBFilter filter(cfg, true, nullptr, mock);

    auto* cond = filter.getConditions().at(0).get();

    // typed into the condition field of the Filters tool
    cond->setValue("20,21");

    CHECK(cond->valueInvalid());
    CHECK(cond->invalidReason().find("IN or NOT IN") != std::string::npos);

    VariableSet read_set;
    bool first = true;
    REQUIRE_NOTHROW(filter.getConditionString(Content, read_set, first));

    cond->setValue("21");

    CHECK_FALSE(cond->valueInvalid());
    CHECK(cond->getValue() == "21");
}
