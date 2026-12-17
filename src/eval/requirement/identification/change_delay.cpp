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

#include "requirement/identification/change_delay.h"
#include "requirement/identification/change_delay_helpers.h"
#include "requirement/identification/identificationchangedelayconfigwidget.h"
#include "requirement/group.h"

#include "results/identification/change_delay.h"

#include "report/report.h"
#include "report/section.h"
#include "report/sectioncontenttable.h"

#include "evaluationmanager.h"
#include "sectorlayer.h"

#include "comparisontype.h"
#include "stringconv.h"
#include "timeconv.h"

#include "logger.h"

using namespace std;
using namespace Utils;
using namespace boost::posix_time;

namespace EvaluationRequirement
{

/********************************************************************************************************
 * IdentificationChangeDelay
 ********************************************************************************************************/

/**
*/
IdentificationChangeDelay::IdentificationChangeDelay(const std::string& name,
                                                     const std::string& short_name,
                                                     const std::string& group_name,
                                                     double prob,
                                                     COMPARISON_TYPE prob_check_type,
                                                     EvaluationCalculator& calculator,
                                                     IdentificationType identification_type,
                                                     float max_delay_s,
                                                     float min_stable_time_s)
    : ProbabilityBase      (name, short_name, group_name, prob, prob_check_type, false, calculator, false)
    , identification_type_ (identification_type)
    , max_delay_s_         (max_delay_s)
    , min_stable_time_s_   (min_stable_time_s)
{
}

/**
*/
std::shared_ptr<EvaluationRequirementResult::Single> IdentificationChangeDelay::evaluate (
        const EvaluationTargetData& target_data, std::shared_ptr<Base> instance,
        const SectorLayer& sector_layer)
{
    logdbg << "'" << name_ << "': utn " << target_data.utn_
           << " max_delay_s " << max_delay_s_ << " min_stable_time_s " << min_stable_time_s_;

    typedef EvaluationRequirementResult::SingleIdentificationChangeDelay Result;
    typedef EvaluationDetail                                             Detail;
    typedef Result::EvaluationDetails                                    Details;
    Details details;

    unsigned int num_events         {0};
    unsigned int num_not_assessable {0};
    unsigned int num_passed         {0};
    unsigned int num_failed         {0};

    std::vector<double> delays;

    const auto& ref_data = target_data.refChain().timestampIndexes();
    const auto& tst_data = target_data.tstChain().timestampIndexes();

    // value of a reference or test report as display/comparison string,
    // empty optional if not set
    auto getValue = [ & ] (const dbContent::TargetReport::Chain& chain,
                           const dbContent::TargetReport::Chain::DataID& id) -> boost::optional<string>
    {
        if (identification_type_ == IdentificationType::AircraftID)
        {
            auto acid = chain.acid(id);
            if (!acid.has_value())
                return {};

            // remove trailing spaces for comparison
            return ChangeDelayHelpers::normalizedACID(acid.value());
        }

        auto mode_a = chain.modeA(id);
        if (!mode_a.has_value())
            return {};

        return String::octStringFromInt(mode_a.value(), 4, '0');
    };

    auto addDetail = [ & ] (const ptime& ts,
                            const dbContent::TargetPosition& pos,
                            const QVariant& value,
                            const QVariant& check_passed,
                            std::uint32_t code)
    {
        details.push_back(Detail(ts, pos).setValue(Result::DetailKey::Value, value)
                                         .setValue(Result::DetailKey::CheckPassed, check_passed)
                                         .addCode(code));
    };

    // changes of the stable reference value (transitional Mode A codes are ignored,
    // ED-129C REC 495 NOTE 1)
    std::vector<ChangeDelayHelpers::TimedValue>         ref_values;
    std::vector<dbContent::TargetReport::Chain::DataID> ref_ids;
    ref_values.reserve(ref_data.size());
    ref_ids.reserve(ref_data.size());

    for (const auto& ref_id : ref_data)
    {
        ref_values.emplace_back(ref_id.first, getValue(target_data.refChain(), ref_id));
        ref_ids.emplace_back(ref_id);
    }

    auto changes = ChangeDelayHelpers::changeEvents(ref_values, min_stable_time_s_);

    std::vector<ChangeDelayHelpers::TimedValue> tst_values;

    if (!changes.empty())
    {
        tst_values.reserve(tst_data.size());

        for (const auto& tst_id : tst_data)
            tst_values.emplace_back(tst_id.first, getValue(target_data.tstChain(), tst_id));
    }

    // assess the changes: search the first test report at or after the event time
    // carrying the new value
    for (const auto& change : changes)
    {
        const ptime& event_ts = ref_values[ change.ref_index ].first;
        const auto&  event_id = ref_ids[ change.ref_index ];

        // only events inside the sector and not excluded
        if (!target_data.isTimeStampNotExcluded(event_ts)
            || !target_data.refPosInside(sector_layer, event_id))
            continue;

        ++num_events;

        auto event_pos = target_data.refChain().pos(event_id);

        auto assessment = ChangeDelayHelpers::assessEvent(event_ts, change.new_value, tst_values, max_delay_s_);

        switch (assessment.result)
        {
            case ChangeDelayHelpers::Assessment::Result::NotAssessable:
                ++num_not_assessable;
                addDetail(event_ts, event_pos, {}, {}, assessment.code);
                break;

            case ChangeDelayHelpers::Assessment::Result::NeverReported:
                ++num_failed;
                addDetail(event_ts, event_pos, {}, false, assessment.code);
                break;

            case ChangeDelayHelpers::Assessment::Result::Passed:
            case ChangeDelayHelpers::Assessment::Result::Failed:
            {
                bool passed = assessment.result == ChangeDelayHelpers::Assessment::Result::Passed;

                delays.push_back(assessment.delay_s.value());

                if (passed)
                    ++num_passed;
                else
                    ++num_failed;

                addDetail(event_ts, event_pos, assessment.delay_s.value(), passed, assessment.code);
                break;
            }
        }
    }

    logdbg << "'" << name_ << "': utn " << target_data.utn_
           << " num_events " << num_events << " num_not_assessable " << num_not_assessable
           << " num_passed " << num_passed << " num_failed " << num_failed;

    traced_assert(num_events == num_not_assessable + num_passed + num_failed);

    return make_shared<EvaluationRequirementResult::SingleIdentificationChangeDelay>(
                "UTN:"+to_string(target_data.utn_), instance, sector_layer, target_data.utn_, &target_data,
                calculator_, details, num_events, num_not_assessable, num_passed, num_failed, delays);
}

/**
*/
std::string IdentificationChangeDelay::probabilityNameShort(IdentificationType identification_type)
{
    switch(identification_type)
    {
        case IdentificationType::AircraftID:
            return "PAACD";
        case IdentificationType::ModeA:
            return "PAMCD";
    }
    return "";
}

/**
*/
std::string IdentificationChangeDelay::probabilityName(IdentificationType identification_type)
{
    return "Probability of Acceptable " + identificationName(identification_type) + " Change Delay";
}

/**
*/
std::string IdentificationChangeDelay::identificationName(IdentificationType identification_type)
{
    switch(identification_type)
    {
        case IdentificationType::AircraftID:
            return "Aircraft ID";
        case IdentificationType::ModeA:
            return "Mode3A";
    }
    return "";
}

/**
*/
std::string IdentificationChangeDelay::probabilityNameShort() const
{
    return IdentificationChangeDelay::probabilityNameShort(identification_type_);
}

/**
*/
std::string IdentificationChangeDelay::probabilityName() const
{
    return IdentificationChangeDelay::probabilityName(identification_type_);
}

/********************************************************************************************************
 * IdentificationChangeDelayConfig
 ********************************************************************************************************/

/**
*/
IdentificationChangeDelayConfig::IdentificationChangeDelayConfig(nlohmann::json& config,
                                                                 Group* parent)
:   ProbabilityBaseConfig(config, parent)
{
    registerParameter("identification_type", reinterpret_cast<int*>(&identification_type_), (int)IdentificationType::AircraftID);

    registerParameter("max_delay_s", &max_delay_s_, 15.0f);
    registerParameter("min_stable_time_s", &min_stable_time_s_, 10.0f);
}

/**
*/
float IdentificationChangeDelayConfig::maxDelay() const
{
    return max_delay_s_;
}

/**
*/
void IdentificationChangeDelayConfig::maxDelay(float value)
{
    max_delay_s_ = value;
}

/**
*/
float IdentificationChangeDelayConfig::minStableTime() const
{
    return min_stable_time_s_;
}

/**
*/
void IdentificationChangeDelayConfig::minStableTime(float value)
{
    min_stable_time_s_ = value;
}

/**
*/
std::shared_ptr<Base> IdentificationChangeDelayConfig::createRequirement()
{
    shared_ptr<IdentificationChangeDelay> req = make_shared<IdentificationChangeDelay>(
                name_,
                short_name_,
                group_.name(),
                prob_,
                prob_check_type_,
                calculator_,
                identification_type_,
                max_delay_s_,
                min_stable_time_s_);
    return req;
}

/**
*/
BaseConfigWidget* IdentificationChangeDelayConfig::createWidget()
{
    return new IdentificationChangeDelayConfigWidget(*this);
}

/**
*/
void IdentificationChangeDelayConfig::addToReport (std::shared_ptr<ResultReport::Report> report)
{
    BaseConfig::addToReport(report);

    auto& section = report->getSection("Appendix:Requirements:"+group_.name()+":"+name_);

    auto& table = section.getTable("req_table");

    table.addRow({"Probability [%]",
                  IdentificationChangeDelay::probabilityName(identification_type_),
                  probabilityPercent(prob_)});
    table.addRow({"Probability Check Type", "",
                  comparisonTypeString(prob_check_type_)});

    table.addRow({"Identification Type", "Compared identification",
                  IdentificationChangeDelay::identificationName(identification_type_)});

    table.addRow({"Maximum Delay [s]",
                  "Maximum acceptable delay from the final reference value change"
                  " to the first test report with the new value",
                  max_delay_s_});

    table.addRow({"Minimum Stable Time [s]",
                  "Minimum time a new reference value must hold to count as a"
                  " change event (transitional code filter)",
                  min_stable_time_s_});
}

} // namespace EvaluationRequirement
