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

#include "results/speed/speed.h"

#include "results/base/featuredefinitions.h"

#include "requirement/base/base.h"
#include "requirement/speed/speed.h"
#include "requirement/speed/speed_helpers.h"

#include "evaluationtargetdata.h"
#include "evaluationmanager.h"

#include "logger.h"
#include "stringconv.h"
#include "timeconv.h"
#include "number.h"
#include "viewpoint.h"

#include "traced_assert.h"
#include <algorithm>
#include <fstream>

#include <QFileDialog>

using namespace std;
using namespace Utils;
using namespace nlohmann;

namespace EvaluationRequirementResult
{

namespace
{

void addErrorHistograms(FeatureDefinitions& defs,
                        const std::string& value_name,
                        const EvaluationCalculator& calculator,
                        const SpeedBase& result)
{
    defs.addDefinition<FeatureDefinitionStringCategoryHistogram>(value_name, calculator, "Error Count", "Error Count")
        .addDataSeries("", { "#CF", "#CP" }, { result.numCompFailed(), result.numCompPassed() });
    defs.addDefinition<FeatureDefinitionHistogram<double>>(value_name, calculator, "Full distribution", "Full distribution [m/s]")
        .addDataSeries("", SingleSpeed::DetailKey::Offset);
}

}

/***********************************************************************************
 * SpeedBase
 ***********************************************************************************/

/**
*/
SpeedBase::SpeedBase() = default;

/**
*/
SpeedBase::SpeedBase(unsigned int num_pos, 
                     unsigned int num_no_ref,
                     unsigned int num_pos_outside, 
                     unsigned int num_pos_inside, 
                     unsigned int num_no_tst_value,
                     unsigned int num_comp_failed, 
                     unsigned int num_comp_passed)
:   num_pos_         (num_pos)
,   num_no_ref_      (num_no_ref)
,   num_pos_outside_ (num_pos_outside)
,   num_pos_inside_  (num_pos_inside)
,   num_no_tst_value_(num_no_tst_value)
,   num_comp_failed_ (num_comp_failed)
,   num_comp_passed_ (num_comp_passed)
{
}

/**
*/
unsigned int SpeedBase::numCompFailed() const
{
    return num_comp_failed_;
}

/**
*/
unsigned int SpeedBase::numCompPassed() const
{
    return num_comp_passed_;
}

/**
*/
unsigned int SpeedBase::numPosOutside() const
{
    return num_pos_outside_;
}

/**
*/
unsigned int SpeedBase::numPosInside() const
{
    return num_pos_inside_;
}

/**
*/
unsigned int SpeedBase::numNoTstValues() const
{
    return num_no_tst_value_;
}

/**
*/
unsigned int SpeedBase::numPos() const
{
    return num_pos_;
}

/**
*/
unsigned int SpeedBase::numNoRef() const
{
    return num_no_ref_;
}

/**
*/
const ValueAccumulator& SpeedBase::accumulator() const
{
    return accumulator_;
}

/***********************************************************************************
 * SingleSpeed
 ***********************************************************************************/

/**
*/
SingleSpeed::SingleSpeed(const std::string& result_id, 
                         std::shared_ptr<EvaluationRequirement::Base> requirement,
                         const SectorLayer& sector_layer,
                         unsigned int utn,
                         const EvaluationTargetData* target,
                         EvaluationCalculator& calculator,
                         const EvaluationDetails& details,
                         unsigned int num_pos,
                         unsigned int num_no_ref,
                         unsigned int num_pos_outside,
                         unsigned int num_pos_inside,
                         unsigned int num_no_tst_value,
                         unsigned int num_comp_failed,
                         unsigned int num_comp_passed)
:   SpeedBase(num_pos, num_no_ref, num_pos_outside, num_pos_inside, num_no_tst_value, num_comp_failed, num_comp_passed)
,   SingleProbabilityBase("SingleSpeed", result_id, requirement, sector_layer, utn, target, calculator, details)
{
    updateResult();
}

/**
*/
std::shared_ptr<Joined> SingleSpeed::createEmptyJoined(const std::string& result_id)
{
    return std::make_shared<JoinedSpeed> (result_id, requirement_, sector_layer_, calculator_);
}

/**
*/
boost::optional<double> SingleSpeed::computeResult_impl() const
{
    traced_assert(num_no_ref_ <= num_pos_);
    traced_assert(num_pos_ - num_no_ref_ == num_pos_inside_ + num_pos_outside_);

    accumulator_.reset();

    auto values = getValues(DetailKey::Offset);

    traced_assert(values.size() == num_comp_failed_ + num_comp_passed_);

    unsigned int num_speeds = values.size();

    if (num_speeds == 0)
        return {};

    accumulator_.accumulate(values, true);

    traced_assert(num_comp_failed_ <= num_speeds);
    
    return (double)num_comp_passed_ / (double)num_speeds;
}

/**
*/
unsigned int SingleSpeed::numIssues() const
{
    return num_comp_failed_;
}

/**
*/
std::vector<std::string> SingleSpeed::targetTableHeadersCustom() const
{
    return { "OMin", "OMax", "OAvg", "OSDev", "#CF", "#CP" };
}

/**
*/
nlohmann::json::array_t SingleSpeed::targetTableValuesCustom() const
{
    return { formatValue(accumulator_.min()),    // "DMin"
             formatValue(accumulator_.max()),    // "DMax"
             formatValue(accumulator_.mean()),   // "DAvg"
             formatValue(accumulator_.stddev()), // "DSDev"
             num_comp_failed_,                   // "#DOK"
             num_comp_passed_ };                 // "#DNOK"
}

std::string SingleSpeed::targetTableCustomSortColumn() const 
{
    return "#CF";
};

/**
*/
std::vector<Single::TargetInfo> SingleSpeed::targetInfos() const
{
    return { { "#Pos [1]"       , "Number of updates"                        , num_pos_                           },
             { "#NoRef [1]"     , "Number of updates w/o reference speeds"   , num_no_ref_                        },
             { "#PosOutside [1]", "Number of updates outside sector"         , num_pos_outside_                   },
             { "#PosInside [1]" , "Number of updates inside sector"          , num_pos_inside_                    },
             { "#NoTstData [1]" , "Number of updates without tst speed data" , num_no_tst_value_                  },
             { "OMin [m/s]"     , "Minimum of speed offset"                  , formatValue(accumulator_.min())    },
             { "OMax [m/s]"     , "Maximum of speed offset"                  , formatValue(accumulator_.max())    },
             { "OAvg [m/s]"     , "Average of speed offset"                  , formatValue(accumulator_.mean())   }, 
             { "OSDev [m/s]"    , "Standard Deviation of speed offset"       , formatValue(accumulator_.stddev()) }, 
             { "OVar [m^2/s^2]" , "Variance of speed offset"                 , formatValue(accumulator_.var())    },
             { "#CF [1]"        , "Number of updates with failed comparison" , num_comp_failed_                   },
             { "#CP [1]"        , "Number of updates with  passed comparison", num_comp_passed_                   } };
}

/**
*/
bool SingleSpeed::detailIsOk(const EvaluationDetail& detail) const
{
    // no comparison (no reference, outside, no test value): not an issue
    auto check_passed = detail.getValueAs<bool>(DetailKey::CheckPassed);
    if (!check_passed.has_value())
        return true;

    return ReportTableDefinition::checkPassedIsOk(check_passed.value(), requirement_->checkPassedOk());
}

/**
*/
void SingleSpeed::addAnnotationForDetail(nlohmann::json& annotations_json, 
                                         const EvaluationDetail& detail, 
                                         TargetAnnotationType type,
                                         bool is_ok) const
{
    traced_assert(detail.numPositions() >= 1);

    if (type == TargetAnnotationType::Highlight)
    {
        addAnnotationPos(annotations_json, detail.position(0), AnnotationArrayType::TypeHighlight);
    }
    else if (type == TargetAnnotationType::TargetOverview)
    {
        addAnnotationPos(annotations_json, detail.position(0), is_ok ? AnnotationArrayType::TypeOk : AnnotationArrayType::TypeError);
    }
}

/**
*/
FeatureDefinitions SingleSpeed::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    addErrorHistograms(defs, requirement()->name(), calculator_, *this);

    return defs;
}

/***********************************************************************************
 * JoinedSpeed
 ***********************************************************************************/

/**
*/
JoinedSpeed::JoinedSpeed(const std::string& result_id, 
                         std::shared_ptr<EvaluationRequirement::Base> requirement,
                         const SectorLayer& sector_layer, 
                         EvaluationCalculator& calculator)
:   SpeedBase()
,   JoinedProbabilityBase("JoinedSpeed", result_id, requirement, sector_layer, calculator)
{
}

/**
*/
unsigned int JoinedSpeed::numIssues() const
{
    return num_comp_failed_;
}

/**
*/
unsigned int JoinedSpeed::numUpdates() const
{
    return num_comp_failed_ + num_comp_passed_;
}

/**
*/
void JoinedSpeed::clearResults_impl() 
{
    num_pos_          = 0;
    num_no_ref_       = 0;
    num_pos_outside_  = 0;
    num_pos_inside_   = 0;
    num_no_tst_value_ = 0;
    num_comp_failed_  = 0;
    num_comp_passed_  = 0;

    accumulator_.reset();
}

/**
*/
void JoinedSpeed::accumulateSingleResult(const std::shared_ptr<Single>& single_result, bool first, bool last)
{
    std::shared_ptr<SingleSpeed> single = std::static_pointer_cast<SingleSpeed>(single_result);

    accumulateSingleResultCounts(single_result);

    accumulator_.join(single->accumulator(), last);
}

/**
*/
void JoinedSpeed::accumulateSingleResultCounts(const std::shared_ptr<Single>& single_result)
{
    std::shared_ptr<SingleSpeed> single = std::static_pointer_cast<SingleSpeed>(single_result);

    num_pos_          += single->numPos();
    num_no_ref_       += single->numNoRef();
    num_pos_outside_  += single->numPosOutside();
    num_pos_inside_   += single->numPosInside();
    num_no_tst_value_ += single->numNoTstValues();
    num_comp_failed_  += single->numCompFailed();
    num_comp_passed_  += single->numCompPassed();
}

/**
*/
boost::optional<double> JoinedSpeed::computeResult_impl() const
{
    loginf << " num_pos " << num_pos_
            << " num_no_ref " << num_no_ref_
            << " num_no_tst_value " << num_no_tst_value_
            << " num_comp_failed " << num_comp_failed_
            << " num_comp_passed " << num_comp_passed_;

    traced_assert(num_no_ref_ <= num_pos_);
    traced_assert(num_pos_ - num_no_ref_ == num_pos_inside_ + num_pos_outside_);

    unsigned int total = num_comp_passed_ + num_comp_failed_;

    if (total == 0)
        return {};

    return (double)num_comp_passed_ / (double)total;
}

/**
*/
std::vector<Joined::SectorInfo> JoinedSpeed::sectorInfos() const
{
    return { { "#Pos [1]"       , "Number of updates"                       , num_pos_                           }, 
             { "#NoRef [1]"     , "Number of updates w/o reference speeds"  , num_no_ref_                        },
             { "#PosOutside [1]", "Number of updates outside sector"        , num_pos_outside_                   },
             { "#PosInside [1]" , "Number of updates inside sector"         , num_pos_inside_                    }, 
             { "#NoTstData [1]" , "Number of updates without tst speed data", num_no_tst_value_                  }, 
             { "OMin [m/s]"     , "Minimum of speed offset"                 , formatValue(accumulator_.min())    }, 
             { "OMax [m/s]"     , "Maximum of speed offset"                 , formatValue(accumulator_.max())    }, 
             { "OAvg [m/s]"     , "Average of speed offset"                 , formatValue(accumulator_.mean())   }, 
             { "OSDev [m/s]"    , "Standard Deviation of speed offset"      , formatValue(accumulator_.stddev()) },
             { "OVar [m^2/s^2]" , "Variance of speed offset"                , formatValue(accumulator_.var())    },
             { "#CF [1]"        , "Number of updates with failed comparison", num_comp_failed_                   }, 
             { "#CP [1]"        , "Number of updates with passed comparison", num_comp_passed_                   } };
}

/**
*/
bool JoinedSpeed::exportAsCSV(std::ofstream& strm) const
{
    // loginf;

    // strm << "speed_offset\n";
    
    // auto values = getValues(SingleSpeed::DetailKey::Offset);

    // for (auto v : values)
    //     strm << v << "\n";

    // if (!strm)
    //     return false;

    // return true;

    return false;
}

/**
*/
FeatureDefinitions JoinedSpeed::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    defs.addDefinition<FeatureDefinitionIssueCountGrid>(requirement()->name(), calculator_, "Issues")
        .addDataSeries(SingleSpeed::DetailKey::CheckPassed, 
                       GridAddDetailMode::AddEvtRefPosition,
                       false);

    addErrorHistograms(defs, requirement()->name(), calculator_, *this);

    return defs;
}

/**
 */
void SingleSpeed::addReportTableColumns(ReportTableDefinition& def) const
{
    def.addColumn("speed_offset_mps", PropertyDataType::DOUBLE, "Speed Offset",
                  "Speed difference between the test report and the reference", "Speed", "Meter/Second");
    def.addColumn("check_passed", PropertyDataType::BOOL, "Check Passed",
                  "Value within the requirement threshold");
    def.addColumn("pos_inside", PropertyDataType::BOOL, "Position Inside",
                  "Test position inside the sector layer");

    DetailCode::addTypeText(def, EvaluationRequirement::SpeedHelpers::NoTstSpeed, "No test speed");
}

/**
 */
void SingleSpeed::fillReportTableRow(ReportTableRows& rows,
                                  const EvaluationDetail& detail,
                                  const EvaluationDetail* parent_detail,
                                  const EvaluationDetail* prev_detail) const
{
    setReportTableValue<double>(rows, "speed_offset_mps", detail, DetailKey::Offset);
    setReportTableValue<bool>(rows, "check_passed", detail, DetailKey::CheckPassed);
    setReportTableValue<bool>(rows, "pos_inside", detail, DetailKey::PosInside);
}

/**
 */
void SingleSpeed::fillDetailFromReportTableRow(EvaluationDetail& detail,
                                  const Buffer& buffer,
                                  unsigned int row,
                                  const EvaluationDetail* prev_detail) const
{
    setDetailValue<double>(detail, DetailKey::Offset, buffer, "speed_offset_mps", row);
    setDetailValue<bool>(detail, DetailKey::CheckPassed, buffer, "check_passed", row);
    setDetailValue<bool>(detail, DetailKey::PosInside, buffer, "pos_inside", row);
}

}
