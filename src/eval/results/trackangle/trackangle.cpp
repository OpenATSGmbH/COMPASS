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

#include "results/trackangle/trackangle.h"

#include "results/base/featuredefinitions.h"

#include "requirement/base/base.h"
#include "requirement/trackangle/trackangle.h"
#include "requirement/trackangle/trackangle_helpers.h"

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
                        const TrackAngleBase& result)
{
    // the offset is signed, the requirement checks its absolute value
    ValueSource<double> abs_offset(SingleTrackAngle::DetailKey::Offset);
    abs_offset.value_tr_func = [] (const double& v) { return std::fabs(v); };

    defs.addDefinition<FeatureDefinitionStringCategoryHistogram>(value_name, calculator, "Error Count", "Error Count")
        .addDataSeries("", { "#CF", "#CP" }, { result.numCompFailed(), result.numCompPassed() });
    defs.addDefinition<FeatureDefinitionHistogram<double>>(value_name, calculator, "Full distribution", "Full distribution [deg]")
        .addDataSeries("", abs_offset);
}

}

/***************************************************************************************
 * TrackAngleBase
 ***************************************************************************************/

/**
*/
TrackAngleBase::TrackAngleBase() = default;

/**
*/
TrackAngleBase::TrackAngleBase(unsigned int num_pos, 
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
unsigned int TrackAngleBase::numCompFailed() const
{
    return num_comp_failed_;
}

/**
*/
unsigned int TrackAngleBase::numCompPassed() const
{
    return num_comp_passed_;
}

/**
*/
unsigned int TrackAngleBase::numPosOutside() const
{
    return num_pos_outside_;
}

/**
*/
unsigned int TrackAngleBase::numPosInside() const
{
    return num_pos_inside_;
}

/**
*/
unsigned int TrackAngleBase::numNoTstValues() const
{
    return num_no_tst_value_;
}

/**
*/
unsigned int TrackAngleBase::numPos() const
{
    return num_pos_;
}

/**
*/
unsigned int TrackAngleBase::numNoRef() const
{
    return num_no_ref_;
}

/**
*/
const ValueAccumulator& TrackAngleBase::accumulator() const
{
    return accumulator_;
}

/***************************************************************************************
 * SingleTrackAngle
 ***************************************************************************************/

/**
*/
SingleTrackAngle::SingleTrackAngle(const std::string& result_id, 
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
:   TrackAngleBase(num_pos, num_no_ref, num_pos_outside, num_pos_inside, num_no_tst_value, num_comp_failed, num_comp_passed)
,   SingleProbabilityBase("SingleTrackAngle", result_id, requirement, sector_layer, utn, target, calculator, details)
{
    updateResult();
}

/**
*/
std::shared_ptr<Joined> SingleTrackAngle::createEmptyJoined(const std::string& result_id)
{
    return std::make_shared<JoinedTrackAngle> (result_id, requirement_, sector_layer_, calculator_);
}

/**
*/
boost::optional<double> SingleTrackAngle::computeResult_impl() const
{
    traced_assert(num_no_ref_ <= num_pos_);
    traced_assert(num_pos_ - num_no_ref_ == num_pos_inside_ + num_pos_outside_);

    accumulator_.reset();

    auto values = getValues(DetailKey::Offset);

    traced_assert(values.size() == num_comp_failed_ + num_comp_passed_);

    unsigned int num_trackangles = values.size();

    if (num_trackangles == 0)
        return {};

    accumulator_.accumulate(values, true);

    traced_assert(num_comp_failed_ <= num_trackangles);

    return (double)num_comp_passed_ / (double)num_trackangles;
}

/**
*/
unsigned int SingleTrackAngle::numIssues() const
{
    return num_comp_failed_;
}

/**
*/
std::vector<std::string> SingleTrackAngle::targetTableHeadersCustom() const
{
    return { "OMin", "OMax", "OAvg", "OSDev", "#CF", "#CP" };
}

/**
*/
nlohmann::json::array_t SingleTrackAngle::targetTableValuesCustom() const
{
    return { formatValue(accumulator_.min()),    // "DMin"
             formatValue(accumulator_.max()),    // "DMax"
             formatValue(accumulator_.mean()),   // "DAvg"
             formatValue(accumulator_.stddev()), // "DSDev"
             num_comp_failed_,                   // "#DOK"
             num_comp_passed_ };                 // "#DNOK"
}

std::string SingleTrackAngle::targetTableCustomSortColumn() const 
{
    return "#CF";
};

/**
*/
std::vector<Single::TargetInfo> SingleTrackAngle::targetInfos() const
{
    return { { "#Pos [1]"       , "Number of updates"                            , num_pos_                           }, 
             { "#NoRef [1]"     , "Number of updates w/o reference trackangles"  , num_no_ref_                        },
             { "#PosOutside [1]", "Number of updates outside sector"             , num_pos_outside_                   },
             { "#PosInside [1]" , "Number of updates inside sector"              , num_pos_inside_                    }, 
             { "#NoTstData [1]" , "Number of updates without tst trackangle data", num_no_tst_value_                  }, 
             { "OMin [deg]"     , "Minimum of track angle offset"                 , formatValue(accumulator_.min())    }, 
             { "OMax [deg]"     , "Maximum of track angle offset"                 , formatValue(accumulator_.max())    }, 
             { "OAvg [deg]"     , "Average of track angle offset"                 , formatValue(accumulator_.mean())   }, 
             { "OSDev [deg]"    , "Standard Deviation of track angle offset"      , formatValue(accumulator_.stddev()) },
             { "OVar [deg^2]"   , "Variance of track angle offset"                , formatValue(accumulator_.var())    },
             { "#CF [1]"        , "Number of updates with failed comparison"     , num_comp_failed_                   }, 
             { "#CP [1]"        , "Number of updates with passed comparison"     , num_comp_passed_                   } };
}

/**
*/
bool SingleTrackAngle::detailIsOk(const EvaluationDetail& detail) const
{
    // no comparison (no reference, outside, no test value): not an issue
    auto check_passed = detail.getValueAs<bool>(DetailKey::CheckPassed);
    if (!check_passed.has_value())
        return true;

    return ReportTableDefinition::checkPassedIsOk(check_passed.value(), requirement_->checkPassedOk());
}

/**
*/
void SingleTrackAngle::addAnnotationForDetail(nlohmann::json& annotations_json, 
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

    // legacy code ahead
    //        for (const auto& line_it : det_it.lines())
    //        {
    //            const QColor& line_color_qt = get<2>(line_it);
    //            line_color = {(float)line_color_qt.redF(), (float)line_color_qt.greenF(), (float)line_color_qt.blueF(), 1.0f};
    //            anno_lines.push_back({get<0>(line_it), get<1>(line_it), line_color});
    //        }
}

/**
*/
FeatureDefinitions SingleTrackAngle::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    addErrorHistograms(defs, requirement()->name(), calculator_, *this);

    return defs;
}

/***************************************************************************************
 * JoinedTrackAngle
 ***************************************************************************************/

/**
*/
JoinedTrackAngle::JoinedTrackAngle(const std::string& result_id, 
                                   std::shared_ptr<EvaluationRequirement::Base> requirement,
                                   const SectorLayer& sector_layer, 
                                   EvaluationCalculator& calculator)
:   TrackAngleBase()
,   JoinedProbabilityBase("JoinedTrackAngle", result_id, requirement, sector_layer, calculator)
{
}

/**
*/
unsigned int JoinedTrackAngle::numIssues() const
{
    return num_comp_failed_;
}

/**
*/
unsigned int JoinedTrackAngle::numUpdates() const
{
    return num_comp_failed_ + num_comp_passed_;
}

/**
*/
void JoinedTrackAngle::clearResults_impl() 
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
void JoinedTrackAngle::accumulateSingleResult(const std::shared_ptr<Single>& single_result, bool first, bool last)
{
    std::shared_ptr<SingleTrackAngle> single_ta = std::static_pointer_cast<SingleTrackAngle>(single_result);

    accumulateSingleResultCounts(single_result);

    accumulator_.join(single_ta->accumulator(), last);
}

/**
*/
void JoinedTrackAngle::accumulateSingleResultCounts(const std::shared_ptr<Single>& single_result)
{
    std::shared_ptr<SingleTrackAngle> single_ta = std::static_pointer_cast<SingleTrackAngle>(single_result);

    num_pos_          += single_ta->numPos();
    num_no_ref_       += single_ta->numNoRef();
    num_pos_outside_  += single_ta->numPosOutside();
    num_pos_inside_   += single_ta->numPosInside();
    num_no_tst_value_ += single_ta->numNoTstValues();
    num_comp_failed_  += single_ta->numCompFailed();
    num_comp_passed_  += single_ta->numCompPassed();
}

/**
*/
boost::optional<double> JoinedTrackAngle::computeResult_impl() const
{
    loginf << "start"
            << " num_pos " << num_pos_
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
std::vector<Joined::SectorInfo> JoinedTrackAngle::sectorInfos() const
{
    return { { "#Pos [1]"       , "Number of updates"                            , num_pos_                           }, 
             { "#NoRef [1]"     , "Number of updates w/o reference trackangles"  , num_no_ref_                        },
             { "#PosOutside [1]", "Number of updates outside sector"             , num_pos_outside_                   },
             { "#PosInside [1]" , "Number of updates inside sector"              , num_pos_inside_                    }, 
             { "#NoTstData [1]" , "Number of updates without tst trackangle data", num_no_tst_value_                  }, 
             { "OMin [deg]"     , "Minimum of track angle offset"                 , formatValue(accumulator_.min())    }, 
             { "OMax [deg]"     , "Maximum of track angle offset"                 , formatValue(accumulator_.max())    }, 
             { "OAvg [deg]"     , "Average of track angle offset"                 , formatValue(accumulator_.mean())   }, 
             { "OSDev [deg]"    , "Standard Deviation of track angle offset"      , formatValue(accumulator_.stddev()) },
             { "OVar [deg^2]"   , "Variance of track angle offset"                , formatValue(accumulator_.var())    },
             { "#CF [1]"        , "Number of updates with failed comparison"     , num_comp_failed_                   }, 
             { "#CP [1]"        , "Number of updates with passed comparison"     , num_comp_passed_                   } };
}

/**
*/
bool JoinedTrackAngle::exportAsCSV(std::ofstream& strm) const
{
    // loginf;

    // strm << "trackangle_offset\n";

    // auto values = getValues(SingleTrackAngle::DetailKey::Offset);

    // for (auto v : values)
    //     strm << v << "\n";
       
    // if (!strm)
    //     return false;

    // return true;

    return false;
}

/**
*/
FeatureDefinitions JoinedTrackAngle::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    defs.addDefinition<FeatureDefinitionIssueCountGrid>(requirement()->name(), calculator_, "Issues")
        .addDataSeries(SingleTrackAngle::DetailKey::CheckPassed, 
                       GridAddDetailMode::AddEvtRefPosition,
                       false);

    addErrorHistograms(defs, requirement()->name(), calculator_, *this);

    return defs;
}

/**
 */
void SingleTrackAngle::addReportTableColumns(ReportTableDefinition& def) const
{
    def.addColumn("track_angle_offset_deg", PropertyDataType::DOUBLE, "Track Angle Offset",
                  "Track angle difference between the test report and the reference", "Angle", "Degree");
    def.addColumn("ref_track_angle_deg", PropertyDataType::DOUBLE, "Reference Track Angle",
                  "Track angle of the reference", "Angle", "Degree");
    def.addColumn("tst_track_angle_deg", PropertyDataType::DOUBLE, "Test Track Angle",
                  "Track angle of the test report", "Angle", "Degree");
    def.addColumn("ref_speed_mps", PropertyDataType::DOUBLE, "Reference Speed",
                  "Ground speed of the reference", "Speed", "Meter/Second");
    def.addColumn("check_passed", PropertyDataType::BOOL, "Check Passed",
                  "Value within the requirement threshold");
    def.addColumn("pos_inside", PropertyDataType::BOOL, "Position Inside",
                  "Test position inside the sector layer");

    DetailCode::addTypeText(def, EvaluationRequirement::TrackAngleHelpers::NoTstTrackAngle, "No test track angle");
    DetailCode::addTypeText(def, EvaluationRequirement::TrackAngleHelpers::RefSpeedTooLow, "Reference speed too low");
}

/**
 */
void SingleTrackAngle::fillReportTableRow(ReportTableRows& rows,
                                  const EvaluationDetail& detail,
                                  const EvaluationDetail* parent_detail,
                                  const EvaluationDetail* prev_detail) const
{
    setReportTableValue<double>(rows, "track_angle_offset_deg", detail, DetailKey::Offset);
    setReportTableValue<double>(rows, "ref_track_angle_deg", detail, DetailKey::ValueRef);
    setReportTableValue<double>(rows, "tst_track_angle_deg", detail, DetailKey::ValueTst);
    setReportTableValue<double>(rows, "ref_speed_mps", detail, DetailKey::SpeedRef);
    setReportTableValue<bool>(rows, "check_passed", detail, DetailKey::CheckPassed);
    setReportTableValue<bool>(rows, "pos_inside", detail, DetailKey::PosInside);
}

/**
 */
void SingleTrackAngle::fillDetailFromReportTableRow(EvaluationDetail& detail,
                                  const Buffer& buffer,
                                  unsigned int row,
                                  const EvaluationDetail* prev_detail) const
{
    setDetailValue<double>(detail, DetailKey::Offset, buffer, "track_angle_offset_deg", row);
    setDetailValue<double>(detail, DetailKey::ValueRef, buffer, "ref_track_angle_deg", row);
    setDetailValue<double>(detail, DetailKey::ValueTst, buffer, "tst_track_angle_deg", row);
    setDetailValue<double>(detail, DetailKey::SpeedRef, buffer, "ref_speed_mps", row);
    setDetailValue<bool>(detail, DetailKey::CheckPassed, buffer, "check_passed", row);
    setDetailValue<bool>(detail, DetailKey::PosInside, buffer, "pos_inside", row);
}

}
