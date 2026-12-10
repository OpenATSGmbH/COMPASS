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

#include "results/base/presentbase.h"
#include "results/base/detailcode.h"
#include "results/base/featuredefinitions.h"

namespace EvaluationRequirementResult
{

/***************************************************************************
 * PresentBase
 ***************************************************************************/

/**
*/
PresentBase::PresentBase(const std::string& no_ref_value_name)
:   no_ref_value_name_(no_ref_value_name)
{
}

/**
*/
PresentBase::PresentBase(int num_updates, 
                         int num_no_ref_pos, 
                         int num_pos_outside, 
                         int num_pos_inside,
                         int num_no_ref_val, 
                         int num_present, 
                         int num_missing,
                         const std::string& no_ref_value_name)
:   num_updates_      (num_updates)
,   num_no_ref_pos_   (num_no_ref_pos)
,   num_pos_outside_  (num_pos_outside)
,   num_pos_inside_   (num_pos_inside)
,   num_no_ref_val_   (num_no_ref_val)
,   num_present_      (num_present)
,   num_missing_      (num_missing)
,   no_ref_value_name_(no_ref_value_name)
{
}

/**
*/
int PresentBase::numUpdates() const
{
    return num_updates_;
}

/**
*/
int PresentBase::numNoRefPos() const
{
    return num_no_ref_pos_;
}

/**
*/
int PresentBase::numPosOutside() const
{
    return num_pos_outside_;
}

/**
*/
int PresentBase::numPosInside() const
{
    return num_pos_inside_;
}

/**
*/
int PresentBase::numNoRefValue() const
{
    return num_no_ref_val_;
}

/**
*/
int PresentBase::numPresent() const
{
    return num_present_;
}

/**
*/
int PresentBase::numMissing() const
{
    return num_missing_;
}

/***************************************************************************
 * SinglePresentBase
 ***************************************************************************/

/**
*/
SinglePresentBase::SinglePresentBase(const std::string& result_type,
                                     const std::string& result_id, 
                                     std::shared_ptr<EvaluationRequirement::Base> requirement,
                                     const SectorLayer& sector_layer,
                                     unsigned int utn, 
                                     const EvaluationTargetData* target, 
                                     EvaluationCalculator& calculator,
                                     const EvaluationDetails& details,
                                     int num_updates, 
                                     int num_no_ref_pos, 
                                     int num_pos_outside, 
                                     int num_pos_inside,
                                     int num_no_ref_val, 
                                     int num_present, 
                                     int num_missing,
                                     const std::string& no_ref_value_name)
:   PresentBase(num_updates, num_no_ref_pos, num_pos_outside, num_pos_inside, num_no_ref_val, num_present, num_missing, no_ref_value_name)
,   SingleProbabilityBase(result_type, result_id, requirement, sector_layer, utn, target, calculator, details)
,   no_ref_value_name_(no_ref_value_name)
{
}

/**
*/
boost::optional<double> SinglePresentBase::computeResult_impl() const
{
    traced_assert(num_updates_ - num_no_ref_pos_ == num_pos_inside_ + num_pos_outside_);
    traced_assert(num_pos_inside_ == num_no_ref_val_ + num_present_ + num_missing_);

    unsigned int total = num_no_ref_val_ + num_present_ + num_missing_;

    if (total == 0)
        return {};

    return (double)(num_no_ref_val_ + num_present_) / (double)total;
}

/**
*/
unsigned int SinglePresentBase::numIssues() const
{
    return num_missing_;
}

/**
*/
std::vector<std::string> SinglePresentBase::targetTableHeadersCustom() const
{
    return { "#Up", "#NoRef", no_ref_value_name_, "#Present", "#Missing" };
}

/**
*/
nlohmann::json::array_t SinglePresentBase::targetTableValuesCustom() const
{
    return { num_updates_, num_no_ref_pos_, num_no_ref_val_, num_present_, num_missing_ };
}

/**
*/
std::vector<Single::TargetInfo> SinglePresentBase::targetInfos() const
{
    std::string nrvn = no_ref_value_name_;

    return { { "#Up [1]"        , "Number of updates"                        , num_updates_     },
             { "#NoRef [1]"     , "Number of updates w/o reference position" , num_no_ref_pos_  },
             { "#NoRefPos [1]"  , "Number of updates w/o reference position ", num_no_ref_pos_  },
             { "#PosOutside [1]", "Number of updates outside sector"         , num_pos_outside_ }, 
             { "#PosInside [1]" , "Number of updates inside sector"          , num_pos_inside_  }, 
             { nrvn + " [1]"    , "Number of updates without reference code" , num_no_ref_val_  }, 
             { "#Present [1]"   , "Number of updates with present tst code"  , num_present_     }, 
             { "#Missing [1]"   , "Number of updates with missing tst code"  , num_missing_     } };
}

/**
*/
bool SinglePresentBase::detailIsOk(const EvaluationDetail& detail) const
{
    auto is_not_ok = detail.getValueAs<bool>(DetailKey::IsNotOk);
    traced_assert(is_not_ok.has_value());

    return !is_not_ok.value();
}

/**
*/
void SinglePresentBase::addAnnotationForDetail(nlohmann::json& annotations_json, 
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

/***************************************************************************
 * JoinedPresentBase
 ***************************************************************************/

/**
*/
JoinedPresentBase::JoinedPresentBase(const std::string& result_type,
                                     const std::string& result_id, 
                                     std::shared_ptr<EvaluationRequirement::Base> requirement,
                                     const SectorLayer& sector_layer, 
                                     EvaluationCalculator& calculator,
                                     const std::string& no_ref_value_name)
:   PresentBase(no_ref_value_name)
,   JoinedProbabilityBase(result_type, result_id, requirement, sector_layer, calculator)
{
}

/**
*/
unsigned int JoinedPresentBase::numIssues() const
{
    return num_missing_;
}

/**
*/
unsigned int JoinedPresentBase::numUpdates() const
{
    return num_no_ref_val_ + num_present_ + num_missing_;
}

/**
*/
void JoinedPresentBase::clearResults_impl() 
{
    num_updates_     = 0;
    num_no_ref_pos_  = 0;
    num_pos_outside_ = 0;
    num_pos_inside_  = 0;
    num_no_ref_val_  = 0;
    num_present_     = 0;
    num_missing_     = 0;
}

/**
*/
void JoinedPresentBase::accumulateSingleResult(const std::shared_ptr<Single>& single_result, bool first, bool last)
{
    accumulateSingleResultCounts(single_result);
}

/**
*/
void JoinedPresentBase::accumulateSingleResultCounts(const std::shared_ptr<Single>& single_result)
{
    std::shared_ptr<SinglePresentBase> single_present = std::static_pointer_cast<SinglePresentBase>(single_result);

    num_updates_     += single_present->numUpdates();
    num_no_ref_pos_  += single_present->numNoRefPos();
    num_pos_outside_ += single_present->numPosOutside();
    num_pos_inside_  += single_present->numPosInside();
    num_no_ref_val_  += single_present->numNoRefValue();
    num_present_     += single_present->numPresent();
    num_missing_     += single_present->numMissing();
}

/**
*/
boost::optional<double> JoinedPresentBase::computeResult_impl() const
{
    loginf << "start" << type()
            << " num_updates " << num_updates_
            << " num_no_ref_pos " << num_no_ref_pos_
            << " num_no_ref_val " << num_no_ref_val_
            << " num_present_id " << num_present_
            << " num_missing_id " << num_missing_;

    traced_assert(num_updates_ - num_no_ref_pos_ == num_pos_inside_ + num_pos_outside_);
    traced_assert(num_pos_inside_ == num_no_ref_val_ + num_present_ + num_missing_);

    unsigned int total = num_no_ref_val_ + num_present_ + num_missing_;

    if (total == 0)
        return {};

    return (double)(num_no_ref_val_ + num_present_) / (double)total;
}

/**
*/
std::vector<Joined::SectorInfo> JoinedPresentBase::sectorInfos() const
{
    std::string nrvn = no_ref_value_name_;
    
    return { { "#Up [1]"        , "Number of updates"                        , num_updates_    },
             { "#NoRef [1]"     , "Number of updates w/o reference position" , num_no_ref_pos_ }, 
             { "#NoRefPos [1]"  , "Number of updates w/o reference position ", num_no_ref_pos_ },
             { "#PosOutside [1]", "Number of updates outside sector"         , num_pos_outside_},
             { "#PosInside [1]" , "Number of updates inside sector"          , num_pos_inside_ },
             { nrvn + " [1]"    , "Number of updates without reference code" , num_no_ref_val_ },
             { "#Present [1]"   , "Number of updates with present tst code"  , num_present_    },
             { "#Missing [1]"   , "Number of updates with missing tst code"  , num_missing_    } };
}

/**
*/
FeatureDefinitions JoinedPresentBase::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    defs.addDefinition<FeatureDefinitionIssueCountGrid>(requirement()->name(), calculator_, "Issues")
        .addDataSeries(SinglePresentBase::DetailKey::IsNotOk, 
                       GridAddDetailMode::AddEvtRefPosition, 
                       true);

    return defs;
}

/**
 */
void SinglePresentBase::addReportTableColumns(ReportTableDefinition& def) const
{
    def.addColumn("ref_exists", PropertyDataType::BOOL, "Reference Exists",
                  "Reference data exists at the time of the test report");
    def.addColumn("ok", PropertyDataType::BOOL, "Ok",
                  "Test report value assessed as correct");
    def.addColumn("pos_inside", PropertyDataType::BOOL, "Position Inside",
                  "Test position inside the sector layer");

    DetailCode::Value::addTexts(def);
}

/**
 */
void SinglePresentBase::fillReportTableRow(ReportTableRows& rows,
                                  const EvaluationDetail& detail,
                                  const EvaluationDetail* parent_detail,
                                  const EvaluationDetail* prev_detail) const
{
    setReportTableValue<bool>(rows, "ref_exists", detail, DetailKey::RefExists);
    {
        auto not_ok = detail.getValueAs<bool>(DetailKey::IsNotOk);
        if (not_ok.has_value())
            rows.set<bool>("ok", !not_ok.value());
    }
    setReportTableValue<bool>(rows, "pos_inside", detail, DetailKey::PosInside);
}

/**
 */
void SinglePresentBase::fillDetailFromReportTableRow(EvaluationDetail& detail,
                                  const Buffer& buffer,
                                  unsigned int row,
                                  const EvaluationDetail* prev_detail) const
{
    setDetailValue<bool>(detail, DetailKey::RefExists, buffer, "ref_exists", row);

    if (buffer.has<bool>("ok") && !buffer.get<bool>("ok").isNull(row))
        detail.setValue(DetailKey::IsNotOk, QVariant(!buffer.get<bool>("ok").get(row)));

    setDetailValue<bool>(detail, DetailKey::PosInside, buffer, "pos_inside", row);
}

}
