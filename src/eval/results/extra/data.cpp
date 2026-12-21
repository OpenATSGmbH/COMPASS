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

#include "results/extra/data.h"

#include "results/base/featuredefinitions.h"

#include "requirement/base/base.h"
#include "requirement/extra/data.h"

#include "evaluationtargetdata.h"
#include "evaluationmanager.h"

#include "logger.h"
#include "timeconv.h"
#include "viewpoint.h"

#include "traced_assert.h"

using namespace std;
using namespace Utils;
using namespace nlohmann;

namespace EvaluationRequirementResult
{

/**********************************************************************************************
 * ExtraDataBase
 **********************************************************************************************/

/**
*/
ExtraDataBase::ExtraDataBase() = default;

/**
*/
ExtraDataBase::ExtraDataBase(unsigned int num_extra, 
                             unsigned int num_ok)
:   num_extra_(num_extra)
,   num_ok_   (num_ok   )
{
}

/**
*/
unsigned int ExtraDataBase::numExtra() const
{
    return num_extra_;
}

/**
*/
unsigned int ExtraDataBase::numOK() const
{
    return num_ok_;
}

/**********************************************************************************************
 * SingleExtraData
 **********************************************************************************************/

/**
*/
SingleExtraData::SingleExtraData(const std::string& result_id, 
                                 std::shared_ptr<EvaluationRequirement::Base> requirement,
                                 const SectorLayer& sector_layer,
                                 unsigned int utn,
                                 const EvaluationTargetData* target,
                                 EvaluationCalculator& calculator,
                                 const EvaluationDetails& details,
                                 unsigned int num_extra,
                                 unsigned int num_ok,
                                 bool has_extra_test_data)
:   ExtraDataBase(num_extra, num_ok)
,   SingleProbabilityBase("SingleExtraData", result_id, requirement, sector_layer, utn, target, calculator, details)
,   has_extra_test_data_(has_extra_test_data)
{
    updateResult();
}

/**
*/
bool SingleExtraData::hasExtraTestData() const
{
    return has_extra_test_data_;
}

/**
*/
std::shared_ptr<Joined> SingleExtraData::createEmptyJoined(const std::string& result_id)
{
    return make_shared<JoinedExtraData> (result_id, requirement_, sector_layer_, calculator_);
}

/**
*/
boost::optional<double> SingleExtraData::computeResult_impl() const
{
    unsigned int num_total = num_extra_ + num_ok_;

    if (num_total == 0)
        return {};

    boost::optional<double> result = (double)num_extra_ / (double)num_total;

    logdbg << "result_id " << result_id_ << " num_extra " << num_extra_ << " num_ok " << num_ok_;

    return result;
}

/**
*/
unsigned int SingleExtraData::numIssues() const
{
    return num_extra_;
}

/**
*/
std::vector<std::string> SingleExtraData::targetTableHeadersCustom() const
{
    return { "#Tst", "Ign.", "#Check", "#OK", "#Extra" };
}

/**
*/
nlohmann::json::array_t SingleExtraData::targetTableValuesCustom() const
{
    return { target_->numTstUpdates(), ignoreResult(), num_extra_ + num_ok_, num_ok_, num_extra_ };
}

/**
*/
std::vector<Single::TargetInfo> SingleExtraData::targetInfos() const
{
    return { TargetInfo("#Ref [1]", "Number of reference updates"   , target_->numRefUpdates()),
             TargetInfo("#Tst [1]", "Number of test updates"        , target_->numTstUpdates()),
             TargetInfo("Ign."    , "Ignore target"                 , ignoreResult()          ),
             TargetInfo("#Check." , "Number of checked test updates", num_extra_ + num_ok_    ),
             TargetInfo("#OK."    , "Number of OK test updates"     , num_ok_                 ),
             TargetInfo("#Extra"  , "Number of extra test updates"  , num_extra_              ) };
}

/**
*/
bool SingleExtraData::detailIsOk(const EvaluationDetail& detail) const
{
    auto is_extra = detail.getValueAs<bool>(DetailKey::Extra);
    traced_assert(is_extra.has_value());

    return !is_extra.value();
}

/**
*/
void SingleExtraData::addAnnotationForDetail(nlohmann::json& annotations_json, 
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

/**********************************************************************************************
 * JoinedExtraData
 **********************************************************************************************/

/**
*/
JoinedExtraData::JoinedExtraData(const std::string& result_id, 
                                 std::shared_ptr<EvaluationRequirement::Base> requirement,
                                 const SectorLayer& sector_layer,
                                 EvaluationCalculator& calculator)
:   JoinedProbabilityBase("JoinedExtraData", result_id, requirement, sector_layer, calculator)
{
}

/**
*/
unsigned int JoinedExtraData::numIssues() const
{
    return num_extra_;
}

/**
*/
unsigned int JoinedExtraData::numUpdates() const
{
    return num_extra_ + num_ok_;
}

/**
*/
void JoinedExtraData::clearResults_impl() 
{
    num_extra_ = 0;
    num_ok_    = 0;
}

/**
*/
void JoinedExtraData::accumulateSingleResult(const std::shared_ptr<Single>& single_result, bool first, bool last)
{
    accumulateSingleResultCounts(single_result);
}

/**
*/
void JoinedExtraData::accumulateSingleResultCounts(const std::shared_ptr<Single>& single_result)
{
    std::shared_ptr<SingleExtraData> single = std::static_pointer_cast<SingleExtraData>(single_result);

    num_extra_ += single->numExtra();
    num_ok_    += single->numOK();
}

/**
*/
boost::optional<double> JoinedExtraData::computeResult_impl() const
{
    loginf << "start"
            << " num_extra " << num_extra_
            << " num_ok " << num_ok_;

    unsigned int total = num_extra_ + num_ok_;

    if (total == 0)
        return {};
    
    return (double)num_extra_ / (double)total;
}

/**
*/
std::vector<Joined::SectorInfo> JoinedExtraData::sectorInfos() const
{
    return { { "#Check." , "Number of checked test updates", num_extra_ + num_ok_ },
             { "#OK."    , "Number of OK test updates"     , num_ok_              },
             { "#Extra"  , "Number of extra test updates"  , num_extra_           } };
}

/**
*/
FeatureDefinitions JoinedExtraData::getCustomAnnotationDefinitions() const
{
    FeatureDefinitions defs;

    defs.addDefinition<FeatureDefinitionIssueCountGrid>(requirement()->name(), calculator_, "Issues")
        .addDataSeries(SingleExtraData::DetailKey::Extra, 
                       GridAddDetailMode::AddEvtPosition, 
                       true);

    return defs;
}

/**
 */
void SingleExtraData::addReportTableColumns(ReportTableDefinition& def) const
{
    def.addColumn("inside", PropertyDataType::BOOL, "Inside",
                  "Test report inside the sector layer");
    def.addColumn("extra", PropertyDataType::BOOL, "Extra",
                  "Test report without reference data, counted as extra");
    def.addColumn("ref_exists", PropertyDataType::BOOL, "Reference Exists",
                  "Reference data exists at the time of the test report");
}

/**
 */
void SingleExtraData::fillReportTableRow(ReportTableRows& rows,
                                  const EvaluationDetail& detail,
                                  const EvaluationDetail* parent_detail,
                                  const EvaluationDetail* prev_detail) const
{
    setReportTableValue<bool>(rows, "inside", detail, DetailKey::Inside);
    setReportTableValue<bool>(rows, "extra", detail, DetailKey::Extra);
    setReportTableValue<bool>(rows, "ref_exists", detail, DetailKey::RefExists);
}

/**
 */
void SingleExtraData::fillDetailFromReportTableRow(EvaluationDetail& detail,
                                  const Buffer& buffer,
                                  unsigned int row,
                                  const EvaluationDetail* prev_detail) const
{
    setDetailValue<bool>(detail, DetailKey::Inside, buffer, "inside", row);
    setDetailValue<bool>(detail, DetailKey::Extra, buffer, "extra", row);
    setDetailValue<bool>(detail, DetailKey::RefExists, buffer, "ref_exists", row);
}

}
