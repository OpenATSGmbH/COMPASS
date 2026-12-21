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

#include "results/base/single.h"
#include "results/base/result_t.h"
#include "results/base/joined.h"
#include "results/reporttablecontent.h"
#include "results/base/detailcode.h"

#include "report/report.h"
#include "report/section.h"
#include "report/sectioncontenttable.h"
#include "report/sectioncontentfigure.h"
#include "report/sectioncontenttext.h"

#include "results/evalsectionid.h"

#include "requirement/base/base.h"

#include "evaluationtargetdata.h"
#include "evaluationmanager.h"
#include "evaluationcalculator.h"
#include "evaluationsettings.h"

#include "dbcontent/target/targetreportchain.h"

#include "dbinterface.h"
#include "itaskprovider.h"
#include "taskresult.h"

#include "sectorlayer.h"

#include "viewpoint.h"
#include "viewpointgenerator.h"

using namespace std;
using namespace nlohmann;

namespace EvaluationRequirementResult
{

const std::string Single::TRDetailsTableName         = "Target Report Details";
const std::string Single::TRDetailsOverviewTableName = "Target Overview";
const std::string Single::TargetOverviewID           = "Target Errors Overview";

const int Single::AnnotationPointSizeOverview  = 8;
const int Single::AnnotationPointSizeHighlight = 12;
const int Single::AnnotationPointSizeError     = 16;
const int Single::AnnotationPointSizeOk        = 10;

const int Single::AnnotationLineWidthHighlight = 4;
const int Single::AnnotationLineWidthError     = 4;
const int Single::AnnotationLineWidthOk        = 2;

const QColor Single::AnnotationColorHighlight = Qt::yellow;
const QColor Single::AnnotationColorError     = QColor("#FF6666");
const QColor Single::AnnotationColorOk        = QColor("#66FF66");

const std::string Single::ContentPropertyUTN         = "utn";
const std::string Single::ContentPropertyReportTable = "report_table";

/**
*/
Single::Single(const std::string& type, 
               const std::string& result_id,
               std::shared_ptr<EvaluationRequirement::Base> requirement,
               const SectorLayer& sector_layer,
               unsigned int utn,
               const EvaluationTargetData* target,
               EvaluationCalculator& calculator,
               const EvaluationDetails& details)
:   Base    (type, result_id, requirement, sector_layer, calculator)
,   utn_    (utn   )
,   target_ (target)
,   details_(details)
{
}

/**
*/
Single::~Single() {}

/**
*/
unsigned int Single::utn() const
{
    return utn_;
}

/**
*/
const EvaluationTargetData* Single::target() const
{
    traced_assert(target_);
    return target_;
}

/**
*/
void Single::setInterestFactor(double factor, bool reset_in_target)
{
    interest_factor_ = factor;

    traced_assert(target_);

    Evaluation::RequirementSumResultID id;
    id.fromResult(*this);

    target_->addInterestFactor(id, factor, reset_in_target);
}

/**
*/
void Single::updateUseFromTarget()
{
    //target ignored by the current standard, e.g. primary-only or never detected in ADS-B
    if (target_->ignoredByStandard())
        setIgnoreResult(target_->ignoredByStandardReason());
    else
    {
        //target not part of the requirement's target selection, e.g. a non-cooperative
        //target in a requirement stated for cooperative targets only
        std::string selection_reason = requirement_->targetSelectionIgnoreReason(*target_);

        if (selection_reason.size())
            setIgnoreResult(selection_reason);
    }

    use_ = (resultUsable()
            && target_->use()
            && !target_->excludedRequirements().count(requirement_->name()));
}

/**
*/
void Single::updateResult()
{
    Base::updateResult(computeResult());

    updateUseFromTarget();
}

/**
*/
boost::optional<double> Single::computeResult() const
{
    return computeResult_impl();
}

/**
*/
std::string Single::getTargetSectionID()
{
    return EvalSectionID::targetID(utn_);
}

/**
*/
std::string Single::getTargetRequirementSectionID ()
{
    return EvalSectionID::targetResultID(utn_, *this);
}

/**
*/
std::string Single::sumSectionName() const
{
    if (calculator_.settings().report_split_results_by_mops_)
    {
        string tmp = target()->mopsVersionStr();

        if (!tmp.size())
            tmp = "Unknown";

        tmp = "MOPS " + tmp;

        return tmp + " " + EvalSectionID::SectionSum;
    }
    else if (calculator_.settings().report_split_results_by_aconly_ms_)
    {
        string tmp = "Primary";

        if (target()->isModeS())
            tmp = "Mode S";
        else if (target()->isModeACOnly())
            tmp = "Mode A/C";
        else
            traced_assert(target()->isPrimaryOnly());

        return tmp + " " + EvalSectionID::SectionSum;
    }

    //default sum section name
    return Base::sumSectionName();
}

/**
*/
std::string Single::getRequirementSectionID () const // TODO hack
{
    return EvalSectionID::requirementResultSumID(*this);
}

/**
*/
std::string Single::getRequirementAnnotationID_impl() const
{
    return (requirement_->name() + ":UTN" + std::to_string(utn_));
}

/**
*/
bool Single::hasStoredDetails() const
{
    return details_.has_value();
}

/**
*/
size_t Single::numStoredDetails() const
{
    if (!hasStoredDetails())
        return 0;

    return details_.value().size();
}

/**
*/
void Single::purgeStoredDetails()
{
    clearDetails();
}

/**
*/
Single::TemporaryDetails Single::temporaryDetails() const
{
    return TemporaryDetails(this);
}

/**
 * Reads the details of this target back from the Report Table of its requirement and sector
 * layer. The rows are the output of addReportTableRows(), the family fills invert
 * fillReportTableRow(). Used for the sector overview rebuild after a usage change, see
 * readme_dynamic_dbcontent.md Section 4.5.
 */
Single::EvaluationDetails Single::loadDetailsFromReportTable() const
{
    traced_assert(requirement_);

    EvaluationDetails details;

    auto& eval_man     = calculator_.manager();
    auto& task_manager = eval_man.taskProvider();

    const std::string& result_name = calculator_.resultName();

    if (result_name.empty() || !task_manager.hasResult(result_name))
    {
        logwrn << "no report '" << result_name << "', details of utn " << utn_ << " not loaded";
        return details;
    }

    auto result = task_manager.result(result_name);
    if (!result)
        return details;

    std::string key = report_table_key_;

    if (key.empty() || !result->hasReportTable(key))
        key = ReportTableDefinition::identifierFrom(sector_layer_.name() + "_"
                                                    + requirement_->groupName() + "_"
                                                    + requirement_->name());

    if (!result->hasReportTable(key))
    {
        logwrn << "no report table '" << key << "', details of utn " << utn_ << " not loaded";
        return details;
    }

    const auto& table = result->reportTable(key);

    const std::string filter = "\"" + ReportTableDefinition::UTNColumnName + "\" = " + std::to_string(utn_)
                             + " ORDER BY \"" + ReportTableDefinition::TimestampColumnName + "\"";

    auto res = eval_man.dbInterface().select(table.tableName(result->id()), table.propertyList(), filter);

    if (!res.ok() || !res.result())
    {
        logerr << "could not read table '" << table.tableName(result->id()) << "'";
        return details;
    }

    return detailsFromReportTableRows(table, *res.result());
}

/**
 * Builds the details of one target from the rows of its Report Table. A family with nested
 * details groups the rows by its period column.
 */
Single::EvaluationDetails Single::detailsFromReportTableRows(const ReportTableDefinition& definition,
                                                             const Buffer& buffer) const
{
    EvaluationDetails details;

    const std::string period_column = reportTablePeriodColumn();
    const bool        nested        = !period_column.empty();

    const bool has_periods = nested &&
                             buffer.has<boost::posix_time::ptime>(period_column);

    boost::posix_time::ptime current_period;
    bool                     period_open = false;

    boost::optional<EvaluationDetail> prev_detail;

    for (unsigned int row = 0; row < buffer.size(); ++row)
    {
        auto timestamp = ReportTableContent::rowTimestamp(buffer, row);
        if (!timestamp.has_value())
            continue;

        auto positions = ReportTableContent::rowPositions(definition, buffer, row);
        if (!positions.valid())
            continue;

        std::vector<EvaluationDetail::Position> row_positions;
        row_positions.emplace_back(positions.event->first, positions.event->second, false, false, 0.0f);

        if (positions.reference.has_value())
            row_positions.emplace_back(positions.reference->first, positions.reference->second, false, false, 0.0f);

        EvaluationDetail detail(timestamp.value(), row_positions);

        fillDetailFromReportTableRow(detail, buffer, row, prev_detail.get_ptr());

        if (buffer.has<unsigned int>(ReportTableDefinition::DetailCodeColumnName) &&
            !buffer.get<unsigned int>(ReportTableDefinition::DetailCodeColumnName).isNull(row))
            detail.addCode(buffer.get<unsigned int>(ReportTableDefinition::DetailCodeColumnName).get(row));

        if (!nested)
        {
            details.push_back(detail);
            prev_detail = detail;
            continue;
        }

        //start a new period when the period column changes, a row without one stays in the
        //open period
        boost::posix_time::ptime period_begin = period_open ? current_period : timestamp.value();

        if (has_periods && !buffer.get<boost::posix_time::ptime>(period_column).isNull(row))
            period_begin = buffer.get<boost::posix_time::ptime>(period_column).get(row);

        if (!period_open || period_begin != current_period)
        {
            EvaluationDetail period(period_begin, row_positions);

            fillPeriodDetailFromReportTableRow(period, buffer, row);

            details.push_back(period);

            current_period = period_begin;
            period_open    = true;
        }

        details.back().addDetail(detail);

        prev_detail = detail;
    }

    logdbg << "utn " << utn_ << " details " << details.size() << " rows " << buffer.size();

    return details;
}

/**
*/
const EvaluationDetail& Single::getDetail(const EvaluationDetails& details,
                                          const DetailIndex& index) const
{
    const auto& d = details.at(index[ 0 ]);

    if (index[ 1 ] < 0)
        return d;

    return d.details().at(index[ 1 ]);
}

/**
*/
const Single::EvaluationDetails& Single::getDetails() const
{
    traced_assert(hasStoredDetails());

    return details_.value();
}

/**
*/
bool Single::detailIndexValid(const DetailIndex& index) const
{
    if (index[ 0 ] < 0 || (details_.has_value() && index[ 0 ] >= (int)details_.value().size()))
        return false;
    if (index[ 1 ] >= 0 && (details_.has_value() && index[ 1 ] >= (int)details_.value()[ index[ 0 ] ].numDetails()))
        return false;

    return true;
}

/**
*/
void Single::clearDetails()
{
    details_.reset();
}

/**
*/
void Single::addToReport(std::shared_ptr<ResultReport::Report> report)
{
    logdbg << "start" <<  requirement_->name();

    // add target to requirements->group->req
    addTargetToOverviewTable(report);

    // add requirement results to targets->utn->requirements->group->req
    // only with a result, a target without data in the requirement's sector gets no section
    if (result().has_value())
        addTargetDetailsToReport(report);

    // @TODO add requirement description, methods
}

/**
*/
void Single::addTargetToOverviewTable(shared_ptr<ResultReport::Report> report)
{
    auto& tgt_overview_section = getRequirementSection(report);

    addTargetToOverviewTable(tgt_overview_section, Joined::SectorTargetsTableName);

    if (calculator_.settings().report_split_results_by_mops_ || 
        calculator_.settings().report_split_results_by_aconly_ms_) // add to general sum table
    {
        auto& sum_section = report->getSection(getRequirementSumSectionID());

        addTargetToOverviewTable(sum_section, Joined::SectorTargetsTableName);
    }
}

/**
*/
void Single::addTargetToOverviewTable(ResultReport::Section& section, 
                                      const std::string& table_name)
{
    if (!section.hasTable(table_name))
    {
        unsigned int sort_column;
        auto headers = targetTableHeaders(&sort_column);

        auto sort_order = targetTableSortOrder();

        auto& table = section.addTable(table_name, headers.size(), headers, true, sort_column, sort_order);

        Joined::setJoinedContentProperties(table, Evaluation::RequirementResultID(sector_layer_.name(),
                                                                                  requirement_->groupName(),
                                                                                  requirement_->name()));
    }

    auto& target_table = section.getTable(table_name);

    auto values = targetTableValues();
    traced_assert(values.size() == target_table.numColumns());

    std::string link = getTargetRequirementSectionID();
    std::string fig  = show_overview_always_ ? TargetOverviewID : (hasIssues() ? TargetOverviewID : "");

    bool is_active = use() && resultUsable();
    
    if (result().has_value())
        target_table.addRow(values, ResultReport::SectionContentViewable(), link, fig, QVariant(), is_active ? 0u : ResultReport::CellStyleInactive);
}

/**
*/
void Single::addTargetDetailsToReport(std::shared_ptr<ResultReport::Report> report)
{
    auto& utn_section     = report->getSection(getTargetSectionID());
    auto& utn_req_section = report->getSection(getTargetRequirementSectionID());

    utn_section.perTargetSection(true); // mark utn section per target

    //generate details overview table
    if (!utn_req_section.hasTable(TRDetailsOverviewTableName))
        utn_req_section.addTable(TRDetailsOverviewTableName, 3, {"Name", "Comment", "Value"}, false);

    auto& utn_req_table = utn_req_section.getTable(TRDetailsOverviewTableName);

    //add common infos
    auto common_infos = targetInfosCommon();

    for (const auto& info : common_infos)
        utn_req_table.addRow({ info.info_name, info.info_comment, info.info_value });

    //add custom infos
    auto infos = targetInfos();

    for (const auto& info : infos)
        utn_req_table.addRow({ info.info_name, info.info_comment, info.info_value });

    //add condition result
    bool failed;
    auto infos_condition = targetConditionInfos(failed);

    for (const auto& info : infos_condition)
        utn_req_table.addRow({ info.info_name, info.info_comment, info.info_value });

    if (failed)
    {
        // mark utn section as with issue
        utn_section.perTargetWithIssues(true); 
        utn_req_section.perTargetWithIssues(true);
    }

    //generate overview figure?
    if (show_overview_always_ || hasIssues())
    {
        auto& fig = utn_req_section.addFigure(TargetOverviewID, ResultReport::SectionContentViewable().setCaption("Target Errors Overview"));

        //setup on-demand and add result info
        fig.setOnDemand();

        Single::setSingleContentProperties(fig, Evaluation::RequirementResultID(sector_layer_.name(),
                                                                                requirement_->groupName(),
                                                                                requirement_->name()), utn_,
                                            report_table_key_);
    }
    else
    {
        utn_req_section.addText("target_errors_overview_no_figure");
        utn_req_section.getText("target_errors_overview_no_figure").
            addText("No target errors found, therefore no figure was generated.");
    }

    //generate details table
    generateDetailsTable(utn_req_section);
}

/**
*/
void Single::generateDetailsTable(ResultReport::Section& utn_req_section)
{
    //init table if needed
    if (!utn_req_section.hasTable(TRDetailsTableName))
    {
        //the columns of the report table carry the details, plus the comment built from them
        auto headers = ReportTableContent::detailsTableHeaders(reportTableDefinition());

        auto& table = utn_req_section.addTable(TRDetailsTableName, headers.size(), headers);

        //setup on-demand and add result info
        table.setOnDemand();

        Single::setSingleContentProperties(table, Evaluation::RequirementResultID(sector_layer_.name(),
                                                                                  requirement_->groupName(),
                                                                                  requirement_->name()), utn_,
                                            report_table_key_);
    }
}

/**
*/
std::vector<std::string> Single::targetTableHeadersCommon() const
{
    return { "UTN", "Begin", "End", "ACIDs", "ACADs", "M3/A" }; // , "MC Min", "MC Max"
}

/**
*/
std::vector<std::string> Single::targetTableHeadersOptional() const
{
    return {};
}

/**
*/
std::vector<std::string> Single::targetTableHeaders(unsigned int* sort_column) const
{
    auto headers          = targetTableHeadersCommon();
    auto headers_custom   = targetTableHeadersCustom();
    auto headers_optional = targetTableHeadersOptional();

    size_t result_value_idx = headers.size() + headers_custom.size();

    //add custom headers
    headers.insert(headers.end(), headers_custom.begin(), headers_custom.end());

    //add result value name
    headers.push_back(requirement_->getConditionResultNameShort(false));

    //add optional headers
    headers.insert(headers.end(), headers_optional.begin(), headers_optional.end());

    //set sort column
    if (sort_column)
    {
        std::string sort_column_custom_name = targetTableCustomSortColumn();

        if (sort_column_custom_name.size())
        {
            int index = -1;
            for (size_t i = 0; i < headers.size(); ++i)
            {
                if (headers[i] == sort_column_custom_name)
                {
                    index = static_cast<int>(i);
                    break;
                }
            }
            // index is -1 if not found, otherwise contains the index
            if (index >= 0)
                *sort_column = (unsigned int)index;
            else
            {
                logerr << "undefined header '" << sort_column_custom_name;
                *sort_column = result_value_idx;
            }
        }
    }

    return headers;
}

/**
*/
Qt::SortOrder Single::targetTableSortOrder() const
{
    //per default infer sort order from requirement
    return requirement_->resultSortOrder();
}

/**
*/
nlohmann::json::array_t Single::targetTableValuesCommon() const
{
    return { utn_, 
             target_->timeBeginStr(), 
             target_->timeEndStr(),
             target_->acidsStr(), 
             target_->acadsStr(),
             target_->modeACodesStr() };
            //  target_->modeCMinStr(), 
            //  target_->modeCMaxStr() 
}

/**
*/
nlohmann::json::array_t Single::targetTableValuesOptional() const
{
    return {};
}

/**
*/
nlohmann::json::array_t Single::targetTableValues() const
{
    auto values          = targetTableValuesCommon();
    auto values_custom   = targetTableValuesCustom();
    auto values_optional = targetTableValuesOptional();

    //add custom values
    values.insert(values.end(), values_custom.begin(), values_custom.end());

    //add result value
    values.push_back(resultValue());

    //add optional values
    values.insert(values.end(), values_optional.begin(), values_optional.end());

    return values;
}

/**
*/
std::vector<Single::TargetInfo> Single::targetInfosCommon() const
{
    return { { "UTN"         , "Unique Target Number"            , utn_                     },
             { "Begin"       , "Begin time of target"            , target_->timeBeginStr()  },
             { "End"         , "End time of target"              , target_->timeEndStr()    },
             { "ACIDs"       , "Mode S aicraft identification(s)", target_->acidsStr()      },
             { "ACADs"       , "Mode S aircraft address(es)"     , target_->acadsStr()      },
             { "Mode 3/A"    , "Mode 3/A code(s)"                , target_->modeACodesStr() },
             { "Mode C Min"  , "Minimum Mode C code [ft]"        , target_->modeCMinStr()   },
             { "Mode C Max"  , "Maximum Mode C code [ft]"        , target_->modeCMaxStr()   },
             { "Use"         , "To be used in results"           , use_                     }};
}

/**
*/
std::vector<Single::TargetInfo> Single::targetConditionInfos(bool& failed) const
{
    std::vector<TargetInfo> infos;

    auto result_val = resultValue();

    infos.push_back({ requirement_->getConditionResultNameShort(true), 
                       requirement_->getConditionResultName(), 
                       result_val });

    infos.push_back({"Condition", "", requirement_->getConditionStr() });

    string result {"Unknown"};

    if (!result_val.is_null())
        result = conditionResultString();

    infos.push_back({"Condition Fulfilled", "", result});

    if (requirement_->mustHoldForAnyTarget().has_value())
        infos.emplace_back("Must hold for any target ", "", requirement_->mustHoldForAnyTarget().value());

    failed = (result == "Failed");

    return infos;
}

/**
*/
bool Single::hasReference (const ResultReport::SectionContentTable& table, 
                           const QVariant& annotation) const
{
    if (table.name() == Joined::SectorTargetsTableName && annotation.toUInt() == utn_)
        return true;
    else
        return false;
}

/**
*/
std::string Single::reference(const ResultReport::SectionContentTable& table, 
                              const QVariant& annotation) const
{
    traced_assert(hasReference(table, annotation));
    return EvalSectionID::createForTargetResult(utn_, *this);
}

/**
*/
std::vector<double> Single::getValues(const ValueSource<double>& source) const
{
    return EvaluationResultTemplates(this).getValues<double>(source);
}

/**
*/
std::vector<double> Single::getValues(int value_id) const
{
    return getValues(ValueSource<double>(value_id));
}

/**
*/
bool Single::hasViewableData (const ResultReport::SectionContentTable& table, 
                              const QVariant& annotation) const
{
    //check validity of annotation index
    if (table.name() == Joined::SectorTargetsTableName && annotation.toUInt() == utn_)
        return true;
    else if (table.name() == TRDetailsTableName && annotation.isValid() && detailIndex(annotation).has_value())
        return true;
    
    return false;
}

/**
*/
bool Single::viewableDataReady() const
{
    //viewable data for single results is always computed on the fly, so return false in any case
    return false;
}

/**
 * Creates viewable data for this target for the given section.
 * BEWARE: !will always recompute the details!
*/
std::shared_ptr<nlohmann::json::object_t> Single::viewableData(const ResultReport::SectionContentTable& table, 
                                                               const QVariant& annotation) const
{
    traced_assert(hasViewableData(table, annotation));

    auto temp_details = temporaryDetails();

    if (table.name() == Joined::SectorTargetsTableName)
    {
        //return target overview viewable
        return createViewable(AnnotationOptions().overview());
    }
    else if (table.name() == TRDetailsTableName && annotation.isValid())
    {
        //obtain detail key from annotation
        auto detail_key = detailIndex(annotation);
        traced_assert(detail_key.has_value());

        //return target detail viewable
        return createViewable(AnnotationOptions().highlight(detail_key.value()));
    }

    return nullptr;
}

/**
 * Creates viewable overview data for this target.
 * BEWARE: !will always recompute the details!
*/
std::shared_ptr<nlohmann::json::object_t> Single::viewableOverviewData() const
{
    auto temp_details = temporaryDetails();

    //create overview viewable
    auto viewable = createViewable(AnnotationOptions().overview());

    return std::shared_ptr<nlohmann::json::object_t>(viewable.release());
}

/**
 * Retrieves (and possibly creates) a json point coordinate array for the given annotation type.
*/
nlohmann::json& Single::annotationPointCoords(nlohmann::json& annotations_json, AnnotationArrayType type, bool overview) const
{
    return EvaluationAnnotations::pointCoordinates(annotations_json, type, overview);
}

/**
 * Retrieves (and possibly creates) a json line coordinate array for the given annotation type.
*/
nlohmann::json& Single::annotationLineCoords(nlohmann::json& annotations_json, AnnotationArrayType type, bool overview) const
{
    return EvaluationAnnotations::lineCoordinates(annotations_json, type, overview);
}

/**
 * Retrieves (and possibly creates) a json annotation for the given annotation type.
*/
nlohmann::json& Single::getOrCreateAnnotation(nlohmann::json& annotations_json, 
                                              AnnotationArrayType type, 
                                              bool overview) const
{
    return EvaluationAnnotations::getOrCreate(annotations_json, type, overview);
}

/**
 * Adds a new position to the position annotation.
*/
void Single::addAnnotationPos(nlohmann::json& annotations_json, 
                              const EvaluationDetail::Position& pos,
                              AnnotationArrayType type) const
{
    auto& coords = annotationPointCoords(annotations_json, type);
    coords.push_back(pos.asVector());
}

/**
 * Adds a new line to the line annotation.
*/
void Single::addAnnotationLine(nlohmann::json& annotations_json,
                               const EvaluationDetail::Position& pos0,
                               const EvaluationDetail::Position& pos1,
                               AnnotationArrayType type) const
{
    auto& coords = annotationLineCoords(annotations_json, type);
    coords.push_back(pos0.asVector());
    coords.push_back(pos1.asVector());
}

/**
*/
void Single::addAnnotationDistance(nlohmann::json& annotations_json,
                                   const EvaluationDetail& detail,
                                   AnnotationArrayType type,
                                   bool add_line,
                                   bool add_ref) const
{
    traced_assert(detail.numPositions() >= 1);

    addAnnotationPos(annotations_json, detail.position(0), type);

    if (add_ref  && detail.numPositions() >= 2) addAnnotationPos(annotations_json, detail.lastPos(), type);
    if (add_line && detail.numPositions() >= 2) addAnnotationLine(annotations_json, detail.position(0), detail.lastPos(), type);
}

/**
 * Returns a detail key given an annotation id.
 * Default behavior will return a first level detail index.
*/
boost::optional<Base::DetailIndex> Single::detailIndex(const QVariant& annotation) const
{
    if (!annotation.isValid())
        return {};

    QPoint index = annotation.toPoint();
    if (index.isNull())
        return {};

    DetailIndex dindex = { index.x(), index.y() };
    if (!detailIndexValid(dindex))
        return {};

    return dindex;
}

/**
 * Definition of the report table of the requirement and sector layer of this result. One table
 * per requirement and sector layer, so the rows are one to one on the record number.
 */
ReportTableDefinition Single::reportTableDefinition() const
{
    const auto kind = reportTableKeyKind();

    const std::string host = kind == ReportTableKeyKind::ReferenceGap ? calculator_.dbContentNameRef()
                                                                      : calculator_.dbContentNameTst();

    std::string key = ReportTableDefinition::identifierFrom(sector_layer_.name() + "_"
                                                            + requirement_->groupName() + "_"
                                                            + requirement_->name());
    //the group keeps the tables apart if a requirement name appears in two groups of the layer
    std::string display_name = sector_layer_.name() + " - " + requirement_->groupName() + "/"
                               + requirement_->shortname();

    auto def = ReportTableDefinition::record(key, display_name, { host });

    if (kind == ReportTableKeyKind::TestReport)
    {
        def.addColumn("dt_prev_s", PropertyDataType::DOUBLE, "Time Since Previous",
                      "Time since the previous test report of the target", "Time", "Second");
        def.addColumn("tst_lat", PropertyDataType::DOUBLE, "Latitude",
                      "Latitude of the test report", "Angle", "Degree");
        def.addColumn("tst_lon", PropertyDataType::DOUBLE, "Longitude",
                      "Longitude of the test report", "Angle", "Degree");
        def.addColumn("ref_lat", PropertyDataType::DOUBLE, "Reference Latitude",
                      "Latitude of the reference at the time of the test report", "Angle", "Degree");
        def.addColumn("ref_lon", PropertyDataType::DOUBLE, "Reference Longitude",
                      "Longitude of the reference at the time of the test report", "Angle", "Degree");
        def.addColumn("ref_rec_num_1", PropertyDataType::ULONGINT, "Reference Record Number 1",
                      "Record number of the reference update before the test report");
        def.addColumn("ref_rec_num_2", PropertyDataType::ULONGINT, "Reference Record Number 2",
                      "Record number of the reference update after the test report");
    }
    else
    {
        def.addColumn("gap_begin", PropertyDataType::TIMESTAMP, "Begin",
                      "Begin of the gap, the last test report before it");
        def.addColumn("gap_end", PropertyDataType::TIMESTAMP, "End",
                      "End of the gap, the first test report after it");
        def.addColumn("duration_s", PropertyDataType::DOUBLE, "Duration",
                      "Duration of the gap", "Time", "Second");
        def.addColumn("ref_lat", PropertyDataType::DOUBLE, "Reference Latitude",
                      "Latitude of the first reference sample inside the gap", "Angle", "Degree");
        def.addColumn("ref_lon", PropertyDataType::DOUBLE, "Reference Longitude",
                      "Longitude of the first reference sample inside the gap", "Angle", "Degree");
        def.addColumn("ref_lat_end", PropertyDataType::DOUBLE, "Reference Latitude End",
                      "Latitude of the last reference sample inside the gap", "Angle", "Degree");
        def.addColumn("ref_lon_end", PropertyDataType::DOUBLE, "Reference Longitude End",
                      "Longitude of the last reference sample inside the gap", "Angle", "Degree");
        def.addColumn("ref_rec_num_last", PropertyDataType::ULONGINT, "Last Reference Record Number",
                      "Record number of the last reference sample inside the gap");
        def.addColumn("tst_rec_num_before", PropertyDataType::ULONGINT, "Test Record Number Before",
                      "Record number of the test report at the begin of the gap");
        def.addColumn("tst_rec_num_after", PropertyDataType::ULONGINT, "Test Record Number After",
                      "Record number of the test report at the end of the gap");
    }

    def.addColumn(ReportTableDefinition::DetailCodeColumnName, PropertyDataType::UINT, "Detail Code",
                  "Reason bits of the comment, texts in the table definition");
    DetailCode::addCommonTexts(def);

    addReportTableColumns(def);

    //the stored rows are judged by the same rule as the details, also in a reopened report
    def.check_passed_ok = requirement_->checkPassedOk();

    return def;
}

/**
 * Writes one row per detail (per child detail for nested details) into the report table.
 * Test report rows are keyed by the record number of the test report at the detail timestamp,
 * gap rows by the first reference sample inside the gap.
 */
void Single::addReportTableRows(ReportTableRows& rows) const
{
    //remembered for the on-demand content, which finds its table by this key
    report_table_key_ = rows.table().key;

    if (!target_ || !details_.has_value())
        return;

    const auto kind = reportTableKeyKind();

    const auto& tst_chain   = target_->tstChain();
    const auto& tst_indexes = tst_chain.timestampIndexes();
    const auto& ref_chain   = target_->refChain();
    const auto& ref_indexes = ref_chain.timestampIndexes();

    typedef dbContent::TargetReport::DataID DataID;

    std::map<boost::posix_time::ptime, unsigned int> seen; // details sharing a timestamp take the reports in order
    const EvaluationDetail* prev_detail = nullptr;

    auto secondsBetween = [] (const boost::posix_time::ptime& t0, const boost::posix_time::ptime& t1)
    {
        return (t1 - t0).total_microseconds() / 1e6;
    };

    auto testRecordNumberAt = [ & ] (const boost::posix_time::ptime& ts) -> boost::optional<std::uint64_t>
    {
        auto it = tst_indexes.find(ts);
        if (it == tst_indexes.end())
            return boost::none;
        return tst_chain.recordNumber(DataID(*it));
    };

    auto writeRow = [ & ] (const EvaluationDetail& detail, const EvaluationDetail* parent_detail)
    {
        if (!reportTableRowWanted(detail, parent_detail))
            return;

        if (kind == ReportTableKeyKind::TestReport)
        {
            auto range = tst_indexes.equal_range(detail.timestamp());
            if (range.first == range.second)
                return; // no test report at the detail time

            unsigned int n  = seen[ detail.timestamp() ]++;
            auto         it = range.first;
            for (unsigned int i = 0; i < n && std::next(it) != range.second; ++i)
                ++it;

            DataID id(*it);

            rows.setRecordNumber(tst_chain.recordNumber(id));
            rows.setUTN(utn_);
            rows.setTimestamp(detail.timestamp());

            if (it != tst_indexes.begin())
                rows.set<double>("dt_prev_s", secondsBetween(std::prev(it)->first, it->first));

            if (detail.numPositions() >= 1)
            {
                rows.set<double>("tst_lat", detail.position(0).latitude_);
                rows.set<double>("tst_lon", detail.position(0).longitude_);
            }
            if (detail.numPositions() >= 2)
            {
                rows.set<double>("ref_lat", detail.lastPos().latitude_);
                rows.set<double>("ref_lon", detail.lastPos().longitude_);
            }

            auto ref_rec_nums = target_->mappedRefRecordNumbers(id);
            if (ref_rec_nums.first)
                rows.set<std::uint64_t>("ref_rec_num_1", *ref_rec_nums.first);
            if (ref_rec_nums.second)
                rows.set<std::uint64_t>("ref_rec_num_2", *ref_rec_nums.second);
        }
        else
        {
            auto bounds = reportTableGapBounds(detail);
            if (!bounds.has_value())
                return;

            const auto& begin = bounds->first;
            const auto& end   = bounds->second;

            //the first free reference sample inside the gap is the key, gaps of one target can
            //overlap, and the record number is the primary key of the table
            auto lb = ref_indexes.lower_bound(begin);

            while (lb != ref_indexes.end() && lb->first < end &&
                   rows.hasRecordNumber(ref_chain.recordNumber(DataID(*lb))))
                ++lb;

            if (lb == ref_indexes.end() || lb->first >= end)
                return; // no free reference sample inside the gap

            DataID first(*lb);

            rows.setRecordNumber(ref_chain.recordNumber(first));
            rows.setUTN(utn_);
            rows.setTimestamp(lb->first);

            rows.set<boost::posix_time::ptime>("gap_begin", begin);
            rows.set<boost::posix_time::ptime>("gap_end", end);
            rows.set<double>("duration_s", secondsBetween(begin, end));

            auto pos = ref_chain.posOpt(first);
            if (pos.has_value())
            {
                rows.set<double>("ref_lat", pos->latitude_);
                rows.set<double>("ref_lon", pos->longitude_);
            }

            auto ub = ref_indexes.upper_bound(end);
            if (ub != ref_indexes.begin())
            {
                --ub;
                if (ub->first > begin)
                {
                    DataID last(*ub);

                    rows.set<std::uint64_t>("ref_rec_num_last", ref_chain.recordNumber(last));

                    auto pos_last = ref_chain.posOpt(last);
                    if (pos_last.has_value())
                    {
                        rows.set<double>("ref_lat_end", pos_last->latitude_);
                        rows.set<double>("ref_lon_end", pos_last->longitude_);
                    }
                }
            }

            auto before = testRecordNumberAt(begin);
            if (before)
                rows.set<std::uint64_t>("tst_rec_num_before", *before);

            auto after = testRecordNumberAt(end);
            if (after)
                rows.set<std::uint64_t>("tst_rec_num_after", *after);
        }

        if (detail.code())
            rows.set<unsigned int>(ReportTableDefinition::DetailCodeColumnName, detail.code());

        fillReportTableRow(rows, detail, parent_detail, prev_detail);

        rows.nextRow();

        prev_detail = &detail;
    };

    const auto& details = details_.value();

    if (detailNestingMode() == DetailNestingMode::Vector)
    {
        for (const auto& detail : details)
            writeRow(detail, nullptr);
    }
    else
    {
        for (const auto& parent : details)
        {
            if (!parent.hasDetails())
                continue;

            for (const auto& child : parent.details())
                writeRow(child, &parent);
        }
    }
}

/**
 * Iterates over all details for which skip_func does not return true, and applies the given functor func.
 * Default behavior will iterate over all first level details.
*/
void Single::iterateDetails(const DetailFunc& func,
                            const DetailSkipFunc& skip_func) const
{
    traced_assert(details_.has_value());

    iterateDetails(details_.value(), func, skip_func);
}

/**
*/
void Single::iterateDetails(const EvaluationDetails& details,
                            const DetailFunc& func,
                            const DetailSkipFunc& skip_func) const
{
    traced_assert(func);

    auto nesting_mode = detailNestingMode();

    const auto& details0 = details;

    int evt_pos_idx     = eventPositionIndex();
    int evt_ref_pos_idx = eventRefPositionIndex();

    if (nesting_mode == DetailNestingMode::Vector)
    {
        for (size_t i = 0; i < details0.size(); ++i)
            if (!skip_func || !skip_func(details0[ i ]))
                func(details0[ i ], nullptr, (int)i, -1, evt_pos_idx, evt_ref_pos_idx);
    }
    else if (nesting_mode == DetailNestingMode::Nested)
    {
        for (size_t i = 0; i < details0.size(); ++i)
        {
            if (!details0[ i ].hasDetails())
                continue;

            const auto& details1 = details0[ i ].details();

            for (size_t j = 0; j < details1.size(); ++j)
                if (!skip_func || !skip_func(details1[ j ]))
                    func(details1[ j ], &details0[ i ], (int)i, (int)j, evt_pos_idx, evt_ref_pos_idx);
        }
    }
    else if (nesting_mode == DetailNestingMode::SingleNested)
    {
        // details read back from a report table are empty for a target without rows (only the
        // child details have rows), as the single detail without children there is nothing to iterate
        traced_assert(details0.size() <= 1);

        if (!details0.empty() && details0[ 0 ].hasDetails())
        {
            const auto& details1 = details0[ 0 ].details();

            for (size_t i = 0; i < details1.size(); ++i)
                if (!skip_func || !skip_func(details1[ i ]))
                    func(details1[ i ], &details0[ 0 ], 0, (int)i, evt_pos_idx, evt_ref_pos_idx);
        }
    }
}

/**
*/
std::unique_ptr<nlohmann::json::object_t> Single::createBaseViewable() const
{
    return calculator_.getViewableForEvaluation(utn_, req_grp_id_, result_id_);
}

/**
*/
Base::ViewableInfo Single::createViewableInfo(const AnnotationOptions& options) const
{
    traced_assert(options.valid());
    traced_assert(details_.has_value());

    Base::ViewableInfo info;
    info.viewable_type = options.viewable_type;

    const double BoundsEps = 1e-12;

    if (options.viewable_type == ViewableType::Overview)
    {
        //overview => iterate over failed details and compute bounds
        auto skip_func = [ this ] (const EvaluationDetail& detail)
        {
            return this->detailIsOk(detail);
        };

        QRectF bounds;

        auto func = [ & ] (const EvaluationDetail& detail, 
                           const EvaluationDetail* parent_detail, 
                           int didx0, 
                           int didx1,
                           int evt_pos_idx, 
                           int evt_ref_pos_idx)
        {
            traced_assert(detail.numPositions() >= 1);

            bounds |= detail.bounds(BoundsEps);
        };

        iterateDetails(func, skip_func);

        info.bounds = bounds;
    }
    else if (options.viewable_type == ViewableType::Highlight)
    {
        //highlight single detail
        const auto& d = getDetail(details_.value(), options.detail_index.value());

        traced_assert(d.numPositions() >= 1);

        info.bounds    = d.bounds(BoundsEps);
        info.timestamp = d.timestamp();
    }
    else
    {
        bool valid_viewable_type = false;
        traced_assert(valid_viewable_type);
    }

    return info;
}

/**
*/
void Single::createSumOverviewAnnotations(nlohmann::json& annotations_json,
                                          bool add_ok_details_to_overview) const
{
    traced_assert(details_.has_value());
    createTargetAnnotations(details_.value(), annotations_json, TargetAnnotationType::SumOverview, {}, add_ok_details_to_overview);
}

/**
*/
void Single::createTargetAnnotations(const EvaluationDetails& details,
                                     nlohmann::json& annotations_json,
                                     TargetAnnotationType type,
                                     const boost::optional<DetailIndex>& detail_index,
                                     bool add_ok_details_to_overview) const
{
    if (type == TargetAnnotationType::SumOverview)
    {
        //add sum overview annotations
        auto skip_func = [ & ] (const EvaluationDetail& detail)
        {
            //skip none?
            if (add_ok_details_to_overview)
                return false;

            //skip ok details
            return detailIsOk(detail);
        };

        auto func = [ & ] (const EvaluationDetail& detail, 
                           const EvaluationDetail* parent_detail, 
                           int didx0, 
                           int didx1,
                           int evt_pos_idx, 
                           int evt_ref_pos_idx)
        {
            addAnnotationForDetail(annotations_json, detail, TargetAnnotationType::SumOverview, detailIsOk(detail));
        };

        iterateDetails(details, func, skip_func);

        return;
    }
    else if (type == TargetAnnotationType::TargetOverview)
    {
        //add target overview annotations
        auto func = [ & ] (const EvaluationDetail& detail, 
                           const EvaluationDetail* parent_detail, 
                           int didx0, 
                           int didx1,
                           int evt_pos_idx, 
                           int evt_ref_pos_idx)
        {
            addAnnotationForDetail(annotations_json, detail, TargetAnnotationType::TargetOverview, detailIsOk(detail));
        };

        iterateDetails(details, func);
    }
    else if (type == TargetAnnotationType::Highlight)
    {
        traced_assert(detail_index.has_value());

        //add target overview annotations?
        if (addOverviewAnnotationsToDetail())
        {
            auto func = [ & ] (const EvaluationDetail& detail, 
                               const EvaluationDetail* parent_detail, 
                               int didx0, 
                               int didx1,
                               int evt_pos_idx, 
                               int evt_ref_pos_idx)
            {
                addAnnotationForDetail(annotations_json, detail, TargetAnnotationType::TargetOverview, detailIsOk(detail));
            };

            iterateDetails(details, func);
        }

        //add detail annotation
        const auto& d = getDetail(details, detail_index.value());
        addAnnotationForDetail(annotations_json, d, TargetAnnotationType::Highlight, detailIsOk(d));
    }
}

/**
*/
void Single::createAnnotations(nlohmann::json& annotations_json, 
                               const AnnotationOptions& options) const
{
    traced_assert(options.valid());
    traced_assert(details_.has_value());

    if (options.viewable_type == ViewableType::Overview)
    {
        //create target overview annotations
        createTargetAnnotations(details_.value(), annotations_json, TargetAnnotationType::TargetOverview);

        //add custom annotations to target overview
        addCustomAnnotations(annotations_json);
    }
    else if (options.viewable_type == ViewableType::Highlight)
    {
        createTargetAnnotations(details_.value(), annotations_json, TargetAnnotationType::Highlight, options.detail_index);
    }
}

/**
*/
void Single::setSingleContentProperties(ResultReport::SectionContent& content,
                                        const Evaluation::RequirementResultID& id,
                                        unsigned int utn,
                                        const std::string& report_table_key)
{
    Base::setContentProperties(content, id);

    content.setJSONProperty(ContentPropertyUTN, utn);

    if (!report_table_key.empty())
        content.setJSONProperty(ContentPropertyReportTable, report_table_key);
}

/**
*/
boost::optional<Single::ContentInfo> Single::singleContentProperties(const ResultReport::SectionContent& content)
{
    if (!content.hasJSONProperty(ContentPropertyUTN))
        return boost::optional<ContentInfo>();

    auto id = Base::contentProperties(content);
    if (!id.has_value())
        return boost::optional<ContentInfo>();

    ContentInfo info;
    info.id = id.value();

    try
    {
        info.utn = content.jsonProperty(ContentPropertyUTN);

        if (content.hasJSONProperty(ContentPropertyReportTable))
            info.report_table_key = content.jsonProperty(ContentPropertyReportTable);
    }
    catch(...)
    {
        return boost::optional<ContentInfo>();
    }

    return info;
}

}
