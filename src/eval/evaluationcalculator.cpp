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

#include "evaluationcalculator.h"
#include "evaluationmanager.h"
#include "evaluationtarget.h"

#include "evaluationstandard.h"
#include "requirement/group.h"
#include "requirement/base/base.h"
#include "requirement/base/baseconfig.h"
#include "results/base/base.h"
#include "results/base/single.h"
#include "results/base/joined.h"

#include "dbinterface.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentmanager.h"
#include "db_context_manager.h"

#include "sectorlayer.h"
//#include "sector.h"
#include "airspace.h"
//#include "dbcontent/variable/metavariable.h"
//#include "dbcontent/variable/variable.h"
//#include "buffer.h"
#include "filtermanager.h"
#include "sectorsfilter.h"
//#include "dbfilter.h"
//#include "viewabledataconfig.h"
#include "viewmanager.h"
#include "stringconv.h"
#include "timeconv.h"
#include "global.h"
#include "viewpoint.h"
#include "projectionmanager.h"
#include "projection.h"
//#include "files.h"

#include "appui.h"

#include "json.hpp"

#include <QCoreApplication>
#include <QThread>

#include <algorithm>
#include <cctype>
#include <memory>
//#include <fstream>
#include <cstdlib>
#include <system.h>

using namespace Utils;
using namespace std;
using namespace nlohmann;
using namespace boost::posix_time;

/**
 */
EvaluationCalculator::EvaluationCalculator(nlohmann::json& config,
                                           EvaluationManager& eval_man,
                                           DBContentManager& dbcontent_man,
                                           bool is_default_calculator)
:   Configurable          (config, &eval_man)
,   eval_man_             (eval_man)
,   data_                 (new EvaluationData(*this, eval_man_, dbcontent_man))
,   results_gen_          (new EvaluationResultsGenerator(*this))
,   tst_srcs_coverage_    (new dbContent::DataSourceCompoundCoverage)
,   is_default_calculator_(is_default_calculator)
{
    readSettings();
    createSubConfigurables();
}

/**
 */
static nlohmann::json& configCopy(const nlohmann::json& src)
{
    static nlohmann::json s_copy;
    s_copy = src;
    return s_copy;
}

EvaluationCalculator::EvaluationCalculator(EvaluationManager& eval_man,
                                           DBContentManager& dbcontent_man,
                                           const nlohmann::json& config,
                                           bool is_default_calculator)
:   Configurable          (configCopy(config), nullptr)
,   eval_man_             (eval_man)
,   data_                 (new EvaluationData(*this, eval_man_, dbcontent_man))
,   results_gen_          (new EvaluationResultsGenerator(*this))
,   tst_srcs_coverage_    (new dbContent::DataSourceCompoundCoverage)
,   is_default_calculator_(is_default_calculator)
{
    readSettings();
    createSubConfigurables();
}

/**
 */
EvaluationCalculator::~EvaluationCalculator() = default;

/**
 */
ResultT<EvaluationCalculator*> EvaluationCalculator::clone()
{
    //ensure nested sub_configs are fully populated before export
    writeBackConfigRecursive();

    //obtain current json config
    nlohmann::json config;
    generateJSON(config, Configurable::JSONExportType::General);

    //clone from config
    return EvaluationCalculator::clone(eval_man_, eval_man_.dbContentManager(), config);
}

/**
 */
ResultT<EvaluationCalculator*> EvaluationCalculator::clone(EvaluationManager& eval_man,
                                                           DBContentManager& dbcontent_man,
                                                           const nlohmann::json& config)
{
    if (!config.is_object())
        return Result::failed("Config not available");

    auto& dbc_man = dbcontent_man;

    EvaluationCalculator* c = nullptr;

    try
    {
        //create calculator based on given config
        c = new EvaluationCalculator(eval_man, dbc_man, config, false);
    }
    catch(const std::exception& ex)
    {
        return ResultT<EvaluationCalculator*>::failed("Could not create calculator from stored config: " + std::string(ex.what()));
    }
    catch(...)
    {
        return ResultT<EvaluationCalculator*>::failed("Could not create calculator from stored config: Unknown error");
    }

    traced_assert(c);

    if (c->canEvaluate().ok())
    {
        //update some stuff in case the cloned calculator can evaluate
        c->updateUsedSectorLayers();
    }

    auto res = ResultT<EvaluationCalculator*>::succeeded(c);
    traced_assert(res.hasResult() && res.result());

    return res;
}

/**
 */
void EvaluationCalculator::readSettings()
{
    typedef EvaluationSettings Settings;

    registerParameter("dbcontent_name_ref", &settings_.dbcontent_name_ref_, Settings().dbcontent_name_ref_);
    registerParameter("line_id_ref", &settings_.line_id_ref_, Settings().line_id_ref_);
    registerParameter("active_sources_ref", &settings_.active_sources_ref_, Settings().active_sources_ref_);

    registerParameter("dbcontent_name_tst", &settings_.dbcontent_name_tst_, Settings().dbcontent_name_tst_);
    registerParameter("line_id_tst", &settings_.line_id_tst_, Settings().line_id_tst_);
    registerParameter("active_sources_tst", &settings_.active_sources_tst_, Settings().active_sources_tst_);

    registerParameter("current_standard", &settings_.current_standard_, Settings().current_standard_);

    registerParameter("use_grp_in_sector", &settings_.use_grp_in_sector_, Settings().use_grp_in_sector_);
    registerParameter("use_requirement", &settings_.use_requirement_, Settings().use_requirement_);

    registerParameter("sector_delta_fraction", &settings_.sector_delta_fraction_, Settings().sector_delta_fraction_);
    registerParameter("sector_delta_min_m", &settings_.sector_delta_min_m_, Settings().sector_delta_min_m_);
    registerParameter("sector_delta_max_deg", &settings_.sector_delta_max_deg_, Settings().sector_delta_max_deg_);

    // registerParameter("max_ref_time_diff", &settings_.max_ref_time_diff_, Settings().max_ref_time_diff_);

    // // load filter
    // registerParameter("use_load_filter", &settings_.use_load_filter_, Settings().use_load_filter_);

    // registerParameter("use_ref_traj_accuracy_filter_", &settings_.use_ref_traj_accuracy_filter_, Settings().use_ref_traj_accuracy_filter_);
    // registerParameter("ref_traj_minimum_accuracy", &settings_.ref_traj_minimum_accuracy_, Settings().ref_traj_minimum_accuracy_);

    // registerParameter("use_adsb_filter", &settings_.use_adsb_filter_, Settings().use_adsb_filter_);
    // registerParameter("use_v0", &settings_.use_v0_, Settings().use_v0_);
    // registerParameter("use_v1", &settings_.use_v1_, Settings().use_v1_);
    // registerParameter("use_v2", &settings_.use_v2_, Settings().use_v2_);

    // // nucp
    // registerParameter("use_min_nucp", &settings_.use_min_nucp_, Settings().use_min_nucp_);
    // registerParameter("min_nucp", &settings_.min_nucp_, Settings().min_nucp_);

    // registerParameter("use_max_nucp", &settings_.use_max_nucp_, Settings().use_max_nucp_);
    // registerParameter("max_nucp", &settings_.max_nucp_, Settings().max_nucp_);

    // // nic
    // registerParameter("use_min_nic", &settings_.use_min_nic_, Settings().use_min_nic_);
    // registerParameter("min_nic", &settings_.min_nic_, Settings().min_nic_);

    // registerParameter("use_max_nic", &settings_.use_max_nic_, Settings().use_max_nic_);
    // registerParameter("max_nic", &settings_.max_nic_, Settings().max_nic_);

    // // nacp
    // registerParameter("use_min_nacp", &settings_.use_min_nacp_, Settings().use_min_nacp_);
    // registerParameter("min_nacp", &settings_.min_nacp_, Settings().min_nacp_);

    // registerParameter("use_max_nacp", &settings_.use_max_nacp_, Settings().use_max_nacp_);
    // registerParameter("max_nacp", &settings_.max_nacp_, Settings().max_nacp_);

    // // sil v1
    // registerParameter("use_min_sil_v1", &settings_.use_min_sil_v1_, Settings().use_min_sil_v1_);
    // registerParameter("min_sil_v1", &settings_.min_sil_v1_, Settings().min_sil_v1_);

    // registerParameter("use_max_sil_v1", &settings_.use_max_sil_v1_, Settings().use_max_sil_v1_);
    // registerParameter("max_sil_v1", &settings_.max_sil_v1_, Settings().max_sil_v1_);

    // // sil v2
    // registerParameter("use_min_sil_v2", &settings_.use_min_sil_v2_, Settings().use_min_sil_v2_);
    // registerParameter("min_sil_v2", &settings_.min_sil_v2_, Settings().min_sil_v2_);

    // registerParameter("use_max_sil_v2", &settings_.use_max_sil_v2_, Settings().use_max_sil_v2_);
    // registerParameter("max_sil_v2", &settings_.max_sil_v2_, Settings().max_sil_v2_);

    registerParameter("result_detail_zoom", &settings_.result_detail_zoom_, Settings().result_detail_zoom_);

    // min height filter
    registerParameter("min_height_filter_layer", &settings_.min_height_filter_layer_, Settings().min_height_filter_layer_);

    // report stuff
    registerParameter("report_skip_no_data_details", &settings_.report_skip_no_data_details_, Settings().report_skip_no_data_details_);
    registerParameter("report_split_results_by_mops", &settings_.report_split_results_by_mops_, Settings().report_split_results_by_mops_);
    registerParameter("report_split_results_by_aconly_ms", &settings_.report_split_results_by_aconly_ms_, Settings().report_split_results_by_aconly_ms_);

    // grid generation
    registerParameter("grid_num_cells_x", &settings_.grid_num_cells_x, Settings().grid_num_cells_x);
    registerParameter("grid_num_cells_y", &settings_.grid_num_cells_y, Settings().grid_num_cells_y);

    // histogram generation
    registerParameter("histogram_num_bins", &settings_.histogram_num_bins, Settings().histogram_num_bins);

    // background set of the geographic report figures
    registerParameter(ReportFigureBackground::ParameterName, &settings_.report_figure_background_, nlohmann::json::object());
    registerParameter(ReportFigureOptions::ParameterName, &settings_.report_figure_options_, nlohmann::json::object());

    // eval task result calculator specific
    if (!is_default_calculator_)
    {
        // global and target constraints
        registerParameter("global_time_filter_enabled", &global_time_filter_enabled_, false);
        registerParameter("global_time_window", &global_time_window_json_, nlohmann::json());
        registerParameter("global_exclusion_time_windows", &global_exclusion_time_windows_json_, nlohmann::json());
        registerParameter("target_constraints", &target_constraints_json_, nlohmann::json());
    }

    updateDerivedParameters();
}

/**
 */
GenerateResult EvaluationCalculator::generateSubConfigurable_impl(nlohmann::json& child_json)
{
    const auto& class_name = Configuration::getClassName(child_json);

    if (class_name == "EvaluationStandard")
    {
        EvaluationStandard* standard = new EvaluationStandard(child_json, this);
        logdbg << "adding standard " << standard->name();

        traced_assert(!hasStandard(standard->name()));

        standards_.push_back(std::unique_ptr<EvaluationStandard>(standard));

        // resort by name
        sort(standards_.begin(), standards_.end(),
             [](const std::unique_ptr<EvaluationStandard>& a, const std::unique_ptr<EvaluationStandard>& b) -> bool
        {
            return a->name() > b->name();
        });
    }
    else
        return GenerateResult::Unknown;

    return GenerateResult::Generated;
}

/**
 */
void EvaluationCalculator::checkSubConfigurables()
{
}

/**
 */
void EvaluationCalculator::updateDerivedParameters()
{
    //data sources - default-constructed json is null, only parse if object
    if (settings_.active_sources_ref_.is_object())
        data_sources_ref_ = settings_.active_sources_ref_.get<std::map<std::string, std::map<std::string, bool>>>();
    else
        data_sources_ref_.clear();

    if (settings_.active_sources_tst_.is_object())
        data_sources_tst_ = settings_.active_sources_tst_.get<std::map<std::string, std::map<std::string, bool>>>();
    else
        data_sources_tst_.clear();

    //read various constraints from config json
    loadGlobalTimeWindow();
    loadGlobalExclusionTimeWindows();
    loadTargetConstraints();
}

/**
 */
Result EvaluationCalculator::canEvaluate() const
{
    loginf << "checking canEvaluate:"
           << " has_associations " << eval_man_.dbContentManager().hasAssociations()
           << " current_standard '" << settings_.current_standard_ << "'"
           << " has_current_standard " << hasCurrentStandard()
           << " sectors_loaded " << sectorsLoaded()
           << " num_sector_layers " << (sectorsLoaded() ? sectorLayers().size() : 0)
           << " use_grp_in_sector " << settings_.use_grp_in_sector_.dump();

    //needs associations
    if (!eval_man_.dbContentManager().hasAssociations())
    {
        logerr << "no associations";
        return Result::failed("Please run target report association");
    }

    //needs a set standard
    if (!hasCurrentStandard())
    {
        logerr << "no current standard '" << settings_.current_standard_ << "'"
               << ", available standards " << standards_.size();
        for (const auto& s : standards_)
            logerr << "  standard '" << s->name() << "'";
        return Result::failed("Please select a standard");
    }

    //needs selected ref data sources
    if (!hasSelectedReferenceDataSources())
    {
        logerr << "no selected reference data sources";
        return Result::failed("Please select reference data sources");
    }

    //reference needs the maximum X/Y standard deviation used for reference accuracy filtering
    //(not available for e.g. CAT001/CAT048), otherwise it cannot be used as reference
    if (!eval_man_.dbContentManager().metaCanGetVariable(
            settings_.dbcontent_name_ref_, dbcontent_vars::meta_var_max_stddev_xy_))
    {
        logerr << "reference dbcontent '" << settings_.dbcontent_name_ref_
               << "' has no maximum X/Y standard deviation";
        return Result::failed("Reference data '" + settings_.dbcontent_name_ref_
                              + "' cannot be used as reference (no position accuracy available)");
    }

    //needs selected test data sources
    if (!hasSelectedTestDataSources())
    {
        logerr << "no selected test data sources";
        return Result::failed("Please select test data sources");
    }

    //needs loaded sectors
    if (!sectorsLoaded())
    {
        logerr << "sectors not loaded";
        return Result::failed("No Database loaded");
    }

    if (sectorLayers().empty())
    {
        logerr << "no sector layers";
        return Result::failed("Please add at least one sector");
    }

    if (!anySectorsWithReq())
    {
        logerr << "no sectors with requirements";
        return Result::failed("Please set requirements for at least one sector");
    }

    //@TODO
    //return "Please activate at least one requirement group";

    return Result::succeeded();
}

/**
 */
void EvaluationCalculator::reset()
{
    clearData();

    //clear data sources
    data_sources_ref_.clear();
    data_sources_tst_.clear();

    custom_report_name_ = "";
}

/**
 */
void EvaluationCalculator::clearData()
{
    loginf;

    clearEvalData();
    clearConstraints();
}

/**
 */
void EvaluationCalculator::clearEvalData()
{
    data_->clear();
    results_gen_->clear();

    used_sector_layers_.clear();

    reference_data_loaded_  = false;
    test_data_loaded_       = false;
    data_loaded_            = false;
    evaluated_              = false;
}

/**
 */
void EvaluationCalculator::clearConstraints()
{
    global_time_filter_enabled_ = false;

    global_time_window_json_            = nlohmann::json();
    global_exclusion_time_windows_json_ = nlohmann::json();
    target_constraints_json_            = nlohmann::json();

    constraints_.clear();
}

/**
 * Runs a full evaluation.
 * - Will update the used constraints
 * - Will regenerate the report
 */
Result EvaluationCalculator::evaluate()
{
    return evaluateInternal(true, true);
}

/**
 * Runs a full evaluation update using the internally stored constraints.
 * - Uses the internally stored constraints
 * - Will regenerate the report
 */
Result EvaluationCalculator::update()
{
    return evaluateInternal(false, true);
}

/**
 */
Result EvaluationCalculator::evaluateInternal(bool update_constraints,
                                              bool update_report)
{
    loginf;

    traced_assert(canEvaluate().ok());

    Result res = Result::succeeded();

    // covers prep, load and evaluation - released on every path below
    BusyScope busy(eval_man_.appState());

    try
    {
        update_report_ = update_report;

        // remove previous stuff
        eval_man_.resetViewableDataConfig(true);

        clearEvalData();
        if (update_constraints)
            clearConstraints();

        emit resultsChanged();

        // clear data
        data_->clear();

        // update stuff before load
        updateCompoundCoverage(activeDataSourcesTst());
        updateUsedSectorLayers();

        if (update_constraints)
            updateConstraints();

        eval_man_.loadData(*this);

        res = loadingDone();
    }
    catch (...)
    {
        res = Result::failed("Evaluation failed due to errors");
    }

    return res;
}

/**
 */
Result EvaluationCalculator::loadingDone()
{
    loginf;

    auto data = eval_man_.fetchData();
 
    data_->setBuffers(data);

    bool has_ref_data = data.count(settings_.dbcontent_name_ref_);
    bool has_tst_data = data.count(settings_.dbcontent_name_tst_);

    if (!has_ref_data)
        return Result::failed("Loading data failed, no reference data was loaded");

    data_->addReferenceData(settings_.dbcontent_name_ref_, settings_.line_id_ref_);
    reference_data_loaded_ = has_ref_data;

    if (!has_tst_data)
        return Result::failed("Loading data failed, no test data was loaded");

    data_->addTestData(settings_.dbcontent_name_tst_, settings_.line_id_tst_);
    test_data_loaded_ = has_tst_data;

    data_loaded_ = reference_data_loaded_ || test_data_loaded_;

    //ready to evaluate?
    if (data_loaded_)
    {
        loginf << "finalizing: has ref data " << has_ref_data << " has tst data " << has_tst_data;

        boost::posix_time::ptime start_time = boost::posix_time::microsec_clock::local_time();

        //finalize loaded data
        data_->finalize();

        boost::posix_time::time_duration time_diff =  boost::posix_time::microsec_clock::local_time() - start_time;

        loginf << "finalize done "
                << String::timeStringFromDouble(time_diff.total_milliseconds() / 1000.0, true);

        loginf << "starting to evaluate";

        return evaluateData();
    }

    //no data loaded => no eval needed
    return Result::succeeded();
}

/**
 */
Result EvaluationCalculator::evaluateData()
{
    loginf;

    traced_assert(data_loaded_);
    traced_assert(canEvaluate().ok());

    Projection& projection = eval_man_.projectionManager().currentProjection();
    projection.clearCoordinateSystems();
    projection.addAllCoordinateSystems();

    // clean previous
    results_gen_->clear();

    evaluated_ = false;

    emit resultsChanged();
    
    // eval
    results_gen_->evaluate(currentStandard(), update_report_);

    evaluated_ = true;

    emit resultsChanged();
    emit evaluationDone();

    return Result::succeeded();
}

/**
 */
/**
 * The active test data sources with the test line, as a load selection.
 */
std::map<unsigned int, std::set<unsigned int>> EvaluationCalculator::usedDataSourcesTst() const
{
    std::map<unsigned int, std::set<unsigned int>> data_sources;

    if (!data_sources_tst_.count(settings_.dbcontent_name_tst_))
        return data_sources;

    for (const auto& ds_it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
        if (ds_it.second && dataSourceAvailable(std::stoull(ds_it.first), settings_.dbcontent_name_tst_))
            data_sources[std::stoull(ds_it.first)] = { settings_.line_id_tst_ };

    return data_sources;
}

/**
 * The update cycles the system under test reports. Cycles are per data source, so
 * they are only unambiguous with exactly one active test data source.
 */
const std::vector<boost::posix_time::ptime>& EvaluationCalculator::testStatusCycles() const
{
    static const std::vector<boost::posix_time::ptime> no_cycles;

    auto ds_selection = usedDataSourcesTst();

    if (ds_selection.size() != 1)
        return no_cycles;

    const unsigned int ds_id = ds_selection.begin()->first;

    if (!eval_man_.hasStatusCycles(ds_id, settings_.line_id_tst_))
        return no_cycles;

    return eval_man_.statusCycles(ds_id, settings_.line_id_tst_);
}

std::map<unsigned int, std::set<unsigned int>> EvaluationCalculator::usedDataSources() const
{
    std::map<unsigned int, std::set<unsigned int>> data_sources;

    auto& ds_man = eval_man_.dbContextManager();

    std::set<unsigned int> line_ref_set = {settings_.line_id_ref_};

    unsigned int ds_id;

    for (auto& ds_it : data_sources_ref_.at(settings_.dbcontent_name_ref_))
    {
        ds_id = stoull(ds_it.first);

        loginf << "ref ds_id '" << ds_it.first << "' uint " << ds_id;

        for (auto& line_it : line_ref_set)
            loginf << "ref line " << line_it;

        traced_assert(ds_man.hasDataSource(ds_id));

        if (ds_it.second && dataSourceAvailable(ds_id, settings_.dbcontent_name_ref_))
            data_sources.insert(make_pair(ds_id, line_ref_set));
    }

    std::set<unsigned int> line_tst_set = {settings_.line_id_tst_};

    for (auto& ds_it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
    {
        ds_id = stoull(ds_it.first);

        loginf << "tst ds_id '" << ds_it.first << "' uint " << ds_id;

        for (auto& line_it : line_tst_set)
            loginf << "tst line " << line_it;

        traced_assert(ds_man.hasDataSource(ds_id));

        if (ds_it.second && dataSourceAvailable(ds_id, settings_.dbcontent_name_tst_))
        {
            if (data_sources.count(ds_id)) // same ds id
                data_sources.at(ds_id).insert(line_tst_set.begin(), line_tst_set.end());
            else
                data_sources.insert(make_pair(ds_id, line_tst_set));
        }
    }

    return data_sources;
}

/**
 */
bool EvaluationCalculator::filterMinimumHeight() const
{
    return !settings_.min_height_filter_layer_.empty();
}   

/**
 */
const std::string& EvaluationCalculator::minHeightFilterLayerName() const
{
    return settings_.min_height_filter_layer_;
}

/**
 */
void EvaluationCalculator::minHeightFilterLayerName(const std::string& layer_name)
{
    traced_assert(layer_name.empty() || eval_man_.dbContextManager().hasSectorLayer(layer_name));

    loginf << "layer changed to "
           << (layer_name.empty() ? "null" : "'" + layer_name + "'");

    settings_.min_height_filter_layer_ = layer_name;
}

/**
 */
std::shared_ptr<SectorLayer> EvaluationCalculator::minHeightFilterLayer() const
{
    if (!filterMinimumHeight())
        return {};

    //!will assert on non-existing layer name!
    return eval_man_.dbContextManager().sectorLayer(settings_.min_height_filter_layer_);
}

/**
 * Called every time a layer is removed from the eval manager.
 * Checks if the selected min height filter layer is still present and resets it needed.
 */
void EvaluationCalculator::checkMinHeightFilterValid()
{
    if (!settings_.min_height_filter_layer_.empty() && !eval_man_.dbContextManager().hasSectorLayer(settings_.min_height_filter_layer_))
    {
        logerr << "Layer '" << settings_.min_height_filter_layer_ << "'"
               << " not present, resetting min height filter";
        
        settings_.min_height_filter_layer_ = "";
    }
}

/**
 * Notice: a selected data source without data in the open database is kept in the selection, but not shown and
 * not used, so the evaluation needs a selected one with data on both sides.
 */
bool EvaluationCalculator::dataSourceAvailable(unsigned int ds_id, const std::string& dbcontent_name) const
{
    const auto& ds_man = eval_man_.dbContextManager();

    return ds_man.hasDataSource(ds_id) && ds_man.numInserted(ds_id, dbcontent_name) > 0;
}

/**
 */
std::string EvaluationCalculator::dbContentNameRef() const
{
    return settings_.dbcontent_name_ref_;
}

/**
 */
void EvaluationCalculator::dbContentNameRef(const std::string& name)
{
    loginf << "name " << name;

    settings_.dbcontent_name_ref_ = name;

    checkReferenceDataSources();
}

/**
 */
bool EvaluationCalculator::hasValidReferenceDBContent () const
{
    if (!settings_.dbcontent_name_ref_.size())
        return false;

    return eval_man_.dbContentManager().existsDBContent(settings_.dbcontent_name_ref_);
}

/**
 */
const std::map<std::string, bool>& EvaluationCalculator::dataSourcesRef() const 
{ 
    return data_sources_ref_.at(settings_.dbcontent_name_ref_);
}

/**
 */
std::map<std::string, bool>& EvaluationCalculator::dataSourcesRef() 
{ 
    return data_sources_ref_.at(settings_.dbcontent_name_ref_);
}

/**
 */
set<unsigned int> EvaluationCalculator::activeDataSourcesRef()
{
    set<unsigned int> srcs;

    auto& ds_man = eval_man_.dbContextManager();

    for (auto& ds_it : data_sources_ref_[settings_.dbcontent_name_ref_])
    {
        unsigned int ds_id = stoull(ds_it.first);
        traced_assert(ds_man.hasDataSource(ds_id));

        if (ds_it.second && dataSourceAvailable(ds_id, settings_.dbcontent_name_ref_))
            srcs.insert(ds_id);
    }

    return srcs;
}

/**
 */
EvaluationCalculator::EvaluationDSInfo EvaluationCalculator::activeDataSourceInfoRef() const
{
    EvaluationDSInfo ds_info;
    ds_info.dbcontent = settings_.dbcontent_name_ref_;

    auto& ds_man = eval_man_.dbContextManager();

    for (auto& ds_it : data_sources_ref_.at(settings_.dbcontent_name_ref_))
    {
        if (!ds_it.second)
            continue;

        unsigned int ds_id = stoull(ds_it.first);
        traced_assert(ds_man.hasDataSource(ds_id));

        if (!dataSourceAvailable(ds_id, settings_.dbcontent_name_ref_))
            continue;

        const auto& name = ds_man.dataSource(ds_id)->name();

        ds_info.data_sources.push_back({ name, ds_id });
    }

    return ds_info;
}

/**
 */
void EvaluationCalculator::selectDataSourceRef(const std::string& name, 
                                               bool select, 
                                               bool update_settings)
{
    dataSourcesRef().at(name) = select;

    if (update_settings)
        settings_.active_sources_ref_ = data_sources_ref_;
}

/**
 */
std::string EvaluationCalculator::dbContentNameTst() const
{
    return settings_.dbcontent_name_tst_;
}

/**
 */
void EvaluationCalculator::dbContentNameTst(const std::string& name)
{
    loginf << "name " << name;

    settings_.dbcontent_name_tst_ = name;

    checkTestDataSources();
}

/**
 */
bool EvaluationCalculator::hasValidTestDBContent () const
{
    if (!settings_.dbcontent_name_tst_.size())
        return false;

    return eval_man_.dbContentManager().existsDBContent(settings_.dbcontent_name_tst_);
}

/**
 */
const std::map<std::string, bool>& EvaluationCalculator::dataSourcesTst() const 
{ 
    return data_sources_tst_.at(settings_.dbcontent_name_tst_);
}
/**
 */
std::map<std::string, bool>& EvaluationCalculator::dataSourcesTst() 
{ 
    return data_sources_tst_.at(settings_.dbcontent_name_tst_);
}

/**
 */
set<unsigned int> EvaluationCalculator::activeDataSourcesTst()
{
    set<unsigned int> srcs;

    auto& ds_man = eval_man_.dbContextManager();

    for (auto& ds_it : data_sources_tst_[settings_.dbcontent_name_tst_])
    {
        unsigned int ds_id = stoull(ds_it.first);
        traced_assert(ds_man.hasDataSource(ds_id));

        if (ds_it.second && dataSourceAvailable(ds_id, settings_.dbcontent_name_tst_))
            srcs.insert(ds_id);
    }

    return srcs;
}

/**
 */
EvaluationCalculator::EvaluationDSInfo EvaluationCalculator::activeDataSourceInfoTst() const
{
    EvaluationDSInfo ds_info;
    ds_info.dbcontent = settings_.dbcontent_name_tst_;

    auto& ds_man = eval_man_.dbContextManager();

    for (auto& ds_it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
    {
        if (!ds_it.second)
            continue;

        unsigned int ds_id = stoull(ds_it.first);
        traced_assert(ds_man.hasDataSource(ds_id));

        if (!dataSourceAvailable(ds_id, settings_.dbcontent_name_tst_))
            continue;

        const auto& name = ds_man.dataSource(ds_id)->name();

        ds_info.data_sources.push_back({ name, ds_id });
    }

    return ds_info;
}

/**
 */
void EvaluationCalculator::selectDataSourceTst(const std::string& name, 
                                               bool select, 
                                               bool update_settings)
{
    dataSourcesTst().at(name) = select;

    if (update_settings)
        settings_.active_sources_tst_ = data_sources_tst_;
}

/**
 */
bool EvaluationCalculator::dataLoaded() const
{
    return data_loaded_;
}

/**
 */
bool EvaluationCalculator::evaluated() const
{
    return evaluated_;
}

/**
 */
bool EvaluationCalculator::hasCurrentStandard() const
{
    return settings_.current_standard_.size() && hasStandard(settings_.current_standard_);
}

/**
 */
std::string EvaluationCalculator::currentStandardName() const
{
    return settings_.current_standard_;
}

/**
 * Internal.
 */
void EvaluationCalculator::setCurrentStandardName(const std::string& name)
{
    settings_.current_standard_ = name;

    //check if standard is present
    if (settings_.current_standard_.size())
        traced_assert(hasStandard(settings_.current_standard_));
}

/**
 */
void EvaluationCalculator::currentStandardName(const std::string& current_standard)
{
    setCurrentStandardName(current_standard);

    emit currentStandardChanged();
}

/**
 */
void EvaluationCalculator::renameCurrentStandard (const std::string& new_name)
{
    loginf << "new name '" << new_name << "'";

    traced_assert(hasCurrentStandard());
    traced_assert(!hasStandard(new_name));

    currentStandard().name(new_name);

    setCurrentStandardName(new_name);

    emit standardsChanged();
    emit currentStandardChanged();
}

/**
 */
void EvaluationCalculator::copyCurrentStandard (const std::string& new_name)
{
    loginf << "new name '" << new_name << "'";

    traced_assert(hasCurrentStandard());
    traced_assert(!hasStandard(new_name));

    nlohmann::json data;
    data["parameters"]["name"] = new_name;

    std::string instance = getConfiguration().newInstanceID("EvaluationStandard");

    Configurable::createSubConfigurableFromJSON(currentStandard(), instance, data);

    setCurrentStandardName(new_name);

    emit standardsChanged();
    emit currentStandardChanged();
}

/**
 */
EvaluationStandard& EvaluationCalculator::currentStandard()
{
    traced_assert(hasCurrentStandard());

    string name = settings_.current_standard_;

    auto iter = std::find_if(standards_.begin(), standards_.end(),
                             [&name](const unique_ptr<EvaluationStandard>& x) { return x->name() == name;});

    traced_assert(iter != standards_.end());

    return *iter->get();
}

/**
 */
const EvaluationStandard& EvaluationCalculator::currentStandard() const
{
    traced_assert(hasCurrentStandard());

    string name = settings_.current_standard_;

    auto iter = std::find_if(standards_.begin(), standards_.end(),
                             [&name](const unique_ptr<EvaluationStandard>& x) { return x->name() == name;});

    traced_assert(iter != standards_.end());

    return *iter->get();
}

/**
 */
bool EvaluationCalculator::hasStandard(const std::string& name) const
{
    auto iter = std::find_if(standards_.begin(), standards_.end(),
                             [&name](const unique_ptr<EvaluationStandard>& x) { return x->name() == name;});

    return iter != standards_.end();
}

/**
 */
std::vector<std::string> EvaluationCalculator::standardNames() const
{
    std::vector<std::string> names;

    for (const auto& standard : standards_)
        names.push_back(standard->name());

    auto lower = [] (unsigned char c) { return std::tolower(c); };

    std::sort(names.begin(), names.end(), [&] (const std::string& a, const std::string& b)
    {
        return std::lexicographical_compare(a.begin(), a.end(), b.begin(), b.end(),
                                            [&] (char x, char y) { return lower(x) < lower(y); });
    });

    return names;
}

/**
 */
void EvaluationCalculator::addStandard(const std::string& name)
{
    loginf << "name " << name;

    traced_assert(!hasStandard(name));

    // allocate a unique instance id independent of the display name, so a later rename
    // of this standard cannot free up a name that a future addStandard would reuse
    auto& child_json = addNewSubConfiguration("EvaluationStandard");
    child_json[Configuration::ParameterSection]["name"] = name;

    createSubConfigurable(child_json);

    emit standardsChanged();

    currentStandardName(name);
}

/**
 */
void EvaluationCalculator::deleteCurrentStandard()
{
    loginf << "name " << settings_.current_standard_;

    traced_assert(hasCurrentStandard());

    string name = settings_.current_standard_;

    auto iter = std::find_if(standards_.begin(), standards_.end(),
                             [&name](const unique_ptr<EvaluationStandard>& x) { return x->name() == name;});

    traced_assert(iter != standards_.end());

    // select the neighbor in the sorted list: the next standard, or the previous one if it was the last
    auto names = standardNames();
    size_t pos = std::find(names.begin(), names.end(), name) - names.begin();
    std::string next_name;

    if (names.size() > 1)
        next_name = pos + 1 < names.size() ? names.at(pos + 1) : names.at(pos - 1);

    // switch first => widgets of the deleted standard are removed while it still exists
    currentStandardName(next_name);

    standards_.erase(iter);

    emit standardsChanged();
}

/**
 */
std::vector<std::string> EvaluationCalculator::currentRequirementNames() const
{
    std::vector<std::string> names;

    if (hasCurrentStandard())
    {
        for (auto& req_grp_it : currentStandard())
        {
            for (auto& req_it : *req_grp_it)
            {
                if (find(names.begin(), names.end(), req_it->name()) == names.end())
                    names.push_back(req_it->name());
            }
        }
    }

    return names;
}

/**
 */
bool EvaluationCalculator::sectorsLoaded() const
{
    return eval_man_.dbContextManager().sectorsLoaded();
}

/**
 */
bool EvaluationCalculator::anySectorsWithReq() const
{
    if (!sectorsLoaded())
    {
        loginf << "sectors not loaded";
        return false;
    }

    bool any = false;

    if (hasCurrentStandard())
    {
        const EvaluationStandard& standard = currentStandard();

        const std::vector<std::shared_ptr<SectorLayer>>& sector_layers = sectorLayers();
        loginf << "checking " << sector_layers.size() << " sector layers, standard '" << settings_.current_standard_ << "'"
               << " use_grp_in_sector: " << settings_.use_grp_in_sector_.dump();

        for (const auto& sec_it : sector_layers)
        {
            const string& sector_layer_name = sec_it->name();

            loginf << "sector '" << sector_layer_name << "' checking requirement groups";

            for (auto& req_group_it : standard)
            {
                const string& requirement_group_name = req_group_it->name();

                bool use = useGroupInSectorLayer(sector_layer_name, requirement_group_name);
                loginf << "sector '" << sector_layer_name << "' group '" << requirement_group_name << "' use=" << use;

                if (use)
                {
                    any = true;
                    break;
                }
            }
        }
    }
    else
    {
        loginf << "no current standard, current_standard_='" << settings_.current_standard_
               << "' num standards=" << standards_.size();
    }

    return any;
}

/**
 */
std::vector<std::shared_ptr<SectorLayer>>& EvaluationCalculator::sectorLayers()
{
    return eval_man_.dbContextManager().sectorLayers();
}

/**
 */
const std::vector<std::shared_ptr<SectorLayer>>& EvaluationCalculator::sectorLayers() const
{
    return eval_man_.dbContextManager().sectorLayers();
}

/**
 */
void EvaluationCalculator::updateSectorLayers()
{
    if (use_fast_sector_inside_check_)
        eval_man_.updateSectorLayers();
}

/**
 */
void EvaluationCalculator::checkReferenceDataSources(bool update_settings)
{
    loginf;

    if (!hasValidReferenceDBContent())
        return;

    auto& ds_man = eval_man_.dbContextManager();

    // clear out old ds_ids
    auto ds_copy = data_sources_ref_[settings_.dbcontent_name_ref_];

    unsigned int ds_id;
    for (auto& ds_it : ds_copy)
    {
        ds_id = stoull(ds_it.first);

        if (!ds_man.hasDataSource(ds_id))
            data_sources_ref_[settings_.dbcontent_name_ref_].erase(ds_it.first);
    }

    // init non-existing ones with false
    if (ds_man.hasDataSourcesOfDBContent(settings_.dbcontent_name_ref_))
    {
        for (const auto& [ds_id, ds] : ds_man.activeContext().dataSources())
        {
            if (ds_man.numInserted(ds.id(), settings_.dbcontent_name_ref_) == 0)
                continue;

            string ds_id_str = to_string(ds.id());

            if (!data_sources_ref_[settings_.dbcontent_name_ref_].count(ds_id_str))
                data_sources_ref_[settings_.dbcontent_name_ref_][ds_id_str] = false; // init with default false
        }
    }

    if (update_settings)
        settings_.active_sources_ref_ = data_sources_ref_;
}

/**
 */
void EvaluationCalculator::checkTestDataSources(bool update_settings)
{
    loginf;

    if (!hasValidTestDBContent())
        return;

    auto& ds_man = eval_man_.dbContextManager();

    // clear out old ds_ids
    auto ds_copy = data_sources_tst_[settings_.dbcontent_name_tst_];

    unsigned int ds_id;
    for (auto& ds_it : ds_copy)
    {
        ds_id = stoull(ds_it.first);

        if (!ds_man.hasDataSource(ds_id))
            data_sources_tst_[settings_.dbcontent_name_tst_].erase(ds_it.first);
    }

    // init non-existing ones with false
    if (ds_man.hasDataSourcesOfDBContent(settings_.dbcontent_name_tst_))
    {
        for (const auto& [ds_id, ds] : ds_man.activeContext().dataSources())
        {
            if (ds_man.numInserted(ds.id(), settings_.dbcontent_name_tst_) == 0)
                continue;

            string ds_id_str = to_string(ds.id());

            if (!data_sources_tst_[settings_.dbcontent_name_tst_].count(ds_id_str))
                data_sources_tst_[settings_.dbcontent_name_tst_][ds_id_str] = false; // init with default false
        }
    }

    if (update_settings)
        settings_.active_sources_tst_ = data_sources_tst_;
}

/**
 */
bool EvaluationCalculator::hasSelectedReferenceDataSources() const
{
    if (!hasValidReferenceDBContent())
        return false;

    for (auto& ds_it : data_sources_ref_.at(settings_.dbcontent_name_ref_))
        if (ds_it.second && dataSourceAvailable(stoull(ds_it.first), settings_.dbcontent_name_ref_))
            return true;

    return false;
}

/**
 */
bool EvaluationCalculator::hasSelectedTestDataSources() const
{
    if (!hasValidTestDBContent())
        return false;

    for (auto& ds_it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
        if (ds_it.second && dataSourceAvailable(stoull(ds_it.first), settings_.dbcontent_name_tst_))
            return true;

    return false;
}

/**
 */
EvaluationCalculator::ResultIterator EvaluationCalculator::begin()
{
    return results_gen_->begin();
}

/**
 */
EvaluationCalculator::ResultIterator EvaluationCalculator::end()
{
    return results_gen_->end();
}

/**
 */
bool EvaluationCalculator::hasResults() const
{
    return results_gen_->results().size();
}

/**
 */
const EvaluationCalculator::ResultMap& EvaluationCalculator::results() const
{
    return results_gen_->results(); 
}

/**
 */
const std::string& EvaluationCalculator::resultName() const
{
    return results_gen_->resultName(); 
}

/**
 */
EvaluationRequirementResult::Single* EvaluationCalculator::singleResult(const Evaluation::RequirementResultID& id,
                                                                        unsigned int utn) const
{
    for (auto& group_results : results())
    {
        for (auto& result : group_results.second)
        {
            if (!result.second->isSingle())
                continue;

            auto single_ptr = dynamic_cast<EvaluationRequirementResult::Single*>(result.second.get());
            traced_assert(single_ptr);

            if (!single_ptr->isResult(id) || single_ptr->utn() != utn)
                continue;

            return single_ptr;
        }
    }

    return nullptr;
}

/**
 */
EvaluationRequirementResult::Joined* EvaluationCalculator::joinedResult(const Evaluation::RequirementResultID& id) const
{
    for (auto& group_results : results())
    {
        for (auto& result : group_results.second)
        {
            if (!result.second->isJoined())
                continue;

            auto joined_ptr = dynamic_cast<EvaluationRequirementResult::Joined*>(result.second.get());
            traced_assert(joined_ptr);

            if (!joined_ptr->isResult(id))
                continue;

            return joined_ptr;
        }
    }

    return nullptr;
}

/**
 */
void EvaluationCalculator::updateResultsToChanges ()
{
    if (evaluated_)
    {
        //update constraints first
        updateConstraints();

        results_gen_->updateToChanges();
    }
}

/**
 */
nlohmann::json::object_t EvaluationCalculator::getBaseViewableDataConfig () const
{
    nlohmann::json data;
    nlohmann::json& load_data = data[ViewPointKeys::VP_LOAD_DATA_KEY];

    load_data[ViewPointKeys::VP_DS_TYPES_KEY] = ViewPointKeys::VP_LOAD_ALL;

    // set data sources

    std::map<unsigned int, std::set<unsigned int>> data_sources;

    for (auto& src_it : data_sources_ref_.at(settings_.dbcontent_name_ref_))
        if (src_it.second && dataSourceAvailable(stoull(src_it.first), settings_.dbcontent_name_ref_))
            data_sources[stoull(src_it.first)].insert(settings_.line_id_ref_);

    for (auto& src_it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
        if (src_it.second && dataSourceAvailable(stoull(src_it.first), settings_.dbcontent_name_tst_))
            data_sources[stoull(src_it.first)].insert(settings_.line_id_tst_);

    load_data[ViewPointKeys::VP_DS_KEY] = data_sources;

    // restrict to the evaluated sector layers, with their exclusion sectors and altitude limits
    if (!used_sector_layers_.empty())
    {
        auto& sectors_filter = load_data[ViewPointKeys::VP_FILTERS_KEY][SectorsFilter::FilterName];

        sectors_filter[SectorsFilter::ViewPointKeyLayers]   = used_sector_layers_;
        sectors_filter[SectorsFilter::ViewPointKeyUseDelta] = true;
        sectors_filter[SectorsFilter::ViewPointKeyDelta]    = sector_delta_deg_;
    }

    // if (settings_.use_adsb_filter_)
    // {
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_v0"] = settings_.use_v0_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_v1"] = settings_.use_v1_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_v2"] = settings_.use_v2_;

    //     // nucp
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_min_nucp"] = settings_.use_min_nucp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["min_nucp"] = settings_.min_nucp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_max_nucp"] = settings_.use_max_nucp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["max_nucp"] = settings_.max_nucp_;

    //     // nic
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_min_nic"] = settings_.use_min_nic_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["min_nic"] = settings_.min_nic_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_max_nic"] = settings_.use_max_nic_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["max_nic"] = settings_.max_nic_;

    //     // nacp
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_min_nacp"] = settings_.use_min_nacp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["min_nacp"] = settings_.min_nacp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_max_nacp"] = settings_.use_max_nacp_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["max_nacp"] = settings_.max_nacp_;

    //     // sil v1
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_min_sil_v1"] =
    //         settings_.use_min_sil_v1_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["min_sil_v1"] = settings_.min_sil_v1_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_max_sil_v1"] =
    //         settings_.use_max_sil_v1_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["max_sil_v1"] = settings_.max_sil_v1_;

    //     // sil v2
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_min_sil_v2"] =
    //         settings_.use_min_sil_v2_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["min_sil_v2"] = settings_.min_sil_v2_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["use_max_sil_v2"] =
    //         settings_.use_max_sil_v2_;
    //     data[ViewPointKeys::VP_FILTERS_KEY]["ADSB Quality"]["max_sil_v2"] = settings_.max_sil_v2_;
    // }

    if (eval_man_.use_timestamp_filter_)
    {
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Timestamp"]["Timestamp Minimum"] =
            Time::toString(eval_man_.load_timestamp_begin_);
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Timestamp"]["Timestamp Maximum"] =
            Time::toString(eval_man_.load_timestamp_end_);
    }

    return data;
}

/**
 */
nlohmann::json::object_t EvaluationCalculator::getBaseViewableNoDataConfig () const
{
    return nlohmann::json::object_t{};
}

/**
 */
std::unique_ptr<nlohmann::json::object_t> EvaluationCalculator::getViewableForUTN (unsigned int utn) const
{
    nlohmann::json::object_t data = getBaseViewableDataConfig();
    data[ViewPointKeys::VP_LOAD_DATA_KEY][ViewPointKeys::VP_FILTERS_KEY]["UTNs"]["utns"] = to_string(utn);

    return std::unique_ptr<nlohmann::json::object_t>{new nlohmann::json::object_t(move(data))};
}

/**
 */
std::unique_ptr<nlohmann::json::object_t> EvaluationCalculator::getViewableForEvaluation (const std::string& req_grp_id, 
                                                                                          const std::string& result_id) const
{
    nlohmann::json::object_t data = getBaseViewableNoDataConfig();

    return std::unique_ptr<nlohmann::json::object_t>{new nlohmann::json::object_t(move(data))};
}

/**
 */
GridBackgroundSettings EvaluationCalculator::reportFigureBackground(const std::string& sector_layer_name) const
{
    GridBackgroundSettings background = reportFigureBackgroundConfig().resolve(reportFigureDefaultHiddenLayers());

    for (const auto& name : usedSectorLayerNames())
        if (name != sector_layer_name)
            background.hidden_sector_layers.insert(name);

    return background;
}

/**
 */
ReportFigureBackground EvaluationCalculator::reportFigureBackgroundConfig() const
{
    ReportFigureBackground background;
    if (!background.fromJSON(settings_.report_figure_background_))
        logerr << "stored report figure background not readable, using the defaults";

    return background;
}

/**
 */
void EvaluationCalculator::reportFigureBackgroundConfig(const ReportFigureBackground& background)
{
    settings_.report_figure_background_ = background.toJSON();
}

/**
 */
std::set<std::string> EvaluationCalculator::reportFigureDefaultHiddenLayers() const
{
    const auto used = usedSectorLayerNames();

    std::set<std::string> hidden;

    for (const auto& layer : eval_man_.dbContextManager().sectorLayers())
        if (std::find(used.begin(), used.end(), layer->name()) == used.end())
            hidden.insert(layer->name());

    return hidden;
}

/**
 */
ReportFigureOptions EvaluationCalculator::reportFigureOptionsConfig() const
{
    ReportFigureOptions options;
    if (!options.fromJSON(settings_.report_figure_options_))
        logerr << "stored report figure options not readable, using the defaults";

    return options;
}

/**
 */
void EvaluationCalculator::reportFigureOptionsConfig(const ReportFigureOptions& options)
{
    settings_.report_figure_options_ = options.toJSON();
}

/**
 */
Result EvaluationCalculator::applyJSONParameters(const nlohmann::json& params_json)
{
    for (const std::string& error : { ReportFigureBackground::checkParameter(params_json),
                                      ReportFigureOptions::checkParameter(params_json) })
        if (!error.empty())
            return Result::failed(error);

    return Configurable::applyJSONParameters(params_json);
}

/**
 */
std::unique_ptr<nlohmann::json::object_t> EvaluationCalculator::getViewableForEvaluation (unsigned int utn,
                                                                                          const std::string& req_grp_id, 
                                                                                          const std::string& result_id) const
{
    return getViewableForUTN(utn);
}

/**
 */
void EvaluationCalculator::showUTN (unsigned int utn)
{
    loginf << "utn " << utn;

    nlohmann::json data = getBaseViewableDataConfig();
    data[ViewPointKeys::VP_LOAD_DATA_KEY][ViewPointKeys::VP_FILTERS_KEY]["UTNs"]["utns"] = to_string(utn);

    loginf << "showing";
    eval_man_.setViewableDataConfig(data);
}

/**
 */
void EvaluationCalculator::showFullUTN (unsigned int utn)
{
    nlohmann::json::object_t data;
    nlohmann::json& load_data = data[ViewPointKeys::VP_LOAD_DATA_KEY];
    load_data = view_point_load::loadAllData();
    load_data[ViewPointKeys::VP_FILTERS_KEY]["UTNs"]["utns"] = to_string(utn);

    eval_man_.setViewableDataConfig(data);
}

/**
 */
void EvaluationCalculator::showSurroundingData (const EvaluationTarget& target)
{
    nlohmann::json::object_t data;
    nlohmann::json& load_data = data[ViewPointKeys::VP_LOAD_DATA_KEY];
    load_data = view_point_load::loadAllData();

    ptime time_begin = target.timeBegin();
    time_begin -= seconds(60);

    ptime time_end = target.timeEnd();
    time_end += seconds(60);

    //    "Timestamp": {
    //    "Timestamp Maximum": "05:56:32.297",
    //    "Timestamp Minimum": "05:44:58.445"
    //    },

    // TODO_TIMESTAMP
    load_data[ViewPointKeys::VP_FILTERS_KEY]["Timestamp"]["Timestamp Maximum"] = Time::toString(time_end);
    load_data[ViewPointKeys::VP_FILTERS_KEY]["Timestamp"]["Timestamp Minimum"] = Time::toString(time_begin);

    //    "Aircraft Address": {
    //    "Aircraft Address Values": "FEFE10"
    //    },
    if (target.aircraftAddresses().size())
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Aircraft Address"]["Aircraft Address Values"] = target.aircraftAddressesStr()+",NULL";

    //    "Mode 3/A Code": {
    //    "Mode 3/A Code Values": "7000"
    //    }

    if (target.modeACodes().size())
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Mode 3/A Codes"]["Mode 3/A Codes Values"] = target.modeACodesStr()+",NULL";

    //    VP_FILTERS_KEY: {
    //    "Barometric Altitude": {
    //    "Barometric Altitude Maximum": "43000",
    //    "Barometric Altitude Minimum": "500"
    //    "Barometric Altitude NULL": false
    //    },

    if (target.hasModeC())
    {
        float alt_min = target.modeCMin();
        alt_min -= 300;
        float alt_max = target.modeCMax();
        alt_max += 300;

        load_data[ViewPointKeys::VP_FILTERS_KEY]["Barometric Altitude"]["Barometric Altitude Maximum"] = alt_max;
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Barometric Altitude"]["Barometric Altitude Minimum"] = alt_min;
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Barometric Altitude"]["Barometric Altitude NULL"] = true;
    }

    //    "Position": {
    //    "Latitude Maximum": "50.78493920733",
    //    "Latitude Minimum": "44.31547147615",
    //    "Longitude Maximum": "20.76559892354",
    //    "Longitude Minimum": "8.5801592186"
    //    }

    if (target.hasPositionBounds())
    {
        double lat_eps = (target.latitudeMax() - target.latitudeMin()) / 10.0;
        lat_eps = min(lat_eps, 0.1); // 10% or 0.1 at max
        double lon_eps = (target.longitudeMax() - target.longitudeMin()) / 10.0; // 10%
        lon_eps = min(lon_eps, 0.1); // 10% or 0.1 at max

        load_data[ViewPointKeys::VP_FILTERS_KEY]["Position"]["Latitude Maximum"] = to_string(target.latitudeMax()+lat_eps);
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Position"]["Latitude Minimum"] = to_string(target.latitudeMin()-lat_eps);
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Position"]["Longitude Maximum"] = to_string(target.longitudeMax()+lon_eps);
        load_data[ViewPointKeys::VP_FILTERS_KEY]["Position"]["Longitude Minimum"] = to_string(target.longitudeMin()-lon_eps);
    }

    eval_man_.setViewableDataConfig(data);
}

/**
 */
const json::boolean_t& EvaluationCalculator::useGroupInSectorLayer(const std::string& sector_layer_name,
                                                                   const std::string& group_name) const
{
    traced_assert(hasCurrentStandard());

    nlohmann::json& use_grp_in_sector = const_cast<nlohmann::json&>(settings_.use_grp_in_sector_);

    // standard_name->sector_layer_name->req_grp_name->bool use
    if (!use_grp_in_sector.contains(settings_.current_standard_) || 
        !use_grp_in_sector.at(settings_.current_standard_).contains(sector_layer_name) || 
        !use_grp_in_sector.at(settings_.current_standard_).at(sector_layer_name).contains(group_name))
        use_grp_in_sector[settings_.current_standard_][sector_layer_name][group_name] = false;

    return use_grp_in_sector[settings_.current_standard_][sector_layer_name][group_name].get_ref<const json::boolean_t&>();
}

/**
 */
void EvaluationCalculator::useGroupInSectorLayer(const std::string& sector_layer_name,
                                                 const std::string& group_name, 
                                                 bool value)
{
    traced_assert(hasCurrentStandard());

    loginf << "start"
           << " standard_name " << settings_.current_standard_
           << " sector_layer_name " << sector_layer_name
           << " group_name " << group_name 
           << " value " << value;

    settings_.use_grp_in_sector_[settings_.current_standard_][sector_layer_name][group_name] = value;
}

/**
 */
const json::boolean_t& EvaluationCalculator::useRequirement(const std::string& standard_name, 
                                                            const std::string& group_name,
                                                            const std::string& req_name) const
{
    nlohmann::json& use_requirement = const_cast<nlohmann::json&>(settings_.use_requirement_);

    // standard_name->req_grp_name->req_grp_name->bool use
    if (!use_requirement.contains(standard_name) || 
        !use_requirement.at(standard_name).contains(group_name) || 
        !use_requirement.at(standard_name).at(group_name).contains(req_name))
        use_requirement[standard_name][group_name][req_name] = true;

    return use_requirement[standard_name][group_name][req_name].get_ref<const json::boolean_t&>();
}

/**
 */
void EvaluationCalculator::useRequirement(const std::string& standard_name, 
                                          const std::string& group_name,
                                          const std::string& req_name,
                                          bool value)
{
    loginf << "start"
           << " standard_name " << standard_name
           << " group_name " << group_name 
           << " req_name " << req_name 
           << " value " << value;

    settings_.use_requirement_[standard_name][group_name][req_name] = value;
}

/**
 */
void EvaluationCalculator::updateUsedSectorLayers()
{
    used_sector_layers_.clear();
    sector_delta_deg_ = 0.0;

    if (!settings_.load_only_sector_data_)
        return;

    used_sector_layers_ = usedSectorLayerNames();

    sector_delta_deg_ = SectorsFilter::extentDeltaDeg(usedSectorFilterLayers(),
                                                      settings_.sector_delta_fraction_,
                                                      settings_.sector_delta_min_m_,
                                                      settings_.sector_delta_max_deg_);

    loginf << "num_layers " << used_sector_layers_.size() << " sector_delta_deg " << sector_delta_deg_;
}

/**
 */
std::vector<SectorsFilter::Layer> EvaluationCalculator::usedSectorFilterLayers() const
{
    std::vector<SectorsFilter::Layer> layers;

    if (used_sector_layers_.empty())
        return layers;

    auto sector_cache = eval_man_.dbInterface().sectorInsideCachePtr();

    if (!sector_cache)
    {
        logerr << "no sector inside cache";
        return layers;
    }

    for (const auto& layer : sectorLayers())
    {
        if (std::find(used_sector_layers_.begin(), used_sector_layers_.end(), layer->name())
                == used_sector_layers_.end())
            continue;

        //geometry for the sector_inside() database function
        sector_cache->setLayer(layer->name(), layer->sectors());

        auto bounds = sector_cache->bounds(layer->name());

        if (bounds.has_value()) // no non-exclusion sectors otherwise
            layers.push_back(SectorsFilter::Layer{layer->name(), bounds.value()});
    }

    return layers;
}

/**
 */
std::vector<std::string> EvaluationCalculator::usedSectorLayerNames() const
{
    std::vector<std::string> names;

    if (!hasCurrentStandard() || !sectorsLoaded())
        return names;

    const auto& standard = currentStandard();

    for (auto& sec_it : sectorLayers())
    {
        const string& sector_layer_name = sec_it->name();

        for (auto& req_group_it : standard)
        {
            if (useGroupInSectorLayer(sector_layer_name, req_group_it->name()))
            {
                names.push_back(sector_layer_name);
                break;
            }
        }
    }

    return names;
}

/**
 */
void EvaluationCalculator::updateCompoundCoverage(std::set<unsigned int> tst_sources)
{
    loginf;

    tst_srcs_coverage_->clear();

    auto& ds_man = eval_man_.dbContextManager();

    for (auto ds_id : tst_sources)
    {
        traced_assert(ds_man.hasDataSource(ds_id));

        auto* ds_ptr = ds_man.dataSource(ds_id);
        traced_assert(ds_ptr);
        auto& ds = *ds_ptr;

        if (ds.hasRadarRanges())
        {
            bool range_max_set = false;
            double range_max = 0;

            for (auto range_it : ds.radarRanges())
            {
                if (range_max_set)
                    range_max = max(range_max, range_it.second);
                else
                {
                    range_max = range_it.second;
                    range_max_set = true;
                }
            }

            if (range_max_set && ds.hasPosition())
            {
                loginf << "adding src " << ds.name()
                       << " range " << range_max * NM2M;

                tst_srcs_coverage_->addRangeCircle(ds_id, ds.latitude(), ds.longitude(), range_max * NM2M);
            }
        }
    }

    tst_srcs_coverage_->finalize();
}

/**
 */
void EvaluationCalculator::updateConstraints()
{
    loginf;

    clearConstraints();

    //obtain current constraints
    constraints_.update(eval_man_);

    //update serializable json
    global_time_filter_enabled_ = constraints_.globalTimeFilterEnabled();

    storeGlobalTimeWindow();
    storeGlobalExclusionTimeWindows();
    storeTargetConstraints();
}

/**
 */
bool EvaluationCalculator::isTimeStampNotExcluded(const boost::posix_time::ptime& ts) const
{
    return constraints_.isTimeStampNotExcluded(ts);
}

/**
 */
bool EvaluationCalculator::globalTimeFilterEnabled() const
{
    return constraints_.globalTimeFilterEnabled();
}

/**
 */
void EvaluationCalculator::storeGlobalTimeWindow()
{
    global_time_window_json_ = constraints_.globalTimeWindowAsJSON();
}

/**
 */
void EvaluationCalculator::loadGlobalTimeWindow()
{
    constraints_.globalTimeFilterEnabled(global_time_filter_enabled_);
    constraints_.globalTimeWindowFromJSON(global_time_window_json_);
}

/**
 */
void EvaluationCalculator::storeGlobalExclusionTimeWindows()
{
    global_exclusion_time_windows_json_ = constraints_.globalExclusionTimeWindowsAsJSON();
}

/**
 */
void EvaluationCalculator::loadGlobalExclusionTimeWindows()
{
    constraints_.globalExclusionTimeWindowsFromJSON(global_exclusion_time_windows_json_);
}

/**
 */
void EvaluationCalculator::storeTargetConstraints()
{
    target_constraints_json_ = constraints_.targetConstraintsAsJSON();
}

/**
 */
void EvaluationCalculator::loadTargetConstraints()
{
    constraints_.targetConstraintsFromJSON(target_constraints_json_);
}

/**
 */
const dbContent::TargetEvalConstraints* EvaluationCalculator::targetConstraint(unsigned int utn) const
{
    return constraints_.targetConstraint(utn);
}

/**
 */
std::string EvaluationCalculator::constraintsAsString() const
{
    std::stringstream ss;
    ss << "global_time_filter_enabled: " << global_time_filter_enabled_ << "\n";
    ss << "global_time_window_json: \n" << global_time_window_json_.dump(4) << "\n";
    ss << "global_exclusion_time_windows_json: \n" << global_exclusion_time_windows_json_.dump(4) << "\n";
    ss << "target_constraints_json: \n" << target_constraints_json_.dump(4) << "\n";

    return ss.str();
}

/**
 */
void EvaluationCalculator::resetCustomReportName()
{
    custom_report_name_ = "";
}

/**
 */
void EvaluationCalculator::setCustomReportName(const std::string& name)
{
    custom_report_name_ = name;
}

/**
 */
bool EvaluationCalculator::hasCustomReportName() const
{
    return !custom_report_name_.empty();
}

/**
 */
const std::string& EvaluationCalculator::customReportName() const
{
    return custom_report_name_;
}

/**
 */
std::string EvaluationCalculator::reportName() const
{
    auto report_name = (custom_report_name_.empty() ? suggestReportName() : custom_report_name_);
    traced_assert(!report_name.empty());

    return report_name;
}

/**
 */
std::string EvaluationCalculator::suggestReportName() const
{
    if (settings_.current_standard_.empty() ||
        settings_.dbcontent_name_tst_.empty() ||
        data_sources_tst_.count(settings_.dbcontent_name_tst_) == 0 ||
        data_sources_tst_.at(settings_.dbcontent_name_tst_).empty())
        return "";

    std::string ds_sel;
    for (const auto& it : data_sources_tst_.at(settings_.dbcontent_name_tst_))
    {
        if (it.second && dataSourceAvailable(stoull(it.first), settings_.dbcontent_name_tst_))
        {
            ds_sel = it.first;
            break;
        }
    }

    //no tst ds selected
    if (ds_sel.empty())
        return "";

    auto& ds_man = eval_man_.dbContextManager();

    unsigned int ds_id = stoull(ds_sel);
    traced_assert(ds_man.hasDataSource(ds_id));

    const auto& ds_name = ds_man.dataSource(ds_id)->name();

    std::string report_name = settings_.current_standard_ + " " + ds_name + " L" + std::to_string(settings_.line_id_tst_ + 1) + " Evaluation";

    return report_name;
}

/**
*/
void EvaluationCalculator::checkConfiguration()
{
    checkReferenceDataSources();
    checkTestDataSources();
    checkMinHeightFilterValid();

    resetCustomReportName();
}

/**
*/
void EvaluationCalculator::onConfigurationChanged(const std::vector<std::string>& changed_params)
{
    //update some derived params after config param change
    updateDerivedParameters();

    //clear data & results
    clearData();

    //check if current config is still valid after reconfigure
    checkConfiguration();

    //for (const auto& p : changed_params)
    //    loginf << "param: " << p;

    //@TODO

    loginf << "configuration changed, can evaluate? " << canEvaluate().ok();
}

