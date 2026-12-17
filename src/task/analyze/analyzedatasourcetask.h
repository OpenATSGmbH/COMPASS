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

#pragma once

#include "configurable.h"
#include "inspectorsettingsbase.h"
#include "subconfigurablefactory.h"
#include "task.h"
#include "global.h"
#include "gridbackgroundsettings.h"
#include "reportfigureoptions.h"

#include "creatorregistry.h"
#include "json_fwd.hpp"

#include <QObject>

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

class TaskManager;
class DataSourceInspectorBase;
class SectorLayer;

class AnalysisDataset;

namespace ResultReport { class Section; }

class COMPASS_TASK_API AnalyzeDataSourceTask : public Task, public Configurable
{
    Q_OBJECT

public:
    /**
     * Slot of an inspector in the inspector registry: the hundreds are the DS type (1 MLAT, 2 ADSB, 3 SMR), the value
     * is the position in the dialog and the report. Plugins add theirs from the DS type's plugin slot on (pluginSlot()).
     */
    enum class InspectorSlot : unsigned int
    {
        MLATDataItem = 110,
        MLATCoverage = 120,
        MLATPlugin   = 130, // plugin inspectors 130..199

        ADSBDataItem = 210,
        ADSBCoverage = 220,
        ADSBPlugin   = 230, // plugin inspectors 230..299

        SMRDataItem  = 310,
        SMRCoverage  = 320,
        SMRPlugin    = 330  // plugin inspectors 330..399
    };

    typedef std::function<std::unique_ptr<DataSourceInspectorBase>(AnalyzeDataSourceTask& task,
                                                                   InspectorSettingsBase& settings)> InspectorCreator;

    /**
     * Inspector in the inspector registry: its settings class (created by inspectorSettingsFactory()) and its creator.
     */
    struct InspectorEntry
    {
        std::string      settings_class;
        InspectorCreator creator;

        explicit operator bool() const { return !settings_class.empty() && creator; } // valid (CreatorRegistry)
    };

    /// Settings of all inspectors: built-in types with creator, plugin types listed without (filled by the plugin).
    DECLARE_SUBCONFIGURABLE_FACTORY(inspectorSettingsFactory, InspectorSettingsBase, AnalyzeDataSourceTask, None)
    /// Inspectors by slot: the built-in ones, plus those added by plugins.
    DECLARE_CREATOR_REGISTRY(inspectorRegistry, InspectorSlot, InspectorEntry)

    /// Slot of the index-th plugin inspector of a DS type, plugin_slot one of the *Plugin slots.
    static InspectorSlot pluginSlot(InspectorSlot plugin_slot, unsigned int index);
    /// DS type of a slot ("MLAT", "ADSB" or "SMR").
    static std::string slotDSType(InspectorSlot slot);

    /// Creator for inspectors with the common constructor Inspector(AnalyzeDataSourceTask&, Settings&).
    template<typename Inspector, typename Settings>
    static std::unique_ptr<DataSourceInspectorBase> createInspector(AnalyzeDataSourceTask& task,
                                                                    InspectorSettingsBase& settings)
    {
        return std::unique_ptr<DataSourceInspectorBase>(new Inspector(task, static_cast<Settings&>(settings)));
    }

    /// `ds_type_default` binds this task instance to a DSType ("MLAT", "ADSB"
    /// or "SMR"): it sets the default for the `ds_type` parameter and selects
    /// which inspector set is registered. `object_name` distinguishes the
    /// instances (one per DSType menu entry). The defaults preserve the
    /// original MLAT-only behavior.
    AnalyzeDataSourceTask(nlohmann::json& config, TaskManager* parent,
                          const std::string& ds_type_default = "MLAT",
                          const std::string& object_name = "AnalyzeDataSourceTask");
    ~AnalyzeDataSourceTask() override;

    /// Accept JSON-injected configuration. Extends the base behavior with a
    /// top-level `inspector_settings` key shaped as `{<InspectorClassName>:
    /// {...params...}}`; each entry is forwarded to the matching inspector
    /// settings via its own `applyJSONParameters()`. The remaining keys are
    /// applied to the task's own registered parameters.
    Result applyJSONParameters(const nlohmann::json& params_json) override;

    /// Apply a configuration stored in an analysis report (the Configurable
    /// JSON written by `generateJSON()`): the task parameters and the
    /// parameters of every inspector settings sub-configuration.
    Result applyStoredConfiguration(const nlohmann::json& config);

    void initTask() override final;
    bool canRun() override;
    void run() override;

    /// DSType this task instance analyzes ("MLAT", "ADSB" or "SMR").
    const std::string& dsType() const { return ds_type_; }

    /// Per-data-source enable flags (test side).
    bool useDataSource(unsigned int ds_id) const;
    void useDataSource(unsigned int ds_id, bool value);
    bool useDataSourceLine(unsigned int ds_id, unsigned int line_id) const;
    void useDataSourceLine(unsigned int ds_id, unsigned int line_id, bool value);

    /// IDs of selected test data sources of `ds_type_` (filters to existing DS only).
    std::set<unsigned int> selectedDataSourceIDs() const;

    /// True if the data source qualifies as a test source of this task's
    /// DSType. MLAT and ADSB compare the context DSType. SMR has no DSType
    /// string of its own: an SMR is always a Radar data source, so the rule is
    /// context DSType Radar with CAT010 data present (asterixInfo).
    bool dataSourceMatches(unsigned int ds_id) const;

    /// All existing data sources matching this DSType, before the per-source
    /// enable flag is applied.
    std::set<unsigned int> testDataSourceCandidateIDs() const;

    /// Human-readable description of the candidate rule, e.g. "data sources of
    /// type MLAT" or "Radar data sources with CAT010 data" (for the dialog).
    std::string testDataSourceRequirementText() const;

    /// True if the cumulative ASTERIX info of the data source has the category.
    bool dataSourceHasCategory(unsigned int ds_id, unsigned int cat) const;

    /// Common test-side line ID (0..3, displayed as L1..L4).
    unsigned int lineIDTst() const { return line_id_tst_; }
    void setLineIDTst(unsigned int line_id);

    /// Per-data-source enable flags for the reference (RefTraj) side.
    bool useReferenceDataSource(unsigned int ds_id) const;
    void useReferenceDataSource(unsigned int ds_id, bool value);

    /// IDs of selected reference (RefTraj) data sources (filters to existing DS only).
    std::set<unsigned int> selectedReferenceDataSourceIDs() const;

    /// Reference-side line ID (0..3).
    unsigned int lineIDRef() const { return line_id_ref_; }
    void setLineIDRef(unsigned int line_id);

    /// All existing RefTraj data source IDs in the active context.
    std::set<unsigned int> referenceDataSourceCandidateIDs() const;

    /// Editable report name. `reportName()` returns the custom name if set,
    /// otherwise `suggestReportName()`.
    std::string reportName() const;
    std::string suggestReportName() const;
    bool hasCustomReportName() const { return !custom_report_name_.empty(); }
    void setCustomReportName(const std::string& name);
    void resetCustomReportName();

    /// Shared grid resolution (consumed by all 3D-grid inspectors).
    float cellSizeMeters() const { return cell_size_m_; }
    float cellSizeFeet()   const { return cell_size_ft_; }
    unsigned int maxCellsPerAxis() const { return max_cells_per_axis_; }
    void setCellSizeMeters(float v);
    void setCellSizeFeet(float v);
    void setMaxCellsPerAxis(unsigned int v);

    /// Shared per-report scope filter (ground-only / flight-level band),
    /// applied when the combined dataset is built (all grid inspectors).
    bool  useGroundOnly() const { return use_ground_only_; }
    bool  useMinFL()      const { return use_min_fl_; }
    float minFL()         const { return min_fl_; }
    bool  useMaxFL()      const { return use_max_fl_; }
    float maxFL()         const { return max_fl_; }
    void  setUseGroundOnly(bool v) { use_ground_only_ = v; }
    void  setUseMinFL(bool v)      { use_min_fl_ = v; }
    void  setMinFL(float v)        { min_fl_ = v; }
    void  setUseMaxFL(bool v)      { use_max_fl_ = v; }
    void  setMaxFL(float v)        { max_fl_ = v; }

    /// Apply the data exclusions of the evaluation (targets with the use flag off,
    /// excluded time windows per target and global), see EvaluationConstraints.
    bool  useEvalExclusions() const { return use_eval_exclusions_; }
    void  setUseEvalExclusions(bool v) { use_eval_exclusions_ = v; }

    /// Limit the analysis to reports inside the selected sector layers (precise
    /// per-report inside test, as in the evaluation). When off, all data is used.
    bool  limitBySectors() const { return limit_by_sectors_; }
    void  setLimitBySectors(bool v) { limit_by_sectors_ = v; }
    /// Per sector-layer "used" flag (defaults to true for an unlisted layer).
    bool  useSector(const std::string& layer_name) const;
    void  setUseSector(const std::string& layer_name, bool value);
    /// Names of the currently selected (used) sector layers that still exist.
    std::vector<std::string> selectedSectorLayers() const;
    /// The selected sector layers resolved to objects, for the per-sector
    /// result breakdown (independent of `limit_by_sectors_`).
    std::vector<std::shared_ptr<SectorLayer>> scopeSectorLayers() const;

    /// Effective cell sizes for an inspector: the configured horizontal and
    /// vertical cell sizes, multiplied by an integer factor on the 1-2-5
    /// ladder (1, 2, 5, 10, 20, 50, ...) only as much as is needed to keep
    /// each axis under `maxCellsPerAxis()` cells across the loaded data
    /// extent. The factor is the smallest ladder value that fits, so the
    /// resulting cells are always integer multiples of the configured cell
    /// size and stay close to the limit.
    ///
    /// Inputs come from the dataset extents (lat/lon/alt) - the task does not
    /// scan the data itself. Altitude defaults to 50000 ft when the dataset
    /// did not record an altitude extent.
    struct CellSizing
    {
        float        cell_size_m;
        float        cell_size_ft;
        unsigned int horizontal_multiplier; // applied to configured cell_size_m
        unsigned int vertical_multiplier;   // applied to configured cell_size_ft
        bool         horizontal_clamped;
        bool         vertical_clamped;
    };
    CellSizing clampedCellSizes(const AnalysisDataset& dataset) const;

    /// True if any selected data source has CAT020 reports (asterixInfo lookup).
    bool selectionContainsCAT020() const;

    /// Inspector enabled / ticked state, keyed by inspector className(). This is
    /// the user's choice, kept while the inspector's prerequisites are not met.
    bool inspectorEnabled(const std::string& inspector_class) const;
    void inspectorEnabled(const std::string& inspector_class, bool value);

    /// True if the inspector runs: enabled and its prerequisites are met.
    /// `reason_out`, when given, holds the unmet prerequisite.
    bool inspectorActive(const DataSourceInspectorBase& inspector,
                         std::string* reason_out = nullptr) const;

    /// True if the configuration allows a run: at least one active inspector,
    /// and a selected sector layer when limited by sectors.
    bool canRunConfiguration(std::string* reason_out = nullptr) const;

    /// Inspectors registered with this task. Pointers are owned by the task.
    const std::vector<std::unique_ptr<DataSourceInspectorBase>>& inspectors() const { return inspectors_; }

    /// Returns the inspector with the given class name, or nullptr.
    DataSourceInspectorBase* inspector(const std::string& class_name) const;

    /// True if the active license enables Professional features.
    bool professionalLicenseEnabled() const;

    /// Stored background set of the report figures, edited in the dialog. The default sector selection hides
    /// all sector layers.
    ReportFigureBackground reportFigureBackgroundConfig() const;
    void reportFigureBackgroundConfig(const ReportFigureBackground& background);
    /// Sector layers that are hidden in the default sector selection: all
    std::set<std::string> reportFigureDefaultHiddenLayers() const;

    /// Stored options of the report figures (histogram log scale, export layout size), edited in the dialog.
    /// The inspectors write the log scale into their histograms of one data series.
    ReportFigureOptions reportFigureOptionsConfig() const;
    void reportFigureOptionsConfig(const ReportFigureOptions& options);

signals:
    // the report of a run is written, after doneSignal (the UI switches to it)
    void resultWrittenSignal(const std::string& result_name);

protected:
    /// Takes over the inspector settings created by inspectorSettingsFactory().
    void childCreated(Configurable* child) override;
    /// Creates the missing settings of the inspectors of this task's DS type.
    void checkSubConfigurables() override;

private:
    void registerInspectors();

    /// writes the stored export layout size into the report figures below the section, and the stored background
    /// set into the ones that have a geographic grid
    void addReportFigureSettings(ResultReport::Section& section) const;

    std::string ds_type_;

    nlohmann::json use_data_sources_;            // ds_id -> bool (test side)
    nlohmann::json use_data_sources_lines_;      // ds_id -> line_id -> bool
    nlohmann::json use_reference_data_sources_;  // ds_id -> bool (reference side)
    nlohmann::json inspector_enabled_;           // inspector_class_name -> bool

    unsigned int line_id_tst_ = 0;
    unsigned int line_id_ref_ = 0;
    std::string  custom_report_name_;

    float        cell_size_m_        = 20.0f;
    float        cell_size_ft_       = 100.0f;
    unsigned int max_cells_per_axis_ = 1000;

    bool         use_ground_only_    = false;
    bool         use_min_fl_         = false;
    float        min_fl_             = 0.0f;
    bool         use_max_fl_         = false;
    float        max_fl_             = 600.0f;

    bool         use_eval_exclusions_ = false;

    bool           limit_by_sectors_ = false;
    nlohmann::json used_sectors_;     // sector-layer name -> bool (unlisted = true)

    nlohmann::json report_figure_background_; // ReportFigureBackground
    nlohmann::json report_figure_options_;    // ReportFigureOptions

    std::map<std::string, std::unique_ptr<InspectorSettingsBase>> inspector_settings_; // settings class -> settings

    std::vector<std::unique_ptr<DataSourceInspectorBase>> inspectors_; // hold references to inspector_settings_
};
