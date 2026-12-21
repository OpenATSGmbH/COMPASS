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


#include "rtcommand.h"
#include "rtcommand_macros.h"
#include "reportdefs.h"

class CompassRoot;

namespace app_commands
{
extern void init_commands(rtcommand::RTCommandRegistry& registry, CompassRoot& root);

// import_data_sources_file
struct RTCommandImportDataSourcesFile : public rtcommand::RTCommand
{
    explicit RTCommandImportDataSourcesFile(CompassRoot& root);

    std::string filename_;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(import_data_sources, "imports a data sources JSON file with the given filename, e.g. '/data/ds1.json'")
    DECLARE_RTCOMMAND_OPTIONS
};

// delete_all_data_sources
struct RTCommandDeleteAllDataSources : public rtcommand::RTCommand
{
    explicit RTCommandDeleteAllDataSources(CompassRoot& root);

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(delete_all_data_sources, "deletes all data sources of the active context, fails while an opened database contains imported data")
    DECLARE_RTCOMMAND_NOOPTIONS
};

// import_sectors_json
struct RTCommandImportSectorsJSON : public rtcommand::RTCommand
{
    explicit RTCommandImportSectorsJSON(CompassRoot& root);

    std::string filename_;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(import_sectors_json,
                      "imports an exported sectors JSON file with the given filename, e.g. '/data/sectors.json'")
    DECLARE_RTCOMMAND_OPTIONS
};

// calc radar plot pos
struct RTCommandCalculateRadarPlotPositions : public rtcommand::RTCommand
{
    explicit RTCommandCalculateRadarPlotPositions(CompassRoot& root);

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(calculate_radar_plot_positions , "runs the Calculate Radar Plot Positions task")
    DECLARE_RTCOMMAND_NOOPTIONS
};

// calc ARTAS assoc
struct RTCommandCalculateARTASAssociations : public rtcommand::RTCommand
{
    explicit RTCommandCalculateARTASAssociations(CompassRoot& root);

protected:
    virtual bool run_impl() override;
    virtual bool checkResult_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(calculate_artas_tr_usage, "associates target reports based on the ARTAS track usage")
    DECLARE_RTCOMMAND_NOOPTIONS
};

// calc ref
struct RTCommandReconstructReferences : public rtcommand::RTCommand
{
    explicit RTCommandReconstructReferences(CompassRoot& root);

    std::string sensor_usage_override_; // JSON, only the given sensor usage entries are set
    std::string config_;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(reconstruct_references, "runs the Reconstruct References task")
    DECLARE_RTCOMMAND_OPTIONS
};

// analyze data source
struct RTCommandAnalyzeDataSource : public rtcommand::RTCommand
{
    explicit RTCommandAnalyzeDataSource(CompassRoot& root);

    std::string ds_type_;
    std::string config_;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(analyze_data_source, "analyzes a data source by DSType (e.g. 'MLAT'), replies with the name of the stored report")
    DECLARE_RTCOMMAND_OPTIONS
};

// load data
struct RTCommandLoadData : public rtcommand::RTCommand
{
    explicit RTCommandLoadData(CompassRoot& root);

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(load_data, "loads the data from the database into the Views, as the Load button")
    DECLARE_RTCOMMAND_NOOPTIONS
};

// export vp report
struct RTCommandExportViewPointsReport : public rtcommand::RTCommand
{
    explicit RTCommandExportViewPointsReport(CompassRoot& root);

    std::string filename_;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(export_view_points_report,
                      "exports the view points report to the given filename, e.g. '/data/db2/report.tex'")
    DECLARE_RTCOMMAND_OPTIONS
};

// export report
struct RTCommandExportReport : public rtcommand::RTCommand
{
    explicit RTCommandExportReport(CompassRoot& root);

    std::string                    result_name_;
    std::string                    export_dir_;
    ResultReport::ReportExportMode mode_ = ResultReport::ReportExportMode::LatexPDF;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(export_report,
                      "exports an existing report")
    DECLARE_RTCOMMAND_OPTIONS
};

/**
 * get_existing_reports
 */
struct RTCommandGetExistingReports : public rtcommand::RTCommand
{
public:
    explicit RTCommandGetExistingReports(CompassRoot& root);
    
protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(get_existing_reports, "returns a list of names of all existing reports")
    DECLARE_RTCOMMAND_NOOPTIONS
};

/**
 * get_report
 */
struct RTCommandGetReport : public rtcommand::RTCommand
{
public:
    explicit RTCommandGetReport(CompassRoot& root);

    virtual rtcommand::IsValid valid() const override;

    std::string result_name;
    std::string section;
    
protected:
    virtual bool run_impl() override;
    virtual bool checkResult_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(get_report, "retrieves report data as JSON: the section IDs of the report, or the given section")
    DECLARE_RTCOMMAND_OPTIONS
};

/**
 * get_report_figure
 */
struct RTCommandGetReportFigure : public rtcommand::RTCommand
{
public:
    explicit RTCommandGetReportFigure(CompassRoot& root);

    virtual rtcommand::IsValid valid() const override;

    std::string result_name;
    std::string section;
    std::string figure;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(get_report_figure, "retrieves the stored view points of the figures in a report section")
    DECLARE_RTCOMMAND_OPTIONS
};

// get_events
struct RTCommandGetEvents : public rtcommand::RTCommand
{
    bool         fresh_     = false;
    unsigned int max_items_ = 0;

protected:
    virtual bool run_impl() override;

    DECLARE_RTCOMMAND(get_events, "retrieves the currently logged events")
    DECLARE_RTCOMMAND_OPTIONS
};

// reconfigure
struct RTCommandReconfigure : public rtcommand::RTCommand
{
    explicit RTCommandReconfigure(CompassRoot& root);

    std::string path;
    std::string json_config;

    virtual rtcommand::IsValid valid() const override;

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(reconfigure, "reconfigures the given configurable")
    DECLARE_RTCOMMAND_OPTIONS
};

// get_events
struct RTCommandClientInfo : public rtcommand::RTCommand
{
    explicit RTCommandClientInfo(CompassRoot& root);

protected:
    virtual bool run_impl() override;

private:
    CompassRoot& root_;

    DECLARE_RTCOMMAND(client_info, "retrieves information about the running compass client")
    DECLARE_RTCOMMAND_NOOPTIONS
};

}

