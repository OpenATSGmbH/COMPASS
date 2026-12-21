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

#include "compass_view_export.h"
#include "configurable.h"
#include "result.h"

#include <QObject>

class ViewManager;
class ViewDeckManager;

/**
 * Writes the view points into a LaTeX report, optionally run through pdflatex.
 * - keeps the progress of a run as data, announced by the run signals
 * - holds no dialog: the UI shows ViewPointsReportGeneratorDialog (form mode from the view points
 *   widget, display-only for command runs)
 */
class COMPASS_VIEW_API ViewPointsReportGenerator : public QObject, public Configurable
{
    Q_OBJECT

signals:
    void runStartedSignal(bool interactive); // interactive: started by the UI, which shows its own dialog
    void runProgressChangedSignal();         // the progress getters changed
    void runDoneSignal();

public:
    /**
     * Outcome of a run without error.
     */
    struct RunResult
    {
        bool        canceled        = false;
        bool        pdf_created     = false;
        std::string pdf_path;                // created pdf, empty if the report file does not end with .tex
        std::string pdflatex_output;         // pdflatex messages, empty if none
        bool        pdflatex_failed = false; // the pdflatex output is a fatal error, no pdf
    };

    // ViewPointsReportGenerator(const std::string& class_name, const std::string& instance_name,
    //                           ViewManager& view_manager);
    ViewPointsReportGenerator(nlohmann::json& config, ViewManager* parent, ViewDeckManager& deck_manager);

    ViewManager& viewManager() { return view_manager_; }

    ResultT<RunResult> run (bool interactive); // fails on an error while writing
    void cancel ();

    // progress of the running (or last) run
    unsigned int progressValue() const { return progress_value_; }
    unsigned int progressMax() const { return progress_max_; }
    const std::string& status() const { return status_; }
    const std::string& elapsedTime() const { return elapsed_time_; }
    const std::string& remainingTime() const { return remaining_time_; }

    std::string reportPath() const;
    void reportPath(const std::string& path);

    std::string reportFilename() const;
    void reportFilename(const std::string& filename);

    void reportPathAndFilename(const std::string& str);

    bool isRunning() const;

    std::string author() const;
    void author(const std::string& author);

    std::string abstract() const;
    void abstract(const std::string& abstract);

    bool exportAllUnsorted() const;
    void exportAllUnsorted(bool value);

    bool runPDFLatex() const;
    void runPDFLatex(bool value);

    bool pdfLatexFound() const;

    bool openCreatedPDF() const;
    void openCreatedPDF(bool value);

    bool groupByType() const;
    void groupByType(bool value);

    bool addOverviewTable() const;
    void addOverviewTable(bool value);

    bool addOverviewScreenshot() const;
    void addOverviewScreenshot(bool value);

    bool waitOnMapLoading() const;
    void waitOnMapLoading(bool value);

protected:
    void progressChanged(unsigned int value,
                         unsigned int max,
                         const std::string& status,
                         const std::string& remaining_time);

    ViewManager&     view_manager_;
    ViewDeckManager& deck_manager_; // the views written into the report

    std::string report_path_;
    std::string report_filename_; // without path

    std::string author_;
    std::string abstract_;

    bool export_all_unsorted_ {false};
    bool group_by_type_ {true};
    bool add_overview_table_ {true};

    bool add_overview_screenshot_ {true};
    bool wait_on_map_loading_ {true};

    bool run_pdflatex_ {true};
    bool pdflatex_found_ {false};

    bool open_created_pdf_ {false};

    bool running_ {false};
    bool cancel_ {false};

    bool pdf_created_ {false};

    unsigned int progress_value_ {0}; // written view points (range 0..progress_max_)
    unsigned int progress_max_   {0};
    std::string  status_;
    std::string  elapsed_time_;
    std::string  remaining_time_;
};
