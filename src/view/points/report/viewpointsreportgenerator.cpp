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

#include "viewpointsreportgenerator.h"
#include "licensemanager.h"
#include "appstate.h"
#include "appui.h"
#include "viewmanager.h"
#include "viewdeckmanager.h"
#include "view.h"
#include "viewpointstablemodel.h"
#include "viewpoint.h"
#include "logger.h"
#include "stringconv.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontentdataengine.h"
#include "global.h"
#include "dbinterface.h"
#include "dbconnection.h"
#include "files.h"
#include "latexdocument.h"
#include "latexrun.h"
#include "latexvisitor.h"
#include "system.h"

#include <QCoreApplication>

#include "boost/date_time/posix_time/posix_time.hpp"

using namespace std;
using namespace Utils;

// ViewPointsReportGenerator::ViewPointsReportGenerator(const std::string& class_name, const std::string& instance_name,
//                                                      ViewManager& view_manager)
//     : Configurable(class_name, instance_name, &view_manager), view_manager_(view_manager)

ViewPointsReportGenerator::ViewPointsReportGenerator(nlohmann::json& config,
                                                     ViewManager* parent,
                                                     ViewDeckManager& deck_manager)
    : Configurable(config, parent), view_manager_(*parent), deck_manager_(deck_manager)
{
    registerParameter("author", &author_, std::string());

    if (!author_.size())
        author_ = System::getUserName();
    if (!author_.size())
        author_ = "User";

    registerParameter("abstract", &abstract_, std::string());

    string current_filename = view_manager_.appState().lastDbFilename();

    report_path_ = Files::getDirectoryFromPath(current_filename)+"/report_"
                + Files::getFilenameFromPath(current_filename) + "/";

    report_filename_ = "report.tex";

    loginf << "report path '" << report_path_ << "'"
           << " filename '"  << report_filename_ << "'";

    registerParameter("export_all_unsorted", &export_all_unsorted_, false);
    registerParameter("group_by_type", &group_by_type_, true);
    registerParameter("add_overview_table", &add_overview_table_, true);

    registerParameter("wait_on_map_loading", &wait_on_map_loading_, true);
    registerParameter("add_overview_screenshot", &add_overview_screenshot_, true);

    registerParameter("run_pdflatex", &run_pdflatex_, true);
    registerParameter("open_created_pdf", &open_created_pdf_, false);

    pdflatex_found_ = view_manager_.appState().pdflatexFound();

    if (!pdflatex_found_)
    {
        run_pdflatex_ = false;
        open_created_pdf_ = false;
    }
}




/**
 * Notice: interactive only marks a run started by the UI with its own dialog open, the run itself is the same.
 */
ResultT<ViewPointsReportGenerator::RunResult> ViewPointsReportGenerator::run (bool interactive)
{
    loginf;

    RunResult run_result;

    emit runStartedSignal(interactive);

    try
    {
        LatexDocument doc (report_path_, report_filename_, view_manager_.licenseManager().licenseeString(true));
        doc.title("View Points Report");

        if (author_.size())
            doc.author(author_);

        if (abstract_.size())
            doc.abstract(abstract_);

        LatexVisitor visitor (doc, group_by_type_, add_overview_table_, add_overview_screenshot_, false,
                              false, 18, wait_on_map_loading_);

        cancel_ = false;
        running_ = true;
        pdf_created_ = false;

        BusyScope busy(view_manager_.appState());

        boost::posix_time::ptime start_time;
        boost::posix_time::ptime stop_time;
        boost::posix_time::time_duration time_diff;

        boost::posix_time::ptime vp_start_time;

        start_time = boost::posix_time::microsec_clock::local_time();

        ViewPointsTableModel* table_model = &view_manager_.viewPointsModel();

        std::vector<unsigned int> vp_ids;

        if (export_all_unsorted_)
            vp_ids = view_manager_.viewPoints();
        else
            vp_ids = view_manager_.viewedViewPoints(); // as shown in the view points table

        string status_str, elapsed_time_str, remaining_time_str;
        DBContentManager& dbcont_man = view_manager_.dbContentManager();

        unsigned int vp_cnt = 0;
        unsigned int vp_size = vp_ids.size();
        double ms;
        double ms_per_vp;

        View::setInstantDisplay(true);

        for (auto vp_id : vp_ids)
        {
            QCoreApplication::processEvents();

            if (cancel_)
            {
                loginf << "cancel";
                break;
            }

            traced_assert(table_model->hasViewPoint(vp_id));
            ViewPoint& view_point = table_model->viewPoint(vp_id);

            loginf << "setting vp " << vp_id;
            view_manager_.setCurrentViewPoint(&view_point);

            dbcont_man.waitUntilEngineIdle();

            // do stuff
            view_point.accept(visitor);
            visitor.imagePrefix("vp_"+to_string(vp_id));

            // visit se views
            for (auto& view_it : deck_manager_.views())
                view_it.second->accept(visitor);

            // update status
            stop_time = boost::posix_time::microsec_clock::local_time();

            time_diff = stop_time - start_time;
            ms = time_diff.total_milliseconds();
            elapsed_time_str =
                    String::timeStringFromDouble(ms / 1000.0, false);

            status_str = "Writing view point "+to_string(vp_cnt+1)+"/"+to_string(vp_size);

            if (vp_cnt && ms > 0)
            {
                ms_per_vp = ms/(double)vp_cnt;

                remaining_time_str = String::timeStringFromDouble((vp_size-vp_cnt) * ms_per_vp / 1000.0, false);

                loginf << "setting vp " << vp_id
                       << " done after " << elapsed_time_str << " remaining " << remaining_time_str;
            }
            else
            {
                loginf << "setting vp " << vp_id
                       << " done after " << elapsed_time_str;
            }

            elapsed_time_ = elapsed_time_str;
            progressChanged(vp_cnt, vp_size, status_str, remaining_time_str);

            ++vp_cnt;
        }

        if (cancel_)
        {
            progressChanged(0, vp_size, "Writing view points canceled", String::timeStringFromDouble(0, false));

            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        }
        else // proceed
        {
            progressChanged(vp_size, vp_size, "Writing view points done", String::timeStringFromDouble(0, false));

            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

            doc.write();

            if (run_pdflatex_)
            {
                std::string command_out;

                loginf << "running pdflatex";
                progressChanged(progress_value_, progress_max_, "Running pdflatex", "");

                QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

                logdbg << "document '" << report_path_ << "/" << report_filename_ << "'";

                command_out = latex::runPDFLatex(report_path_, report_filename_);

                logdbg << "cmd done";

                // update status
                stop_time = boost::posix_time::microsec_clock::local_time();

                time_diff = stop_time - start_time;
                ms = time_diff.total_milliseconds();
                elapsed_time_str = String::timeStringFromDouble(ms / 1000.0, false);
                elapsed_time_ = elapsed_time_str;
                progressChanged(progress_value_, progress_max_, status_, remaining_time_);

                while (!latex::hasFatalError(command_out) && latex::needsRerun(command_out))
                {
                    loginf << "re-running pdflatex";
                    progressChanged(progress_value_, progress_max_, "Re-running pdflatex", remaining_time_);

                    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

                    command_out = latex::runPDFLatex(report_path_, report_filename_);

                    time_diff = stop_time - start_time;
                    ms = time_diff.total_milliseconds();
                    elapsed_time_str = String::timeStringFromDouble(ms / 1000.0, false);
                    elapsed_time_ = elapsed_time_str;
                    progressChanged(progress_value_, progress_max_, status_, remaining_time_);

                    logdbg << "re-run done";
                }

                loginf << "result '" << command_out << "'";

                // pdflatex prints warnings on almost every run (underfull boxes,
                // package notices), so only a fatal error means no PDF was produced
                bool fatal_error = latex::hasFatalError(command_out);

                if (!fatal_error)
                {
                    pdf_created_ = true;

                    progressChanged(progress_value_, progress_max_, "Running pdflatex done", remaining_time_);

                    run_result.pdf_created = true;

                    std::string fullpath = report_path_+report_filename_;

                    if (String::hasEnding(fullpath, ".tex"))
                    {
                        String::replace(fullpath, ".tex", ".pdf");
                        run_result.pdf_path = fullpath;
                    }
                }

                run_result.pdflatex_output = command_out;
                run_result.pdflatex_failed = fatal_error;

                // shown by the UI if interactions are allowed (see ViewPointsReportGeneratorDialog::runDone)
                if (command_out.size() && !view_manager_.appState().allowUserInteractions())
                {
                    if (fatal_error)
                        logerr << "pdflatex failed '" << command_out << "'";
                    else
                        logwrn << "pdflatex warnings '" << command_out << "'";
                }
            }
        }

        View::setInstantDisplay(false);

        running_ = false;

        run_result.canceled = cancel_;
    }
    catch (exception& e)
    {
        logwrn << "caught exception '" << e.what() << "'";

        progressChanged(0, 1, "Writing report failed", String::timeStringFromDouble(0, false));

        running_ = false;

        emit runDoneSignal();

        return Result::failed(e.what());
    }

    emit runDoneSignal();

    return ResultT<RunResult>::succeeded(run_result);
}

/**
 */
void ViewPointsReportGenerator::cancel ()
{
    loginf;

    cancel_ = true;
}

/**
 */
void ViewPointsReportGenerator::progressChanged(unsigned int value,
                                                unsigned int max,
                                                const std::string& status,
                                                const std::string& remaining_time)
{
    progress_value_ = value;
    progress_max_   = max;
    status_         = status;
    remaining_time_ = remaining_time;

    emit runProgressChangedSignal();
}

std::string ViewPointsReportGenerator::reportPath() const
{
    return report_path_;
}

void ViewPointsReportGenerator::reportPath(const std::string& path)
{
    loginf << "'" << path << "'";
    report_path_ = path;
}

std::string ViewPointsReportGenerator::reportFilename() const
{
    return report_filename_;
}

void ViewPointsReportGenerator::reportFilename(const std::string& filename)
{
    loginf << "'" << filename << "'";
    report_filename_ = filename;
}

void ViewPointsReportGenerator::reportPathAndFilename(const std::string& str)
{
    report_path_ = Files::getDirectoryFromPath(str) + "/";
    report_filename_ = Files::getFilenameFromPath(str);

    loginf << "path '" << report_path_
           << "' filename '" << report_filename_ << "'";
}

bool ViewPointsReportGenerator::isRunning() const
{
    return running_;
}

std::string ViewPointsReportGenerator::author() const
{
    return author_;
}

void ViewPointsReportGenerator::author(const std::string& author)
{
    author_ = author;
}

std::string ViewPointsReportGenerator::abstract() const
{
    return abstract_;
}

void ViewPointsReportGenerator::abstract(const std::string& abstract)
{
    abstract_ = abstract;
}

bool ViewPointsReportGenerator::exportAllUnsorted() const
{
    return export_all_unsorted_;
}

void ViewPointsReportGenerator::exportAllUnsorted(bool value)
{
    export_all_unsorted_ = value;
}

bool ViewPointsReportGenerator::runPDFLatex() const
{
    return run_pdflatex_;
}

void ViewPointsReportGenerator::runPDFLatex(bool value)
{
    run_pdflatex_ = value;
}

bool ViewPointsReportGenerator::pdfLatexFound() const
{
    return pdflatex_found_;
}

bool ViewPointsReportGenerator::openCreatedPDF() const
{
    return open_created_pdf_;
}

void ViewPointsReportGenerator::openCreatedPDF(bool value)
{
    open_created_pdf_ = value;
}

bool ViewPointsReportGenerator::groupByType() const
{
    return group_by_type_;
}

void ViewPointsReportGenerator::groupByType(bool value)
{
    group_by_type_ = value;
}

bool ViewPointsReportGenerator::addOverviewTable() const
{
    return add_overview_table_;
}

void ViewPointsReportGenerator::addOverviewTable(bool value)
{
    add_overview_table_ = value;
}

bool ViewPointsReportGenerator::addOverviewScreenshot() const
{
    return add_overview_screenshot_;
}

void ViewPointsReportGenerator::addOverviewScreenshot(bool value)
{
    add_overview_screenshot_ = value;
}

bool ViewPointsReportGenerator::waitOnMapLoading() const
{
    return wait_on_map_loading_;
}

void ViewPointsReportGenerator::waitOnMapLoading(bool value)
{
    wait_on_map_loading_ = value;
}

