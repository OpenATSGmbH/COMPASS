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

#include "client.h"
#include "compassroot.h"

#include "compass.h"
#include "crashbreadcrumbs.h"
#include "dbcontent.h"
#include "db_context_manager.h"
#include "config.h"
#include "configurationmanager.h"
#include "files.h"
#include "stacktrace_format.h"
#include "global.h"
#include "logger.h"
#include "rtcommand_manager.h"
#include "projectionmanager.h"
#include "stringconv.h"
#include "taskmanager.h"
#include "asteriximporttask.h"
#include "mainwindow.h"
#include "system.h"
#include "render.h"

#include "json.hpp"
#include "tbbhack.h"

#include "traced_assert.h"

#include <sstream>

#include <QApplication>
#include <QScreen>
#include "questiondialog.h"
#include "apppalette.h"

#include <QMessageBox>
#include <QMetaEnum>
#include <QPainter>
#include <QSurfaceFormat>
#include <QSplashScreen>
#include <QStyle>
#include <QStyleFactory>
#include <QThreadPool>
#include <QFontDatabase>
#include <QGLFormat>

#include "tbbhack.h"

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>
#include "boost/date_time/posix_time/posix_time.hpp"

#include <osgEarth/Capabilities>
#include <osgEarth/Registry>
#include <osgEarth/ScreenSpaceLayout>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <locale.h>
#include <thread>

#if USE_EXPERIMENTAL_SOURCE == true
#include <osgDB/Registry>

#include "cpl_conv.h"
#endif

using namespace std;
using namespace Utils;

namespace po = boost::program_options;

namespace
{
    std::string jsonParam2RTCommandString(const std::string& param)
    {
        return QString::fromStdString(param).replace("\"", "\\\"").toStdString();
    }
}

Client::Client(int& argc,
               char** argv,
               const AppHooks& app_hooks)
:   QApplication(argc, argv)
,   app_hooks_(app_hooks)
{
    setlocale(LC_ALL, "C");

    APP_FILENAME = argv[0];

    //use QSurfaceFormat for QOpenGLWidget
    QSurfaceFormat surf_format = QSurfaceFormat::defaultFormat();

 #ifdef OSG_GL3_AVAILABLE

    cout << "COMPASSClient: OSG_GL3_AVAILABLE true, version "
         << surf_format.majorVersion() << "." << surf_format.minorVersion() << endl;

    surf_format.setVersion(3, 3);
    surf_format.setProfile(QSurfaceFormat::OpenGLContextProfile::CoreProfile);
    
    // also set osg to GL 3.3 => enables core profile
    osg::DisplaySettings::instance()->setGLContextVersion("3.3");
    osg::DisplaySettings::instance()->setShaderHint(osg::DisplaySettings::SHADER_GL3);

 #else

    cout << "COMPASSClient: OSG_GL3_AVAILABLE false, version "
         << surf_format.majorVersion() << "." << surf_format.minorVersion() << endl;

    //not build with GL3+ => assert
    bool no_gl3_available = true;
    traced_assert(!no_gl3_available);

#endif

    //surf_format.setSamples(8);
    //surf_format.setStencilBufferSize(8);
    //surf_format.setSwapBehavior(QSurfaceFormat::SwapBehavior::DoubleBuffer);

    QSurfaceFormat::setDefaultFormat(surf_format);

    //    QApplication::setAttribute(Qt::AA_ShareOpenGLContexts);

    //    QSurfaceFormat format;
    //    format.setRenderableType(QSurfaceFormat::OpenGL);
    //    format.setProfile(QSurfaceFormat::CoreProfile);
    //    format.setVersion(3,3);

    //    QSurfaceFormat format;
    //    format.setSwapBehavior(QSurfaceFormat::SwapBehavior::SingleBuffer); //DoubleBuffer
    //    format.setRedBufferSize(8);
    //    format.setGreenBufferSize(8);
    //    format.setBlueBufferSize(8);
    //    format.setAlphaBufferSize(8);
    //    format.setDepthBufferSize(32); //24
    //    format.setStencilBufferSize(8);
    //    format.setSwapInterval(0);
    //    format.setSamples(8);

    cout << "COMPASSClient: qt platform in use " << QGuiApplication::platformName().toStdString() << endl;

    //set screenspace render bin to a high number, so it does not collide with our other used render bins,
    //otherwise the screen space layer bleeds transforms into our own shaders
    osgEarth::ScreenSpaceLayoutOptions sso = osgEarth::ScreenSpaceLayout::getOptions();
    sso.renderOrder() = SCREEN_SPACE_LAYOUT_RENDER_BIN;
    osgEarth::ScreenSpaceLayout::setOptions(sso);

    po::options_description desc("Allowed options");
    po::options_description hidden_options("Hidden options");

    desc.add_options()("help", "shows this help message")
        ("headless", po::bool_switch(&headless_),
         "runs without a user interface (no main window, no views, no display needed), "
         "requires --quit or --open_rt_cmd_port")
        ("reset,r", po::bool_switch(&config_and_data_copy_wanted_) ,"resets the user configuration and data")
        ("override_cfg_path", po::value<std::string>(&override_cfg_path_),
         "overrides 'default' config subfolder to other value, e.g. 'org'")
        ("expert_mode", po::bool_switch(&expert_mode_) ,"sets the expert mode")
        ("create_db", po::value<std::string>(&create_new_db_filename_),
         "creates and opens a new DuckDB database with the given filename, e.g. '/data/file1.db'")
        ("open_db", po::value<std::string>(&open_db_filename_),
         "opens an existing DuckDB database with the given filename, e.g. '/data/file1.db'")
        ("import_data_sources_file", po::value<std::string>(&import_data_sources_filename_),
         "imports a data sources JSON file with the given filename, e.g. '/data/ds1.json'")
        ("import_view_points", po::value<std::string>(&import_view_points_filename_),
         "imports a view points JSON file with the given filename, e.g. '/data/file1.json'")
        ("import_asterix_file", po::value<std::string>(&import_asterix_filename_),
         "imports an ASTERIX file with the given filename, e.g. '/data/file1.ff'")
        ("import_asterix_files", po::value<std::string>(&import_asterix_filenames_),
         "imports multiple ASTERIX files with the given filenames, e.g. '/data/file1.ff;/data/file2.ff'")
        ("import_asterix_pcap_file", po::value<std::string>(&import_asterix_pcap_filename_),
         "imports an ASTERIX PCAP file with the given filename, e.g. '/data/file1.pcap'")
        ("import_asterix_pcap_files", po::value<std::string>(&import_asterix_pcap_filenames_),
         "imports multiple ASTERIX PCAP files with the given filenames, e.g. '/data/file1.pcap;/data/file2.pcap'")
        ("import_asterix_file_line", po::value<std::string>(&import_asterix_file_line_),
         "line to import the ASTERIX data into, e.g. 'L2'")
        ("import_asterix_date", po::value<std::string>(&import_asterix_date_),
         "date of the imported ASTERIX data, in YYYY-MM-DD format, e.g. '2020-04-20'")
        ("import_asterix_file_time_offset", po::value<std::string>(&import_asterix_file_time_offset_),
         "Time of Day offset for the ASTERIX file import, in HH:MM:SS.ZZZ format, e.g. '00:00:10.000'")
        ("import_asterix_ignore_time_jumps", po::bool_switch(&import_asterix_ignore_time_jumps_),
         "ignores 24h time jumps during the ASTERIX file import")
        ("import_asterix_network", po::bool_switch(&import_asterix_network_),
         "imports ASTERIX from the configured network UDP streams")
        ("import_asterix_network_time_offset", po::value<std::string>(&import_asterix_network_time_offset_),
         "Time of Day offset added during the ASTERIX network import, in HH:MM:SS.ZZZ format, e.g. '00:00:10.000'")
        ("import_asterix_network_max_lines", po::value<int>(&import_asterix_network_max_lines_),
         "maximum number of lines per data source during ASTERIX network import, 1..4")
        ("import_asterix_network_ignore_future_ts", po::bool_switch(&import_asterix_network_ignore_future_ts_),
         "keeps target reports with future timestamps during the ASTERIX network import, skips the future timestamp check")
        ("import_asterix_network_replay_file", po::value<std::string>(&import_asterix_network_replay_file_),
         "simulates live input by replaying the given IOSS-framed ASTERIX recordings simultaneously "
         "via UDP to a configured network line, e.g. '/data/file1.ff;/data/file2.ff'")
        ("import_asterix_network_replay_speed", po::value<float>(&import_asterix_network_replay_speed_),
         "replay speed factor during ASTERIX network replay, 1.0 replays in recorded time")
        ("import_asterix_network_replay_line", po::value<std::string>(&import_asterix_network_replay_line_),
         "network line the replayed data is sent to, L1..L4")
        ("import_asterix_network_replay_stop_at_end", po::bool_switch(&import_asterix_network_replay_stop_at_end_),
         "stops the ASTERIX network import when the replay file ends")
        ("asterix_framing", po::value<std::string>(&asterix_framing),
         "sets ASTERIX framing, e.g. 'none', 'ioss', 'ioss_seq', 'rff', the configured value is used if not set")
        ("asterix_decoder_cfg", po::value<std::string>(&asterix_decoder_cfg),
         "sets the ASTERIX decoder configuration as JSON string, e.g. ''{\"10\":{\"edition\":\"0.31\"}}''"
         " (including one pair of single quotes)")
        ("import_asterix_parameters", po::value<std::string>(&import_asterix_parameters_),
         "ASTERIX import parameters as JSON string, e.g. ''{\"filter_modec_active\": true,\"filter_modec_max\": 50000.0,\"filter_modec_min\": -10000.0}'' (including one pair of single quotes)")
        ("import_gps_trail", po::value<std::string>(&import_gps_trail_filename_),
         "imports a GPS trail NMEA file with the given filename, e.g. '/data/file2.txt'")
        ("import_gps_parameters", po::value<std::string>(&import_gps_parameters_),
         "GPS trail import parameters as JSON string, e.g. ''{\"callsign\": \"ENTRPRSE\", \"ds_name\": \"GPS Trail\", \"ds_sac\": 0, \"ds_sic\": 0, \"mode_3a_code\": 961, \"set_callsign\": true, \"set_mode_3a_code\": true, \"set_target_address\": true, \"target_address\": 16702992, \"tod_offset\": 0.0}'' (including one pair of single quotes)")
        ("import_sectors_json", po::value<std::string>(&import_sectors_filename_),
         "imports an exported sectors JSON file with the given filename, e.g. '/data/sectors.json'")
        ("list_contexts", po::bool_switch(&list_contexts_),
         "lists all available data contexts and exits")
        ("set_context", po::value<std::string>(&set_context_name_),
         "sets the active data context, e.g. 'Test'")
        ("calculate_radar_plot_positions", po::bool_switch(&calculate_radar_plot_positions_),
         "runs the Calculate Radar Plot Positions task")
        ("calculate_artas_tr_usage", po::bool_switch(&calculate_artas_tr_usage_), "associates target reports based on the ARTAS track usage")
        ("reconstruct_references", po::bool_switch(&reconstruct_references_),
         "runs the Reconstruct References task (references from sensor and tracker data)")
        ("reconstruct_references_cfg", po::value<std::string>(&reconstruct_references_cfg_),
         "reconstructor configuration as JSON string, e.g. ''{\"current_reconstructor_str\": \"Scoring + UMKalman\"}''")
        ("analyze_data_source", po::value<std::string>(&analyze_data_source_ds_type_),
         "analyzes the data sources of the given DSType, 'MLAT', 'ADSB' or 'SMR'")
        ("analyze_parameters", po::value<std::string>(&analyze_data_source_cfg_),
         "analyze data source parameters as JSON string, e.g. ''{\"line_id_tst\": 0, \"cell_size_m\": 50.0, \"inspector_settings\": {\"MLATCoverageInspector\": {\"pd_method_int\": 1}}}'' (including one pair of single quotes)")
        ("load_data", po::bool_switch(&load_data_), "loads the data into the Views after the start")
        ("export_view_points_report", po::value<std::string>(&export_view_points_report_filename_),
         "exports the view points report after the start to the given filename, e.g. '/data/db2/report.tex'")
        ("evaluate", po::bool_switch(&evaluate_), "runs the evaluation")
        ("evaluation_parameters", po::value<std::string>(&evaluation_parameters_),
         "evaluation parameters as JSON string, e.g. ''{\"current_standard\": \"test\", \"dbcontent_name_ref\": \"CAT062\", \"dbcontent_name_tst\": \"CAT020\"}'' (including one pair of single quotes)")
        ("evaluate_run_filter", po::bool_switch(&evaluate_run_filter_), "runs the evaluation filter before the evaluation")
        
        ("export_report", po::value<std::string>(&export_report_name_), "name of the report to export, e.g. 'EUROCAE ED-87E Evaluation', as PDF if no export mode is given")
        ("export_report_directory", po::value<std::string>(&export_report_directory_), "export directory, e.g. '/data/report2/'")
        ("export_report_mode", po::value<std::string>(&export_report_mode_), "export mode, one of 'DocX', 'JSON', 'Latex', 'PDF'")
        
         ("no_cfg_save", po::bool_switch(&no_config_save_), "does not save the configuration on quit")
        ("open_rt_cmd_port", po::bool_switch(&open_rt_cmd_port_), "opens the runtime command port (default 27960)")
        ("enable_event_log", po::bool_switch(&enable_event_log_), "collects warnings and errors in the event log")
        ("quit", po::bool_switch(&quit_), "quits after all previous steps are finished")
        ("no_highdpi", "disables Qt high-DPI scaling (fixes double-sized UI on some systems)")
        ("bundled_font", po::value<float>(&bundled_font_size_),
         "uses the bundled Ubuntu font at the given point size, e.g. '11' for reproducible screenshots")
        ;

    // add hidden options
    hidden_options.add_options()
        ("assert", po::bool_switch(&do_assert_), "")
        ("throw", po::bool_switch(&do_throw_), "")
        ("numerical_crash", po::bool_switch(&do_numerical_crash_), "")
        ("segfault", po::bool_switch(&do_segfault_), "")
        ("stray_window", po::bool_switch(&do_stray_window_), "") // shows a message box, for the headless guard
        ("sensor_status_hack", po::bool_switch(&do_sensor_status_hack_), "")
        // main-thread stall self-reporting (see main_thread_stall in main.cpp):
        // diagnostic, so opt-in
        ("stall_watchdog", po::bool_switch(&stall_watchdog_), "")
        ;

    // Print full command line for debugging
    cout << "COMPASSClient: command line: ";
    for (int i = 0; i < argc; ++i) {
        cout << "'" << argv[i] << "'";
        if (i < argc - 1) cout << " ";
    }
    cout << endl;

    try
    {
        po::options_description all_options;
        all_options.add(desc).add(hidden_options);

        po::variables_map vm;
        po::store(po::parse_command_line(argc, argv, all_options), vm);
        po::notify(vm);

        if (vm.count("help"))
        {
            cout << desc << "\n";
            quit_requested_ = true;
            return;
        }
    }
    catch (exception& e)
    {
        cout << "COMPASSClient: unable to parse command line parameters: " 
         << string(e.what()) << "\n";
        quit_requested_ = true;
        return;
    }

    // headless: without a quit at the end or a command port, nothing would ever end the run
    if (headless_ && !quit_ && !open_rt_cmd_port_ && !list_contexts_)
    {
        cerr << "COMPASSClient: --headless requires --quit or --open_rt_cmd_port" << endl;
        quit_requested_ = true;
        exit_code_      = ExitCodeError;
        return;
    }

    // the GL capabilities need a GL context, which headless has none of
    if (!headless_)
    {
        const osgEarth::Capabilities& caps = osgEarth::Registry::instance()->capabilities();

        std::cout << "--- osgEarth Runtime Capabilities ---" << std::endl;
        std::cout << "Vendor:   " << caps.getVendor() << std::endl;
        std::cout << "Renderer: " << caps.getRenderer() << std::endl;
        std::cout << "Version:  " << caps.getVersion() << std::endl;

        if (caps.isCoreProfile())
        {
            std::cout << "Profile:  CORE (GL3+)" << std::endl;
        }
        else
        {
            std::cout << "Profile:  COMPATIBILITY / LEGACY" << std::endl;
        }

        std::cout << "GLSL Version: " << caps.getGLSLVersion() << std::endl;
    }

    checkAndSetupConfig();

    // check if more than 1 ASTERIX import operations are defined
    unsigned int import_count = 0;

    if (do_assert_)
        traced_assert(!do_assert_);

    if (do_throw_)
        throw std::runtime_error("error of interest");

    if (do_numerical_crash_)
    {
        int crash = 0/0;  // Integer division by zero
        double crash2 = std::sqrt(-1.0);  // NaN
        double crash3 = std::log(0.0);    // -Infinity
    }

    if (do_segfault_)
    {
        int* ptr = nullptr;
        *ptr = 42;  // Classic segfault
    }

    if (do_stray_window_)
        QMessageBox::information(nullptr, "Stray Window", "Test of the stray window guard");

    if (import_asterix_network_) import_count++;
    if (!import_asterix_filename_.empty()) import_count++;
    if (!import_asterix_filenames_.empty()) import_count++;
    if (!import_asterix_pcap_filename_.empty()) import_count++;
    if (!import_asterix_pcap_filenames_.empty()) import_count++;

    if (import_count > 1)
    {
        logerr << "unable run multiple ASTERIX import operations at the same time";
        return;
    }

    //    if (quit_requested_)
    //        return;

}

/**
 * Creates the application, queues the command line steps as runtime commands and runs the event loop.
 * Returns the exit code of the process.
 */
int Client::run()
{
    // #define TBB_VERSION_MAJOR 4

    int num_threads = 0;

#if TBB_VERSION_MAJOR <= 2020

    // in appimage

    num_threads = tbb::task_scheduler_init::default_num_threads();;

    loginf << "started with " << num_threads << " threads (tbb old)";
    tbb::task_scheduler_init init {num_threads};

#else
    num_threads = oneapi::tbb::info::default_concurrency();

    tbb::global_control global_limit(tbb::global_control::max_allowed_parallelism, num_threads);

    loginf << "started with " << num_threads << " threads";
#endif

    loginf << "qt ideal thread count " << QThread::idealThreadCount()
           << " max thread count " << QThreadPool::globalInstance()->maxThreadCount()
           << " setting num_threads " << num_threads;

    QThreadPool::globalInstance()->setMaxThreadCount(num_threads);

    //axThreadCount() is QThread::idealThreadCount().

    //    unsigned int data_size = 10e6;
    //    tbb::parallel_for(uint(0), data_size, [&](unsigned int cnt) {
    //        double x = 0;

    //        for (unsigned int cnt2=1; cnt2 < data_size * data_size; ++ cnt2)
    //            x += (data_size * cnt) % cnt2;

    //        loginf << x;
    //    });

    // Enable High DPI support
    QGuiApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);

    std::unique_ptr<QSplashScreen> splash;
    boost::posix_time::ptime start_time;

    // Fusion respects palette colors uniformly across distros and renders
    // checkbox/radio/slider indicators correctly under the dark palette.
    // Headless too: needs no display and keeps report figures as in the GUI on all platforms.
    QApplication::setStyle(QStyleFactory::create("Fusion"));

    if (!headless_)
    {
        QPixmap logo_pixmap(Files::getImageFilepath("compass_client.png").c_str());
        logo_pixmap = logo_pixmap.scaledToWidth(500, Qt::SmoothTransformation);
        const int padding = 12;
        QPixmap pixmap(logo_pixmap.width() + 2 * padding, logo_pixmap.height() + 2 * padding);
        pixmap.fill(Qt::white);
        {
            QPainter painter(&pixmap);
            painter.drawPixmap(padding, padding, logo_pixmap);
            painter.setPen(QPen(QColor(120, 120, 120), 1));
            painter.drawRect(0, 0, pixmap.width() - 1, pixmap.height() - 1);
        }
        splash.reset(new QSplashScreen(pixmap));
        splash->show();

        start_time = boost::posix_time::microsec_clock::local_time();

        while ((boost::posix_time::microsec_clock::local_time() - start_time).total_milliseconds() < 50)
        {
            QCoreApplication::processEvents();
        }
    }

    if (open_rt_cmd_port_)
    {
        RTCommandManager::open_port_ = true; // has to be done before COMPASS ctor is called
    }

    loginf << "creating COMPASS instance...";

    try
    {
        root_.reset(new CompassRoot(*config_manager_, app_hooks_));
        compass_ = &root_->compass();

        if (!headless_)
            applyDarkMode(compass_->appState().darkMode());

        // headless: always the bundled font, so the text in exported figures does not depend on the system
        if (headless_ && bundled_font_size_ <= 0)
            bundled_font_size_ = 9; // the Windows default

        // make system your application font (applies to all widgets)
        if (Utils::System::appDir() != nullptr || bundled_font_size_ > 0)
        {
            QFont system_font = QFontDatabase::systemFont(QFontDatabase::GeneralFont);

            // --bundled_font: the Ubuntu font shipped in data/fonts/ubuntu at a fixed size,
            // independent of the desktop settings
            qreal   bundled_font_point_size = bundled_font_size_;
            QString font_dir = QString::fromStdString(Utils::Files::getFontFilepath("ubuntu/", false));

#ifdef _WIN32
            // Windows: the Ubuntu font shipped in data/fonts/ubuntu, so COMPASS looks as on Linux,
            // at the size of the Windows UI font (9 pt by default, follows the Windows text size)
            if (bundled_font_point_size <= 0)
                bundled_font_point_size = system_font.pointSizeF();
            font_dir = QString::fromStdString(system_install_path_ + "data/fonts/ubuntu/");
#endif

            if (bundled_font_point_size > 0)
            {
                bool fonts_loaded = true;

                for (const char* file : { "Ubuntu-R.ttf", "Ubuntu-B.ttf", "Ubuntu-RI.ttf", "Ubuntu-BI.ttf" })
                {
                    if (QFontDatabase::addApplicationFont(font_dir + file) < 0)
                    {
                        logwrn << "could not load font '" << (font_dir + file).toStdString() << "'";
                        fonts_loaded = false;
                    }
                }

                if (fonts_loaded)
                {
                    system_font = QFont("Ubuntu");
                    system_font.setPointSizeF(bundled_font_point_size);
                }
            }

            system_font.setPointSizeF(system_font.pointSizeF() * compass_->appState().settings().app_font_scale);
            setFont(system_font);
        }

        root_->init(); //here everything created in compass instance should be available

        compass_->projectionManager().test();
    }
    catch(const std::exception& e)
    {
        logerr << "creating COMPASS instance failed: " << e.what();
        quit_requested_ = true;
        System::printBacktrace();

        return ExitCodeError;
    }
    catch(...)
    {
        logerr << "creating COMPASS instance failed: unknown error";
        quit_requested_ = true;
        return ExitCodeError;
    }

    loginf << "created COMPASS instance";

    if (expert_mode_)
        compass_->appState().expertMode(true);

    if (do_sensor_status_hack_)
        compass_->appState().sensorStatusTimeHack(do_sensor_status_hack_);

    MainWindow* main_window = nullptr;

    if (headless_)
    {
        loginf << "running headless";

        // no user to answer: tasks run with their defaults, as in a runtime command
        compass_->appState().allowUserInteractions(false);
    }
    else
    {
        main_window = &root_->mainWindow();
        main_window->init();
        splash->raise();

        start_time = boost::posix_time::microsec_clock::local_time();
        while ((boost::posix_time::microsec_clock::local_time() - start_time).total_milliseconds()
                < 10)
        {
            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
            QThread::msleep(1);
        }

        main_window->show();
        splash->raise();

        start_time = boost::posix_time::microsec_clock::local_time();
        while ((boost::posix_time::microsec_clock::local_time() - start_time).total_milliseconds()
                < 10)
        {
            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
            QThread::msleep(1);
        }

        splash->finish(main_window);
    }

    if (list_contexts_)
    {
        auto& ctx_man = compass_->dbContextManager();
        string active = ctx_man.hasActiveContext() ? ctx_man.activeContextName() : "";

        cout << "Available contexts:" << endl;
        for (const auto& name : ctx_man.contextNames())
        {
            cout << "  " << name;
            if (name == active)
                cout << "  (active)";
            cout << endl;
        }
        return 0;
    }

    if (set_context_name_.size())
    {
        auto& ctx_man = compass_->dbContextManager();

        if (!ctx_man.hasContext(set_context_name_))
        {
            cerr << "Context '" << set_context_name_ << "' does not exist" << endl;
            return ExitCodeError;
        }

        ctx_man.setActiveContext(set_context_name_);
        loginf << "set active context to '" << set_context_name_ << "'";
    }

    RTCommandManager& rt_man = compass_->rtCommandManager();

    if (no_config_save_)
    {
        if (main_window)
            main_window->disableConfigurationSaving(); // also disables its menu action
        else
            root_->disableConfigurationSaving();
    }

    try
    {
        if (create_new_db_filename_.size())
            rt_man.addCommandFromConsole("create_db " + create_new_db_filename_);

        if (open_db_filename_.size())
            rt_man.addCommandFromConsole("open_db " + open_db_filename_);

        if (import_data_sources_filename_.size())
            rt_man.addCommandFromConsole("import_data_sources " + import_data_sources_filename_);

        if (import_view_points_filename_.size())
            rt_man.addCommandFromConsole("import_view_points " + import_view_points_filename_);

        TaskManager& task_man = root_->taskManager();

        if (asterix_decoder_cfg.size())
            task_man.asterixImporterTask().asterixDecoderConfig(asterix_decoder_cfg);

        if (import_asterix_filename_.size())
        {
            string cmd = "import_asterix_file " + import_asterix_filename_;

            if (asterix_framing.size() && asterix_framing != "none")
                cmd += " --framing " + asterix_framing;

            if (import_asterix_file_line_.size())
                cmd += " --line " + import_asterix_file_line_;
            else
                cmd += " --line L1";

            if (import_asterix_date_.size())
                cmd += " --date " + import_asterix_date_;

            if (import_asterix_file_time_offset_.size())
                cmd += " --time_offset " + import_asterix_file_time_offset_;

            if (import_asterix_ignore_time_jumps_)
                cmd += " --ignore_time_jumps";

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_asterix_filenames_.size())
        {
            string cmd = "import_asterix_files '" + import_asterix_filenames_ + "'";

            if (asterix_framing.size())
                cmd += " --framing " + asterix_framing;

            if (import_asterix_file_line_.size())
                cmd += " --line " + import_asterix_file_line_;
            else
                cmd += " --line L1";

            if (import_asterix_date_.size())
                cmd += " --date " + import_asterix_date_;

            if (import_asterix_file_time_offset_.size())
                cmd += " --time_offset " + import_asterix_file_time_offset_;

            if (import_asterix_ignore_time_jumps_)
                cmd += " --ignore_time_jumps";

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_asterix_pcap_filename_.size())
        {
            string cmd = "import_asterix_pcap_file " + import_asterix_pcap_filename_;

            if (import_asterix_file_line_.size())
                cmd += " --line " + import_asterix_file_line_;
            else
                cmd += " --line L1";

            if (import_asterix_date_.size())
                cmd += " --date " + import_asterix_date_;

            if (import_asterix_file_time_offset_.size())
                cmd += " --time_offset " + import_asterix_file_time_offset_;

            if (import_asterix_ignore_time_jumps_)
                cmd += " --ignore_time_jumps";

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_asterix_pcap_filenames_.size())
        {
            string cmd = "import_asterix_pcap_files '" + import_asterix_pcap_filenames_ + "'";

            if (import_asterix_file_line_.size())
                cmd += " --line " + import_asterix_file_line_;
            else
                cmd += " --line L1";

            if (import_asterix_date_.size())
                cmd += " --date " + import_asterix_date_;

            if (import_asterix_file_time_offset_.size())
                cmd += " --time_offset " + import_asterix_file_time_offset_;

            if (import_asterix_ignore_time_jumps_)
                cmd += " --ignore_time_jumps";

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_asterix_network_)
        {
            string cmd = "import_asterix_network";

            if (import_asterix_network_time_offset_.size())
                cmd += " --time_offset " + import_asterix_network_time_offset_;

            if (import_asterix_network_max_lines_ != -1)
            {
                if (import_asterix_network_max_lines_ < 1 || import_asterix_network_max_lines_ > 4)
                    throw runtime_error(
                        "COMPASSClient: number of maximum network lines must be between 1 and 4");

                cmd += " --max_lines " + to_string(import_asterix_network_max_lines_);
            }

            if (import_asterix_network_ignore_future_ts_)
                cmd += " --ignore_future_ts";

            if (import_asterix_network_replay_file_.size())
            {
                cmd += " --replay_file '" + import_asterix_network_replay_file_ + "'";

                if (import_asterix_network_replay_speed_ != 1.0f)
                    cmd += " --replay_speed " + to_string(import_asterix_network_replay_speed_);

                if (import_asterix_network_replay_line_.size())
                    cmd += " --replay_line " + import_asterix_network_replay_line_;

                if (import_asterix_network_replay_stop_at_end_)
                    cmd += " --replay_stop_at_end";
            }

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_gps_trail_filename_.size())
        {
            string cmd = "import_gps_trail --filename='" + import_gps_trail_filename_ + "'";
            if (!import_gps_parameters_.empty())
                cmd += " --config='" + jsonParam2RTCommandString(import_gps_parameters_) + "'";

            rt_man.addCommandFromConsole(cmd);
        }

        if (import_sectors_filename_.size())
            rt_man.addCommandFromConsole("import_sectors_json " + import_sectors_filename_);

        if (calculate_radar_plot_positions_)
            rt_man.addCommandFromConsole("calculate_radar_plot_positions");

        if (calculate_artas_tr_usage_)
            rt_man.addCommandFromConsole("calculate_artas_tr_usage");

        if (reconstruct_references_)
        {
            string cmd = "reconstruct_references";
            if (!reconstruct_references_cfg_.empty())
                cmd += " --config='" + jsonParam2RTCommandString(reconstruct_references_cfg_) + "'";
            rt_man.addCommandFromConsole(cmd);
        }

        if (load_data_)
            rt_man.addCommandFromConsole("load_data");

        if (export_view_points_report_filename_.size())
            rt_man.addCommandFromConsole("export_view_points_report " +
                                         export_view_points_report_filename_);

        if (evaluate_)
        {
            string cmd = "evaluate";

            if (evaluate_run_filter_)
                cmd += " --run_filter";
            if (!evaluation_parameters_.empty())
                cmd += " --config='" + jsonParam2RTCommandString(evaluation_parameters_) + "'";

            rt_man.addCommandFromConsole(cmd);
        }

        if (!analyze_data_source_ds_type_.empty())
        {
            string cmd = "analyze_data_source --ds_type " + analyze_data_source_ds_type_;
            if (!analyze_data_source_cfg_.empty())
                cmd += " --config='" + jsonParam2RTCommandString(analyze_data_source_cfg_) + "'";
            rt_man.addCommandFromConsole(cmd);
        }

        if (export_report_name_.size())
        {
            if (export_report_mode_ == "PDF" && !compass_->appState().pdflatexFound())
                throw runtime_error("Cannot export as PDF: pdflatex not installed");

            string cmd = "export_report --report '"+export_report_name_+"'";

            if (export_report_directory_.size())
                cmd += " --dir "+export_report_directory_;

            cmd += " --mode "+export_report_mode_; // default value PDF always set

            rt_man.addCommandFromConsole(cmd);
        }

        if (quit_)
            rt_man.addCommandFromConsole("quit");

        rt_man.startCommandProcessing();

        // finally => set compass as running
        compass_->appState().phase(AppPhase::Running);
    }
    catch (exception& e)
    {
        logerr << "error: " << e.what();
        return ExitCodeError;
    }

    return exec();
}

Client::~Client()
{
    logdbg;
}

static std::string describeNotifyContext(QObject* receiver, QEvent* event)
{
    std::string class_name = "<null receiver>";
    std::string object_name;
    if (receiver && receiver->metaObject())
    {
        class_name = receiver->metaObject()->className();
        object_name = receiver->objectName().toStdString();
    }

    std::string event_name = "<null event>";
    int event_type_int = -1;
    if (event)
    {
        event_type_int = static_cast<int>(event->type());
        const char* key = QMetaEnum::fromType<QEvent::Type>().valueToKey(event_type_int);
        event_name = key ? key : "User/Unknown";
    }

    std::ostringstream oss;
    oss << "receiver " << class_name;
    if (!object_name.empty())
        oss << " ('" << object_name << "')";
    if (auto* dbc = dynamic_cast<DBContent*>(receiver))
        oss << " dbcontent '" << dbc->name() << "'";
    oss << " event " << event_name << " (" << event_type_int << ")";
    return oss.str();
}

bool Client::notify(QObject* receiver, QEvent* event)
{
    crash_breadcrumbs::record(receiver, event);

    if (headless_ &&
        event &&
        event->type() == QEvent::Show &&
        receiver &&
        receiver->isWidgetType() &&
        static_cast<QWidget*>(receiver)->isWindow())
        strayWindowShown(static_cast<QWidget*>(receiver));

    try
    {
        return QApplication::notify(receiver, event);
    }
    catch (exception& e)
    {
        std::string msg = "Unhandled exception '" + std::string(e.what()) + "' | "
                          + describeNotifyContext(receiver, event);

        // the stack trace of the assertion is taken here, after the unwinding: add the one of the throw
        const std::string site = stacktrace_format::throwSite(dynamic_cast<const void*>(&e));
        if (!site.empty())
            msg += "\n\nStacktrace at throw site:\n" + site;

        traced_assert_msg(false, msg.c_str());
    }
    catch (...)
    {
        std::string msg = "Unhandled unknown exception | "
                          + describeNotifyContext(receiver, event);
        traced_assert_msg(false, msg.c_str());
    }
    return false;
}

/**
 * Headless: a window is shown, e.g. a dialog on a code path that was missed. It would wait for a user who is
 * not there => logs the window and ends the process with a dedicated exit code.
 */
void Client::strayWindowShown(QWidget* window)
{
    std::string text;
    if (auto* box = qobject_cast<QMessageBox*>(window))
        text = box->text().toStdString();

    // one string: the error stream flushes after its first value
    const std::string msg = "window shown in headless mode, aborting: class '"
                          + std::string(window->metaObject()->className())
                          + "' title '" + window->windowTitle().toStdString() + "'"
                          + (text.empty() ? std::string() : " text '" + text + "'");
    logerr << msg;

    System::printBacktrace();

    std::fflush(stdout);
    std::fflush(stderr);

    std::_Exit(ExitCodeStrayWindow);
}

bool Client::quitRequested() const { return quit_requested_; }

COMPASS& Client::compass()
{
    traced_assert(compass_);
    return *compass_;
}

void Client::applyDarkMode(bool dark)
{
    Utils::Files::IconProvider::setDarkMode(dark);

    if (!dark)
    {
        // Restore the Fusion light palette via standardPalette() rather than
        // a runtime capture. QApplication::setPalette() only propagates the
        // roles set in the incoming palette's resolveMask; a captured startup
        // palette has a sparse mask (only the roles Fusion happens to
        // initialize explicitly), so the rest of the dark roles set on the
        // toggle-on path leak through and "switch back to light" does
        // nothing for those widgets. standardPalette() returns a fully
        // resolved light palette, so every role flips back. Repro requires
        // the AppImage's bundled Qt - the system Qt used in local builds
        // resolves more of the startup palette by default.
        QApplication::setPalette(app_palette::light());
        qApp->setStyleSheet(QString());
        return;
    }

    QPalette dark_pal;
    // Window drives Fusion's indicator/frame outlines via
    // Window.darker(140).lighter(110). Higher value → brighter borders.
    dark_pal.setColor(QPalette::Window, QColor(95, 95, 95));
    dark_pal.setColor(QPalette::WindowText, Qt::white);
    dark_pal.setColor(QPalette::Base, QColor(25, 25, 25));
    dark_pal.setColor(QPalette::AlternateBase, QColor(53, 53, 53));
    dark_pal.setColor(QPalette::ToolTipBase, Qt::white);
    dark_pal.setColor(QPalette::ToolTipText, Qt::white);
    dark_pal.setColor(QPalette::Text, Qt::white);
    dark_pal.setColor(QPalette::Button, QColor(75, 75, 75));
    dark_pal.setColor(QPalette::ButtonText, Qt::white);
    dark_pal.setColor(QPalette::BrightText, Qt::red);
    dark_pal.setColor(QPalette::Link, QColor(42, 130, 218));
    dark_pal.setColor(QPalette::Highlight, QColor(42, 130, 218));
    dark_pal.setColor(QPalette::HighlightedText, Qt::black);

    // Fusion derives indicator/frame borders from these roles. Without explicit
    // values they collapse onto Window and checkbox/radio borders disappear.
    dark_pal.setColor(QPalette::Light,    QColor(95, 95, 95));
    dark_pal.setColor(QPalette::Midlight, QColor(80, 80, 80));
    dark_pal.setColor(QPalette::Mid,      QColor(120, 120, 120));
    dark_pal.setColor(QPalette::Dark,     QColor(35, 35, 35));
    dark_pal.setColor(QPalette::Shadow,   QColor(20, 20, 20));

    dark_pal.setColor(QPalette::Disabled, QPalette::Window, dark_pal.window().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::WindowText, dark_pal.windowText().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::Base, dark_pal.base().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::AlternateBase, dark_pal.alternateBase().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::Text, dark_pal.text().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::Button, dark_pal.button().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::ButtonText, dark_pal.buttonText().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::BrightText, dark_pal.brightText().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::Link, dark_pal.link().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::Highlight, dark_pal.highlight().color().darker());
    dark_pal.setColor(QPalette::Disabled, QPalette::HighlightedText, dark_pal.highlightedText().color().darker());

    QApplication::setPalette(dark_pal);

    // Fusion paints the menu background as Base.lighter(108) and separators as a
    // fixed translucent black, which vanishes on the dark Base => lighter Base for
    // menus only. Must stay above Window.darker(160) (menu frame) to keep the frame
    // visible. Set after the app palette, since QApplication::setPalette() clears
    // class-specific palettes (which also resets this on the light path).
    QPalette menu_pal = dark_pal;
    menu_pal.setColor(QPalette::Base, QColor(65, 65, 65));
    QApplication::setPalette(menu_pal, "QMenu");

    qApp->setStyleSheet("QToolTip { color: #ffffff; background-color: #2a2a2a; border: 1px solid white; }");
}

void Client::checkAndSetupConfig()
{
    // check if basic configuration works
    try
    {
        cout << "COMPASSClient: setting directory paths" << endl;

        system_install_path_ = SYSTEM_INSTALL_PATH;

#if USE_EXPERIMENTAL_SOURCE == true
        cout << "COMPASSClient: includes experimental features" << endl;

        const char* appdir = Utils::System::appDir();
        if (appdir)
        {
            cout << "COMPASSClient: assuming fuse environment in '" << appdir << "'" << endl;
            assert(appdir);
            assert(Files::directoryExists(appdir));

            system_install_path_ = string(appdir) + "/compass/";

            cout << "COMPASSClient: set install path to '" << system_install_path_ << "'" << endl;
            assert(Files::directoryExists(system_install_path_));

            osgDB::FilePathList path_list;

            //path_list.push_back("$ORIGIN/appdir/lib");
            path_list.push_back("$ORIGIN/lib");
            path_list.push_back("lib");

            osgDB::Registry::instance()->setLibraryFilePathList(string(appdir) + "/lib");

            string gdal_path = string(appdir) + "/compass/data/gdal";
            CPLSetConfigOption("GDAL_DATA", gdal_path.c_str());

            // proj.db of the package: the bundled PROJ cannot read the database of a different PROJ
            // version, e.g. on the host system => null SRS in osgEarth. PROJ < 9.1 reads PROJ_LIB.
            string proj_path = string(appdir) + "/proj";
            qputenv("PROJ_DATA", proj_path.c_str());
            qputenv("PROJ_LIB", proj_path.c_str());

#ifdef _WIN32
            // no OSGEARTH_DEFAULT_FONT here: osgEarth reads it when its DLL loads, before main. Its
            // attempt with arial.ttf then fails ("Error reading file arial.ttf"), harmless: the
            // geographic view sets times.ttf as default font (GeographicViewRenderWidget)
#endif
        }
#endif

        checkNeededActions();

        performNeededActions();

        if (quit_requested_)
            return;

        cout << "COMPASSClient: opening simple config file at '" << HOME_CONF_DIRECTORY + "main.conf'"
             << endl;

        SimpleConfig config("config.json");
        assert(config.existsId("version"));
        assert(config.existsId("configuration_path"));
        assert(config.existsId("save_config_on_exit"));
        assert(config.existsId("log_properties_file"));
        assert(config.existsId("save_config_on_exit"));

        if (override_cfg_path_.size())
        {
            cout << "COMPASSClient: overriding config path to '" << override_cfg_path_ + "'" << endl;

            CURRENT_CONF_DIRECTORY = HOME_CONF_DIRECTORY + override_cfg_path_ + "/";
        }
        else
            CURRENT_CONF_DIRECTORY = HOME_CONF_DIRECTORY + config.getString("configuration_path") + "/";

        cout << "COMPASSClient: current configuration path is '" << CURRENT_CONF_DIRECTORY + "'"
             << endl;

        string log_config_path = HOME_CONF_DIRECTORY + config.getString("log_properties_file");
        Files::verifyFileExists(log_config_path);

        const std::string& log_file = Logger::logFilePath(HOME_LOG_DIRECTORY);

        cout << "COMPASSClient: initializing logger using '" << log_config_path << "', log file '"
             << log_file << "'" << endl;
        Logger::getInstance().init(log_config_path, enable_event_log_, log_file);

        loginf << "startup version " << VERSION;
        string config_version = config.getString("version");
        loginf << "configuration version " << config_version;

        // display scaling info for later issue analysis
        loginf << "qt version " << qVersion()
               << " platform " << QGuiApplication::platformName().toStdString()
               << " high dpi scaling "
               << (QCoreApplication::testAttribute(Qt::AA_DisableHighDpiScaling) ? "disabled" : "enabled");

        for (const QScreen* screen : QGuiApplication::screens())
            loginf << "screen " << screen->name().toStdString()
                   << " geometry " << screen->geometry().width() << "x" << screen->geometry().height()
                   << " device pixel ratio " << screen->devicePixelRatio()
                   << " logical dpi " << screen->logicalDotsPerInch()
                   << " physical dpi " << screen->physicalDotsPerInch()
                   << " physical size mm " << screen->physicalSize().width() << "x" << screen->physicalSize().height()
                   << (screen == QGuiApplication::primaryScreen() ? " primary" : "");

        config_manager_ = std::make_unique<ConfigurationManager>();
        config_manager_->init(config.getString("main_configuration_file"));

        if (import_asterix_parameters_.size())
        {
            loginf << "overriding ASTERIX import parameters";
            using namespace nlohmann;

            try {
                json json_config = json::parse(import_asterix_parameters_);

                traced_assert(config_manager_->hasRootConfigJSON(
                    "COMPASS", "COMPASS0"));
                auto& compass_json = config_manager_->getRootConfigJSON("COMPASS", "COMPASS0").json();

                auto* task_man_ptr = Configuration::findSubConfigEntry(
                    compass_json, "TaskManager", "TaskManager0");
                traced_assert(task_man_ptr);

                auto* task_ptr = Configuration::findSubConfigEntry(
                    *task_man_ptr, "ASTERIXImportTask", "ASTERIXImportTask0");
                traced_assert(task_ptr);
                auto& task_params = (*task_ptr)[Configuration::ParameterSection];

                for (auto& [key, val] : json_config.items())
                    task_params[key] = val;
            }
            catch (exception& e)
            {
                logerr << "JSON parse error in '" << import_asterix_parameters_ << "'";
                throw e;
            }
        }

    }
    catch (exception& ex)
    {
        logerr << "caught exception '" << ex.what() << "'";
        //logerr.flush();
        // traced_assert(false);

        quit_requested_ = true;
        return;
    }
    catch (...)
    {
        logerr << "caught exception";
        //logerr.flush();
        // traced_assert(false);

        quit_requested_ = true;
        return;
    }
}

void Client::checkNeededActions()
{
    cout << "COMPASSClient: SAVE CONFIG: " << (no_config_save_ ? "NO" : "YES") << std::endl;
    cout << "COMPASSClient: checking if compass home directory exists ... ";

    bool home_subdir_exists = Files::directoryExists(HOME_SUBDIRECTORY);

    if (home_subdir_exists)
        cout << " yes" << endl;
    else
    {
        cout << " no" << endl;

        cout << "COMPASSClient: complete copy into compass home directory needed";
        config_and_data_copy_wanted_ = true;

        return;
    }

    // home subdir exists
    cout << "COMPASSClient: checking if old compass config exists ... ";

    bool old_cfg_exists = Files::fileExists(HOME_SUBDIRECTORY + "conf/config.json");

    if (old_cfg_exists) // complete delete needed
    {
        cout << " yes" << endl;

        cout << "COMPASSClient: complete delete of compass home directory needed";

        home_subdir_deletion_wanted_ = true;
        config_and_data_copy_wanted_ = true;

        return;
    }
    else
        cout << " no" << endl;

    // home subdir exists, no old config exists
    cout << "COMPASSClient: checking if current compass config exists ... ";

    bool current_cfg_subdir_exists = Files::directoryExists(HOME_SUBDIRECTORY)
                                     && Files::directoryExists(HOME_VERSION_SUBDIRECTORY);

    if (current_cfg_subdir_exists)
    {
        cout << " yes" << endl;

        SimpleConfig config("config.json");
        string config_version;

        if (config.existsId("version"))
            config_version = config.getString("version");

        if (String::compareVersions(VERSION, config_version) != 0)
            cerr << "COMPASSClient: app version '" << VERSION << "' config version " << config_version << "'" << endl;

        assert(String::compareVersions(VERSION, config_version) == 0);  // must be same
        return; // nothing to do
    }
    else
    {
        cout << " no" << endl;

        cout << "COMPASSClient: complete copy into compass home directory needed";
        config_and_data_copy_wanted_ = true;

        return;
    }
}

void Client::performNeededActions()
{
    if (home_subdir_deletion_wanted_)  // version so old it should be deleted before
    {
        // headless: nobody to confirm the deletion
        if (headless_)
        {
            cerr << "COMPASSClient: the previous configuration and data in '~/.compass' must be deleted,"
                 << " start COMPASS once with a user interface or delete the folder" << endl;
            quit_requested_ = true;
            exit_code_      = ExitCodeError;
            return;
        }

        if (QuestionDialog::ask(nullptr, "Delete Previous Configuration & Data",
                "Complete deletion of the previous configuration and data is required. This will delete"
                " the folder '~/.compass'. Do you want to continue?"))
        {
            cout << "COMPASSClient: config & data delete confirmed, deleting" << endl;

            deleteCompleteHomeSubDir();
        }
        else
        {
            cout << "COMPASSClient: required config & data delete denied" << endl;
            quit_requested_ = true;
            return;
        }
    }

    if (config_and_data_copy_wanted_)
    {
        cout << "COMPASSClient: copying current config & data" << endl;

        copyConfigurationAndData();
    }

}

void Client::deleteCompleteHomeSubDir()
{
    if (!Files::directoryExists(HOME_SUBDIRECTORY))
        throw runtime_error("COMPASSClient: unable to delete directory'" + HOME_SUBDIRECTORY +
                            "'");

    Files::deleteFolder(HOME_SUBDIRECTORY);

    assert(!Files::directoryExists(HOME_SUBDIRECTORY));
}

void Client::copyConfigurationAndData()
{
    if (!Files::directoryExists(system_install_path_))
        throw runtime_error("COMPASSClient: unable to locate system installation files at '" +
                            system_install_path_ + "'");

    if (!Files::directoryExists(OSGEARTH_CACHE_SUBDIRECTORY))
    {
        cout << "COMPASSClient: creating GDAL cache directory '" << OSGEARTH_CACHE_SUBDIRECTORY
             << "'";
        Files::createMissingDirectories(OSGEARTH_CACHE_SUBDIRECTORY);
        assert(Files::directoryExists(OSGEARTH_CACHE_SUBDIRECTORY));
    }

    cout << "COMPASSClient: copying files from system installation from '" << system_install_path_
         << "' to '" << HOME_VERSION_SUBDIRECTORY << "' ... ";

    if (!Files::copyRecursively(system_install_path_, HOME_VERSION_SUBDIRECTORY))
        throw runtime_error("COMPASSClient: copying files from system installation from '" +
                            system_install_path_ + "' to '" + HOME_VERSION_SUBDIRECTORY + " failed");

    cout << " done" << endl;
}

//void Client::copyConfiguration()
//{
//    string system_conf_path = system_install_path_ + "conf/";
//    string home_conf_path = HOME_SUBDIRECTORY + "conf/";

//    cout << "COMPASSClient: reset config from from '" << system_conf_path << "' to '"
//         << home_conf_path << "' ... ";

//    if (!Files::copyRecursively(system_conf_path, home_conf_path))
//        throw runtime_error("COMPASSClient: reset config from from '" + system_conf_path + "' to '" +
//                            home_conf_path + "' failed");

//    cout << " done" << endl;
//}
