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

#include "mainwindow.h"
#include "app_commands.h"
#include "client.h"
#include "compassroot.h"
#include "compass.h"
#include "appui.h"
#include "configurationmanager.h"
#include "db_context_conflict_dialog.h"
#include "db_context_merge_dialog.h"
#include "db_context_copy_dialog.h"
#include "db_context_create_dialog.h"
#include "db_context_delete_dialog.h"
#include "db_context_edit_dialog.h"
#include "dbcontent/dbcontentmanager.h"
#include "dbcontent/dbcontent.h"
#include "dbcontent/dbcontentdataengine.h"
#include "dbcontent/target/targetlistwidget.h"
#include "datasourcestoolwidget.h"
#include "datasourcesstatustoolwidget.h"
#include "dbcontent/db_content_edit_dialog.h"
#include "files.h"
#include "filtermanager.h"
#include "filtermanagerwidget.h"
#include "global.h"
#include "logger.h"
#include "msghandler.h"
#include "taskmanager.h"
#include "viewmanager.h"
#include "viewdeckmanager.h"
#include "loadprogressdisplay.h"
#include "viewpointsreportgenerator.h"
#include "viewpointsreportgeneratordialog.h"
#include "report/reportexportdialog.h"
#include "taskresult.h"
#include "dialogs.h"
#include "viewpointsimporttask.h"
#include "viewpointsimporttaskdialog.h"
#include "dbinterface.h"
#include "gpstrailimporttask.h"
#include "gpstrailimporttaskdialog.h"
#include "evaluationmanager.h"
#include "evaluationdialog.h"
#include "evaluationuiprovider.h"
#include "evaluationresultmenus.h"
#include "widgetobjectresolver.h"
#include "report/reportwidget.h"
#include "taskdefs.h"
#include "compass.h"
#include "db_context_manager.h"
#include "ui_test_common.h"
#include "ui_test_cmd.h"
#include "rtcommand_shell.h"
#include "rtcommand_registry.h"
#include "licensemanagerdialog.h"
#include "licensemanager.h"
#include "toolbox.h"
#include "toolboxwidget.h"
#include "viewdeck.h"
#include "viewpointswidget.h"
#include "taskresultswidget.h"

#include "asteriximporttask.h"
#include "asteriximporttaskdialog.h"

#include "radarplotpositioncalculatortask.h"
#include "radarplotpositioncalculatortaskdialog.h"
#include "createartasassociationstask.h"
#include "createartasassociationstaskdialog.h"
#include "reconstructortask.h"
#include "reconstructortaskdialog.h"
#include "reconstructorprogressdialog.h"
#include "asteriximportprogressdialog.h"
#include "createartasassociationsstatusdialog.h"
#include "analyzedatasourcetask.h"
#include "analyzedatasourcedialog.h"
#include "async.h"
#include "system.h"
#include "stringconv.h"

#include "logwidget.h"

#include <QApplication>
#include <QFileDialog>
#include <QCloseEvent>
#include <QFrame>
#include <QSettings>
#include <QStackedWidget>
#include <QLocale>
#include <QInputDialog>
#include <QLineEdit>
#include "questiondialog.h"
#include "dialogs.h"

#include <QMessageBox>
#include <QPushButton>
#include <QMenu>
#include <QMenuBar>
#include <QThread>
#include <QVBoxLayout>
#include <QLabel>
#include <QCheckBox>
#include <QTimer>
#include <QShortcut>

#include <sstream>

using namespace Utils;
using namespace std;

MainWindow::MainWindow(CompassRoot& root)
    : root_(root), compass_(root.compass())
{
    logdbg;

    QLocale::setDefault(QLocale::c());
    setLocale(QLocale::c());

    const char* appdir = Utils::System::appDir();
    if (appdir && compass_.appState().settings().disable_native_dialogs)
        QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs); // disable native

    setMinimumSize(QSize(compass_.appState().settings().min_app_width, compass_.appState().settings().min_app_height));

    QIcon ats_icon(Files::IconProvider::getIcon("ats.png"));
    setWindowIcon(ats_icon);  // for the glory of the empire

    // evaluation dialogs of the target list and the report's "Target Usage" menus
    eval_ui_provider_.reset(new EvaluationUIProvider(root_.evaluationManager()));

    //create ui
    createUI();

    // widget roots of the runtime command object paths (mainwindow, dialog, popup, last_view, ...)
    ui_object_resolver_.reset(new WidgetObjectResolver(*view_deck_manager_));
    compass_.setUIObjectResolver(ui_object_resolver_.get());

    installContextConflictHandling();
    installTaskDecisionHandling();
    installCriticalErrorHandling();

    auto& cmd_registry = rtcommand::RTCommandRegistry::instance();

    //init ui related commands (the other commands are registered by the composition root)
    ui_test::initUITestCommands(cmd_registry);

    cmd_registry.registerCommand<app_commands::RTCommandExportViewPointsReport>(root_); // needs the views
}

void MainWindow::init()
{
    QSettings settings("COMPASS", "Client");
    restoreGeometry(settings.value("MainWindow/geometry").toByteArray());

    if (settings.value("MainWindow/isFullScreen", false).toBool())
    {
        setWindowFlags(Qt::FramelessWindowHint);
        showMaximized();
        showFullScreen();
    }
    else
    {
        setWindowFlags(Qt::Window);
        restoreGeometry(settings.value("MainWindow/geometry").toByteArray());
        showNormal();
    }
}

MainWindow::~MainWindow()
{
    logdbg;

            // remember: this not called! insert deletes into closeEvent function
}

/**
 * Installs the dialogs deciding DB context conflicts (on DB open) and merges in the DB context manager.
 * Notice: the dialogs are shown without the wait cursor of a running operation (e.g. DB open).
 */
void MainWindow::installContextConflictHandling()
{
    auto resolveContextConflict = [ ] (const context::DBContextDiff& diff,
                                       const context::ContextConflictInfo& info)
    {
        const bool busy = QApplication::overrideCursor() != nullptr;
        if (busy)
            QApplication::restoreOverrideCursor();

        context::DBContextConflictDialog dlg(info.context_name, diff,
                                             info.config_modified, info.db_modified,
                                             info.db_has_sensor_data,
                                             QApplication::activeWindow());
        dlg.exec();

        if (busy)
            QApplication::setOverrideCursor(Qt::WaitCursor);

        return dlg.resolution();
    };

    auto editContextMerge = [ ] (const context::DBContext& config_context,
                                 const context::DBContext& db_context,
                                 const context::DBContextDiff& diff,
                                 const std::set<unsigned int>& ds_ids_with_data,
                                 const context::ContextMergeSettings& settings) -> std::optional<context::DBContext>
    {
        const bool busy = QApplication::overrideCursor() != nullptr;
        if (busy)
            QApplication::restoreOverrideCursor();

        context::DBContextMergeDialog dlg(config_context, db_context, diff,
                                          ds_ids_with_data,
                                          settings.cancellable,
                                          QString::fromStdString(settings.cancel_tooltip),
                                          QString::fromStdString(settings.config_label),
                                          QString::fromStdString(settings.db_label),
                                          settings.default_to_db,
                                          QApplication::activeWindow());
        const bool accepted = dlg.exec() == QDialog::Accepted;

        if (busy)
            QApplication::setOverrideCursor(Qt::WaitCursor);

        if (!accepted)
            return {};

        return dlg.mergedContext();
    };

    compass_.dbContextManager().setConflictResolver(resolveContextConflict);
    compass_.dbContextManager().setMergeEditor(editContextMerge);
}

/**
 * Installs the questions the tasks ask the user during runs with user interaction.
 */
void MainWindow::installTaskDecisionHandling()
{
    auto askInsertDespiteErrors = [ ] (unsigned int transformation_errors,
                                       size_t num_projected)
    {
        std::string question =
                "There were " + std::to_string(transformation_errors) +
                " skipped coordinates with transformation errors, " +
                std::to_string(num_projected) +
                " coordinates were projected correctly. Do you want to insert the data?";

        return QuestionDialog::ask(nullptr, "Insert Data", question.c_str());
    };

    auto askSaveMalformedAssociations = [ ] (const std::string& question)
    {
        return QuestionDialog::ask(nullptr, "Malformed Associations", QString::fromStdString(question));
    };

    root_.taskManager().radarPlotPositionCalculatorTask().setInsertDecision(askInsertDespiteErrors);
    root_.taskManager().createArtasAssociationsTask().setSaveDecision(askSaveMalformedAssociations);
}

/**
 * Installs the message box showing critical errors (slogcrit / ulogcrit), called by the message handler
 * on the main thread. Notice: code moved from the former MessageHandler::showAbortMessage().
 */
void MainWindow::installCriticalErrorHandling()
{
    auto showCriticalError = [ ] (const msghandler::Message& msg)
    {
        try
        {
            // no gui application no ui
            if (!QApplication::instance() || QApplication::closingDown())
                return;

            bool is_shutdown = msg.severity == msghandler::Severity::Abort;

            auto parent = QApplication::activeWindow();

            std::string component = (msg.component.empty() ? "Unknown" : msg.component);

            std::stringstream ss;
            ss << "<html><body><table>";
            ss << "<tr><td><b>Error:      </b></td><td>" << msg.content  << "</td></tr>";
            ss << "<tr><td><b>Code:       </b></td><td>" << msg.err_code << "</td></tr>";
            ss << "<tr><td><b>Component:  </b></td><td>" << component    << "</td></tr>";
            ss << "<tr><td><b>File:       </b></td><td>" << msg.file     << "</td></tr>";
            ss << "<tr><td><b>Line:       </b></td><td>" << msg.line     << "</td></tr>";
            ss << "</table></body></html>";

            QString info = QString::fromStdString(ss.str());
            QString txt;

            if (is_shutdown)
            {
                txt = "The application has encountered a critical error and will shut down.";
            }
            else
            {
                txt = "The application has encountered a critical error";
            }

            QMessageBox msg_box(parent);
            msg_box.setIcon(QMessageBox::Critical);
            msg_box.setTextFormat(Qt::TextFormat::RichText);
            msg_box.setWindowTitle("Critical Error");
            msg_box.setText(txt);
            msg_box.setInformativeText(info);
            msg_box.setStandardButtons(QMessageBox::Button::Ok);
            msg_box.setDefaultButton(QMessageBox::Button::Ok);

            msg_box.exec();
        }
        catch(...)
        {
        }
    };

    msghandler::MessageHandler::setCriticalErrorHandler(showCriticalError);
}

void MainWindow::createUI()
{
    main_widget_ = new QWidget();

    QVBoxLayout* main_layout = new QVBoxLayout();
    main_layout->setContentsMargins(0, 0, 0, 0);
    main_layout->setSpacing(2);
    main_widget_->setLayout(main_layout);

    QHBoxLayout* content_layout = new QHBoxLayout;
    content_layout->setContentsMargins(0, 0, 0, 0);
    content_layout->setSpacing(0);

    main_layout->addLayout(content_layout);

    view_deck_ = new ViewDeck();

    //plugins add their UI parts (e.g. views) before the view containers are created
    for (auto plugin : root_.appHooks().plugins)
        plugin->initUI(root_);

    // the data part of the managers is initialized by the composition root (CompassRoot::init()),
    // the views are reached through the installed deck manager: installing creates the stored views
    view_deck_manager_.reset(new ViewDeckManager(root_.viewManager(), view_deck_));
    root_.setViewDeckManager(*view_deck_manager_);

    view_deck_manager_->updateFeatures();
    connect(&compass_.licenseManager(), &LicenseManager::changed,
            view_deck_manager_.get(), &ViewDeckManager::updateFeatures);

    // initialize toolbox
    tool_box_ = new ToolBox(this);
    tool_box_->setObjectName("toolbox");
    
    // data source tools: created here, owned by the tool box (qt)
    auto ds_tool      = new DataSourcesToolWidget(compass_.dbContextManager(), compass_.dbContentManager());
    auto sstatus_tool = new DataSourcesStatusToolWidget(compass_.dbContextManager(), root_.sensorStatusTracker());

    ViewPointsWidget* vp_tool = nullptr;
    {
        BusyScope busy(compass_.appState());

        vp_tool = new ViewPointsWidget(root_.viewManager(), *view_deck_manager_);
    }

    connect(vp_tool, &ViewPointsWidget::importRequestedSignal, this, &MainWindow::importViewPointsSlot);

    task_results_widget_ = new TaskResultsWidget(root_.taskManager());

    // evaluation entries of the report table menus
    eval_result_menus_.reset(new EvaluationResultMenus(root_.evaluationManager(), *eval_ui_provider_));
    task_results_widget_->reportWidget().setMenuProvider(task::TaskResultType::Evaluation, eval_result_menus_.get());

    tool_ds_      = tool_box_->addTool(ds_tool); // 0
    tool_filters_ = tool_box_->addTool(new FilterManagerWidget(root_.filterManager())); // 1
    tool_targets_ = tool_box_->addTool(new dbContent::TargetListWidget(*compass_.dbContentManager().targetModel(),
                                                                       compass_.dbContentManager(),
                                                                       *eval_ui_provider_)); // 2
    tool_sstatus_ = tool_box_->addTool(sstatus_tool); // 3
    tool_reports_ = tool_box_->addTool(task_results_widget_); // 4
    tool_vp_      = tool_box_->addTool(vp_tool); // 5
    tool_log_     = tool_box_->addTool(new LogWidget(compass_.logStore())); // 6

    //@TODO: !handle filter check box!

    tool_box_->setViewDeck(view_deck_);

    // both decks get the same button size, fixed for the session
    const QSize deck_button_size = tool_box_->buttonSize().expandedTo(view_deck_->buttonSize());

    tool_box_->setButtonSize(deck_button_size);
    view_deck_->setButtonSize(deck_button_size);

    tool_box_->selectTool("Data Sources");

    //disable sensor status by default (only available in live mode)
    tool_box_->disableTools({ tool_sstatus_ });

    // Flight Deck icon column and splitter (tool panel, view area) in the tool box, View Deck icon bar at the right edge
    content_layout->addWidget(tool_box_);
    content_layout->addWidget(view_deck_);

    // bottom widget
    QWidget* bottom_widget = new QWidget();
    bottom_widget->setMaximumHeight(40);

    QHBoxLayout* bottom_layout = new QHBoxLayout();
    bottom_layout->setContentsMargins(2, 2, 2, 2);

    db_label_ = new QLabel();
    bottom_layout->addWidget(db_label_);

    bottom_layout->addStretch();

    // add status & button
    status_label_ = new QLabel();
    bottom_layout->addWidget(status_label_);

    live_pause_resume_button_ = new QPushButton("Pause");
    live_pause_resume_button_->setObjectName("livebutton");
    connect(live_pause_resume_button_, &QPushButton::clicked, this, &MainWindow::livePauseResumeSlot);
    bottom_layout->addWidget(live_pause_resume_button_);

    if (!compass_.appState().settings().disable_live_to_offline_switch)
    {
        live_stop_button_ = new QPushButton("Stop");
        connect(live_stop_button_, &QPushButton::clicked, this, &MainWindow::liveStopSlot);

        bottom_layout->addWidget(live_stop_button_);
    }

    bottom_layout->addStretch();

    // load button
    load_button_ = new QPushButton("&Load");
    load_button_->setShortcut(QKeySequence("Ctrl+L"));
    load_button_->setToolTip("Load data (Ctrl+L)");
    connect(load_button_, &QPushButton::clicked, this, &MainWindow::loadButtonSlot);
    bottom_layout->addWidget(load_button_);

    load_button_->setObjectName("reload");

    bottom_widget->setLayout(bottom_layout);

    updateBottomWidget();

    QFrame* bottom_separator = new QFrame();
    bottom_separator->setFrameShape(QFrame::HLine);
    bottom_separator->setFrameShadow(QFrame::Sunken);
    main_layout->addWidget(bottom_separator);

    main_layout->addWidget(bottom_widget);

    setCentralWidget(main_widget_);

    // create menus
    createMenus();
    updateMenus();

    tool_box_->adjustSizings();

    updateWindowTitle();

    // connect signal slots
    connect (&compass_, &COMPASS::appModeSwitchSignal,
            this, &MainWindow::appModeSwitchSlot);

    // database changes, also by commands
    connect(&compass_, &COMPASS::databaseOpenedSignal, this, &MainWindow::updateBottomWidget);
    connect(&compass_, &COMPASS::databaseOpenedSignal, this, &MainWindow::updateMenus);
    connect(&compass_, &COMPASS::databaseClosedSignal, this, &MainWindow::updateBottomWidget);
    connect(&compass_, &COMPASS::databaseClosedSignal, this, &MainWindow::updateMenus);
    connect(&compass_, &COMPASS::dbFileListChangedSignal, this, &MainWindow::updateMenus);

    // progress dialogs of the view loads
    new LoadProgressDisplay(root_.viewManager().loadController(), this);

    // progress of view points reports and report exports run by commands
    connect(&view_deck_manager_->viewPointsGenerator(), &ViewPointsReportGenerator::runStartedSignal,
            this, &MainWindow::viewPointsReportStartedSlot);
    connect(&root_.taskManager(), &TaskManager::reportExportStartedSignal,
            this, &MainWindow::reportExportStartedSlot);

    // outcome boxes of tasks run with user interaction
    connect(&root_.taskManager().asterixImporterTask(), &ASTERIXImportTask::doneSignal,
            this, &MainWindow::asterixImportDoneSlot);
    connect(&root_.taskManager().gpsTrailImportTask(), &GPSTrailImportTask::doneSignal,
            this, &MainWindow::gpsTrailImportDoneSlot);
    connect(&root_.taskManager().radarPlotPositionCalculatorTask(), &RadarPlotPositionCalculatorTask::doneSignal,
            this, &MainWindow::radarPlotPositionsDoneSlot);

    // requests of tasks and tools
    for (auto analyze_task : { &root_.taskManager().analyzeMLATDataSourceTask(),
                               &root_.taskManager().analyzeADSBDataSourceTask(),
                               &root_.taskManager().analyzeSMRDataSourceTask() })
        connect(analyze_task, &AnalyzeDataSourceTask::resultWrittenSignal, this, &MainWindow::showResult);

    // progress dialogs of tasks
    connect(&root_.taskManager().asterixImporterTask(), &ASTERIXImportTask::fileProgressStartedSignal,
            this, &MainWindow::asterixFileProgressStartedSlot);
    connect(&root_.taskManager().createArtasAssociationsTask(), &CreateARTASAssociationsTask::statusStartedSignal,
            this, &MainWindow::artasStatusStartedSlot);
    connect(&root_.taskManager().reconstructReferencesTask(), &ReconstructorTask::progressStartedSignal,
            this, &MainWindow::reconstructionProgressStartedSlot);

    connect(&root_.viewManager(), &ViewManager::loadingStartedSignal,
            this, &MainWindow::loadingStartedSlot);
    connect(&root_.viewManager(), &ViewManager::loadingDoneSignal,
            this, &MainWindow::loadingDoneSlot);
    connect (&compass_.dbContentManager(), &DBContentManager::associationStatusChangedSignal,
            this, &MainWindow::updateMenus);

    connect (&compass_.dbContextManager(), &context::DBContextManager::dataSourcesChangedSignal,
            this, &MainWindow::updateMenus);
    connect (&compass_.dbContextManager(), &context::DBContextManager::countsChangedSignal,
            this, &MainWindow::updateMenus);

    connect(&compass_.licenseManager(), &LicenseManager::changed,
            this, &MainWindow::updateWindowTitle);

    connect(&root_.evaluationManager(), &EvaluationManager::evaluationDoneSignal,
            this, &MainWindow::showEvaluationResult);

    connect(&compass_.dbContextManager(), &context::DBContextManager::activeContextChangedSignal,
            this, &MainWindow::updateMenuEnabledState);
    connect(&compass_.dbContextManager(), &context::DBContextManager::contextsChangedSignal,
            this, &MainWindow::updateMenuEnabledState);

    // ensure "No Context" gating is applied before the first user interaction
    updateMenuEnabledState();
}

void MainWindow::createMenus ()
{
    bool expert_mode = compass_.appState().expertMode();

    menuBar()->setObjectName("mainmenu");

    // file menu
    QMenu* file_menu = menuBar()->addMenu("&File");
    file_menu->setObjectName("main_window_file_menu");
    file_menu->setToolTipsVisible(true);

    // db operations
    new_db_action_ = new QAction("&New");
    new_db_action_->setShortcuts(QKeySequence::New);
    new_db_action_->setToolTip("Create a new database");
    connect(new_db_action_, &QAction::triggered, this, &MainWindow::newDBSlot);
    file_menu->addAction(new_db_action_);

    open_existing_db_action_ = new QAction("&Open");
    open_existing_db_action_->setShortcuts(QKeySequence::Open);
    open_existing_db_action_->setToolTip("Open an existing database");
    connect(open_existing_db_action_, &QAction::triggered, this, &MainWindow::openExistingDBSlot);
    file_menu->addAction(open_existing_db_action_);

    open_recent_db_menu_ = file_menu->addMenu("Open Recent");
    open_recent_db_menu_->setToolTip("Open a recent database");

    open_recent_db_menu_->addSeparator();

    export_db_action_ = new QAction("&Export", file_menu);
    export_db_action_->setObjectName("main_window_exportdb_action");
    export_db_action_->setToolTip("Export database into file");
    connect(export_db_action_, &QAction::triggered, this, &MainWindow::exportDBSlot);
    file_menu->addAction(export_db_action_);

    QAction* clear_act = new QAction("Clear");
    connect(clear_act, &QAction::triggered, this, &MainWindow::clearExistingDBsSlot);
    open_recent_db_menu_->addAction(clear_act);

    close_db_action_ = new QAction("&Close");
    close_db_action_->setToolTip("Close opened database");
    connect(close_db_action_, &QAction::triggered, this, &MainWindow::closeDBSlot);
    file_menu->addAction(close_db_action_);

    file_menu->addSeparator();

    // config operations

    if (!compass_.appState().settings().disable_menu_config_save)
    {
        save_config_action_ = new QAction("&Save Config");
        save_config_action_->setShortcut(tr("Ctrl+S"));
        connect(save_config_action_, &QAction::triggered, this, &MainWindow::saveConfigSlot);
        file_menu->addAction(save_config_action_);

        file_menu->addSeparator();
    }

    // quit operations
    quit_wo_cfg_sav_action_ = new QAction("Quit &Without Saving Config");
    quit_wo_cfg_sav_action_->setShortcut(tr("Ctrl+W"));
    quit_wo_cfg_sav_action_->setToolTip("Quit the application withour saving the configuration");
    connect(quit_wo_cfg_sav_action_, &QAction::triggered, this, &MainWindow::quitWOConfigSlot);
    file_menu->addAction(quit_wo_cfg_sav_action_);

    QAction* quit_act = new QAction("&Quit");
    quit_act->setShortcuts(QKeySequence::Quit);
    //QKeySequence("Ctrl+P");
    quit_act->setToolTip("Quit the application");
    connect(quit_act, &QAction::triggered, this, &MainWindow::quitSlot);
    file_menu->addAction(quit_act);

    // context menu - shows current context name as menu title
    createContextMenu();

    // import menu

    import_menu_ = menuBar()->addMenu("&Import");
    import_menu_->setToolTipsVisible(true);

    QAction* import_ast_file_action = new QAction("&ASTERIX Recording");
    import_ast_file_action->setShortcut(tr("Ctrl+A"));
    import_ast_file_action->setToolTip("Import ASTERIX Recording File");
    connect(import_ast_file_action, &QAction::triggered, this, &MainWindow::importAsterixRecordingSlot);
    import_menu_->addAction(import_ast_file_action);

    QAction* import_pcap_file_action = new QAction("&PCAP ASTERIX Recording");
    import_pcap_file_action->setShortcut(tr("Ctrl+P"));
    import_pcap_file_action->setToolTip("Import PCAP Recording File");
    connect(import_pcap_file_action, &QAction::triggered, this, &MainWindow::importAsterixFromPCAPSlot);
    import_menu_->addAction(import_pcap_file_action);

    QAction* import_ast_net_action = new QAction("ASTERIX From Network");
    import_ast_net_action->setToolTip("Import ASTERIX From Network");
    connect(import_ast_net_action, &QAction::triggered, this, &MainWindow::importAsterixFromNetworkSlot);
    import_menu_->addAction(import_ast_net_action);

    QAction* import_gps_nmea_action = new QAction("&GPS Trail NMEA");
    import_gps_nmea_action->setShortcut(tr("Ctrl+G"));
    import_gps_nmea_action->setToolTip("Import GPS Trail NMEA File");
    connect(import_gps_nmea_action, &QAction::triggered, this, &MainWindow::importGPSTrailSlot);
    import_menu_->addAction(import_gps_nmea_action);

    QAction* import_vp_file_action = new QAction("&View Points");
    import_vp_file_action->setShortcut(tr("Ctrl+V"));
    import_vp_file_action->setToolTip("Import View Points File");
    connect(import_vp_file_action, &QAction::triggered, this, &MainWindow::importViewPointsSlot);
    import_menu_->addAction(import_vp_file_action);

    // configuration menu
    config_menu_ = menuBar()->addMenu("&Configuration");
    config_menu_->setToolTipsVisible(true);

            // configure operations
    dbcontent_action_ = new QAction("DBContent");

    if (expert_mode)
        dbcontent_action_->setToolTip("Configure DBContent");
    else
        dbcontent_action_->setToolTip("Show DBContent");

    connect(dbcontent_action_, &QAction::triggered, this, &MainWindow::configureDBContentSlot);
    config_menu_->addAction(dbcontent_action_);

#if USE_EXPERIMENTAL_SOURCE == true
    config_menu_->addSeparator();

    license_action_ = config_menu_->addAction("Licenses");
    license_action_->setToolTip("Manage licenses");
    connect(license_action_, &QAction::triggered, this, &MainWindow::manageLicensesSlot);
    config_menu_->addAction(license_action_);
#endif

    config_menu_->addSeparator();

    dark_mode_action_ = config_menu_->addAction("Dark Mode");
    dark_mode_action_->setCheckable(true);
    dark_mode_action_->setChecked(compass_.appState().darkMode());
    dark_mode_action_->setShortcut(tr("Ctrl+D"));
    connect(dark_mode_action_, &QAction::toggled, this, &MainWindow::toggleDarkModeSlot);

    fullscreen_action_ = config_menu_->addAction("Fullscreen");
    fullscreen_action_->setCheckable(true);
    fullscreen_action_->setChecked(isFullScreen());
    fullscreen_action_->setShortcut(Qt::Key_F11);
    fullscreen_action_->setShortcutContext(Qt::ApplicationShortcut);
    connect(fullscreen_action_, &QAction::toggled, this, &MainWindow::toggleFullscreenSlot);

    ViewManager& view_manager = root_.viewManager();

    auto_refresh_views_action_ = config_menu_->addAction("Refresh Views Automatically");
    auto_refresh_views_action_->setCheckable(true);
    auto_refresh_views_action_->setChecked(view_manager.automaticReloadEnabled());
    connect(auto_refresh_views_action_, &QAction::toggled, &view_manager, &ViewManager::enableAutomaticReload);

    // process menu
    process_menu_ = menuBar()->addMenu("&Process");
    process_menu_->setToolTipsVisible(true);

    QAction* calc_radar_plpos_action = new QAction("Calculate Radar Plot Positions");
    calc_radar_plpos_action->setToolTip("Calculate Radar Plot Positions, only needed if Radar Position information"
        " was changed");
    connect(calc_radar_plpos_action, &QAction::triggered, this, &MainWindow::calculateRadarPlotPositionsSlot);
    process_menu_->addAction(calc_radar_plpos_action);

    QAction* assoc_artas_action = new QAction("Calculate ARTAS Target Report Usage");
    assoc_artas_action->setToolTip("Create target report usage based on ARTAS TRI information");
    connect(assoc_artas_action, &QAction::triggered, this, &MainWindow::calculateAssociationsARTASSlot);
    process_menu_->addAction(assoc_artas_action);

    QAction* reconstruct_action = new QAction("Reconstruct References");
    reconstruct_action->setToolTip("Associate Unique Targets andd reconstruct Reference Trajectories");
    connect(reconstruct_action, &QAction::triggered, this, &MainWindow::reconstructReferencesSlot);
    process_menu_->addAction(reconstruct_action);

    analyze_menu_ = process_menu_->addMenu("Analyze");
    analyze_menu_->setToolTipsVisible(true);

    QAction* analyze_mlat_action = new QAction("MLAT");
    analyze_mlat_action->setToolTip(
        "Analyze one or more MLAT (CAT020 / CAT010) data sources from multiple angles "
        "(data items, sensor coverage / PD, position accuracy)");
    connect(analyze_mlat_action, &QAction::triggered,
            this, &MainWindow::analyzeMLATDataSourceSlot);
    analyze_menu_->addAction(analyze_mlat_action);

    QAction* analyze_adsb_action = new QAction("ADS-B");
    analyze_adsb_action->setToolTip(
        "Analyze one or more ADS-B (CAT021) data sources from multiple angles "
        "(data items, sensor coverage / PD per transponder, position accuracy per transponder)");
    connect(analyze_adsb_action, &QAction::triggered,
            this, &MainWindow::analyzeADSBDataSourceSlot);
    analyze_menu_->addAction(analyze_adsb_action);

    QAction* analyze_smr_action = new QAction("SMR");
    analyze_smr_action->setToolTip(
        "Analyze one or more SMR (CAT010) data sources from multiple angles "
        "(data items, scan-based sensor coverage, position accuracy, unassociated target reports)");
    connect(analyze_smr_action, &QAction::triggered,
            this, &MainWindow::analyzeSMRDataSourceSlot);
    analyze_menu_->addAction(analyze_smr_action);

    QAction* eval_action = new QAction("Evaluate");
    eval_action->setToolTip("Evaluate test against reference data according to defined standards");
    connect(eval_action, &QAction::triggered, this, &MainWindow::evaluateSlot);
    process_menu_->addAction(eval_action);

    // ui menu
    ui_menu_ = menuBar()->addMenu("&UI");
    ui_menu_->setToolTipsVisible(true);

    QAction* reset_views_action = new QAction("Reset Views");
    reset_views_action->setToolTip(
        "Enable all data sources, reset labels,\n"
        "disable all filters and reset Views to startup configuration");
    connect(reset_views_action, &QAction::triggered, this, &MainWindow::resetViewsMenuSlot);
    ui_menu_->addAction(reset_views_action);

    //debug menu (internal)
    createDebugMenu();
}

void MainWindow::updateMenus()
{
    traced_assert(new_db_action_);
    traced_assert(open_existing_db_action_);
    traced_assert(open_recent_db_menu_);
    traced_assert(close_db_action_);

    traced_assert(import_menu_);

#if USE_EXPERIMENTAL_SOURCE == true
    traced_assert(license_action_); // only created with experimental source
#endif

    bool in_live_running        = compass_.appState().appMode() == AppMode::LiveRunning;
    bool in_live_paused         = compass_.appState().appMode() == AppMode::LivePaused;
    bool in_live                = in_live_running || in_live_paused;
    bool asterix_import_running = root_.taskManager().asterixImporterTask().isRunning();

    open_recent_db_menu_->clear();

            // recent db files
    vector<string> recent_file_list = compass_.dbFileList();

    for (auto& fn_it : recent_file_list)
    {
        QAction* file_act = new QAction(fn_it.c_str());
        file_act->setData(fn_it.c_str());
        connect(file_act, &QAction::triggered, this, &MainWindow::openRecentDBSlot);
        open_recent_db_menu_->addAction(file_act);
    }

    if (recent_file_list.size() == 0)
        open_recent_db_menu_->setDisabled(true);
    else // add clear action
    {
        open_recent_db_menu_->addSeparator();

        QAction* clear_file_act = new QAction("Clear");
        connect(clear_file_act, &QAction::triggered, this, &MainWindow::clearExistingDBsSlot);
        open_recent_db_menu_->addAction(clear_file_act);
    }

    bool db_open = compass_.dbOpened();

    new_db_action_->setDisabled(db_open || in_live);
    open_existing_db_action_->setDisabled(db_open || in_live);

    if (recent_file_list.size()) // is disabled otherwise
        open_recent_db_menu_->setDisabled(db_open || in_live);

    export_db_action_->setDisabled(!db_open || in_live_running);
    close_db_action_->setDisabled(!db_open || in_live);

    import_menu_->setDisabled(!db_open || asterix_import_running || in_live);
    process_menu_->setDisabled(!db_open || asterix_import_running || in_live);

    if (analyze_menu_)
    {
        bool has_ref_traj_with_data = false;
        if (db_open)
        {
            auto& ctx = compass_.dbContextManager();
            for (auto ds_id : root_.taskManager().analyzeMLATDataSourceTask()
                                  .referenceDataSourceCandidateIDs())
            {
                if (ctx.hasNumInserted(ds_id))
                {
                    has_ref_traj_with_data = true;
                    break;
                }
            }
        }
        analyze_menu_->setEnabled(has_ref_traj_with_data);
        analyze_menu_->menuAction()->setToolTip(
            has_ref_traj_with_data
                ? QString()
                : "Analyze requires at least one Reference Trajectory data source with data");
    }

    traced_assert(config_menu_);
    config_menu_->setDisabled(asterix_import_running || in_live);

    for (auto a : config_menu_->actions())
        a->setEnabled(a == license_action_
                      || a == auto_refresh_views_action_
                              || a == dark_mode_action_
                              || a == fullscreen_action_
                              || a == dbcontent_action_ ? true : db_open);

    // context-state gating always wins - applied after DB/live-state logic above
    updateMenuEnabledState();
}

void MainWindow::updateMenuEnabledState()
{
    // Applies "no active context" gating on top of the DB/live-state logic
    // performed by updateMenus(). When no context is active, the only
    // actions the user can take are: open a DB, create/switch/import a
    // context, or exit the application.

    const bool has_context = compass_.dbContextManager().hasActiveContext();
    const bool any_contexts = !compass_.dbContextManager().contextNames().empty();

    // File menu: only "Open", "Open Recent", and quit actions are enabled without a context.
    if (!has_context)
    {
        if (new_db_action_)
            new_db_action_->setDisabled(true);
        if (export_db_action_)
            export_db_action_->setDisabled(true);
        if (close_db_action_)
            close_db_action_->setDisabled(true);
        if (save_config_action_)
            save_config_action_->setDisabled(true);

        // Import / Process / UI: entire menus disabled.
        // Configuration menu stays enabled so DBContent / Dark Mode / Fullscreen /
        // Refresh-Views-Automatically remain reachable without an open DB.
        if (import_menu_)
            import_menu_->menuAction()->setEnabled(false);
        if (process_menu_)
            process_menu_->menuAction()->setEnabled(false);
        if (ui_menu_)
            ui_menu_->menuAction()->setEnabled(false);

        // Context menu: only New / Switch (if any) remain enabled.
        if (context_edit_action_)
            context_edit_action_->setEnabled(false);
        if (context_copy_action_)
            context_copy_action_->setEnabled(false);
        if (context_delete_action_)
            context_delete_action_->setEnabled(false);
        if (context_compare_action_)
            context_compare_action_->setEnabled(false);
        if (context_switch_menu_)
            context_switch_menu_->setEnabled(any_contexts && !context_switch_menu_->isEmpty());
        // context_new_action_ stays enabled (updateContextMenuTitle manages its tooltip).
    }
    else
    {
        // Re-enable menu containers gated off above; their inner actions are
        // managed by updateMenus() / updateContextMenuTitle().
        if (import_menu_)
            import_menu_->menuAction()->setEnabled(true);
        if (process_menu_)
            process_menu_->menuAction()->setEnabled(true);
        if (ui_menu_)
            ui_menu_->menuAction()->setEnabled(true);

        if (context_edit_action_)
            context_edit_action_->setEnabled(true);
        if (context_copy_action_)
            context_copy_action_->setEnabled(true);
        // context_delete_action_ / context_switch_menu_ enabled state is
        // managed by updateContextMenuTitle() - leave as-is.
        // context_compare_action_ stays disabled (deferred feature).
    }
}

void MainWindow::updateBottomWidget()
{
    COMPASS& compass = compass_;

    traced_assert(db_label_);

    if (compass.dbOpened())
        db_label_->setText(("DB: "+compass.appState().lastDbFilename()).c_str());
    else
        db_label_->setText("No Database");

    traced_assert(status_label_);
    status_label_->setText(compass.appState().appModeStr().c_str());

    traced_assert(load_button_);
    traced_assert(live_pause_resume_button_);

    AppMode app_mode = compass.appState().appMode();

    if (!compass.dbOpened())
    {
        load_button_->setHidden(true);

        live_pause_resume_button_->setHidden(true);

        if (live_stop_button_)
            live_stop_button_->setHidden(true);
    }
    else if (app_mode == AppMode::Offline)
    {
        load_button_->setHidden(false);

        live_pause_resume_button_->setHidden(true);

        if (live_stop_button_)
            live_stop_button_->setHidden(true);
    }
    else if (app_mode == AppMode::LivePaused)
    {
        load_button_->setHidden(false);

        live_pause_resume_button_->setHidden(false);
        live_pause_resume_button_->setText("Resume");

        if (live_stop_button_)
            live_stop_button_->setHidden(false);
    }
    else if (app_mode == AppMode::LiveRunning)
    {
        load_button_->setHidden(true);

        live_pause_resume_button_->setHidden(false);
        live_pause_resume_button_->setText("Pause");

        if (live_stop_button_)
            live_stop_button_->setHidden(false);
    }
    else
        logerr << "unknown app mode " << (unsigned int) compass_.appState().appMode();
}

void MainWindow::disableConfigurationSaving()
{
    logdbg;

    root_.disableConfigurationSaving();

    traced_assert(quit_wo_cfg_sav_action_);
    quit_wo_cfg_sav_action_->setEnabled(false);
}

Result MainWindow::openExistingDB(const std::string& filename)
{
    loginf << "filename '" << filename << "'";

    auto result = compass_.openDBFile(filename);

    showDBError(result);

    updateBottomWidget();
    updateMenus();

    return result;
}

Result MainWindow::createDB(const std::string& filename)
{
    loginf << "filename '" << filename << "'";

    auto result = compass_.createNewDBFile(filename);

    showDBError(result);

    updateBottomWidget();
    updateMenus();

    return result;
}

/**
 * Shows a failed DB action, not in command runs (their result carries the error).
 */
void MainWindow::showDBError(const Result& result)
{
    if (result.ok() || !compass_.appState().allowUserInteractions())
        return;

    QMessageBox::critical(QApplication::activeWindow(), "Error", QString::fromStdString(result.error()));
}

void MainWindow::newDBSlot()
{
    loginf;

    string filename = QFileDialog::getSaveFileName(
                          this, "New Database File", compass_.appState().lastUsedPath().c_str()).toStdString();

    if (filename.size() > 0)
        createDB(filename);
}

void MainWindow::openExistingDBSlot()
{
    loginf;

    string filename = QFileDialog::getOpenFileName(
                          this, "Open Database File", compass_.appState().lastUsedPath().c_str()).toStdString();

    if (filename.size() > 0)
        openExistingDB(filename);
}

void MainWindow::openRecentDBSlot()
{
    loginf;

    QAction* action = dynamic_cast<QAction*> (QObject::sender());
    traced_assert(action);

    string filename = action->data().toString().toStdString();

    traced_assert(filename.size());

    openExistingDB(filename);
}

void MainWindow::exportDBSlot()
{
    loginf;

    string filename = QFileDialog::getSaveFileName(
                          this, "Export Database File", compass_.appState().lastUsedPath().c_str()).toStdString();

    if (filename.size() > 0)
        showDBError(compass_.exportDBFile(filename));
}

void MainWindow::clearExistingDBsSlot()
{
    loginf;

    compass_.clearDBFileList();

    updateBottomWidget();
    updateMenus();
}

void MainWindow::closeDBSlot()
{
    loginf;

    showDBError(compass_.closeDB());

    updateBottomWidget();
    updateMenus();
}

void MainWindow::saveConfigSlot()
{
    loginf;

    traced_assert(!compass_.appState().settings().disable_menu_config_save);

    compass_.configManager().saveConfiguration();
}

void MainWindow::quitWOConfigSlot()
{
    loginf;

    root_.disableConfigurationSaving();

    shutdown();

    QApplication::quit();
}
void MainWindow::quitSlot()
{
    loginf;

    shutdown();

    QApplication::quit();
}

void MainWindow::importAsterixRecordingSlot()
{
    loginf;

    ASTERIXImportTask& task = root_.taskManager().asterixImporterTask();

    task.source().setSourceType(ASTERIXImportSource::SourceType::FileASTERIX);

    QStringList filenames = Dialogs::getOpenFileNames(this, "Import ASTERIX File(s)",
                                                      compass_.appState().lastUsedPath().c_str());
    if (!filenames.isEmpty())
    {

        vector<string> filenames_vec;

        for (auto& filename : filenames)
        {
            traced_assert(Files::fileExists(filename.toStdString()));
            compass_.appState().lastUsedPath(Files::getDirectoryFromPath(filename.toStdString()));

            filenames_vec.push_back(filename.toStdString());
        }

        task.source().addFiles(filenames_vec);

        updateMenus();

        runASTERIXImportDialog();
    }
}

void MainWindow::importRecentAsterixRecordingSlot()
{
    loginf;

    QAction* action = dynamic_cast<QAction*> (QObject::sender());
    traced_assert(action);

    string filename = action->data().toString().toStdString();

    traced_assert(filename.size());

    auto& task = root_.taskManager().asterixImporterTask();

    task.source().setSourceType(ASTERIXImportSource::SourceType::FileASTERIX, {filename});

    updateMenus();

    runASTERIXImportDialog();
}

void MainWindow::importAsterixFromPCAPSlot()
{
    loginf;

    // auto fn = QFileDialog::getOpenFileName(this,
    //                                        "Import PCAP File",
    //                                        compass_.appState().lastUsedPath().c_str(),
    //                                        "PCAP Files (*.pcap *.PCAP)");
    // if (fn.isEmpty())
    //     return;

    // ASTERIXImportTask& task = root_.taskManager().asterixImporterTask();

    // task.source().setSourceType(ASTERIXImportSource::SourceType::FilePCAP, { fn.toStdString() });

    // updateMenus();

    // task.runDialog(this);

    ASTERIXImportTask& task = root_.taskManager().asterixImporterTask();

    task.source().setSourceType(ASTERIXImportSource::SourceType::FilePCAP);

    QStringList filenames = Dialogs::getOpenFileNames(this, "Import PCAP File(s)",
                                                      compass_.appState().lastUsedPath().c_str(),
                                                      "PCAP Files (*.pcap *.PCAP)");
    if (!filenames.isEmpty())
    {

        vector<string> filenames_vec;

        for (auto& filename : filenames)
        {
            traced_assert(Files::fileExists(filename.toStdString()));
            compass_.appState().lastUsedPath(Files::getDirectoryFromPath(filename.toStdString()));

            filenames_vec.push_back(filename.toStdString());
        }

        task.source().addFiles(filenames_vec);

        updateMenus();

        runASTERIXImportDialog();
    }
}

void MainWindow::importAsterixFromJSONSlot()
{
    loginf;

    auto fn = QFileDialog::getOpenFileName(this, 
                                           "Import JSON File", 
                                           compass_.appState().lastUsedPath().c_str());
    if (fn.isEmpty())
        return;

    ASTERIXImportTask& task = root_.taskManager().asterixImporterTask();

    task.source().setSourceType(ASTERIXImportSource::SourceType::FileJSON, { fn.toStdString() });

    updateMenus();

    runASTERIXImportDialog();
}

void MainWindow::importAsterixFromNetworkSlot()
{
    loginf;

    ASTERIXImportTask& task = root_.taskManager().asterixImporterTask();

    // manual start: re-enable interactions before the source change, so the
    // network probe runs again even if a previous rt-command import disabled them
    task.allowUserInteractions(true);

    task.source().setSourceType(ASTERIXImportSource::SourceType::NetASTERIX);

    runASTERIXImportDialog();
}

void MainWindow::importGPSTrailSlot()
{
    string filename = Dialogs::getOpenFileName(this, "Import GPS Trail",
                                               compass_.appState().lastUsedPath().c_str(),
                                               "Text Files (*.nmea *.txt)").toStdString();

    if (filename.size() > 0)
    {
        auto& task = root_.taskManager().gpsTrailImportTask();

        task.importFilename(filename);
        compass_.appState().lastUsedPath(Files::getDirectoryFromPath(filename));

        updateMenus();

        // non-modal, one at a time: the dialog edits the settings, the import runs on its request
        if (!gps_trail_import_dialog_)
        {
            gps_trail_import_dialog_ = new GPSTrailImportTaskDialog(task);
            gps_trail_import_dialog_->setAttribute(Qt::WA_DeleteOnClose, true);

            connect(gps_trail_import_dialog_, &GPSTrailImportTaskDialog::importSignal,
                    this, &MainWindow::gpsTrailImportRequestedSlot);
            connect(gps_trail_import_dialog_, &GPSTrailImportTaskDialog::cancelSignal,
                    gps_trail_import_dialog_, &QDialog::close);
        }

        gps_trail_import_dialog_->show();
    }
}

/**
 * Closes the GPS trail import dialog, then runs the import.
 */
void MainWindow::gpsTrailImportRequestedSlot()
{
    auto& task = root_.taskManager().gpsTrailImportTask();

    traced_assert(task.canRun());

    if (gps_trail_import_dialog_)
        gps_trail_import_dialog_->close();

    task.allowUserInteractions(true);
    task.run();
}

// void MainWindow::importGPSCSVSlot()
// {
//     string filename = QFileDialog::getOpenFileName(this, "Import GPS Trail CSV",
//                                                    compass_.appState().lastUsedPath().c_str(),
//                                                    "Text Files (*.csv *.txt)").toStdString();

//     if (filename.size() > 0)
//     {
//         root_.taskManager().gpsImportCSVTask().importFilename(filename);
//         compass_.appState().lastUsedPath(Files::getDirectoryFromPath(filename));

//         updateMenus();

//         root_.taskManager().gpsImportCSVTask().dialog()->show();
//     }
// }

void MainWindow::importViewPointsSlot()
{
    string filename = Dialogs::getOpenFileName(this, "Import View Points",
                                               compass_.appState().lastUsedPath().c_str(), "*.json").toStdString();

    if (filename.size() > 0)
    {
        auto& task = root_.taskManager().viewPointsImportTask();

        task.importFilename(filename);
        compass_.appState().lastUsedPath(Files::getDirectoryFromPath(filename));

        updateMenus();

        // first the dialog, then the run
        ViewPointsImportTaskDialog dialog(task, QApplication::activeWindow());

        if (dialog.exec() == QDialog::Rejected)
            return;

        traced_assert(task.canRun());

        task.allowUserInteractions(true);

        // the import replaces existing view points: ask first
        DBInterface& db_interface = compass_.dbInterface();

        if (db_interface.existsViewPointsTable() && db_interface.viewPoints().size() && task.allowUserInteractions())
        {
            if (!QuestionDialog::ask(nullptr, "Clear Existing View Points",
                    "There are already view points defined in the database.\n\n"
                    "Do you agree to delete all view points?"))
            {
                loginf << "aborted";
                return;
            }

            loginf << "deleting all view points";
        }

        task.run();
    }
}

void MainWindow::calculateRadarPlotPositionsSlot()
{
    loginf;

    auto& task = root_.taskManager().radarPlotPositionCalculatorTask();

    // first the dialog, then the run
    RadarPlotPositionCalculatorTaskDialog dialog(task, QApplication::activeWindow());

    if (dialog.exec() == QDialog::Rejected)
        return;

    traced_assert(task.canRun());

    task.allowUserInteractions(true);
    task.run();
}

void MainWindow::calculateAssociationsARTASSlot()
{
    loginf;

    auto& task = root_.taskManager().createArtasAssociationsTask();

    // first the dialog, then the run
    CreateARTASAssociationsTaskDialog dialog(task, QApplication::activeWindow());

    if (dialog.exec() == QDialog::Rejected)
        return;

    traced_assert(task.canRun());

    task.allowUserInteractions(true);
    task.run();
}

void MainWindow::reconstructReferencesSlot()
{
    loginf;

    auto& task = root_.taskManager().reconstructReferencesTask();

    // first the dialog, then the run
    ReconstructorTaskDialog dialog(task, QApplication::activeWindow());

    if (dialog.exec() == QDialog::Rejected)
        return;

    traced_assert(task.canRun());

    task.allowUserInteractions(true);
    task.run();
}

void MainWindow::analyzeMLATDataSourceSlot()
{
    loginf;

    runAnalyzeDataSourceDialog(root_.taskManager().analyzeMLATDataSourceTask());
}

void MainWindow::analyzeADSBDataSourceSlot()
{
    loginf;

    runAnalyzeDataSourceDialog(root_.taskManager().analyzeADSBDataSourceTask());
}

void MainWindow::analyzeSMRDataSourceSlot()
{
    loginf;

    runAnalyzeDataSourceDialog(root_.taskManager().analyzeSMRDataSourceTask());
}

/**
 * Shows the import dialog of the ASTERIX import task (source set by the caller), then runs the import.
 */
void MainWindow::runASTERIXImportDialog()
{
    auto& task = root_.taskManager().asterixImporterTask();

    // first the dialog, then the run
    ASTERIXImportTaskDialog dialog(task, this);

    if (dialog.exec() != QDialog::Accepted)
        return;

    task.allowUserInteractions(true);
    task.run();
}

/**
 * Shows the dialog of the analysis task, then runs the analysis if the selection allows it.
 */
void MainWindow::runAnalyzeDataSourceDialog(AnalyzeDataSourceTask& task)
{
    // first the dialog, then the run
    AnalyzeDataSourceDialog dialog(task, QApplication::activeWindow());

    if (dialog.exec() == QDialog::Rejected)
        return;

    std::string reason;
    if (!task.canRunConfiguration(&reason))
    {
        QMessageBox::warning(QApplication::activeWindow(), "Analyze Data Source",
                             QString::fromStdString("The task cannot run with the current selection: "
                                                    + reason));
        return;
    }

    task.allowUserInteractions(true);
    task.run();
}

void MainWindow::evaluateSlot()
{
    loginf;

    auto& eval_man = root_.evaluationManager();
    traced_assert(eval_man.calculator());

    // first the dialog, then the run
    EvaluationDialog dlg(*eval_man.calculator(), QApplication::activeWindow());

    if (dlg.exec() == QDialog::Rejected)
        return;

    auto res = eval_man.evaluate(dlg.reportName());

    if (!res.ok())
        QMessageBox::critical(QApplication::activeWindow(), "Evaluation Failed", QString::fromStdString(res.error()));
}

void MainWindow::configureDBContentSlot()
{
    loginf;

    // created per call => shows the current state, deleted when closed
    // (no parent: addressed as top-level window by UI tests)
    auto* dialog = new dbContent::DBContentEditDialog(compass_.dbContentManager());
    connect(dialog, &QDialog::finished, dialog, &QObject::deleteLater);

    dialog->show();
}

void MainWindow::quitRequestedSlot()
{
    shutdown();
    QApplication::quit();
}

void MainWindow::resetViewsMenuSlot()
{
    loginf;

    if (!compass_.appState().settings().disable_confirm_reset_views
        && !QuestionDialog::ask(this, "Reset Views",
                "Confirm to enable all data sources, reset labels,\n"
                "disable all filters and reset Views to startup configuration?"))
        return;

    QApplication::setOverrideCursor(QCursor(Qt::WaitCursor));

    traced_assert(view_deck_);

    {
        QMessageBox msg_box;
        msg_box.setWindowTitle("Resetting");
        msg_box.setText( "Please wait...");
        msg_box.setStandardButtons(QMessageBox::NoButton);
        msg_box.setWindowModality(Qt::ApplicationModal);
        // do not steal os focus from other applications when popping up
        msg_box.setAttribute(Qt::WA_ShowWithoutActivating, true);
        msg_box.show();

        setVisible(false);

        Async::waitAndProcessEventsFor(50);

        // enable all data source types, data sources and lines, as the confirmation promises
        compass_.dbContextManager().resetLoadingSelection();

        root_.filterManager().resetToStartupConfiguration();

        view_deck_manager_->resetToStartupConfiguration();

        // set AppMode
        if (compass_.appState().appMode() == AppMode::LivePaused)
            compass_.appState().appMode(AppMode::LiveRunning);
        else
        {
            root_.viewManager().appModeSwitchSlot(
                compass_.appState().appMode(), compass_.appState().appMode());
        }

        msg_box.hide();
    }

    setVisible(true);

    QApplication::restoreOverrideCursor();
}

void MainWindow::appModeSwitchSlot (AppMode app_mode_previous, AppMode app_mode_current)
{
    bool enable_tabs = app_mode_current == AppMode::Offline;

    loginf << "app_mode " << compass_.appState().appModeStr()
           << " enable_tabs " << enable_tabs;

    traced_assert(tool_box_);
    if (app_mode_current == AppMode::LiveRunning)
    {
        tool_box_->disableTools({}); // enable all
        tool_box_->disableTools({tool_targets_, 
                                 tool_reports_, 
                                 tool_vp_});
        selectTool("Data Sources");
    }
    else
    {
        tool_box_->disableTools({}); // enable all
        tool_box_->disableTools({ tool_sstatus_ });
    }

    updateBottomWidget();
    updateMenus();

    if (app_mode_current == AppMode::LivePaused)
    {
        traced_assert(!auto_resume_timer_);

        auto_resume_timer_ = new QTimer();

        connect(auto_resume_timer_, &QTimer::timeout, this, &MainWindow::autoResumeTimerSlot);
        auto_resume_timer_->start(compass_.appState().settings().auto_live_running_resume_ask_time * 60 * 1000); // min -> ms
    }
    else if (auto_resume_timer_)
    {
        delete auto_resume_timer_;
        auto_resume_timer_ = nullptr;
    }

    if (auto_resume_dialog_)
    {
        auto_resume_dialog_->close();
        auto_resume_dialog_ = nullptr;
    }
}

void MainWindow::autoResumeTimerSlot()
{
    loginf;

    traced_assert(!auto_resume_dialog_);

    // parented to the main window so the dialog is centered over it
    auto_resume_dialog_.reset(new AutoResumeDialog(compass_.appState().settings().auto_live_running_resume_ask_wait_time * 60, this));

            // min to s
    connect (auto_resume_dialog_.get(), &AutoResumeDialog::resumeSignal, this, &MainWindow::autoResumeResumeSlot);
    connect (auto_resume_dialog_.get(), &AutoResumeDialog::stayPausedSignal, this, &MainWindow::autoResumeStaySlot);

    auto_resume_dialog_->show();
}

void MainWindow::autoResumeResumeSlot()
{
    loginf;

    traced_assert(auto_resume_dialog_);
    auto_resume_dialog_->close();

    auto_resume_dialog_ = nullptr;

    livePauseResumeSlot();
}

void MainWindow::autoResumeStaySlot()
{
    loginf;

    auto_resume_dialog_->close();

    auto_resume_dialog_ = nullptr;

            // restart timer
    auto_resume_timer_->start(compass_.appState().settings().auto_live_running_resume_ask_time * 60 * 1000); // min -> ms
}

void MainWindow::toggleDarkModeSlot()
{
    loginf;

    bool dark = !compass_.appState().darkMode();
    Client::applyDarkMode(dark);
    compass_.appState().darkMode(dark);
}

void MainWindow::toggleFullscreenSlot()
{
    loginf << "isFullScreen " << isFullScreen();

    if (isFullScreen())
    {
        // Exit fullscreen: restore window flags and normal size
        //setWindowFlag(Qt::FramelessWindowHint, false); // Remove frameless
        //setWindowFlag(Qt::Window, true);               // Ensure normal window flags
        setWindowFlags(Qt::Window);

        QSettings settings("COMPASS", "Client");

        // if (settings.value("MainWindow/isMaximized", false).toBool())
        // {
        //     loginf << "isMaximized";
        //     showMaximized();
        // }
        // else
        {
            restoreGeometry(settings.value("MainWindow/geometry").toByteArray());
            showNormal();
        }
    }
    else
    {
        QSettings settings("COMPASS", "Client");
        settings.setValue("MainWindow/geometry", saveGeometry());
        //settings.setValue("MainWindow/isMaximized", isMaximized());

        // Enter fullscreen with no decorations
        //setWindowFlag(Qt::FramelessWindowHint, true);
        setWindowFlags(Qt::FramelessWindowHint);
        showMaximized();
        showFullScreen(); // Re-show to apply
    }
}

void MainWindow::loadButtonSlot()
{
    loginf;

    traced_assert(load_button_);

    if (loading_)
    {
        load_button_->setDisabled(true);
        compass_.dbContentManager().dataEngine().cancelLoad();
        return;
    }

    loading_ = true;
    load_button_->setText("Stop");

    root_.viewManager().reload(/*blocking=*/false, /*measure_performance=*/true);
}

/**
 * A view points report run started: shows the progress of runs not started by the UI (commands)
 * in a display-only dialog, closed when the run is done.
 */
void MainWindow::viewPointsReportStartedSlot(bool interactive)
{
    if (interactive)
        return; // started by the view points widget, which shows its own dialog

    auto& generator = view_deck_manager_->viewPointsGenerator();

    auto dialog = new ViewPointsReportGeneratorDialog(generator, Dialogs::statusDialogParent());
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    // batch export: pure progress display, do not steal os focus from other applications
    dialog->setAttribute(Qt::WA_ShowWithoutActivating, true);
    dialog->setRunning(true);

    connect(&generator, &ViewPointsReportGenerator::runDoneSignal, dialog, &QDialog::close);

    dialog->show();

    QCoreApplication::processEvents();
}

/**
 * A report export started: shows the progress of exports not started by the UI (commands)
 * in a display-only dialog, closed when the export is done.
 */
void MainWindow::reportExportStartedSlot(const std::string& result_name,
                                         ResultReport::ReportExportMode mode,
                                         const std::string& export_dir,
                                         const std::string& section,
                                         bool interactive)
{
    if (interactive)
        return; // started by the task results widget, which shows its own dialog

    auto& task_man = root_.taskManager();

    auto result = task_man.result(result_name);
    traced_assert(result);

    auto dialog = new ResultReport::ReportExportDialog(*result,
                                                       task_man.reportExport(),
                                                       mode,
                                                       true,
                                                       export_dir,
                                                       section,
                                                       Dialogs::statusDialogParent()); // centered over the main window
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    dialog->setModal(true);

    connect(&task_man, &TaskManager::reportExportDoneSignal, dialog, &QDialog::close);

    dialog->show();

    QCoreApplication::processEvents();
}

/**
 * Re-enables the import menu after an ASTERIX import run, then shows its decoding error for a run with user interaction.
 */
void MainWindow::asterixImportDoneSlot()
{
    updateMenus();

    auto& task = root_.taskManager().asterixImporterTask();

    if (!task.hasError() || !task.allowUserInteractions())
        return;

    QMessageBox msgBox(QApplication::activeWindow());
    msgBox.setText(("Decoding error: " + task.error() + "\n\nPlease check the decoder settings.").c_str());
    msgBox.setIcon(QMessageBox::Warning);
    msgBox.exec();
}

/**
 * Confirms a GPS trail import run with user interaction.
 */
void MainWindow::gpsTrailImportDoneSlot()
{
    auto& task = root_.taskManager().gpsTrailImportTask();

    if (!task.allowUserInteractions())
        return;

    QMessageBox msg_box(Dialogs::statusDialogParent()); // centered over the main window

    msg_box.setWindowTitle("Import GPS Trail");
    msg_box.setText("Import of "+QString::number(task.numImportedFixes())+" GPS fixes done.");
    msg_box.setStandardButtons(QMessageBox::Ok);
    // do not steal os focus from other applications when popping up
    msg_box.setAttribute(Qt::WA_ShowWithoutActivating, true);

    msg_box.exec();
}

/**
 * Confirms a radar plot position calculation run with user interaction.
 */
void MainWindow::radarPlotPositionsDoneSlot()
{
    auto& task = root_.taskManager().radarPlotPositionCalculatorTask();

    if (!task.allowUserInteractions())
        return;

    QMessageBox msg_box(Dialogs::statusDialogParent());
    msg_box.setWindowTitle("Calculating Radar Plot Positions");
    msg_box.setText("Writing of object data done.");
    msg_box.setStandardButtons(QMessageBox::Ok);
    // do not steal os focus from other applications when popping up
    msg_box.setAttribute(Qt::WA_ShowWithoutActivating, true);

    msg_box.exec();
}

/**
 * Shows the file progress of an ASTERIX import until the import is done.
 */
void MainWindow::asterixFileProgressStartedSlot()
{
    auto& task = root_.taskManager().asterixImporterTask();

    auto dialog = new ASTERIXImportProgressDialog(task.source(), Dialogs::statusDialogParent());
    dialog->setWindowModality(Qt::ApplicationModal);
    // do not steal os focus from other applications when popping up
    dialog->setAttribute(Qt::WA_ShowWithoutActivating, true);

    auto updateDialog = [ dialog, &task ] ()
    {
        if (task.fileProgressWriting())
            dialog->setMessage("Writing to Database...");
        else
            dialog->updateStatus(task.fileProgressStatus());
    };

    // hidden at once: deleteLater alone could be delivered only after a following modal dialog
    auto closeDialog = [ dialog ] ()
    {
        dialog->hide();
        dialog->deleteLater();
    };

    connect(&task, &ASTERIXImportTask::fileProgressChangedSignal, dialog, updateDialog);
    connect(&task, &ASTERIXImportTask::fileProgressDoneSignal, dialog, closeDialog);
    connect(dialog, &ASTERIXImportProgressDialog::abortRequestedSignal, &task, &ASTERIXImportTask::abortFileImport);

    dialog->show();
}

/**
 * Shows the status of an ARTAS association run; after a run with user interaction it stays
 * open until "OK".
 */
void MainWindow::artasStatusStartedSlot()
{
    auto& task = root_.taskManager().createArtasAssociationsTask();

    // parented to the main window so the dialog is centered over it
    auto dialog = new CreateARTASAssociationsStatusDialog(task, Dialogs::statusDialogParent());
    dialog->markStartTime();

    auto updateDialog = [ dialog, &task ] ()
    {
        if (task.hasStatusCounts())
        {
            const auto& stats = task.resultStats();

            dialog->setAssociationCounts(stats.association_counts_);
            dialog->setFoundHashes(stats.found_hashes_);
            dialog->setMissingHashesAtBeginning(stats.missing_hashes_at_beginning_);
            dialog->setMissingHashes(stats.missing_hashes_);
            dialog->setDubiousAssociations(stats.dubious_associations_);
            dialog->setFoundDuplicates(stats.found_hash_duplicates_);
        }

        dialog->setAssociationStatus(task.associationStatus());
    };

    auto closeDialog = [ dialog ] ()
    {
        dialog->hide();
        dialog->deleteLater();
    };

    auto finishDialog = [ dialog, &task, updateDialog, closeDialog ] ()
    {
        updateDialog();
        dialog->setDone();

        // the dialog shows this run only
        QObject::disconnect(&task, nullptr, dialog, nullptr);

        if (!task.allowUserInteractions())
            closeDialog();
    };

    connect(&task, &CreateARTASAssociationsTask::statusChangedSignal, dialog, updateDialog);
    connect(&task, &CreateARTASAssociationsTask::statusDoneSignal, dialog, finishDialog);
    connect(dialog, &CreateARTASAssociationsStatusDialog::closeSignal, dialog, closeDialog);

    updateDialog();
    dialog->show();
}

/**
 * Shows the progress of a reconstruction run; after a run with user interaction it stays open
 * until "OK", otherwise it closes when the task ends the progress.
 */
void MainWindow::reconstructionProgressStartedSlot()
{
    auto& task = root_.taskManager().reconstructReferencesTask();

    auto dialog = new ReconstructorProgressDialog(task, Dialogs::statusDialogParent());

    auto closeDialog = [ dialog ] ()
    {
        dialog->hide();
        dialog->deleteLater();
    };

    connect(&task, &ReconstructorTask::progressChangedSignal, dialog, &ReconstructorProgressDialog::updateProgress);
    connect(&task, &ReconstructorTask::progressEndedSignal, dialog, closeDialog);

    dialog->show();
}

/**
 * Notice: also for loads not started by the load button (e.g. commands), so the button cancels them.
 */
void MainWindow::loadingStartedSlot()
{
    loginf;

    loading_start_time_ = boost::posix_time::microsec_clock::local_time();

    loading_ = true;

    traced_assert(load_button_);
    load_button_->setText("Stop");
}

void MainWindow::loadingDoneSlot()
{
    loginf;

    traced_assert(load_button_);

    // reconstructor uses different load meachnism, so might not be set
    if (!loading_start_time_.is_not_a_date_time())
    {
        double elapsed_s = (boost::posix_time::microsec_clock::local_time() - loading_start_time_)
                               .total_milliseconds() / 1000.0;

        loginf << "MainWindow: loading took " << String::timeStringFromDouble(elapsed_s, true)
               << ", used RAM " << String::doubleToStringPrecision(System::getProcessRAMinGB(),2) << " GB";

        loading_start_time_ = boost::posix_time::ptime(); // reset
    }

    loading_ = false;
    load_button_->setText("&Load");
    load_button_->setDisabled(false);

    emit dataLoaded();
}

void MainWindow::livePauseResumeSlot()
{
    loginf;

    AppMode app_mode = compass_.appState().appMode();

    traced_assert(app_mode == AppMode::LivePaused || AppMode::LiveRunning);

    if (app_mode == AppMode::LiveRunning)
        compass_.appState().appMode(AppMode::LivePaused);
    else // AppMode::LivePaused)
        compass_.appState().appMode(AppMode::LiveRunning);
}

void MainWindow::liveStopSlot()
{
    loginf;

    showDBError(compass_.liveStop());
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    loginf;

    shutdown();
    event->accept();

    logdbg << "done";
}

void MainWindow::shutdown()
{
    // the shutdown pumps events => a close or quit may arrive while it runs
    if (shutdown_started_)
        return;

    shutdown_started_ = true;

    QSettings settings("COMPASS", "Client");
    settings.setValue("MainWindow/geometry", saveGeometry());
    //settings.setValue("MainWindow/isMaximized", isMaximized());
    settings.setValue("MainWindow/isFullScreen", isFullScreen());

    // non-modal dialogs still open use the managers shut down below
    if (gps_trail_import_dialog_)
        delete gps_trail_import_dialog_;

    // the resolver and the critical error box belong to this window => uninstalled with it
    compass_.setUIObjectResolver(nullptr);
    msghandler::MessageHandler::setCriticalErrorHandler(nullptr);

    root_.shutdownApplication();

    if (view_deck_)
    {
        delete view_deck_;
        view_deck_ = nullptr;
    }
}

// void MainWindow::keyPressEvent ( QKeyEvent * event )
//{
//    logdbg << "'" << event->text().toStdString() << "'";
//}

void MainWindow::createContextMenu()
{
    auto& ctx_mgr = compass_.dbContextManager();

    // menu title is the active context name (or "No Context")
    QString title = ctx_mgr.hasActiveContext()
                        ? QString::fromStdString(ctx_mgr.activeContextName())
                        : "No Context";

    context_menu_ = menuBar()->addMenu(title);
    context_menu_->setToolTipsVisible(true);

    // Edit
    context_edit_action_ = new QAction("Edit...", context_menu_);
    context_edit_action_->setToolTip("Edit the current context");
    connect(context_edit_action_, &QAction::triggered, this, [this]()
    {
        // DBContents shown in the colors palette
        std::vector<std::string> dbcontent_names;
        for (const auto& [ name, dbcontent ] : compass_.dbContentManager())
            if (dbcontent && dbcontent->containsTargetReports())
                dbcontent_names.push_back(name);

        context::DBContextEditDialog dialog(compass_.dbContextManager(), dbcontent_names, this);
        dialog.exec();
    });
    context_menu_->addAction(context_edit_action_);

    // Switch submenu
    context_switch_menu_ = context_menu_->addMenu("Switch");
    context_switch_menu_->setToolTip("Switch to another context");

    for (const auto& name : ctx_mgr.contextNames())
    {
        if (name == ctx_mgr.activeContextName())
            continue;

        QAction* act = new QAction(QString::fromStdString(name), context_switch_menu_);
        connect(act, &QAction::triggered, this, [this, name]()
        {
            compass_.dbContextManager().setActiveContext(name);
        });
        context_switch_menu_->addAction(act);
    }

    bool can_switch = !context_switch_menu_->isEmpty();
    context_switch_menu_->setEnabled(can_switch);
    context_switch_menu_->setToolTip(can_switch ? "Switch to another context"
                                                : "No other contexts available");

    // Compare
    context_compare_action_ = new QAction("Compare...", context_menu_);
    context_compare_action_->setToolTip("Compare contexts");
    context_compare_action_->setEnabled(false); // deferred
    context_menu_->addAction(context_compare_action_);

    context_menu_->addSeparator();

    // New
    context_new_action_ = new QAction("New...", context_menu_);
    context_new_action_->setToolTip("Create a new empty context");
    connect(context_new_action_, &QAction::triggered, this, [this]()
    {
        context::DBContextCreateDialog dialog(compass_.dbContextManager(), this);
        if (dialog.exec() == QDialog::Accepted)
            compass_.dbContextManager().setActiveContext(dialog.createdContextName());
    });
    context_menu_->addAction(context_new_action_);

    // Copy
    context_copy_action_ = new QAction("Copy...", context_menu_);
    context_copy_action_->setToolTip("Copy a context under a new name");
    connect(context_copy_action_, &QAction::triggered, this, [this]()
    {
        context::DBContextCopyDialog dialog(compass_.dbContextManager(), this);
        dialog.exec();
    });
    context_menu_->addAction(context_copy_action_);

    // Delete
    context_delete_action_ = new QAction("Delete...", context_menu_);
    bool can_delete = ctx_mgr.contextNames().size() > 1;
    context_delete_action_->setEnabled(can_delete);
    context_delete_action_->setToolTip(can_delete ? "Delete one or more contexts"
                                                  : "Cannot delete the last remaining context");
    connect(context_delete_action_, &QAction::triggered, this, [this]()
    {
        context::DBContextDeleteDialog dialog(compass_.dbContextManager(), this);
        dialog.exec();
    });
    context_menu_->addAction(context_delete_action_);

    // update menu when context or DB state changes
    connect(&ctx_mgr, &context::DBContextManager::activeContextChangedSignal,
            this, &MainWindow::updateContextMenuTitle);
    connect(&ctx_mgr, &context::DBContextManager::contextsChangedSignal,
            this, &MainWindow::updateContextMenuTitle);
    connect(&ctx_mgr, &context::DBContextManager::countsChangedSignal,
            this, &MainWindow::updateContextMenuTitle);
}

void MainWindow::updateContextMenuTitle()
{
    if (!context_menu_)
        return;

    auto& ctx_mgr = compass_.dbContextManager();
    QString title = ctx_mgr.hasActiveContext()
                        ? QString::fromStdString(ctx_mgr.activeContextName())
                        : "No Context";
    context_menu_->setTitle(title);

    // rebuild switch submenu
    context_switch_menu_->clear();
    for (const auto& name : ctx_mgr.contextNames())
    {
        if (name == ctx_mgr.activeContextName())
            continue;

        QAction* act = new QAction(QString::fromStdString(name), context_switch_menu_);
        connect(act, &QAction::triggered, this, [this, name]()
        {
            compass_.dbContextManager().setActiveContext(name);
        });
        context_switch_menu_->addAction(act);
    }

    bool db_has_data = compass_.dbOpened() && ctx_mgr.hasInsertedData();

    bool can_switch = !context_switch_menu_->isEmpty() && !db_has_data;
    context_switch_menu_->setEnabled(can_switch);
    context_switch_menu_->setToolTip(db_has_data  ? "Cannot switch context while a database with imported data is open"
                                   : can_switch   ? "Switch to another context"
                                                  : "No other contexts available");

    // update new action
    context_new_action_->setEnabled(!db_has_data);
    context_new_action_->setToolTip(db_has_data ? "Cannot create contexts while a database with imported data is open"
                                                : "Create a new empty context");

    // update delete action
    bool can_delete = ctx_mgr.contextNames().size() > 1 && !db_has_data;
    context_delete_action_->setEnabled(can_delete);
    context_delete_action_->setToolTip(db_has_data  ? "Cannot delete contexts while a database with imported data is open"
                                     : can_delete   ? "Delete one or more contexts"
                                                    : "Cannot delete the last remaining context");
}

void MainWindow::createDebugMenu()
{
    //add debug menu entry
    auto debug_menu = menuBar()->addMenu("Debug");

        //entries of the test labs, then of the plugins (e.g. their test labs)
    DebugMenuEntries entries;

    if (root_.appHooks().debug_menu_entries)
        entries = root_.appHooks().debug_menu_entries(root_);

    for (auto plugin : root_.appHooks().plugins)
    {
        auto plugin_entries = plugin->debugMenuEntries();
        entries.insert(entries.end(), plugin_entries.begin(), plugin_entries.end());
    }

        //build the entries, entries with the same path share their submenus
    std::map<std::vector<std::string>, QMenu*> submenus;

    for (const auto& entry : entries)
    {
        QMenu*                   menu = debug_menu;
        std::vector<std::string> path;

        for (const auto& submenu_name : entry.menu_path)
        {
            path.push_back(submenu_name);

            auto it = submenus.find(path);
            if (it == submenus.end())
                it = submenus.emplace(path, menu->addMenu(QString::fromStdString(submenu_name))).first;

            menu = it->second;
        }

        auto action = menu->addAction(QString::fromStdString(entry.name));
        connect(action, &QAction::triggered, entry.run);
    }

        //add command shell
    {
        auto action = debug_menu->addAction("Command Shell");
        connect(action, &QAction::triggered, [ this ] () { this->showCommandShell(); });

        auto shortcut = new QShortcut(this);
        shortcut->setKey(QKeySequence(tr("Ctrl+Alt+S")));
        connect(shortcut, &QShortcut::activated, [ this ] () { this->showCommandShell(); });
    }

    debug_menu->menuAction()->setVisible(!AppState::isAppImage());
}

void MainWindow::showCommandShell()
{
    QDialog dlg(this);
    QHBoxLayout* layout = new QHBoxLayout;
    dlg.setLayout(layout);

    rtcommand::RTCommandShell* shell = new rtcommand::RTCommandShell(compass_.rtCommandManager(), &dlg);
    layout->addWidget(shell);

    dlg.resize(800, 600);
    dlg.exec();
}

void MainWindow::manageLicensesSlot()
{
    LicenseManagerDialog dlg(compass_.licenseManager(), this);
    dlg.resize(1000, 600);
    dlg.exec();
}

void MainWindow::updateWindowTitle()
{
    auto version  = compass_.licenseManager().versionString(compass_.appState().appVersion());
    auto licensee = compass_.licenseManager().licenseeString();

    auto title = version;
    if (!licensee.empty())
        title += "   |   " + licensee;

    QWidget::setWindowTitle(title.c_str());
}

void MainWindow::loadingStarted()
{
    if (tool_box_)
        tool_box_->loadingStarted();
}

void MainWindow::loadingDone()
{
    if (tool_box_)
        tool_box_->loadingDone();
}

void MainWindow::selectTool(const std::string& name)
{
    loginf << "selecting tool '" << name << "'";

    if (tool_box_)
        tool_box_->selectTool(name);
}

void MainWindow::showResult(const std::string& name)
{
    loginf << "showing result '" << name << "'";

    traced_assert(task_results_widget_);

    //select task results tool
    std::string tool_name = task_results_widget_->toolName();
    selectTool(tool_name);

    //show result of given name
    task_results_widget_->setReport(name);
}

void MainWindow::showEvaluationResult()
{
    std::string result_name = root_.evaluationManager().lastResultName();

    if (!result_name.empty())
        showResult(result_name);
}
