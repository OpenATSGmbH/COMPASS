# COMPASS - Compliance Assessment

OpenATS COMPASS is a C++ application for air traffic surveillance data inspection, analysis, and evaluation. It imports EUROCONTROL ASTERIX recordings into a database for visualization, compliance assessment (e.g. EUROCAE ED-116, ED-117), and report generation.

## Platform & distribution

- **OS**: Linux 64-bit (x86_64) and Windows 10 or later (64-bit), with the same features - no macOS support
- **Tested distributions**: Debian 10+, Ubuntu/Linux Mint 20.04+, RHEL/AlmaLinux/Rocky 8+ (glibc 2.28 or newer), Windows 10
- **Distribution format**: two binary packages, downloaded from GitHub releases, no installation required:
  - Linux: AppImage (`COMPASS_<version>-x86_64.AppImage`), a single self-contained executable. Built on AlmaLinux 8 via Docker (`docker/Dockerfile_alma8`, glibc 2.28, as Debian 10) to maximize glibc compatibility across distributions.
  - Windows: zip package (`COMPASS_<version>_win64.zip` with the folder `COMPASS_<version>_win64`), started with `compass_handler.exe` (the watchdog, as in the AppImage: starts `compass_client.exe`, shows a crash message with the log file; `compass_client.exe` can also be started directly). Cross-compiled with MinGW in the `win_deb12` Docker image (`docker/Dockerfile_win_deb12`, `docker/win_build.sh`), packaged by `docker/win_deploy.sh --zip` in the same layout as the AppImage (DLLs next to the executables, `plugins/`, `compass/conf`, `compass/data`, `compass/presets`). It needs only Windows system DLLs. Test PC deployment and suite scripts: `docker/win_test/`.
  - Both use the config folder `<home>/.compass/<version>/` (`QDir::homePath()`, on Windows `C:\Users\<user>`).
- **Plugins**: ProbIMM reconstruction, the Geographic View, the DocX report export and the pro analysis inspectors (ExtraAnalysis) are closed-source plugins in a separate repository (`experimental_src/plugins/<name>/`), only published in the binary packages (AppImage and Windows zip), not in source builds. Each implements the `Plugin` interface (`src/app/plugin/plugin.h`, init steps called by `CompassRoot` / `MainWindow`). `compass_client`'s `main.cpp` loads the plugin modules (`MODULE` targets in `build/lib/compass_plugins/`, nothing links them) with `plugin_manager::loadPlugins()` (`src/app/plugin/pluginmanager.h`) from the list of expected plugins (all or none: none without `experimental_src`). A plugin is declared with the CMake macro `compass_add_plugin(<Name> <dir> [LIBRARIES <lib>...])` (top-level `CMakeLists.txt`, called in `experimental_src/CMakeLists.txt`, call order = load order): its sources are an `OBJECT` library (`compass_plugin_<name>_obj`, links `compass_plugin_sdk` and the `LIBRARIES`), linked by its `MODULE` and by `compass_tests`; the entry symbol (`COMPASS_DECLARE_PLUGIN`) is in `<dir>/<name>plugin_entry.cpp`, compiled only into the `MODULE`; the name reaches `main.cpp` as `COMPASS_EXPECTED_PLUGINS`. Plan: `readme_plugins.md`.
- **Licensing**: Source code is GPL-3.0; the binaries (AppImage, Windows zip) are CC BY 4.0; Geographic View is closed-source (binary packages only). Free for all use including commercial.
- **Headless mode**: `compass_client --headless` (also `compass_handler --headless`) runs without a user interface: no `MainWindow`, no views, no dialogs, so no display and no GPU needed. It needs `--quit` (batch run) or `--open_rt_cmd_port` (remote control). On Linux `main.cpp` sets `QT_QPA_PLATFORM=offscreen` (unless set), the AppImage bundles `libqoffscreen.so` (`EXTRA_PLATFORM_PLUGINS` in `docker/deploy_compass.sh`, checked by `docker/check_appimage.sh`); Windows keeps its default platform. A window shown headless ends the process with exit code 10 (stray window guard in `Client::notify()`). Not available headless: the `ui*` commands, `export_view_points_report` (registered by `MainWindow`), `set_map` (needs a Geographic View). Plan and status: `readme_headless.md`, user documentation: `readme_cli.md`.
- **Hardware requirements** (GUI; headless needs no GPU): Minimum 2+ physical CPU cores, dedicated NVidia or ATI GPU (native drivers, OpenGL 3.0+), 8 GB RAM. Recommended: Intel i5+, 16 GB+ RAM. Large datasets (>1M reports/hour): 32 GB RAM.

## Application architecture

COMPASS is a **monolithic Qt5 desktop application** with a **DuckDB** embedded database backend. There is no client-server split - the GUI, database, and processing engine run in a single process (`compass_client`), with a separate `compass_handler` watchdog process for long-running/live deployments. With `--headless` the same process runs without the GUI (see Headless mode above).

**Key architectural layers:**
- **GUI layer**: Qt5 Widgets with signals/slots. Main thread runs the Qt event loop; views render from a single shared in-memory dataset.
- **Data layer**: Columnar `Buffer`/`NullableVector<T>` containers loaded from DuckDB. Only one unified dataset exists at a time; all views share it.
- **Processing layer**: Async job management (`JobManager`), parallelized via Intel TBB. Reconstruction and evaluation run in background jobs on worker threads.
- **3D rendering**: OpenSceneGraph + osgEarth for the Geographic View. Runs on the main thread with 1-second update intervals and overload detection (skip rendering at >3s latency, skip ASTERIX decoding at >60s).
- **Configuration**: `Configurable` base class - most components inherit from it. Parameters are auto-serialized to/from JSON files in `~/.compass/<version>/`. Read at startup, written at shutdown.
- **External interfaces**: CLI for batch processing (options executed in order), TCP runtime command interface (`localhost:27960`) for controlling a running instance from Python or other tools.

**Design patterns**: Dependency injection (not singletons) - the composition root `CompassRoot` (`src/app/compassroot.h`, owned by `Client`) creates `COMPASS` and all managers, wires them and runs the startup and shutdown sequence. `COMPASS` (`src/app/compass.h`) is the application facade of the app layer (DB session, app state, config parameters): it holds pointers to the core managers and the provider interfaces of the upper ones, it does not own them. The managers get their dependencies injected (constructor and `setManagers(...)` from `CompassRoot`) and expose them as accessors (e.g. `task_.manager().dbContentManager()`). Only `Logger` and `RTCommandRegistry` are true singletons (via `Singleton` base class). Qt signals/slots throughout GUI, `Configurable` inheritance for JSON persistence, smart pointers (`unique_ptr`/`shared_ptr`).

## Library layering

The code is split into shared libraries with acyclic dependencies, linked with `-Wl,--no-undefined` (each library must link everything it uses). Each library is one directory, and a library may only depend on the libraries below it (bottom to top):

| Layer | Library | Directory |
|---|---|---|
| 1 | `compass_util` | `src/util/` |
| 2 | `compass_config` | `src/config/` |
| 3 | `compass_core` | `src/core/` (incl. `db/`, `gui/`, `latex/`, `context/`, ...) |
| 4 | `compass_gui` | `src/gui/` |
| 5 | `compass_filter`, `compass_reconstruction` | `src/filter/`, `src/reconstruction/` |
| 6 | `compass_view` | `src/view/` |
| 7 | `compass_result` | `src/result/` |
| 8 | `compass_eval` | `src/eval/` |
| 9 | `compass_task` | `src/task/` |
| 10 | `compass_app`, `compass_client` | `src/app/` |

Rules:
- **Only downward dependencies**, in includes and in `target_link_libraries`. A library's include paths only reach its own directory and, through its links, the libraries below it, so an upward `#include` does not compile. Never add include paths into other module directories or global include paths into `src/`.
- **Upward calls** go through an interface in the lower layer, implemented by the upper one and wired in `CompassRoot` (e.g. `IViewProvider`, `IFilterProvider`, `IEvalProvider` in core, `ITaskProvider` in result, injected via `setManagers(...)`, e.g. `dbcont_man.viewProvider()`). Upward notifications are signals, connected in `CompassRoot`.
- **Directory = library.** Code that belongs to another library is moved there (`git mv`), never compiled into a target from another directory or referenced with `../` paths in CMake.
- **Includes are relative to the library's include directories** (e.g. `"report/section.h"`, `"dbcontent/dbcontentmanager.h"`), not to `src/`.
- **Classes with signals carry their library's export macro** `COMPASS_<LIB>_API` (`#include "compass_<lib>_export.h"`, generated per library by `generate_export_header`), e.g. `class COMPASS_CORE_API DBContentManager : ...`. On Windows (MinGW) a pointer-based `connect()` to a signal of a class in another DLL only finds the signal with `dllimport`; everything else is exported by `-Wl,--export-all-symbols` without annotations. Plugin classes need none.
- **Check:** `python3 scripts/check_layering.py --build-dir build` checks the headers each compiled file actually includes and the CMake link and include paths (without `--build-dir` it analyzes the include lines). It is run manually (not part of the build or CI), e.g. after larger refactorings; the allowlist `scripts/layering_allowlist.txt` is empty and may not grow.
- **Sub-layers inside `compass_core`** (bottom to top): `base` (incl. the directory `ui/`: `IAppUI` and its helpers, no widgets) → `rtcommand` (incl. `test/`) → `gui` → `services` (job, unit, sector, license) → `dbinterface` → `context` → `projection` → `dbcontent` (incl. `db/job`, `i*provider.h`) → `ui` (`source/`). The check verifies them too; the allowlist `scripts/layering_core_allowlist.txt` is empty and may not grow (workstream I in `readme_dependencies.md`). `DBInterface` is generic database access; DB content specific access (DB content tables, targets table) goes through `DBContentDB` (`dbcont_man.contentDB()`).
- **`compass.h` only at app level:** it lives in `src/app/` (so an include from a lower `src/` library does not compile); besides `src/app/` only the app-level parts of `experimental_src/` (`rtcommand/`, `test/`, linked to `compass_app`) may include it. `compass_app` never names these parts: `compass_client`'s `main.cpp` hooks them in via `AppHooks` (`src/app/apphooks.h`, reached via `CompassRoot::appHooks()`). The check enforces this for `src/` and `experimental_src/`; the allowlist `scripts/layering_compass_allowlist.txt` is empty and may not grow (workstream J). Code above core gets its managers directly (e.g. `filter_manager.dbContextManager()`, `view_->viewManager().appState()`).
- **Plugins** (`experimental_src/plugins/<name>/`) sit on top: they link the host through the INTERFACE target `compass_plugin_sdk` (`src/app/CMakeLists.txt`), and the host never names plugin types. They register through generic extension points, e.g. sub-configurable factories (`DECLARE_SUBCONFIGURABLE_FACTORY`, `src/config/subconfigurablefactory.h`, plugin types listed by the host and filled with `addPlugin()`), creator registries for other extension points (`DECLARE_CREATOR_REGISTRY`, `src/util/creatorregistry.h`, e.g. `ReportExport::exporterRegistry()`, `AnalyzeDataSourceTask::inspectorRegistry()`), virtuals like `ReconstructorBase::createKalmanInterface()` / `createWidget()` and `View::visitLatex()`, and interfaces like `GeoImageSink`. Plan and decisions: `readme_plugins.md`, background of the layering: `readme_dependencies.md`.

## Build

```bash
cmake -B build -S .
make -C build -j$(nproc)
```

Build output goes to `build/bin/` (executables) and `build/lib/` (libraries).

Third-party libraries linked into the COMPASS libraries must be shared or built with `-fPIC`: jASTERIX and NemaTode (hpuhr fork) are built shared (their default), see `docker/build_jasterix.sh` and the Dockerfiles.

**C++ standard**: The project uses **C++17** (`-std=c++17`). The AppImage is built inside an AlmaLinux 8 Docker container (see `docker/Dockerfile_alma8`) using GCC 13 (gcc-toolset-13), the Windows package with MinGW GCC 14.2 (mingw-w64 13.0.0, built from source in `docker/Dockerfile_win_deb12`). C++17 features such as structured bindings (`auto [x, y] = ...`), `std::optional`, `std::variant`, `if constexpr`, `std::string_view`, and `std::any` are available and may be used freely.

**Targets:**
- `compass_util` ... `compass_task`, `compass_app` - the libraries, see Library layering
- `compass_client` - GUI application
- `compass_handler` - watchdog process
- `compass_tests` - unit tests

## Testing

Framework: **Catch2** (header-only, in `lib/catch.hpp`)

```bash
./build/bin/compass_tests
```

Unit tests live inside each module's `unit_tests/` subdirectory (e.g. `src/core/unit_tests/`, `src/filter/unit_tests/`, `src/config/unit_tests/`, `src/gui/unit_tests/`, `experimental_src/unit_tests/`). Test files are named `test_<topic>.cpp`. A dedicated `test_main.cpp` in `src/unit_tests/` defines `CATCH_CONFIG_MAIN`. Tests use `TEST_CASE`, `SECTION`, `REQUIRE`, and `Approx()`.

When adding tests, add new `test_<topic>.cpp` files in the appropriate module's `unit_tests/` directory and register them in that module's `unit_tests/CMakeLists.txt`. The top-level test CMakeLists is `src/unit_tests/CMakeLists.txt`.

The unit tests take their resources from the repository, never from `~/.compass` (CI containers have none): `test_main.cpp` points `Utils::Files::setDataDirectory()` to the repository's `data/` (used by all `Utils::Files::dataDirectory()` lookups: icons, images, fonts, maps, ...), and tests read other files via `COMPASS_SOURCE_DIR` (e.g. `conf/default/`). Application code reads data resources via `Utils::Files::dataDirectory()`, not `HOME_DATA_DIRECTORY`.

## Project structure

```
src/                    Main source code, one directory per library (see Library layering)
  util/                 compass_util: utilities (logger.h, singleton.h, files, strings, time, global.h)
  config/               compass_config: configuration framework (Configurable, ConfigurationManager)
  core/                 compass_core
    appstate.h          App state and global settings (AppState)
    i*provider.h        Interfaces for upward calls (view, filter, eval), implemented by upper managers
    buffer/             Core data container (Buffer, NullableVector<T>)
    db/                 Database layer
      dbcontent/        Database content types, variables, targets, labels
      interface/        Database backend (DuckDB)
    context/            DB context, data source and sector context
    gui/                Generic widgets used by core (dialogs, popup menu, range edit, ...)
    job/                Async job management (JobManager, async tasks)
    latex/              LaTeX document generation
    net/                Networking
    projection/         Geographic projections (OGR, RS2G, geo)
    rtcommand/          Runtime command interface
    sector/             Airspace sector definitions
    source/             Data source management
    unit/               Physical unit management
    unit_tests/         Core unit tests (buffer, projection, number)
  gui/                  compass_gui: shared GUI widgets and helpers
  filter/               compass_filter: data filtering system
  reconstruction/       compass_reconstruction: trajectory reconstruction (simple reconstructor, associator)
  view/                 compass_view: view system
    viewbase/           Base view classes
    gridview/           2D grid visualization
    histogramview/      Histogram visualization
    points/             View points (report/: view points LaTeX report)
    scatterplotview/    Scatter plot visualization
    tableview/          Text table visualization
  result/               compass_result: task results (TaskResult, TaskResultDB), report model and exporters
  eval/                 compass_eval: evaluation framework
    requirement/        Requirement definitions (detection, position, speed, ...)
    results/            Evaluation results
  task/                 compass_task: task system (TaskManager, import, reconstruction, analysis, calc)
    import/             Import tasks and parsing (asterix/, json/, gps/, view_points/)
  app/                  compass_app, compass_client, compass_handler
    compass.h           COMPASS application facade (DB session, app state, config parameters, command host)
    compassroot.h       Composition root: creates COMPASS and the managers, wiring, startup/shutdown
    plugin/             Plugin interface (plugin.h), loading of plugin modules (pluginmanager.h)
    client/             GUI application (Client, MainWindow, main.cpp)
    watchdog/           Watchdog process (compass_handler)
  unit_tests/           Test main (CATCH_CONFIG_MAIN) and top-level test CMakeLists
experimental_src/       Experimental features (separate git repo)
  plugins/probimm/      ProbIMM plugin: advanced reconstruction (Kalman, JPDA, ProbIMM)
  plugins/geoview/      Geographic view plugin (OSG/osgEarth)
  plugins/docx/         DocX plugin: DOCX document library + report exporter
  plugins/extraanalysis/  ExtraAnalysis plugin: pro inspectors of Analyze Data Source (MLAT, ADS-B, SMR)
  unit_tests/           Experimental unit tests
lib/                    Third-party headers (catch.hpp, json.hpp, spline.h)
conf/                   Runtime configuration (JSON)
data/                   Runtime data (icons, textures, maps, ASTERIX definitions)
cmake_modules/          CMake find-scripts for dependencies
doc/                    Documentation and user manual (LaTeX)
```

## Code conventions

### Naming
- **Files:** lowercase with underscores: `main_window.cpp`, `buffer.h`
- **Headers:** `.h` (not `.hpp`), use `#pragma once`
- **Classes:** PascalCase: `Buffer`, `DBContent`, `ViewManager`
- **Functions:** camelCase: `dbOpened()`, `addProperty()`, `lastUsedPath()`
- **Member variables:** snake_case with trailing underscore: `db_opened_`, `app_mode_`
- **Local variables:** snake_case without trailing underscore
- **Qt signals:** suffixed with `Signal`: `databaseOpenedSignal()`
- **Qt slots:** suffixed with `Slot`: `databaseOpenedSlot()`

### Patterns
- **COMPASS access:** `COMPASS` is not a singleton - it is created by `CompassRoot` and used only by the app level (`CompassRoot`, `Client`, `MainWindow`, the app-level runtime commands, the test lab). Other code reaches its dependencies via the parent chain, e.g. `task_.manager().dbContentManager()`, `view_->viewManager().dbContextManager()`. `COMPASS` offers the core managers it needs for the DB session and the command host (DB interface, DB content, DB context, license, projection, runtime commands) and `viewProvider()` for the view lookups of the command host.
- **Inside `compass_core`** nothing uses `COMPASS`. Core managers take `Configurable` as parent and get their dependencies directly (`AppState&`, peers via `setManagers(...)` from `CompassRoot`, e.g. `dbcont_man.dbInterface()`, `ctx_man.appState()`). App state and global settings live in `AppState` (`src/core/appstate.h`), reached via `appState()` (`COMPASS` has no forwards for them). Runtime command execution reaches the application through `rtcommand::IRTCommandHost` (implemented by `COMPASS`); object paths below `compass` (configurables) are resolved in core, the widget roots (`mainwindow`, `dialog`, `popup`, `last_view`, ...) through the `rtcommand::IUIObjectResolver` that `MainWindow` installs (`WidgetObjectResolver`, none headless). The UI test code (`ui*` commands, injection, widget get/set) is in `compass_gui` (`src/gui/uitest/`).
- **Upper managers** (`FilterManager`, `ViewManager`, `EvaluationManager`, `TaskManager`) are reached through their own library's parent chain (`view_->viewManager()`, `task().manager()`). Their peers are set by `CompassRoot` via `setManagers(...)` and exposed as accessors (e.g. `task().manager().viewManager()`). Every manager with peers set after construction implements `IManager` (`src/core/imanager.h`): `checkWired()` returns whether all of them are present, and `CompassRoot::startManagers()` asserts it for all such managers at its end (a new manager with `setManagers(...)` must be added there). The app layer uses `CompassRoot`'s accessors (`MainWindow::root_`).
- **View system, data part and UI part:** `ViewManager` (`src/view/viewmanager.h`) is the data part: displayed dataset and load / live lifecycle, selection, view points, reload state, read sets; it names no view or widget class. `ViewDeckManager` (`src/view/viewdeckmanager.h`) is the UI part: view containers and windows, the view registry and lookups (`views()`, `viewsOfType<>()`, `latestView()`, ...), presets, compatible views on a shown view point, the view points report generator. `MainWindow` creates it and hands it to `CompassRoot::setViewDeckManager()`, which installs it as the view UI (`IViewUI`, `ViewManager::setViewUI()`) and clears it when the shutdown closes the views; installing makes `ViewManager` create its stored containers through `IViewUI::createChild()` (it stays their configuration parent, a new window goes through `addUIChild()`). Headless there is none: every view call is skipped and the container config stays stored. Views reach the data part via `view->viewManager()` and the UI part via `view->deckManager()`; the app level reaches the UI part via `CompassRoot::viewDeckManager()` (nullptr headless, e.g. `set_map` then fails).
- **Runtime commands** get their managers in the constructor (no static manager pointers) and are registered by the `init_*_commands(registry, managers...)` function of their module via `registry.registerCommand<Cmd>(managers...)`; the `DECLARE_RTCOMMAND` macro only declares name and description. App-level commands take `CompassRoot&` (`src/app/app_commands*.cpp`). All commands are registered in the `CompassRoot` constructor (plugins, extra commands, app commands), so they work headless; `MainWindow` registers only the UI commands (`ui*` UI test commands, `export_view_points_report`). The registry is cleared at the start of `CompassRoot::shutdown()`.
- **True singletons:** Only `Logger::getInstance()` and `RTCommandRegistry::instance()` (both inherit from `Singleton` base class in `src/util/singleton.h`).
- **Configurable base class:** most components inherit from `Configurable` for JSON-based config persistence
- **Qt signals/slots** throughout the GUI layer; `Q_OBJECT` macro required
- **No widgets or dialogs cached in non-UI classes:** the widget or dialog governs the data class, not the other way round. It is created on the fly by its UI host (e.g. `MainWindow`, a parent widget), gets the data class as a reference, reads or modifies the data on demand when shown, and is owned and destroyed by the host. The data class has no widget members and no `widget()` / `dialog()` accessors; it reports changes by signals the widget connects to (e.g. `FilterManager::filterChangedSignal`). State that must live on without the widget belongs in a model class owned by the data class (e.g. `SensorStatusTracker` for the Sensor Status tool, the view points model of `ViewManager`).
- **Menus are built by the UI that shows them:** data classes build no `QMenu` / `QAction` (nor widget actions or dialogs opened from menu entries); they only provide the operations and the state a menu shows (e.g. `EvaluationTaskResult::showFullUTN()`, the interest factor switches). Generic UI gets type-specific entries through providers registered by the UI host (e.g. `IResultMenuProvider` for the report tables, implemented by `EvaluationResultMenus`, registered by `MainWindow` via `ReportWidget::setMenuProvider()`) or through lists of name and function (`DebugMenuEntry` from `Plugin::debugMenuEntries()` and `AppHooks::debug_menu_entries`, the callbacks of a report table content).
- **No UI on data paths (headless):** data code (managers, tasks, generators, anything a runtime command reaches) shows no dialogs, message boxes, progress dialogs or cursors:
  - errors and "done" information: return `Result` / `ResultT<T>`, the UI caller shows the box, a runtime command puts the error into its result;
  - questions: asked by the UI before the operation and passed as a parameter or setting; real mid-operation decisions via a `std::function` hook installed by the UI host (e.g. the conflict resolver of `DBContextManager`), without a hook the non-interactive default applies;
  - progress and busy state: `ProgressScope`, `BusyScope` (`src/core/ui/appui.h`) and `app_ui::runTask()` (`src/core/job/appuitask.h`) report to the `IAppUI` (`src/core/ui/iappui.h`) installed in `AppState` (`appState().appUI()`): `WidgetAppUI` (`src/gui/`) with the GUI, none headless (the scopes then only log). Dialogs with their own content (e.g. ASTERIX import status) are created by `MainWindow` from task signals;
  - config dialogs: created by the UI host, which calls `run()` after the dialog is accepted (and sets the task's `allowUserInteractions(true)`); dialogs never call `run()`;
  - UI-only code (widgets, test labs) runs an async task with a progress dialog via `AsyncTaskDialog::run()` (`src/gui/asynctaskdialog.h`).
- **Smart pointers:** prefer `std::unique_ptr` and `std::shared_ptr`
- **Buffer/NullableVector<T>:** columnar data storage - the central data structure for surveillance records. Supports bool, char, uchar, int, uint, long, ulong, float, double, string, json, ptime.
- **PropertyList / PropertyDataType:** type-safe schema for Buffer columns

### Logging
Use the LOG4CPP-based stream macros defined in `logger.h`. They auto-prepend the function name and are used like C++ output streams:
- `logerr` - errors (always printed)
- `logwrn` - warnings
- `loginf` - informational messages
- `logdbg` - debug (compiled in, but filtered by runtime log level)

Usage: `loginf << "loaded " << count << " records";`

Do **not** use `std::cout`, `std::cerr`, `printf`, or `qDebug()` for application logging.

### License header
All source files must include the GPL-3.0 header (see any existing `.h`/`.cpp` file).

## Key dependencies

- **Qt5** (Widgets, Core, OpenGL, Charts, Test)
- **Boost** (regex, system, program_options, filesystem, iostreams, thread, stacktrace_backtrace)
- **Eigen3** - linear algebra
- **DuckDB** - embedded database backend
- **GDAL** - geographic data
- **OpenSceneGraph** - 3D rendering
- **osgEarth** - geographic visualization
- **GeographicLib** - geographic calculations
- **jASTERIX** - ASTERIX data decoding
- **LOG4CPP** - logging
- **TBB** - threading
- **nlohmann/json** - JSON (header-only in `lib/`)
