add_library(compass_gui SHARED "")

# COMPASS_GUI_API for the classes with signals (top-level CMakeLists.txt)
generate_export_header(compass_gui
    EXPORT_MACRO_NAME COMPASS_GUI_API
    EXPORT_FILE_NAME "${CMAKE_CURRENT_BINARY_DIR}/compass_gui_export.h")
target_include_directories(compass_gui PUBLIC "${CMAKE_CURRENT_BINARY_DIR}")

target_sources(compass_gui
    PUBLIC
        "${CMAKE_CURRENT_LIST_DIR}/apppalette.h"
        "${CMAKE_CURRENT_LIST_DIR}/autoresumedialog.h"
        "${CMAKE_CURRENT_LIST_DIR}/invalidqlineedit.h"
        "${CMAKE_CURRENT_LIST_DIR}/formatselectionwidget.h"
        "${CMAKE_CURRENT_LIST_DIR}/datatypeformatselectionwidget.h"
        "${CMAKE_CURRENT_LIST_DIR}/groupbox.h"
        "${CMAKE_CURRENT_LIST_DIR}/selectdatasourceswidget.h"
        "${CMAKE_CURRENT_LIST_DIR}/textinputdialog.h"
        "${CMAKE_CURRENT_LIST_DIR}/fileimportdialog.h"
        "${CMAKE_CURRENT_LIST_DIR}/colorscaleselection.h"
        "${CMAKE_CURRENT_LIST_DIR}/propertyvalueedit.h"
        "${CMAKE_CURRENT_LIST_DIR}/logwidget.h"
        "${CMAKE_CURRENT_LIST_DIR}/timewindowcollectionwidget.h"
        "${CMAKE_CURRENT_LIST_DIR}/timewindowdialog.h"
        "${CMAKE_CURRENT_LIST_DIR}/noscrollqspinbox.h"
        "${CMAKE_CURRENT_LIST_DIR}/styledlabel.h"
        "${CMAKE_CURRENT_LIST_DIR}/test_plot.h"
        "${CMAKE_CURRENT_LIST_DIR}/progressview.h"
        "${CMAKE_CURRENT_LIST_DIR}/widgetappui.h"
        "${CMAKE_CURRENT_LIST_DIR}/asynctaskdialog.h"
        "${CMAKE_CURRENT_LIST_DIR}/rtcommand_shell.h"
    PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/apppalette.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/autoresumedialog.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/formatselectionwidget.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/datatypeformatselectionwidget.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/groupbox.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/selectdatasourceswidget.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/textinputdialog.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/fileimportdialog.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/colorscaleselection.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/propertyvalueedit.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/logwidget.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/timewindowcollectionwidget.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/timewindowdialog.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/styledlabel.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/test_plot.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/progressview.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/widgetappui.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/asynctaskdialog.cpp"
        "${CMAKE_CURRENT_LIST_DIR}/rtcommand_shell.cpp"
)

include("${CMAKE_CURRENT_LIST_DIR}/uitest/CMakeLists.txt")

target_include_directories(compass_gui PUBLIC "${CMAKE_CURRENT_LIST_DIR}")

target_link_libraries(compass_gui
    PUBLIC
        compass_core
        Qt5::Widgets
        Qt5::Charts
        Qt5::Test # uitest/ui_test_event_injections.cpp (QTest key and mouse events)
)

compass_automoc(compass_gui)
