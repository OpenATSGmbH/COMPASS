
target_include_directories(compass_core PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}"
    )

# the UI test code (injection, widget get / set, ui* commands) is in compass_gui (src/gui/uitest/)
target_sources(compass_core
PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}/ui_test_common.h"
    "${CMAKE_CURRENT_LIST_DIR}/ui_test_testable.h"
    "${CMAKE_CURRENT_LIST_DIR}/ui_test_conversions.h"
    "${CMAKE_CURRENT_LIST_DIR}/ui_test_file_dialog.h"

PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/ui_test_file_dialog.cpp"
)
