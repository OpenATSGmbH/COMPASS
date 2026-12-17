
target_include_directories(compass_core PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}"
    )

target_sources(compass_core
    PUBLIC
        "${CMAKE_CURRENT_LIST_DIR}/iappui.h"
        "${CMAKE_CURRENT_LIST_DIR}/appui.h"
    PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/appui.cpp"
)
