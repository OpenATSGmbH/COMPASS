target_sources(compass_tests PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/test_report_table_column.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_report_table_show_unused.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_report_table_model.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_latexrun.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_latex_graphics_path.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_figure_render_entries.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_report_document_layout.cpp
)
