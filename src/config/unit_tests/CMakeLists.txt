target_sources(compass_tests PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/test_configurable.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_leaf_configurables.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_interior_configurables.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_subconfigurable_factory.cpp
    ${CMAKE_CURRENT_LIST_DIR}/test_configjson.cpp
)
