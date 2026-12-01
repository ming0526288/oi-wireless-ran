add_library(vrtsim MODULE vrtsim.c)
target_link_libraries(vrtsim PRIVATE shm_td_iq_channel pthread)
set_target_properties(vrtsim PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
