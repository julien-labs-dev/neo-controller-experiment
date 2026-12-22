add_executable(neo_demo demo.cpp)
target_link_libraries(neo_demo PRIVATE neo::core)
neo_defaults(neo_demo)
install(TARGETS neo_demo RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
