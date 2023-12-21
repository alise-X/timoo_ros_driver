


# Add library
add_subdirectory(./common)
add_subdirectory(./interface)
add_subdirectory(./input)
add_subdirectory(./data_parser)


aux_source_directory(. DIR_SRCS)
# aux_source_directory( DIR_SRCS)

# The recommended prefix ensures that target names across packages don't collide
add_library(timoo_driver SHARED
  timoo_driver.cpp
)

target_link_libraries(timoo_driver
  timoo_input
  timoo_data_parser
)


