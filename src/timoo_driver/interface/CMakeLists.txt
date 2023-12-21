


##################################################################################################
## install
##################################################################################################
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  DESTINATION interface
  FILES_MATCHING 
  PATTERN "*.h"
  PATTERN "*.hpp"
)

