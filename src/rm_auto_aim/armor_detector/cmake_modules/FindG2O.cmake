IF(UNIX)
  FIND_PATH(G2O_INCLUDE_DIR
    NAMES g2o/core/sparse_optimizer.h
    PATHS /usr/local/include /usr/include ${CMAKE_PREFIX_PATH}
    NO_DEFAULT_PATH)
  SET(G2O_INCLUDE_DIRS ${G2O_INCLUDE_DIR})

  FIND_LIBRARY(G2O_CORE_LIB NAMES g2o_core PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)
  FIND_LIBRARY(G2O_STUFF_LIB NAMES g2o_stuff PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)
  FIND_LIBRARY(G2O_TYPES_SLAM3D_LIB NAMES g2o_types_slam3d PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)
  FIND_LIBRARY(G2O_TYPES_SBA_LIB NAMES g2o_types_sba PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)
  FIND_LIBRARY(G2O_SOLVER_DENSE_LIB NAMES g2o_solver_dense PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)
  FIND_LIBRARY(G2O_SOLVER_CSPARSE_LIB NAMES g2o_solver_csparse PATHS /usr/local/lib /usr/lib/x86_64-linux-gnu /usr/lib)

  SET(G2O_LIBRARIES "")
  FOREACH(_lib G2O_CORE_LIB G2O_STUFF_LIB G2O_TYPES_SLAM3D_LIB G2O_TYPES_SBA_LIB G2O_SOLVER_DENSE_LIB G2O_SOLVER_CSPARSE_LIB)
    IF(${_lib})
      LIST(APPEND G2O_LIBRARIES ${${_lib}})
    ENDIF()
  ENDFOREACH()

  IF(G2O_INCLUDE_DIR AND G2O_CORE_LIB)
    SET(G2O_FOUND TRUE)
    IF(NOT G2O_FIND_QUIETLY)
      MESSAGE(STATUS "Found g2o headers: ${G2O_INCLUDE_DIR}")
      MESSAGE(STATUS "Found libg2o: ${G2O_LIBRARIES}")
    ENDIF()
  ELSE()
    IF(G2O_FIND_REQUIRED)
      MESSAGE(FATAL_ERROR "Could not find g2o!")
    ENDIF()
  ENDIF()
ENDIF(UNIX)
