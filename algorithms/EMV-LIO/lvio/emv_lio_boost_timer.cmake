# LVIO benchmark: included right after project(emv_lio) via CMAKE_PROJECT_emv_lio_INCLUDE (Dockerfile); no source change.
# GTSAM 4.0 (borglab PPA, as LVI-SAM's README) exports Boost::timer in its link interface. LVI-SAM's CMakeLists
# requests that component (find_package(Boost REQUIRED COMPONENTS timer)); EMV-LIO's asks only for filesystem,
# program_options and system, so the imported target is undefined and the linker gets a literal "-lBoost::timer"
# (imuPreintegration, mapOptmization). This defines it, as LVI-SAM does.
find_package(Boost REQUIRED COMPONENTS timer)
