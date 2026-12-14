cmake_minimum_required(VERSION 3.0.2)
project(go2_navigation)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY navigation perception native vendor control scripts bin provenance docs config tests
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
        USE_SOURCE_PERMISSIONS
        PATTERN "__pycache__" EXCLUDE PATTERN "logs" EXCLUDE PATTERN "runs" EXCLUDE)
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
