cmake_minimum_required(VERSION 3.19)
project(xgoduck_description)
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Normal checkout layout; Docker supplies an explicit input snapshot instead.
get_filename_component(default_repo "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(XGODUCK_REPO_ROOT "${default_repo}" CACHE PATH "Repository containing pinned XGO inputs")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_description.py"
    --repo-root "${XGODUCK_REPO_ROOT}" --check
    --mesh-dir "${CMAKE_CURRENT_BINARY_DIR}/meshes"
  COMMAND_ERROR_IS_FATAL ANY
)
install(DIRECTORY urdf "${CMAKE_CURRENT_BINARY_DIR}/meshes" DESTINATION share/${PROJECT_NAME})
install(FILES package.xml README.md NOTICE.md DESTINATION share/${PROJECT_NAME})
install(FILES "${XGODUCK_REPO_ROOT}/reference/xgoduck/xgoduck_rl/LICENSE"
  DESTINATION share/${PROJECT_NAME} RENAME LICENSE)
ament_package()
