cmake_minimum_required(VERSION 3.14)
project(orbital_physics_relativity_unit LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CPM_USE_LOCAL_PACKAGES ON)
set(PHYSICS_RELATIVITY_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH "Module source")
include(${PHYSICS_RELATIVITY_SOURCE_DIR}/cmake/CPM.cmake)
include(${PHYSICS_RELATIVITY_SOURCE_DIR}/package-lock.cmake)
include(package-lock.cmake)
CPMGetPackage("Common")
CPMGetPackage("GTest")
enable_testing()
add_executable(physics_relativity_unit_tests
    post_newtonian_field_test.cpp
    clock_delay_test.cpp
    relativity_physics_test.cpp
    adaptive_integrator_test.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/PhysicsAPI.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/RelativityPhysics.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/components/StateSynchronizer.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/integration/AdaptiveIntegrator.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/integration/DormandPrince.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/integration/StepController.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/kinematics/ClockDelay.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/forces/EihTerms.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/forces/GravitationalPotential.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/forces/NewtonianField.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/forces/PostNewtonianField.cpp
    ${PHYSICS_RELATIVITY_SOURCE_DIR}/src/forces/Separation.cpp)
target_include_directories(physics_relativity_unit_tests PRIVATE ${PHYSICS_RELATIVITY_SOURCE_DIR}/src)
target_compile_definitions(physics_relativity_unit_tests PRIVATE
    ORBITAL_MODULE_NAME="${PROJECT_NAME}"
    ORBITAL_MODULE_VERSION="unit-tests")
target_link_libraries(physics_relativity_unit_tests PRIVATE Common GTest::gtest_main)
target_compile_options(physics_relativity_unit_tests PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>)
include(GoogleTest)
gtest_discover_tests(physics_relativity_unit_tests PROPERTIES TIMEOUT 10)
