cmake_minimum_required(VERSION 3.16)
project(surgery_sim_port LANGUAGES CXX)

option(SURGERY_SIM_BUILD_CUDA "Build CUDA sparse-solver variant" ON)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(OpenGL REQUIRED)
find_package(GLUT REQUIRED)
find_package(GLEW REQUIRED)
find_package(OpenMP)
find_package(Threads REQUIRED)

set(LEGACY_ROOT "${CMAKE_CURRENT_LIST_DIR}/..")
set(LEGACY_SRC "${LEGACY_ROOT}/src")

set(LEGACY_SOURCES
  ${LEGACY_SRC}/deformable_model/CGSolver.cpp
  ${LEGACY_SRC}/deformable_model/DeformableModel.cpp
  ${LEGACY_SRC}/deformable_model/FEM.cpp
  ${LEGACY_SRC}/deformable_model/NewmarkBetaSWFEM.cpp
  ${LEGACY_SRC}/deformable_model/StiffnessWarpingFEM.cpp
  ${LEGACY_SRC}/collision_detection/CollisionDetection.cpp
  ${LEGACY_SRC}/collision_detection/CollisionManager.cpp
  ${LEGACY_SRC}/collision_detection/CollisionVoxel.cpp
  ${LEGACY_SRC}/data_io/FileIO.cpp
  ${LEGACY_SRC}/data_io/GetTime.cpp
  ${LEGACY_SRC}/data_io/Log.cpp
  ${LEGACY_SRC}/operation/GetTimeofDay.cpp
  ${LEGACY_SRC}/operation/dirope.cpp
  ${LEGACY_SRC}/operation/ope.cpp
  ${LEGACY_SRC}/rigid/Aspirator.cpp
  ${LEGACY_SRC}/rigid/Knife.cpp
  ${LEGACY_SRC}/rigid/Rigid.cpp
  ${LEGACY_SRC}/rigid/Skull.cpp
  ${LEGACY_SRC}/rigid/Spatula.cpp
)

function(configure_surgery_target target_name)
  target_include_directories(${target_name} PRIVATE
    ${LEGACY_SRC}/headers
  )

  target_compile_definitions(${target_name} PRIVATE
    EIGEN_NO_DEBUG
    SURGERY_SIM_DATA_DIR="${LEGACY_ROOT}"
    SURGERY_SIM_SHADER_DIR="${CMAKE_CURRENT_LIST_DIR}/shaders"
  )

  target_compile_options(${target_name} PRIVATE
    -Wall
    -Wextra
    -Wno-deprecated-declarations
    -Wno-unused-parameter
  )

  target_link_libraries(${target_name} PRIVATE
    Eigen3::Eigen
    GLEW::GLEW
    OpenGL::GL
    OpenGL::GLU
    GLUT::GLUT
    Threads::Threads
  )

  if(OpenMP_CXX_FOUND)
    target_link_libraries(${target_name} PRIVATE OpenMP::OpenMP_CXX)
  endif()
endfunction()

add_executable(surgery_sim_gl
  src/main_gl.cpp
  ${LEGACY_SOURCES}
)
configure_surgery_target(surgery_sim_gl)

if(SURGERY_SIM_BUILD_CUDA)
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)

    set(CMAKE_CUDA_STANDARD 14)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    if(NOT CMAKE_CUDA_ARCHITECTURES)
      set(CMAKE_CUDA_ARCHITECTURES 89)
    endif()

    add_library(surgery_cuda_solver STATIC
      cuda/CudaSolver.cu
    )
    target_include_directories(surgery_cuda_solver PUBLIC
      ${CMAKE_CURRENT_LIST_DIR}/cuda
    )
    target_link_libraries(surgery_cuda_solver PUBLIC
      CUDA::cudart
      CUDA::cusparse
      CUDA::cublas
    )

    add_executable(surgery_sim_gl_cuda
      src/main_gl.cpp
      ${LEGACY_SOURCES}
    )
    configure_surgery_target(surgery_sim_gl_cuda)
    target_include_directories(surgery_sim_gl_cuda PRIVATE
      ${CMAKE_CURRENT_LIST_DIR}/cuda
    )
    target_compile_definitions(surgery_sim_gl_cuda PRIVATE
      GPGPU
    )
    target_link_libraries(surgery_sim_gl_cuda PRIVATE
      surgery_cuda_solver
    )
  else()
    message(WARNING "CUDA compiler not found; skipping surgery_sim_gl_cuda")
  endif()
endif()
