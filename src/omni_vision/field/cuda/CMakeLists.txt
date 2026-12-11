add_library(vision_field_cuda STATIC evidence.cu)
set_target_properties(vision_field_cuda PROPERTIES
  CUDA_STANDARD 17 CUDA_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_include_directories(vision_field_cuda PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../.. ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_field_cuda PUBLIC vision_field PRIVATE CUDA::cudart)
