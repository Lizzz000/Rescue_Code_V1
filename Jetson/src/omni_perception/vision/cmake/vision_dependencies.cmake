# 自动探测和强制构建使用同一套 Jetson SDK 搜索路径。
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS ${TENSORRT_DIR}/include $ENV{TENSORRT_DIR}/include
        /usr/include/aarch64-linux-gnu /usr/include)
find_library(NVINFER_LIB nvinfer
  HINTS ${TENSORRT_DIR}/lib $ENV{TENSORRT_DIR}/lib
        /usr/lib/aarch64-linux-gnu)
find_library(NVONNXPARSER_LIB nvonnxparser
  HINTS ${TENSORRT_DIR}/lib $ENV{TENSORRT_DIR}/lib
        /usr/lib/aarch64-linux-gnu)
find_path(NVBUFSURFACE_INCLUDE_DIR nvbufsurface.h
  HINTS /usr/src/jetson_multimedia_api/include /opt/nvidia/deepstream/deepstream/sources/includes)
find_library(NVBUFSURFACE_LIB nvbufsurface
  HINTS /usr/lib/aarch64-linux-gnu/nvidia /usr/lib/aarch64-linux-gnu/tegra)
find_library(EGL_LIB EGL)
