# Use an installed ONNX Runtime CPU SDK, or point to an unpacked header and
# shared library. Neither the executable nor its build requires a Python SDK.
if(NOT OMO_WITH_ONNX)
    return()
endif()

option(OMO_FETCH_ORT_HEADER "Fetch the pinned ONNX Runtime C API header into the build directory" OFF)
if(OMO_FETCH_ORT_HEADER)
    # API v20 works with the matching SDK and newer ORT 1.x releases.
    include("${CMAKE_CURRENT_LIST_DIR}/FetchOrtHeader.cmake")
    set(OMO_ORT_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/omo-ort/include")
    file(MAKE_DIRECTORY "${OMO_ORT_INCLUDE_DIR}")
    set(_ort_version v1.20.1)
    set(_ort_header include/onnxruntime/core/session/onnxruntime_c_api.h)
    omo_fetch_ort_header("${OMO_ORT_INCLUDE_DIR}/onnxruntime_c_api.h"
        573a117ae6b83ead7f53da6cedaa0d7b7d9cdb45c0ba4726bac9081e67696a82
        "https://raw.githubusercontent.com/microsoft/onnxruntime/${_ort_version}/${_ort_header}"
        "https://api.github.com/repos/microsoft/onnxruntime/contents/${_ort_header}?ref=${_ort_version}")
else()
    find_path(OMO_ORT_INCLUDE_DIR NAMES onnxruntime_c_api.h
              HINTS ENV ONNXRUNTIME_ROOT
              PATH_SUFFIXES include include/onnxruntime include/onnxruntime/core/session)
endif()
find_library(OMO_ORT_LIBRARY NAMES onnxruntime
             HINTS ENV ONNXRUNTIME_ROOT PATH_SUFFIXES lib lib64)
if(NOT EXISTS "${OMO_ORT_INCLUDE_DIR}/onnxruntime_c_api.h" OR NOT EXISTS "${OMO_ORT_LIBRARY}")
    message(FATAL_ERROR
        "OMO_WITH_ONNX requires the ONNX Runtime CPU SDK. Set OMO_ORT_INCLUDE_DIR "
        "to the directory containing onnxruntime_c_api.h and OMO_ORT_LIBRARY "
        "to the full path of the shared library.")
endif()

# A wheel may contain only libonnxruntime.so.X.Y.Z (or .X.Y.Z.dylib)
# despite its SONAME naming the major version. Resolve that name in the
# build tree without modifying the SDK or an installed Python environment.
set(_ort_library "${OMO_ORT_LIBRARY}")
if(APPLE)
    set(_ort_soname libonnxruntime.1.dylib)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(_ort_soname libonnxruntime.so.1)
endif()
get_filename_component(_ort_dir "${_ort_library}" DIRECTORY)
if(_ort_soname AND NOT EXISTS "${_ort_dir}/${_ort_soname}")
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/omo-ort")
    set(_ort_library "${CMAKE_CURRENT_BINARY_DIR}/omo-ort/${_ort_soname}")
    file(CREATE_LINK "${OMO_ORT_LIBRARY}" "${_ort_library}" SYMBOLIC)
endif()

add_library(omo_onnxruntime SHARED IMPORTED)
set_target_properties(omo_onnxruntime PROPERTIES
    IMPORTED_LOCATION "${_ort_library}"
    INTERFACE_INCLUDE_DIRECTORIES "${OMO_ORT_INCLUDE_DIR}")
target_link_libraries(omo_runtime PRIVATE omo_onnxruntime)
target_compile_definitions(omo_runtime PRIVATE OMO_WITH_ONNX=1)
