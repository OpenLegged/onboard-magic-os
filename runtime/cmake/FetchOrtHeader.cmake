function(omo_fetch_ort_header destination sha256)
    if(EXISTS "${destination}")
        file(SHA256 "${destination}" actual)
        if(actual STREQUAL sha256)
            return()
        endif()
        file(REMOVE "${destination}")
    endif()

    # EXPECTED_HASH aborts configuration on HTTP errors before we can try
    # the next URL. Only publish the temporary file after checking its hash.
    foreach(url IN LISTS ARGN)
        file(DOWNLOAD "${url}" "${destination}.part"
            HTTPHEADER "Accept: application/vnd.github.raw+json"
            TLS_VERIFY ON TIMEOUT 60 STATUS result)
        list(GET result 0 code)
        if(code EQUAL 0)
            file(SHA256 "${destination}.part" actual)
            if(actual STREQUAL sha256)
                file(RENAME "${destination}.part" "${destination}")
                return()
            endif()
            set(result "SHA-256 mismatch (got ${actual})")
        endif()
        file(REMOVE "${destination}.part")
        message(STATUS "Failed to fetch ${url}: ${result}")
    endforeach()
    message(FATAL_ERROR "Could not fetch onnxruntime_c_api.h with SHA-256 ${sha256}")
endfunction()
