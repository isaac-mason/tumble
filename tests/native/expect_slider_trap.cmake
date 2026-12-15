execute_process(COMMAND "${TESTS}" --slider-after-body-removal RESULT_VARIABLE result ERROR_VARIABLE log)
if(result MATCHES "^[0-9]+$" OR NOT log MATCHES "reading slider position")
    message(FATAL_ERROR "Expected a trap while reading the slider position, got ${result}: ${log}")
endif()
