execute_process(COMMAND "${TESTS}" --query-during-contact RESULT_VARIABLE result ERROR_VARIABLE log)
if(result MATCHES "^[0-9]+$" OR NOT log MATCHES "issuing contact query")
    message(FATAL_ERROR "Expected a trap inside the contact query, got ${result}: ${log}")
endif()
