# cmake -DPROGRAMS="a|b|c" -P same_output.cmake
#
# Runs each program and fails if any fails, or if any prints to stdout other than what
# the first printed. Used to require that builds of one test with different settings
# (SIMD width, say) reach the same results.

string(REPLACE "|" ";" programs "${PROGRAMS}")
set(expected "")
set(first "")
foreach(program IN LISTS programs)
    execute_process(COMMAND "${program}" RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err TIMEOUT 600)
    message("${program}:\n${err}${out}")
    if(NOT rc EQUAL 0)
        message(FATAL_ERROR "${program} failed: ${rc}")
    endif()
    if(first STREQUAL "")
        set(first "${program}")
        set(expected "${out}")
    elseif(NOT out STREQUAL expected)
        message(FATAL_ERROR "${program} printed other than ${first}")
    endif()
endforeach()
