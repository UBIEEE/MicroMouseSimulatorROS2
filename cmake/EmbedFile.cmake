# Generate a header defining `unsigned char NAME[]` and `const unsigned NAME_size` with the contents of a file.
function(mms_embed_file INPUT_PATH OUTPUT_PATH NAME)
    file(READ "${INPUT_PATH}" DATA HEX)
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," DATA "${DATA}")

    set(CONTENTS "#pragma once\n\ninline unsigned char ${NAME}[] = {${DATA}};\ninline const unsigned ${NAME}_size = sizeof(${NAME});\n")

    # Only write when changed, so that dependents aren't rebuilt every time CMake runs.
    if(EXISTS "${OUTPUT_PATH}")
        file(READ "${OUTPUT_PATH}" OLD_CONTENTS)
    endif()
    if(NOT "${CONTENTS}" STREQUAL "${OLD_CONTENTS}")
        file(WRITE "${OUTPUT_PATH}" "${CONTENTS}")
    endif()

    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${INPUT_PATH}")
endfunction()
