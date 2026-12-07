# picotool ya compilado (el que trae arduino-pico): evita bajarlo y compilarlo
if (NOT TARGET picotool)
    find_program(SUGAR_PICOTOOL_EXE picotool
        HINTS $ENV{PICOTOOL_BIN_DIR}
        PATHS $ENV{HOME}/.arduino15/packages/rp2040/tools/pqt-picotool
        PATH_SUFFIXES 5.0.0-9576866
        NO_CMAKE_FIND_ROOT_PATH)
    if (NOT SUGAR_PICOTOOL_EXE)
        message(FATAL_ERROR "No encuentro picotool: define PICOTOOL_BIN_DIR")
    endif()
    add_executable(picotool IMPORTED GLOBAL)
    set_property(TARGET picotool PROPERTY IMPORTED_LOCATION ${SUGAR_PICOTOOL_EXE})
endif()
set(picotool_FOUND 1)
