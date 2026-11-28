# cmake -DFILE=<file> -DMAX_SIZE=<bytes> -P check_size.cmake
file(SIZE "${FILE}" _size)
if(MAX_SIZE GREATER 0 AND _size GREATER MAX_SIZE)
    message(FATAL_ERROR "${FILE} is ${_size} bytes, exceeding limit ${MAX_SIZE}")
endif()
