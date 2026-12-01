file(GLOB DRIVER_SRCS "drivers/*.cpp" "drivers/*.c")
idf_component_register(
    SRCS "main.cpp" ${DRIVER_SRCS}
    INCLUDE_DIRS "." "drivers" "mavlink"
)
