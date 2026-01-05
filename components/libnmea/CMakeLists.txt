set(LIBNMEA_PARSER_SOURCES
    src/parsers/gpgga.c
    src/parsers/gpgll.c
    src/parsers/gpgsa.c
    src/parsers/gpgsv.c
    src/parsers/gprmc.c
    src/parsers/gptxt.c
    src/parsers/gpvtg.c
)

set(LIBNMEA_CORE_SOURCES
    src/nmea/nmea.c
    src/nmea/parser_static.c
    src/parsers/parse.c
)

idf_component_register(
    SRCS ${LIBNMEA_CORE_SOURCES} ${LIBNMEA_PARSER_SOURCES}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src/nmea" "src/parsers"
)

# Rename parser entry points so they match the expectations in parser_static.c
set(_libnmea_parsers gpgga gpgll gpgsa gpgsv gprmc gptxt gpvtg)
foreach(_parser ${_libnmea_parsers})
    string(TOUPPER ${_parser} _parser_upper)
    set(_definitions
        init=nmea_${_parser}_init
        allocate_data=nmea_${_parser}_allocate_data
        set_default=nmea_${_parser}_set_default
        free_data=nmea_${_parser}_free_data
        parse=nmea_${_parser}_parse
    )
    set_property(SOURCE src/parsers/${_parser}.c APPEND PROPERTY COMPILE_DEFINITIONS ${_definitions})
    set_property(TARGET ${COMPONENT_LIB} APPEND PROPERTY COMPILE_DEFINITIONS ENABLE_${_parser_upper})
endforeach()

set_property(TARGET ${COMPONENT_LIB} APPEND PROPERTY COMPILE_DEFINITIONS PARSER_COUNT=7)
