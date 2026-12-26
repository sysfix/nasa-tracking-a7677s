# Set private compile macros
SET(SDK_ADD_PRIV_PREMACRO
    -D__TM_ZONE=tm_zone
    -D__TM_GMTOFF=tm_gmtoff
    -D_REENT_SMALL
)

# Set third-party libraries
# SET(THIRD_LIB
#     "${CMAKE_CURRENT_SOURCE_DIR}/third_lib/*.a"
# )
