idf_component_register(SRCS "app_main.c"
                       INCLUDE_DIRS ".")

if(DEFINED CONFIG_SLAVE_NODE_ID)
    if(NOT CONFIG_SLAVE_NODE_ID MATCHES "^[12]$")
        message(FATAL_ERROR "CONFIG_SLAVE_NODE_ID must be 1 (RX2) or 2 (RX3)")
    endif()
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_SLAVE_NODE_ID=${CONFIG_SLAVE_NODE_ID})
endif()
