idf_component_register(SRCS "main.c"
                    PRIV_REQUIRES 
                    INCLUDE_DIRS "."
                    REQUIRES rs485_modbus_rtu vfd_cfm50)
