idf_component_register(SRCS "main.c"
                    PRIV_REQUIRES 
                    INCLUDE_DIRS "."
                    REQUIRES modbus_rtu vdf_model_cfm50 vdf_model_ig5a vdf)
