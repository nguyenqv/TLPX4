px4_add_module(
    MODULE modules__fly_ae3_bridge
    MAIN fly_ae3_bridge
    STACK_MAIN 3500
    SRCS
        fly_ae3_bridge.cpp
        ae3_protocol.cpp
    MODULE_CONFIG
        module.yaml
)

px4_add_unit_gtest(SRC perch_request_test.cpp)
