TOP = ..
include $(TOP)/configure/CONFIG

USR_CXXFLAGS += -std=c++17
SRC_DIRS += $(TOP)/aprilTagApp/src

TESTPROD_HOST += testTagConfig
testTagConfig_SRCS += test_tag_config.cpp
testTagConfig_SRCS += tag_config.cpp
testTagConfig_LIBS += Com
TESTS += testTagConfig

TESTSCRIPTS_HOST += $(TESTS:%=%.t)

include $(TOP)/configure/RULES
