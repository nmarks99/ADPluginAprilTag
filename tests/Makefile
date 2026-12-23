TOP = ..
include $(TOP)/configure/CONFIG

USR_CXXFLAGS += -std=c++17
SRC_DIRS += $(TOP)/aprilTagApp/src
USR_INCLUDES += -I$(TOP)/apriltagSupport/apriltag

TESTPROD_HOST += testTagConfig
testTagConfig_SRCS += test_tag_config.cpp
testTagConfig_SRCS += tag_config.cpp
testTagConfig_LIBS += Com
TESTS += testTagConfig

TESTPROD_HOST += testAprilTagProcessor
testAprilTagProcessor_SRCS += test_apriltag_processor.cpp
testAprilTagProcessor_SRCS += tag_renderer.cpp
testAprilTagProcessor_SRCS += apriltag_processor.cpp
testAprilTagProcessor_SRCS += tag_config.cpp
testAprilTagProcessor_LIBS += apriltag Com
TESTS += testAprilTagProcessor

TESTSCRIPTS_HOST += $(TESTS:%=%.t)

include $(TOP)/configure/RULES
