TOP = ../..
include $(TOP)/configure/CONFIG

USR_CXXFLAGS += -std=c++17
USR_INCLUDES += -I$(TOP)/apriltagSupport/apriltag

LIBRARY_IOC += ADPluginAprilTag

ADPluginAprilTag_SRCS += tag_config.cpp
ADPluginAprilTag_SRCS += apriltag_processor.cpp

ADPluginAprilTag_LIBS += apriltag

ADPluginAprilTag_LIBS += $(EPICS_BASE_IOC_LIBS)

include $(TOP)/configure/RULES
