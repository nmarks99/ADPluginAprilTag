TOP = ..
include $(TOP)/configure/CONFIG

APRILTAG = ../apriltag

SRC_DIRS += $(APRILTAG) $(APRILTAG)/common $(APRILTAG)/aruco
USR_INCLUDES += -I$(APRILTAG)
USR_CFLAGS += -std=gnu99
USR_CFLAGS += -DNDEBUG

LIBRARY_IOC = apriltag

apriltag_SRCS += apriltag.c
apriltag_SRCS += apriltag_pose.c
apriltag_SRCS += apriltag_quad_thresh.c
apriltag_SRCS += $(notdir $(wildcard $(APRILTAG)/common/*.c))
apriltag_SRCS += $(notdir $(wildcard $(APRILTAG)/tag*.c))
apriltag_SRCS += $(notdir $(wildcard $(APRILTAG)/aruco/tag*.c))

apriltag_SYS_LIBS += pthread m

include $(TOP)/configure/RULES
