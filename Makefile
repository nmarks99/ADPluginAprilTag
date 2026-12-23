#Makefile at top of application tree
TOP = .
include $(TOP)/configure/CONFIG

DIRS := $(DIRS) configure
DIRS := $(DIRS) apriltagSupport
DIRS := $(DIRS) $(wildcard *App)
DIRS := $(DIRS) $(wildcard tests)

apriltagSupport_DEPEND_DIRS = configure
$(foreach dir, $(wildcard *App), $(eval $(dir)_DEPEND_DIRS = apriltagSupport))
tests_DEPEND_DIRS = $(wildcard *App)

include $(TOP)/configure/RULES_TOP
