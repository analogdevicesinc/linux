# SPDX-License-Identifier: GPL-2.0
#
# First run: make -C ../../../.. headers_install

CFLAGS += -Wall -O2 $(KHDR_INCLUDES)

LOCAL_HDRS += common.h

TEST_GEN_PROGS := ptrace_scope_test ptracer_test

include ../lib.mk

$(OUTPUT)/ptracer_test: LDLIBS += -lpthread
