# Klipper build system
#
# Copyright (C) 2016-2020  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# Output directory
OUT=out/

# Kconfig includes
# KCONFIG_CONFIG names the configuration file (.config in the top directory); it
# is exported so the Kconfig tools use it, and included (if present) to define
# the CONFIG_* make variables.
export KCONFIG_CONFIG     := $(CURDIR)/.config
-include $(KCONFIG_CONFIG)

# Common command definitions
# CROSS_PREFIX is set by the board makefile. CC, AS, LD, OBJCOPY, OBJDUMP and
# STRIP are the cross tool names; CPP preprocesses linker scripts; PYTHON runs
# the helper scripts in scripts/ and lib/kconfiglib/.
CC=$(CROSS_PREFIX)gcc
AS=$(CROSS_PREFIX)as
LD=$(CROSS_PREFIX)ld
OBJCOPY=$(CROSS_PREFIX)objcopy
OBJDUMP=$(CROSS_PREFIX)objdump
STRIP=$(CROSS_PREFIX)strip
CPP=cpp
PYTHON=python3

# Source files
# src-y collects the C files (relative to src/) that are compiled and linked;
# src/Makefile and the board makefile append to it. dirs-y collects the source
# directories that need an object directory and a dependency-file glob under
# $(OUT).
src-y =
dirs-y = src

# Default compiler flags
# cc-option: $(call cc-option,compiler,flag,fallback) expands to flag if the
# compiler accepts it on an empty C input, otherwise to fallback.
cc-option=$(shell if test -z "`$(1) $(2) -S -o /dev/null -xc /dev/null 2>&1`" \
    ; then echo "$(2)"; else echo "$(3)"; fi ;)

# CFLAGS: include paths (the out directory, src, and out/board-generic), the C
# dialect and warning options, -MD to write dependency files, and per-section
# code placement so the linker can drop unused functions and data.
CFLAGS := -iquote $(OUT) -iquote src -iquote $(OUT)board-generic/ \
		-std=gnu11 -O2 -MD -Wall \
		-Wold-style-definition $(call cc-option,$(CC),-Wtype-limits,) \
    -ffunction-sections -fdata-sections -fno-delete-null-pointer-checks
# Add whole-program link time optimization and full debug information.
CFLAGS += -flto=auto -fwhole-program -fno-use-linker-plugin -ggdb3

# OBJS_klipper.elf: one object per src-y file under $(OUT)src/, plus the
# generated compile_time_request.o that carries the command and response tables.
OBJS_klipper.elf = $(patsubst %.c, $(OUT)src/%.o,$(src-y))
OBJS_klipper.elf += $(OUT)compile_time_request.o
# CFLAGS_klipper.elf: flags used when linking klipper.elf; --gc-sections drops
# unreferenced sections.
CFLAGS_klipper.elf = $(CFLAGS) -Wl,--gc-sections

# CPPFLAGS: preprocessor flags (no line markers, write a dependency file named
# after the target).
CPPFLAGS = -I$(OUT) -P -MD -MT $@

# Default targets
# target-y lists the files built by the default target; the board makefile
# appends further images to it.
target-y := $(OUT)klipper.elf

# Empty first rule so that all is the default goal; its prerequisites are added
# in the generic rules below.
all:

# Run with "make V=1" to see the actual compile commands
# Q is put in front of every recipe command: empty when V is set (commands are
# shown), @ otherwise (commands are hidden).
ifdef V
Q=
else
Q=@
MAKEFLAGS += --no-print-directory
endif

# Include board specific makefile
# Load the common source list, then the board makefile chosen by
# CONFIG_BOARD_DIRECTORY (the quotes of the Kconfig string are removed by
# patsubst).
include src/Makefile
-include src/$(patsubst "%",%,$(CONFIG_BOARD_DIRECTORY))/Makefile

################ Main build rules

# Compile any C file under src/ to an object in $(OUT); the generated autoconf.h
# is a prerequisite so a configuration change rebuilds it.
$(OUT)%.o: %.c $(OUT)autoconf.h
	@echo "  Compiling $@"
	$(Q)$(CC) $(CFLAGS) -c $< -o $@

# Preprocess a linker script template (.lds.S) into a linker script (.ld) with
# the CONFIG_* values from autoconf.h.
$(OUT)%.ld: %.lds.S $(OUT)autoconf.h
	@echo "  Preprocessing $@"
	$(Q)$(CPP) -I$(OUT) -P -MD -MT $@ $< -o $@

# Link all objects into klipper.elf, then run scripts/check-gcc.sh to compare
# the ARM ISA attribute of the result with that of compile_time_request.o (the
# script deletes the elf and fails on a mismatch).
$(OUT)klipper.elf: $(OBJS_klipper.elf)
	@echo "  Linking $@"
	$(Q)$(CC) $(OBJS_klipper.elf) $(CFLAGS_klipper.elf) -o $@
	$(Q)scripts/check-gcc.sh $@ $(OUT)compile_time_request.o

################ Compile time requests

# Extract the .compile_time_request section of an object into a raw .ctr file;
# the section holds the requests (commands, constants, enumerations...) that C
# sources declare.
$(OUT)%.o.ctr: $(OUT)%.o
	$(Q)$(OBJCOPY) -j '.compile_time_request' -O binary $^ $@

# Build compile_time_request.o: concatenate all .ctr files into
# compile_time_request.txt (NUL bytes become newlines), run
# scripts/buildcommands.py on it to write compile_time_request.c and the
# protocol dictionary klipper.dict (the -t option passes the tool names whose
# versions are recorded), then compile the generated C file.
# BUILD_NOTE: with CONFIG_QIDI_BOX_FIXES the fixed build is marked in the
# dictionary's build_versions ("... note: qidi-box-fixes-8"; F6 used
# qidi-box-fixes-6, v5 qidi-box-fixes-5, v4 qidi-box-fixes-4); in
# the stock build it is empty and buildcommands.py gets the arguments it
# always got.
BUILD_NOTE := $(if $(filter y,$(CONFIG_QIDI_BOX_FIXES)),--build-note qidi-box-fixes-8)
$(OUT)compile_time_request.o: $(patsubst %.c, $(OUT)src/%.o.ctr,$(src-y)) ./scripts/buildcommands.py
	@echo "  Building $@"
	$(Q)cat $(patsubst %.c, $(OUT)src/%.o.ctr,$(src-y)) | tr -s '\0' '\n' > $(OUT)compile_time_request.txt
	$(Q)$(PYTHON) ./scripts/buildcommands.py -d $(OUT)klipper.dict -t "$(CC);$(AS);$(LD);$(OBJCOPY);$(OBJDUMP);$(STRIP)" $(BUILD_NOTE) $(OUT)compile_time_request.txt $(OUT)compile_time_request.c
	$(Q)$(CC) $(CFLAGS) -c $(OUT)compile_time_request.c -o $@

################ Auto generation of "board/" include file link

# create-board-link: create the object directories, remove stale dependency
# files, and make out/board a symbolic link to src/$(CONFIG_BOARD_DIRECTORY) and
# out/board-generic/board a link to src/generic, so sources can include
# "board/..." headers.
create-board-link:
	@echo "  Creating symbolic link $(OUT)board"
	$(Q)mkdir -p $(addprefix $(OUT), $(dirs-y))
	$(Q)rm -f $(OUT)*.d $(patsubst %,$(OUT)%/*.d,$(dirs-y))
	$(Q)rm -f $(OUT)board
	$(Q)ln -sf $(CURDIR)/src/$(CONFIG_BOARD_DIRECTORY) $(OUT)board
	$(Q)mkdir -p $(OUT)board-generic
	$(Q)rm -f $(OUT)board-generic/board
	$(Q)ln -sf $(CURDIR)/src/generic $(OUT)board-generic/board

# Hack to rebuild OUT directory and reload make dependencies on Kconfig change
# The board-link file is regenerated whenever .config changes; its recipe re-
# runs create-board-link, and including it below makes make reload its
# dependencies.
$(OUT)board-link: $(KCONFIG_CONFIG)
	$(Q)mkdir -p $(OUT)
	$(Q)echo "# Makefile board-link rule" > $@
	$(Q)$(MAKE) create-board-link
# Including the file forces the rule above to run (and make to restart) before
# anything else.
include $(OUT)board-link

################ Kconfig rules

# Generate the C header of CONFIG_* values from src/Kconfig and .config with
# kconfiglib's genconfig.py.
$(OUT)autoconf.h: $(KCONFIG_CONFIG)
	@echo "  Building $@"
	$(Q)mkdir -p $(OUT)
	$(Q) KCONFIG_AUTOHEADER=$@ $(PYTHON) lib/kconfiglib/genconfig.py src/Kconfig

# Create or update .config from src/Kconfig, keeping existing values and filling
# new symbols with their defaults (kconfiglib olddefconfig.py).
$(KCONFIG_CONFIG) olddefconfig: src/Kconfig
	$(Q)$(PYTHON) lib/kconfiglib/olddefconfig.py src/Kconfig

# Interactive configuration editor (kconfiglib menuconfig.py) for src/Kconfig.
menuconfig:
	$(Q)$(PYTHON) lib/kconfiglib/menuconfig.py src/Kconfig

################ Generic rules

# Make definitions
# Targets that do not name files. .DELETE_ON_ERROR removes a target file if its
# recipe fails.
.PHONY : all clean distclean olddefconfig menuconfig create-board-link FORCE
.DELETE_ON_ERROR:

# all builds every file listed in target-y.
all: $(target-y)

# clean removes the whole $(OUT) directory.
clean:
	$(Q)rm -rf $(OUT)

# distclean also removes the configuration file and its backup: the file
# KCONFIG_CONFIG names, not always .config.  Quoted, as the name is absolute
# and a checkout path may hold spaces.
distclean: clean
	$(Q)rm -f "$(KCONFIG_CONFIG)" "$(KCONFIG_CONFIG).old"

# Read the dependency files written by the compiler (-MD) and preprocessor, so
# header changes trigger rebuilds.
-include $(OUT)*.d $(patsubst %,$(OUT)%/*.d,$(dirs-y))
