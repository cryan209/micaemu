# Builds the native board and mica_line into ../.build.
#
#   make -C native                          # ../courier-emu alongside this repo
#   make -C native COURIER_EMU=/path/to/courier-emu

COURIER_EMU ?= ../../courier-emu
C5X := $(COURIER_EMU)/native
BUILD := ../.build

CXX ?= c++
# LTO lets the board's bus and the cores' memory helpers inline across files.
CXXFLAGS ?= -O2 -flto
# Kept apart from CXXFLAGS so overriding that on the command line keeps them.
REQUIRED := -std=c++20 -Wall -Wextra -I. -I$(C5X)

DISPATCH_OBJECT := $(if $(wildcard $(C5X)/c5x_optable.cpp),$(BUILD)/obj/c5x_optable.o)
DISPATCH_INCLUDE := $(wildcard $(C5X)/c5x_optable.ipp)
OBJECTS := $(BUILD)/obj/i960_core.o $(BUILD)/obj/mica_board.o \
           $(BUILD)/obj/c5x_core.o $(DISPATCH_OBJECT)

all: $(BUILD)/mica_line $(BUILD)/mica_trace

$(BUILD)/mica_line: $(BUILD)/obj/mica_line.o $(BUILD)/obj/mica_dte.o $(OBJECTS)
	$(CXX) $(REQUIRED) $(CXXFLAGS) -o $@ $^

# Replays a recorded call and looks inside the C53; see mica_trace.cpp.
$(BUILD)/mica_trace: $(BUILD)/obj/mica_trace.o $(OBJECTS)
	$(CXX) $(REQUIRED) $(CXXFLAGS) -o $@ $^

$(BUILD)/obj/%.o: %.cpp i960_core.h mica_board.h mica_dte.h $(C5X)/c5x_core.h | $(BUILD)/obj
	$(CXX) $(REQUIRED) $(CXXFLAGS) -c -o $@ $<

$(BUILD)/obj/c5x_%.o: $(C5X)/c5x_%.cpp $(C5X)/c5x_core.h $(C5X)/c5x_ops.ipp $(DISPATCH_INCLUDE) | $(BUILD)/obj
	$(CXX) $(REQUIRED) $(CXXFLAGS) -c -o $@ $<

$(BUILD)/obj:
	mkdir -p $@

# mica_line with the sampling profiler linked in and debug info kept; see
# tools/profile_report.py. No LTO, so atos can map every address to a line.
profile: $(BUILD)/mica_line_prof

PROFILE_OBJECTS := $(addprefix $(BUILD)/prof/,mica_line.o mica_dte.o mica_board.o i960_core.o \
                   profile_sampler.o c5x_core.o) $(if $(DISPATCH_OBJECT),$(BUILD)/prof/c5x_optable.o)

# dsymutil reads the debug information out of the objects, so they are kept.
$(BUILD)/mica_line_prof: $(PROFILE_OBJECTS)
	$(CXX) $(REQUIRED) -g -o $@ $^
	dsymutil $@

$(BUILD)/prof/%.o: %.cpp i960_core.h mica_board.h mica_dte.h $(C5X)/c5x_core.h | $(BUILD)/prof
	$(CXX) $(REQUIRED) -O2 -g -c -o $@ $<

$(BUILD)/prof/c5x_%.o: $(C5X)/c5x_%.cpp $(C5X)/c5x_core.h $(C5X)/c5x_ops.ipp $(DISPATCH_INCLUDE) | $(BUILD)/prof
	$(CXX) $(REQUIRED) -O2 -g -c -o $@ $<

$(BUILD)/prof:
	mkdir -p $@

clean:
	rm -rf $(BUILD)/obj $(BUILD)/prof $(BUILD)/mica_line $(BUILD)/mica_trace $(BUILD)/mica_line_prof $(BUILD)/mica_line_prof.dSYM

.PHONY: all clean profile
