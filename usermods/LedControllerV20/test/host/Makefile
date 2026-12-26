# Host tests for the LedControllerV20 sign engine and J4 frame order, with the real board library ledv20.
# Needs g++ (C++11) and the board repository beside this WLED tree: LED/controller next to LED/WLED.
#   make -C usermods/LedControllerV20/test/host test
# Override BOARD_FW if the board repository is elsewhere.
BOARD_FW ?= ../../../../../controller/hardware/v2.0/firmware
GEN   := $(BOARD_FW)/../hw/generated/LEDCTL-V20
LIB   := $(BOARD_FW)/lib/ledv20/src
FAKE  := $(BOARD_FW)/test/host
UM    := ../..
BUILD := build
OPT   ?= -O1 -g
FLAGS := -std=c++11 $(OPT) -Wall -Wextra -Werror -I$(UM) -I$(LIB) -I$(GEN) -I$(FAKE)
SRCS  := $(LIB)/tca9535.cpp $(LIB)/ina237.cpp $(LIB)/u6.cpp $(LIB)/channel_ctrl.cpp $(UM)/sign_engine.cpp test_main.cpp
DEPS  := $(SRCS) $(wildcard $(LIB)/*.h) $(wildcard $(UM)/*.h) $(FAKE)/fake_board.h $(GEN)/pins.h $(GEN)/board_config.h

.PHONY: test
test: $(BUILD)/host_tests
	./$(BUILD)/host_tests $(UM)/sign_htm.h

$(BUILD)/host_tests: $(DEPS)
	mkdir -p $(BUILD)
	$(CXX) $(FLAGS) -o $@ $(SRCS) -lm
