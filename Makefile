.DEFAULT_GOAL := all
CPPFLAGS += -Iinclude -I.
WARN := -Wall -Wextra -Wpedantic -Werror
CFLAGS ?= -O2 -g
CXXFLAGS ?= -O2 -g
B := build
PYTHON ?= python3
CORE := $(B)/runtime/scheduler/scheduler.o $(B)/runtime/buffer/history.o $(B)/runtime/loop/loop.o
LIB := $(B)/libkairtos.a
CLOCK := $(B)/platform/linux/clock.o
DEMO := $(B)/apps/demo.o $(B)/hal/sim/cart.o $(B)/controllers/balance/balance.o
TEST := $(B)/tests/test_runtime.o
EXTRA := $(CLOCK) $(TEST) $(B)/apps/timing.o

include controllers/wheelleg/velocity.mk
include controllers/wheelleg/kinematics.mk

.PHONY: all demo compare timing paced c-test check clean wheelleg-sim wheelleg-check
all: $(B)/kairtos $(B)/timing
$(B)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(WARN) -std=c11 -MMD -MP -c $< -o $@
$(B)/%.o: %.cpp
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 -MMD -MP -c $< -o $@
$(LIB): $(CORE)
	$(AR) rcs $@ $^
$(B)/kairtos: $(DEMO) $(CLOCK) $(LIB)
	$(CXX) $(LDFLAGS) $^ -lm -o $@
$(B)/timing: $(B)/apps/timing.o $(CLOCK)
	$(CC) $(LDFLAGS) $^ -o $@
$(B)/test_runtime: $(TEST) $(LIB)
	$(CC) $(LDFLAGS) $^ -lm -o $@
c-test: $(B)/test_runtime
	./$(B)/test_runtime
demo: $(B)/kairtos
	./$(B)/kairtos
compare: $(B)/kairtos
	@for ms in 0 40 80; do ./$(B)/kairtos --delay-ms $$ms || exit 1; done
paced: $(B)/kairtos
	./$(B)/kairtos --paced
timing: $(B)/timing
	./$(B)/timing
check: c-test all wheelleg-controller-test wheelleg-kinematics-test
	python3 tests/system_test.py
	python3 tests/docs_test.py
	$(PYTHON) tests/wheelleg_model_test.py
	$(PYTHON) tests/wheelleg_sim_test.py
clean:
	rm -rf build

wheelleg-sim: $(WHEEL_LEG_CONTROLLER_LIB) wheelleg-kinematics-lib
	$(PYTHON) -m hal.sim.wheelleg --viewer

wheelleg-check: wheelleg-controller-test wheelleg-kinematics-test
	$(PYTHON) tests/wheelleg_model_test.py
	$(PYTHON) tests/wheelleg_sim_test.py
-include $(CORE:.o=.d) $(DEMO:.o=.d) $(EXTRA:.o=.d)

.PHONY: lesson
$(B)/lesson: $(B)/apps/lesson.o $(LIB)
	$(CC) $(LDFLAGS) $^ -lm -o $@
lesson: $(B)/lesson
	./$(B)/lesson
all: $(B)/lesson
-include $(B)/apps/lesson.d
