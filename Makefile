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
check: c-test all wheelleg-controller-test wheelleg-kinematics-test wheelleg-body-height-test
	python3 tests/system_test.py
	python3 tests/docs_test.py
	$(PYTHON) tests/wheelleg_model_test.py
	$(PYTHON) tests/wheelleg_sim_test.py
	$(PYTHON) tests/wheelleg_probe_test.py
	$(PYTHON) tests/wheelleg_sensor_noise_test.py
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

# D13 public terrain/sensor tests run independently under make check and wheelleg-probe-test.
# Strategy-dependent C++/experiment tests stay in ignored tests/private; private targets fail with an explicit dependency hint when those files are absent.
PROBE_LIB := $(B)/libwheelleg_probe.so
PROBE_TEST := $(B)/wheelleg_probe_private_test
PROBE_CXXFLAGS := $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 -fPIC
.PHONY: wheelleg-probe-test wheelleg-probe-private-test wheelleg-probe-experiment

$(PROBE_LIB): controllers/wheelleg/probe.cpp controllers/wheelleg/probe_c_api.cpp controllers/wheelleg/probe.hpp include/kairtos/wheelleg_probe.h
	@mkdir -p $(@D)
	$(CXX) $(PROBE_CXXFLAGS) -shared -DWHEEL_LEG_PROBE_BUILD_DLL controllers/wheelleg/probe.cpp controllers/wheelleg/probe_c_api.cpp -lm -o $@

$(PROBE_TEST): tests/private/wheelleg_probe_private_test.cpp controllers/wheelleg/probe.cpp controllers/wheelleg/probe_c_api.cpp controllers/wheelleg/probe.hpp include/kairtos/wheelleg_probe.h
	@mkdir -p $(@D)
	$(CXX) $(PROBE_CXXFLAGS) tests/private/wheelleg_probe_private_test.cpp controllers/wheelleg/probe.cpp controllers/wheelleg/probe_c_api.cpp -lm -o $@

wheelleg-probe-test:
	$(PYTHON) tests/wheelleg_probe_test.py

.PHONY: wheelleg-sensor-noise-test
wheelleg-sensor-noise-test:
	$(PYTHON) tests/wheelleg_sensor_noise_test.py

wheelleg-probe-private-test:
	@if [ ! -f controllers/wheelleg/probe.cpp ] || [ ! -f tests/private/wheelleg_probe_private_test.cpp ] || [ ! -f tests/private/wheelleg_probe_private_test.py ]; then echo "D13 private probe strategy/tests are not present in this public checkout. They are intentionally kept only in the private workspace; restore them under controllers/wheelleg/probe.cpp and tests/private/ before running."; exit 1; fi
	$(MAKE) $(PROBE_TEST) $(PROBE_LIB)
	./$(PROBE_TEST)
	$(PYTHON) tests/private/wheelleg_probe_private_test.py

wheelleg-probe-experiment:
	@if [ ! -f controllers/wheelleg/probe.cpp ] || [ ! -f hal/sim/wheelleg/probe_experiments.py ]; then echo "D13 private probe strategy/experiment driver is not present in this public checkout. This target requires the private workspace files; public terrain/sensor tests remain available via make wheelleg-probe-test and make check."; exit 1; fi
	$(MAKE) $(PROBE_LIB)
	$(PYTHON) -m hal.sim.wheelleg.probe_experiments

.PHONY: wheelleg-body-height-test wheelleg-body-height-experiment
wheelleg-body-height-test: $(WHEEL_LEG_BODY_HEIGHT_TEST) $(WHEEL_LEG_KINEMATICS_LIB)
	@mkdir -p results/wheelleg_body_height
	./$(WHEEL_LEG_BODY_HEIGHT_TEST) results/wheelleg_body_height/native_summary.json
	$(PYTHON) tests/wheelleg_body_height_test.py
wheelleg-body-height-experiment: $(WHEEL_LEG_KINEMATICS_LIB) $(WHEEL_LEG_BODY_HEIGHT_TEST)
	$(PYTHON) -m hal.sim.wheelleg.body_height_experiments
