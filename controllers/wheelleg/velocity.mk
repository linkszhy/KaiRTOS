# 轮腿速度控制器的独立构建规则；由根目录 Makefile 包含。
# 产物集中放在 build/，不改变现有运行时、示例程序和 MuJoCo 资源的布局。

WHEEL_LEG_CONTROLLER_DIR := controllers/wheelleg
WHEEL_LEG_CONTROLLER_OBJECTS := \
	$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity.o \
	$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity_c_api.o \
	$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.o \
	$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/controller_c_api.o
WHEEL_LEG_CONTROLLER_LIB := $(B)/libwheelleg_velocity.so
WHEEL_LEG_CONTROLLER_TEST := $(B)/wheelleg_velocity_test
WHEEL_LEG_ARCHITECTURE_TEST := $(B)/wheelleg_controller_architecture_test
WHEEL_LEG_CONTROLLER_CXXFLAGS := \
	$(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 -fPIC \
	-DWHEEL_LEG_VELOCITY_BUILD_DLL
ifeq ($(OS),Windows_NT)
# MinGW 默认导出 CRT/libstdc++ 符号会干扰同进程 MuJoCo 的模型加载；
# 仅导出头文件里显式标记的 wheelleg_* C ABI 函数。
WHEEL_LEG_EXPORT_LDFLAGS := -Wl,--exclude-all-symbols
else
WHEEL_LEG_EXPORT_LDFLAGS :=
endif

.PHONY: wheelleg-controller-lib wheelleg-controller-test wheelleg-experiment

wheelleg-controller-lib: $(WHEEL_LEG_CONTROLLER_LIB)

# 共享库只暴露两个公共 C ABI 头文件中声明的 wheelleg_* 函数。
$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity.o: \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity.cpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_CONTROLLER_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity_c_api.o: \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity_c_api.cpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity.hpp \
		include/kairtos/wheelleg_velocity.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_CONTROLLER_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.o: \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.cpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/controller.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/motion_command.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_action.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_config.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_topology.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_state.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_CONTROLLER_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_CONTROLLER_DIR)/controller_c_api.o: \
		$(WHEEL_LEG_CONTROLLER_DIR)/controller_c_api.cpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/state_estimator.hpp \
		include/kairtos/wheelleg_controller.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_CONTROLLER_CXXFLAGS) -MMD -MP -c $< -o $@

$(WHEEL_LEG_CONTROLLER_LIB): $(WHEEL_LEG_CONTROLLER_OBJECTS)
	@mkdir -p $(@D)
	$(CXX) -shared $(LDFLAGS) $(WHEEL_LEG_EXPORT_LDFLAGS) $^ -lm -o $@

# 原生测试同时覆盖 C++ 控制律与 C ABI，因此直接链接两个对象文件。
$(WHEEL_LEG_CONTROLLER_TEST): tests/wheelleg_velocity_test.cpp \
		$(WHEEL_LEG_CONTROLLER_OBJECTS) \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity.hpp \
		include/kairtos/wheelleg_velocity.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_velocity_test.cpp $(WHEEL_LEG_CONTROLLER_OBJECTS) \
		-lm -o $@

$(WHEEL_LEG_ARCHITECTURE_TEST): tests/wheelleg_controller_architecture_test.cpp \
		$(WHEEL_LEG_CONTROLLER_OBJECTS) \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_config.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_observation.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_state.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/robot_action.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/motion_command.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/controller.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/state_estimator.hpp \
		$(WHEEL_LEG_CONTROLLER_DIR)/velocity_controller.hpp \
		include/kairtos/wheelleg_controller.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_controller_architecture_test.cpp $(WHEEL_LEG_CONTROLLER_OBJECTS) \
		-lm -o $@

wheelleg-controller-test: $(WHEEL_LEG_CONTROLLER_TEST) $(WHEEL_LEG_ARCHITECTURE_TEST) $(WHEEL_LEG_CONTROLLER_LIB) wheelleg-kinematics-lib
	./$(WHEEL_LEG_CONTROLLER_TEST)
	./$(WHEEL_LEG_ARCHITECTURE_TEST)
	$(PYTHON) tests/wheelleg_controller_test.py
	$(PYTHON) tests/wheelleg_unified_controller_test.py
	$(PYTHON) tests/wheelleg_acceptance_test.py
	$(PYTHON) tests/wheelleg_visual_session_test.py

wheelleg-experiment: $(WHEEL_LEG_CONTROLLER_LIB) wheelleg-kinematics-lib
	$(PYTHON) -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1

-include $(WHEEL_LEG_CONTROLLER_OBJECTS:.o=.d)
