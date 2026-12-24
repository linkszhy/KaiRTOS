# 12-DOF 正运动学的独立构建与测试目标；由根目录 Makefile 包含。

WHEEL_LEG_KINEMATICS_DIR := controllers/wheelleg
WHEEL_LEG_KINEMATICS_OBJECTS := \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics_c_api.o
WHEEL_LEG_KINEMATICS_LIB := $(B)/libwheelleg_kinematics.so
WHEEL_LEG_KINEMATICS_TEST := $(B)/wheelleg_kinematics_test
WHEEL_LEG_KINEMATICS_CXXFLAGS := \
	$(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 -fPIC \
	-DWHEEL_LEG_KINEMATICS_BUILD_DLL

ifeq ($(OS),Windows_NT)
WHEEL_LEG_KINEMATICS_EXPORT_LDFLAGS := -Wl,--exclude-all-symbols
else
WHEEL_LEG_KINEMATICS_EXPORT_LDFLAGS :=
endif

.PHONY: wheelleg-kinematics-lib wheelleg-kinematics-test

wheelleg-kinematics-lib: $(WHEEL_LEG_KINEMATICS_LIB)

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_config.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_topology.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_state.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/leg_geometry.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics_c_api.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics_c_api.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.hpp \
		include/kairtos/wheelleg_kinematics.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(WHEEL_LEG_KINEMATICS_LIB): $(WHEEL_LEG_KINEMATICS_OBJECTS)
	@mkdir -p $(@D)
	$(CXX) -shared $(LDFLAGS) $(WHEEL_LEG_KINEMATICS_EXPORT_LDFLAGS) $^ -lm -o $@

# 原生测试覆盖几何、解析公式、默认站姿、雅可比/中心差分、运动隔离、异常、C ABI 与零堆分配。
$(WHEEL_LEG_KINEMATICS_TEST): tests/wheelleg_kinematics_test.cpp \
		$(WHEEL_LEG_KINEMATICS_OBJECTS) \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/leg_geometry.hpp \
		include/kairtos/wheelleg_kinematics.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_kinematics_test.cpp $(WHEEL_LEG_KINEMATICS_OBJECTS) \
		-lm -o $@

wheelleg-kinematics-test: $(WHEEL_LEG_KINEMATICS_TEST) $(WHEEL_LEG_KINEMATICS_LIB)
	./$(WHEEL_LEG_KINEMATICS_TEST)
	$(PYTHON) tests/wheelleg_kinematics_test.py
	$(PYTHON) tests/wheelleg_ik_lift_test.py

-include $(WHEEL_LEG_KINEMATICS_OBJECTS:.o=.d)
