# 12-DOF 正运动学的独立构建与测试目标；由根目录 Makefile 包含。

WHEEL_LEG_KINEMATICS_DIR := controllers/wheelleg
WHEEL_LEG_KINEMATICS_OBJECTS := \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/kinematics_c_api.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking_c_api.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry_c_api.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/body_height.o \
	$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/body_height_c_api.o
WHEEL_LEG_KINEMATICS_LIB := $(B)/libwheelleg_kinematics.so
WHEEL_LEG_KINEMATICS_TEST := $(B)/wheelleg_kinematics_test
WHEEL_LEG_TRAJECTORY_TEST := $(B)/wheelleg_trajectory_test
WHEEL_LEG_JOINT_TRACKING_TEST := $(B)/wheelleg_joint_tracking_test
WHEEL_LEG_SUPPORT_GEOMETRY_TEST := $(B)/wheelleg_support_geometry_test
WHEEL_LEG_BODY_HEIGHT_TEST := $(B)/wheelleg_body_height_test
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
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.hpp \
		include/kairtos/wheelleg_kinematics.h \
		include/kairtos/wheelleg_trajectory.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_topology.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_topology.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking_c_api.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking_c_api.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/state_estimator.hpp \
		include/kairtos/wheelleg_joint_tracking.h \
		include/kairtos/wheelleg_controller.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@

$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry_c_api.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry_c_api.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.hpp \
		include/kairtos/wheelleg_support_geometry.h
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

# 轨迹原生测试：五次多项式参考表、参数/限幅、176点实验、失败原子性、零分配。
$(WHEEL_LEG_TRAJECTORY_TEST): tests/wheelleg_trajectory_test.cpp \
		$(WHEEL_LEG_KINEMATICS_OBJECTS) \
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.hpp \
		include/kairtos/wheelleg_trajectory.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_trajectory_test.cpp $(WHEEL_LEG_KINEMATICS_OBJECTS) \
		-lm -o $@

# Day7 关节跟踪原生测试：参考/限位/误差/速度/保护/急停/IK失败/C ABI/零分配。
$(WHEEL_LEG_JOINT_TRACKING_TEST): tests/wheelleg_joint_tracking_test.cpp \
		$(WHEEL_LEG_KINEMATICS_OBJECTS) \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.hpp \
		include/kairtos/wheelleg_joint_tracking.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_joint_tracking_test.cpp $(WHEEL_LEG_KINEMATICS_OBJECTS) \
	-lm -o $@

$(WHEEL_LEG_SUPPORT_GEOMETRY_TEST): tests/wheelleg_support_geometry_test.cpp \
		$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.o \
		$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry_c_api.o \
		$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.hpp \
		include/kairtos/wheelleg_support_geometry.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_support_geometry_test.cpp \
		$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry.o \
		$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/support_geometry_c_api.o \
		-lm -o $@

# D15 机身高度原生测试：轨迹/几何/事务/限位/时间/保护锁存与 C ABI 回归。
$(WHEEL_LEG_BODY_HEIGHT_TEST): tests/wheelleg_body_height_test.cpp \
		$(WHEEL_LEG_KINEMATICS_OBJECTS) \
		$(WHEEL_LEG_KINEMATICS_DIR)/body_height.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_topology.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/state_estimator.hpp \
		include/kairtos/wheelleg_body_height.h
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(WARN) -std=c++17 \
		tests/wheelleg_body_height_test.cpp $(WHEEL_LEG_KINEMATICS_OBJECTS) \
		-lm -o $@

wheelleg-kinematics-test: $(WHEEL_LEG_KINEMATICS_TEST) $(WHEEL_LEG_TRAJECTORY_TEST) $(WHEEL_LEG_JOINT_TRACKING_TEST) $(WHEEL_LEG_SUPPORT_GEOMETRY_TEST) $(WHEEL_LEG_KINEMATICS_LIB)
	./$(WHEEL_LEG_KINEMATICS_TEST)
	./$(WHEEL_LEG_TRAJECTORY_TEST)
	./$(WHEEL_LEG_JOINT_TRACKING_TEST)
	./$(WHEEL_LEG_SUPPORT_GEOMETRY_TEST)
	$(PYTHON) tests/wheelleg_kinematics_test.py
	$(PYTHON) tests/wheelleg_ik_lift_test.py
	$(PYTHON) tests/wheelleg_trajectory_test.py
	$(PYTHON) tests/wheelleg_joint_tracking_test.py
	$(PYTHON) tests/wheelleg_support_test.py

-include $(WHEEL_LEG_KINEMATICS_OBJECTS:.o=.d)


$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/body_height.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/body_height.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/body_height.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/joint_tracking.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/kinematics.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_action.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_config.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_state.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/robot_topology.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/trajectory.hpp
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@
$(B)/$(WHEEL_LEG_KINEMATICS_DIR)/body_height_c_api.o: \
		$(WHEEL_LEG_KINEMATICS_DIR)/body_height_c_api.cpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/body_height.hpp \
		$(WHEEL_LEG_KINEMATICS_DIR)/state_estimator.hpp \
		include/kairtos/wheelleg_body_height.h \
		include/kairtos/wheelleg_controller.h \
		include/kairtos/wheelleg_joint_tracking.h
	@mkdir -p $(@D)
	$(CXX) $(WHEEL_LEG_KINEMATICS_CXXFLAGS) -MMD -MP -c $< -o $@
