# UnifiedMocapRouter top-level build wrapper
# Works standalone (`make`, `make help`), inside Paparazzi UAV, and offline without internet access.

.DEFAULT_GOAL := all

SHELL := /bin/bash
Q ?= @

BUILD_DIR  ?= build
BUILD_TYPE ?= Release
JOBS       ?= $(shell nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)
CMAKE      ?= cmake
CMAKE_ARGS ?=

# Inherit parent GNU Make jobserver when invoked under 'make -jN'; otherwise parallelize across all cores.
# Always pass an explicit job count to '--parallel' so CMake 3.16 (Ubuntu 20.04) never spawns unbounded 'make -j'.
ifneq ($(filter -j% --jobserver%,$(MAKEFLAGS)),)
  CMAKE_BUILD_PARALLEL :=
else
  CMAKE_BUILD_PARALLEL := --parallel $(JOBS)
endif

# Forward MOCAPS / AGENTS / BUILD_TYPE whenever explicitly passed on command line or environment
CMAKE_CONFIG_FLAGS := -DCMAKE_BUILD_TYPE="$(BUILD_TYPE)"
FORCE_RECONFIGURE  := 0

ifneq ($(filter command line environment,$(origin MOCAPS)),)
  CMAKE_CONFIG_FLAGS += -DMOCAPS="$(MOCAPS)"
  FORCE_RECONFIGURE  := 1
endif
ifneq ($(filter command line environment,$(origin AGENTS)),)
  CMAKE_CONFIG_FLAGS += -DAGENTS="$(AGENTS)"
  FORCE_RECONFIGURE  := 1
endif
ifneq ($(filter command line,$(origin BUILD_TYPE)),)
  FORCE_RECONFIGURE  := 1
endif
ifneq ($(strip $(CMAKE_ARGS)),)
  CMAKE_CONFIG_FLAGS += $(CMAKE_ARGS)
  FORCE_RECONFIGURE  := 1
endif

.PHONY: all build reconfigure pprz ros2 debug clean help

all: build

build:
	$(Q)if ! command -v "$(CMAKE)" >/dev/null 2>&1; then \
		echo "Error: '$(CMAKE)' is not installed (Ubuntu: sudo apt install cmake build-essential)." >&2; \
		exit 1; \
	fi
	$(Q)src_dir="$$(pwd -P)"; \
	if [ -f "$(BUILD_DIR)/CMakeCache.txt" ]; then \
		cache_src="$$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$(BUILD_DIR)/CMakeCache.txt")"; \
		if [ ! -f "$(BUILD_DIR)/Makefile" ] && [ ! -f "$(BUILD_DIR)/build.ninja" ]; then \
			rm -rf "$(BUILD_DIR)"; \
		elif [ -n "$$cache_src" ] && [ "$$cache_src" != "$$src_dir" ]; then \
			echo "-- Build cache moved from '$$cache_src' to '$$src_dir'; reconfiguring..."; \
			rm -rf "$(BUILD_DIR)"; \
		fi; \
	fi; \
	mkdir -p "$(BUILD_DIR)"; \
	if [ ! -f "$(BUILD_DIR)/CMakeCache.txt" ] || [ "$(FORCE_RECONFIGURE)" = "1" ]; then \
		"$(CMAKE)" -S . -B "$(BUILD_DIR)" $(CMAKE_CONFIG_FLAGS); \
	fi
	+$(Q)"$(CMAKE)" --build "$(BUILD_DIR)" $(CMAKE_BUILD_PARALLEL)

reconfigure:
	$(Q)mkdir -p "$(BUILD_DIR)"
	$(Q)"$(CMAKE)" -S . -B "$(BUILD_DIR)" -DMOCAPS="$${MOCAPS:-auto}" -DAGENTS="$${AGENTS:-auto}" -DCMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CMAKE_ARGS)
	+$(Q)"$(CMAKE)" --build "$(BUILD_DIR)" $(CMAKE_BUILD_PARALLEL)

pprz:
	+$(Q)$(MAKE) --no-print-directory build MOCAPS="$${MOCAPS:-optitrack,qualisys,test}" AGENTS="$${AGENTS:-ivy,udp,mavlink,console,log}"

ros2:
	+$(Q)if [ -z "$${AMENT_PREFIX_PATH:-}" ]; then \
		ros_setup=""; \
		for d in /opt/ros/kilted /opt/ros/jazzy /opt/ros/iron /opt/ros/humble /opt/ros/galactic /opt/ros/foxy /opt/ros/*; do \
			if [ -f "$$d/setup.bash" ]; then ros_setup="$$d/setup.bash"; break; fi; \
		done; \
		if [ -z "$$ros_setup" ]; then \
			echo "Error: ROS 2 was not found in AMENT_PREFIX_PATH or /opt/ros/*/setup.bash." >&2; \
			exit 1; \
		fi; \
		echo "-- Sourcing ROS 2 environment: $$ros_setup"; \
		source "$$ros_setup"; \
	fi; \
	"$(CMAKE)" -S . -B "$(BUILD_DIR)" -DUMR_REQUIRE_ROS2=ON -DMOCAPS="$${MOCAPS:-auto}" -DAGENTS="$${AGENTS:-auto}" -DCMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CMAKE_ARGS) && \
	"$(CMAKE)" --build "$(BUILD_DIR)" $(CMAKE_BUILD_PARALLEL)

debug:
	+$(Q)$(MAKE) --no-print-directory build BUILD_TYPE=Debug

clean:
	rm -rf "$(BUILD_DIR)"

help:
	@printf '%s\n' \
		"UnifiedMocapRouter Build System" \
		"" \
		"Usage:" \
		"  make [target] [VARIABLE=value ...]" \
		"" \
		"Targets:" \
		"  all, build    Configure (if needed) and build ./$(BUILD_DIR)/mocap-router (default)" \
		"  pprz          Build with Paparazzi UAV agents (ivy, udp, mavlink, console, log)" \
		"  ros2          Auto-source ROS 2 (if needed) and build with ros2 & ros2px4 agents" \
		"  debug         Build with Debug symbols (-g, CMAKE_BUILD_TYPE=Debug)" \
		"  reconfigure   Force CMake re-detection of available SDKs/agents and rebuild" \
		"  clean         Remove ./$(BUILD_DIR) directory" \
		"  help          Show this help message" \
		"" \
		"Variables:" \
		"  MOCAPS=...      Mocaps to compile: auto (default), all, or comma/semicolon list" \
		"                  Available: optitrack, qualisys, test" \
		"  AGENTS=...      Agents to compile: auto (default), all, or comma/semicolon list" \
		"                  Available: ivy, udp, mavlink, ros2, ros2px4, console, log" \
		"  BUILD_TYPE=...  CMake build type: Release (default), RelWithDebInfo, Debug" \
		"  BUILD_DIR=...   Build output directory (default: build)" \
		"  JOBS=...        Parallel build jobs when not under make -j (default: $(JOBS))" \
		"  CMAKE_ARGS=...  Extra flags forwarded to CMake" \
		"  Q=              Show full underlying commands (verbose mode)" \
		"" \
		"Examples:" \
		"  make                                      # Auto-detect & build offline in Release mode" \
		"  make MOCAPS=optitrack AGENTS=console,ivy  # Build specific mocap + agents" \
		"  make ros2                                 # Build including ROS 2 & PX4 agents" \
		"  make clean && make                        # Clean rebuild" \
		"  ./$(BUILD_DIR)/mocap-router -v            # Print UnifiedMocapRouter version"
