CC ?= gcc
PYTHON ?= python3
CPPFLAGS ?=
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
LDFLAGS ?=
PKG_CONFIG ?= pkg-config
HOST_WINDOWS :=
ifeq ($(OS),Windows_NT)
HOST_WINDOWS := 1
endif
ifneq ($(strip $(ComSpec)),)
HOST_WINDOWS := 1
endif

ifeq ($(HOST_WINDOWS),1)
USB_CFLAGS ?=
USB_LIBS ?=
TEST_RUNTIME_LDFLAGS ?= -static
else
USB_CFLAGS ?= $(shell $(PKG_CONFIG) --cflags libusb-1.0 2>/dev/null)
USB_LIBS ?= $(shell $(PKG_CONFIG) --libs libusb-1.0 2>/dev/null)
TEST_RUNTIME_LDFLAGS ?=
endif
BACKEND ?= libusb

BUILD_DIR := build
COMMON_SRC := src/dummy_transport.c src/dummy_protocol.c src/dummy_robot.c
TEST_SRC := tests/test_dummy.c
LIBUSB_APP_SRC := $(COMMON_SRC) src/dummy_transport_libusb.c src/rgb_test.c
USBFS_APP_SRC := $(COMMON_SRC) src/dummy_transport_usbfs.c src/rgb_test.c

ifeq ($(BACKEND),usbfs)
APP_SRC := $(USBFS_APP_SRC)
BACKEND_CPPFLAGS := -DDUMMY_USE_USBFS
BACKEND_CFLAGS :=
BACKEND_LIBS :=
else ifeq ($(BACKEND),libusb)
APP_SRC := $(LIBUSB_APP_SRC)
BACKEND_CPPFLAGS :=
BACKEND_CFLAGS := $(USB_CFLAGS)
BACKEND_LIBS := $(USB_LIBS)
else
$(error BACKEND must be either libusb or usbfs)
endif

.PHONY: all test syntax usbfs-syntax rt-smart-syntax safety clean

all: $(BUILD_DIR)/rgb_test

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/rgb_test: $(APP_SRC) | $(BUILD_DIR)

ifeq ($(BACKEND),libusb)
	@if [ -z "$(USB_LIBS)" ]; then \
		echo "libusb-1.0 not found. Set USB_CFLAGS and USB_LIBS for the K230 sysroot."; \
		exit 1; \
	fi
endif
	$(CC) $(CPPFLAGS) $(BACKEND_CPPFLAGS) -D_POSIX_C_SOURCE=200809L \
		$(CFLAGS) $(BACKEND_CFLAGS) -Isrc $(APP_SRC) $(LDFLAGS) \
		$(BACKEND_LIBS) -o $@

$(BUILD_DIR)/test_dummy: $(COMMON_SRC) $(TEST_SRC) | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror -Isrc $(COMMON_SRC) $(TEST_SRC) \
		$(LDFLAGS) -o $@


$(BUILD_DIR)/rgb_test_dry_stub: $(LIBUSB_APP_SRC) tests/stubs/libusb_abort_stub.c | $(BUILD_DIR)
	$(CC) $(CPPFLAGS) -D_POSIX_C_SOURCE=200809L $(CFLAGS) -Werror \
		-Itests/stubs -Isrc $(LIBUSB_APP_SRC) tests/stubs/libusb_abort_stub.c \
		$(LDFLAGS) $(TEST_RUNTIME_LDFLAGS) -o $@

test: $(BUILD_DIR)/test_dummy $(BUILD_DIR)/rgb_test_dry_stub syntax safety \
	usbfs-syntax rt-smart-syntax
	$(PYTHON) tests/test_canmv_protocol.py
	$(PYTHON) tests/test_canmv_controller.py
	$(PYTHON) tests/test_protocol_cache.py
	$(PYTHON) tests/test_dummy_robot_api.py
	$(PYTHON) tests/test_vision_bridge.py
	$(PYTHON) tests/test_vision_service.py
	$(PYTHON) tests/test_offline_motion_test.py
	$(PYTHON) tests/test_calibration_tools.py
	$(PYTHON) tests/test_eye_to_hand_tools.py
	$(PYTHON) tests/test_eye_in_hand_tools.py
	$(PYTHON) tests/test_vision_geometry.py
	$(PYTHON) tests/test_physical_correction.py
	$(PYTHON) tests/test_pivot_motion.py
	$(PYTHON) tests/test_calibration_teach.py
	$(PYTHON) tests/test_cli.py
	$(PYTHON) tests/test_cli_rpc.py
	$(PYTHON) tests/test_local_gripper.py
	./$(BUILD_DIR)/test_dummy
	./$(BUILD_DIR)/rgb_test_dry_stub
	$(PYTHON) tests/check_invalid_token.py $(BUILD_DIR)/rgb_test_dry_stub

syntax:
	$(CC) $(CPPFLAGS) -D_POSIX_C_SOURCE=200809L $(CFLAGS) -Werror \
		-Itests/stubs -Isrc -fsyntax-only $(LIBUSB_APP_SRC)

usbfs-syntax:
	$(CC) $(CPPFLAGS) -D_POSIX_C_SOURCE=200809L $(CFLAGS) -Werror \
		-DDUMMY_USE_USBFS -Itests/stubs -Isrc -fsyntax-only $(USBFS_APP_SRC)

rt-smart-syntax:
	$(CC) $(CPPFLAGS) $(CFLAGS) -Werror -Itests/rt_stubs \
		-fsyntax-only rt-smart/usbh_dummy_fibre.c

safety:
	$(PYTHON) tests/safety_scan.py

clean:
	rm -f $(BUILD_DIR)/rgb_test $(BUILD_DIR)/test_dummy \
		$(BUILD_DIR)/rgb_test_dry_stub
