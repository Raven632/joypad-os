# PC tests for the parts of Joypad OS that need no hardware.
#   make -C tests

CC ?= gcc
CFLAGS := -std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all
SRC := ../src
BUILD ?= build
TESTS := test_switch_pro test_switch_hd_rumble test_switch_motion test_switch_pose test_switch_center test_switch_wake test_switch_pad_camera test_switch_pad_scroll test_switch_back test_switch_setup test_switch_pad_mouse test_joycon2 test_joycon2_motion test_joycon2_rumble test_joycon2_pipe test_pair_return test_hub test_hub_wake test_steam_controller_2 test_sc2_tune test_sc2_battery
PRO := $(SRC)/usb/usbd/switch_pro
JOY := $(SRC)/usb/usbd/joycon2
HUB := $(SRC)/usb/usbd/hub

.PHONY: test clean
test: $(TESTS:%=run-%)

run-%: $(BUILD)/%
	./$<

$(BUILD)/test_switch_pro: test_switch_pro.c $(PRO)/switch_pro_proto.c $(PRO)/switch_hd_rumble.c $(PRO)/switch_motion.c
$(BUILD)/test_switch_hd_rumble: test_switch_hd_rumble.c $(PRO)/switch_hd_rumble.c
$(BUILD)/test_switch_motion: test_switch_motion.c $(PRO)/switch_motion.c
$(BUILD)/test_switch_pose: test_switch_pose.c $(PRO)/switch_pose.c $(PRO)/switch_motion.c
$(BUILD)/test_switch_center: test_switch_center.c $(PRO)/switch_center.c $(PRO)/switch_pose.c $(PRO)/switch_motion.c
$(BUILD)/test_switch_wake: test_switch_wake.c $(PRO)/switch_wake.c
$(BUILD)/test_switch_pad_camera: test_switch_pad_camera.c $(PRO)/switch_pad_camera.c
$(BUILD)/test_switch_pad_scroll: test_switch_pad_scroll.c $(PRO)/switch_pad_scroll.c
$(BUILD)/test_switch_back: test_switch_back.c $(PRO)/switch_back.c
$(BUILD)/test_switch_setup: test_switch_setup.c
$(BUILD)/test_switch_setup: CFLAGS += -Wno-unused-parameter  # input_event.h
$(BUILD)/test_switch_pad_mouse: test_switch_pad_mouse.c $(JOY)/switch_pad_mouse.c
$(BUILD)/test_joycon2: test_joycon2.c $(JOY)/joycon2_proto.c $(JOY)/joycon2_motion.c $(JOY)/joycon2_rumble.c $(PRO)/switch_motion.c
$(BUILD)/test_joycon2_motion: test_joycon2_motion.c $(JOY)/joycon2_motion.c $(PRO)/switch_motion.c
$(BUILD)/test_joycon2_rumble: test_joycon2_rumble.c $(JOY)/joycon2_rumble.c
$(BUILD)/test_joycon2_pipe: test_joycon2_pipe.c $(JOY)/joycon2_pipe.c $(JOY)/joycon2_proto.c $(JOY)/joycon2_motion.c $(JOY)/joycon2_rumble.c $(PRO)/switch_motion.c
$(BUILD)/test_pair_return: test_pair_return.c $(HUB)/pair_return.c
$(BUILD)/test_hub: test_hub.c $(HUB)/hub_usb.c $(HUB)/hub_wire.c
$(BUILD)/test_hub_wake: test_hub.c $(HUB)/hub_usb.c $(HUB)/hub_wire.c
$(BUILD)/test_hub_wake: CFLAGS += -DHUB_CAN_WAKE=0x20
$(BUILD)/test_steam_controller_2: test_steam_controller_2.c
$(BUILD)/test_sc2_tune: test_sc2_tune.c $(SRC)/usb/usbh/hid/devices/vendors/valve/sc2_tune.c
$(BUILD)/test_sc2_battery: test_sc2_battery.c
$(BUILD)/test_sc2_tune: CFLAGS += -DCONFIG_JOYCON2_PAIR_DIARY

$(BUILD)/%:
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -MMD -I$(SRC) -I$(PRO) -I$(JOY) -I$(HUB) -o $@ $(filter %.c,$^) -lm

-include $(wildcard $(BUILD)/*.d)

clean:
	rm -rf $(BUILD)
