# PC tests for the parts of Joypad OS that need no hardware.
#   make -C tests

CC ?= gcc
CFLAGS := -std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all
SRC := ../src
BUILD ?= build
TESTS := test_switch_pro test_steam_controller_2

.PHONY: test clean
test: $(TESTS:%=run-%)

run-%: $(BUILD)/%
	./$<

$(BUILD)/test_switch_pro: test_switch_pro.c $(SRC)/usb/usbd/switch_pro/switch_pro_proto.c
$(BUILD)/test_steam_controller_2: test_steam_controller_2.c

$(BUILD)/%:
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -MMD -I$(SRC) -I$(SRC)/usb/usbd/switch_pro -o $@ $(filter %.c,$^)

-include $(wildcard $(BUILD)/*.d)

clean:
	rm -rf $(BUILD)
