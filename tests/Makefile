# PC tests for the parts of Joypad OS that need no hardware.
#   make -C tests

CC ?= gcc
CFLAGS := -std=gnu11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all
SRC := ../src
BUILD ?= build

.PHONY: test clean
test: $(BUILD)/test_switch_pro
	./$(BUILD)/test_switch_pro

$(BUILD)/test_switch_pro: test_switch_pro.c $(SRC)/usb/usbd/switch_pro/switch_pro_proto.c $(SRC)/usb/usbd/switch_pro/switch_pro_proto.h
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -I$(SRC) -I$(SRC)/usb/usbd/switch_pro -o $@ $(filter %.c,$^)

clean:
	rm -rf $(BUILD)
