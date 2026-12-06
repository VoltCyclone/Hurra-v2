TOOLCHAIN = /Users/ramseymcgrath/.platformio/packages/toolchain-gccarmnoneeabi-teensy/bin
CC      = $(TOOLCHAIN)/arm-none-eabi-gcc
OBJCOPY = $(TOOLCHAIN)/arm-none-eabi-objcopy
SIZE    = $(TOOLCHAIN)/arm-none-eabi-size
HOST_CC ?= cc

TARGET = firmware

MCU_FLAGS = -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb

# Protocol selector: 'hurra' (binary, TinyFrame, default) or 'ferrum' (ASCII).
PROTOCOL ?= hurra

# mouse_proxy.modify carries up to 240 frames on one line (~6 KB), so the
# Ferrum build raises the parser's line limit from its 256-byte default. The
# value must be identical for ferrum_parse.c and every firmware source that
# embeds ferrum_line_t / ferrum_parser_t, so it is passed as a global define
# (and to the host tests).
FERRUM_DEFS = -DFERRUM_LINE_MAX=8192

# UART baud for kmbox <-> host link (LPUART3, Teensy pins 16/17, no flow control).
# Hurra defaults to 4 Mbps (its design target, matching the hurra-app/hurra-bridge
# default); Ferrum keeps 115200, the power-on default the Ferrum spec mandates.
# Override either with `make CMD_BAUD=N`.
ifeq ($(PROTOCOL),hurra)
  CMD_BAUD ?= 4000000
  PROTO_DEF = -DPROTOCOL_HURRA
  PROTO_SRC = src/hurra.c src/third_party/TinyFrame/TinyFrame.c
else ifeq ($(PROTOCOL),ferrum)
  CMD_BAUD ?= 115200
  PROTO_DEF = -DPROTOCOL_FERRUM
  PROTO_SRC = src/ferrum.c src/mouse_proxy.c src/third_party/ferrum-parser/ferrum_parse.c
  PROTO_DEF += $(FERRUM_DEFS)
else
  $(error PROTOCOL must be 'hurra' or 'ferrum')
endif

# F_CPU: core clock. 600 MHz is the part's rated max; this board runs
# overclocked. 912 MHz needs ~1525 mV core (set_arm_clock interpolates it,
# capped at the 1575 mV silicon max). IPG = F_CPU/4 = 228 MHz stays a whole
# MHz so the GPT2 1 µs tick and LED scale (both F_CPU-derived) remain exact.
# Above ~864 MHz exceeds NXP's 1300 mV recommended limit — trades silicon
# lifetime for clock. Drop to 816000000 to back off. The tempmon monitor
# (main.c) flags overtemp via LED/telemetry but does NOT downclock — it warns,
# it does not protect; manage cooling accordingly.
F_CPU ?= 912000000
DEFINES = -DARDUINO_TEENSY_MICROMOD -D__IMXRT1062__ -DF_CPU=$(F_CPU) \
          -DCMD_BAUD=$(CMD_BAUD) $(PROTO_DEF)

CFLAGS = $(MCU_FLAGS) $(DEFINES) \
         -Os -Wall \
         -ffunction-sections -fdata-sections \
         -flto -fsingle-precision-constant \
         -Iinclude -Isrc -Isrc/third_party/TinyFrame -Isrc/third_party/ferrum-parser \
         -MD -MP

LDFLAGS = $(MCU_FLAGS) \
          -Tcore/imxrt1062_mm.ld \
          -Wl,--gc-sections \
          -Wl,-Map=$(TARGET).map \
          -Wl,--print-memory-usage \
          -flto -fuse-linker-plugin \
          --specs=nano.specs --specs=nosys.specs

CORE_SRC = core/startup.c core/bootdata.c
SRC = src/main.c src/usb_host.c src/usb_device.c src/desc_capture.c \
      src/kmbox.c src/humanize.c src/actions.c src/led.c src/kb_layout.c \
      $(PROTO_SRC)

OBJ = $(CORE_SRC:.c=.o) $(SRC:.c=.o)

all: $(TARGET).hex
	@$(SIZE) $(TARGET).elf

$(TARGET).elf: $(OBJ)
	$(CC) $(LDFLAGS) -o $@ $^ -lm

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

# Hot-path sources get -O2 instead of -Os. main.c is included because the
# central poll loop (PIT tick dispatch, EP polling, merge/send) lives there.
HOT_SRC = src/main.o src/usb_host.o src/usb_device.o src/kmbox.o \
          src/humanize.o src/actions.o
ifeq ($(PROTOCOL),hurra)
  HOT_SRC += src/hurra.o src/third_party/TinyFrame/TinyFrame.o
else
  HOT_SRC += src/ferrum.o src/mouse_proxy.o src/third_party/ferrum-parser/ferrum_parse.o
endif
$(HOT_SRC): CFLAGS := $(patsubst -O%,,$(CFLAGS)) -O2 -ffast-math

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

flash: $(TARGET).hex
	teensy_loader_cli --mcu=TEENSY_MICROMOD -w -v $(TARGET).hex

clean:
	rm -f $(OBJ) $(OBJ:.o=.d) $(TARGET).elf $(TARGET).hex $(TARGET).map
	rm -f /tmp/humanize_test /tmp/motion_test /tmp/synth_cadence_test

.PHONY: all flash clean test test-all

# Host-native unit tests (no cross-compile). humanize.c must stay free of
# hardware headers behind HUMANIZE_HOSTTEST so it builds with system gcc.
.PHONY: test
TEST_BUILD_DIR ?= /tmp/hurra-v2-tests
test:
	@mkdir -p $(TEST_BUILD_DIR)
	$(HOST_CC) -std=c11 -O2 -DHUMANIZE_HOSTTEST -Isrc -o $(TEST_BUILD_DIR)/humanize_test \
	   test/humanize_test.c src/humanize.c -lm
	$(TEST_BUILD_DIR)/humanize_test
	$(HOST_CC) -std=c11 -O2 -Isrc -o $(TEST_BUILD_DIR)/motion_test \
	   test/motion_test.c src/actions.c -lm
	$(TEST_BUILD_DIR)/motion_test
	$(HOST_CC) -std=c11 -O2 -Isrc -o $(TEST_BUILD_DIR)/kb_layout_test test/kb_layout_test.c src/kb_layout.c
	$(TEST_BUILD_DIR)/kb_layout_test
	$(HOST_CC) -std=c11 -O2 -Isrc -o $(TEST_BUILD_DIR)/synth_cadence_test test/synth_cadence_test.c
	$(TEST_BUILD_DIR)/synth_cadence_test
	$(HOST_CC) -std=c11 -O1 -g -fsanitize=address,undefined -DHUMANIZE_HOSTTEST $(FERRUM_DEFS) \
	   -Itest/support -Isrc -Isrc/third_party/ferrum-parser -o $(TEST_BUILD_DIR)/ferrum_test \
	   test/ferrum_test.c src/actions.c src/humanize.c src/mouse_proxy.c \
	   src/third_party/ferrum-parser/ferrum_parse.c -lm
	$(TEST_BUILD_DIR)/ferrum_test

# Independent reliability checks execute production parsers and mocked eDMA IO.
.PHONY: test-reliability test-all
test-reliability:
	@mkdir -p $(TEST_BUILD_DIR)
	$(HOST_CC) -std=c11 -O1 -g -fsanitize=address,undefined -Isrc test/uart_buffers_test.c -o $(TEST_BUILD_DIR)/uart_buffers_test
	$(TEST_BUILD_DIR)/uart_buffers_test
	$(HOST_CC) -std=c11 -O1 -g -fsanitize=address,undefined -DHUMANIZE_HOSTTEST -DTEST_FERRUM=1 $(FERRUM_DEFS) -Itest/support -Isrc -Isrc/third_party/TinyFrame -Isrc/third_party/ferrum-parser test/protocol_reliability_test.c src/actions.c src/humanize.c src/mouse_proxy.c src/third_party/ferrum-parser/ferrum_parse.c -lm -o $(TEST_BUILD_DIR)/ferrum_reliability_test
	$(TEST_BUILD_DIR)/ferrum_reliability_test
	$(HOST_CC) -std=c11 -O1 -g -fsanitize=address,undefined -DHUMANIZE_HOSTTEST -DTEST_FERRUM=0 -Itest/support -Isrc -Isrc/third_party/TinyFrame test/protocol_reliability_test.c src/actions.c src/humanize.c src/third_party/TinyFrame/TinyFrame.c -lm -o $(TEST_BUILD_DIR)/hurra_reliability_test
	$(TEST_BUILD_DIR)/hurra_reliability_test
	python3 test/kmbox_rx_test.py

test-all: test test-reliability
	$(MAKE) clean && $(MAKE) PROTOCOL=hurra
	$(MAKE) clean && $(MAKE) PROTOCOL=ferrum

# Rebuild objects when their headers change.
-include $(OBJ:.o=.d)
