# Host-side codec tests — run the exact C the 3DS builds against golden
# frames from the hardware-verified Python reference codecs:
#   golden.h      <- gen_golden.py      (dji_robomaster_re/tools/duml_codec.py, v1)
#   golden_swv2.h <- gen_golden_swv2.py (dji_robomaster_re/tools/sw_v2_client.py, sw_v2)
CC ?= cc
CFLAGS := -Wall -Wextra -O1 -I../src

DUML_SRC := ../src/duml/crc.c ../src/duml/frame.c ../src/duml/commands.c ../src/duml/telemetry.c

test: test_duml test_swv2 test_input test_h264sps test_discovery
	./test_duml
	./test_swv2
	./test_input
	./test_h264sps
	./test_discovery

test_duml: test_duml.c golden.h $(DUML_SRC)
	$(CC) $(CFLAGS) -o $@ test_duml.c $(DUML_SRC) -lm

test_swv2: test_swv2.c golden_swv2.h ../src/swv2.c ../src/duml/crc.c
	$(CC) $(CFLAGS) -o $@ test_swv2.c ../src/swv2.c ../src/duml/crc.c

# Mapping + touch aim: ctru-free by design, so the decisions that reach the
# robot are testable without a console.
test_input: test_input.c ../src/input.c ../src/input.h
	$(CC) $(CFLAGS) -o $@ test_input.c ../src/input.c -lm

# H.264 SPS reader for the MVD test (mvd_h264/).  ctru-free by design, so the
# parse that sizes MVD's work buffer on the console is pinned here to the same
# golden records sw_v2_client.py --sps-golden uses, and to the shape of the
# fixtures the console test feeds it.
test_h264sps: test_h264sps.c golden_sps.h mvd_h264/source/h264sps.c mvd_h264/source/h264sps.h
	$(CC) $(CFLAGS) -o $@ test_h264sps.c mvd_h264/source/h264sps.c

# Discovery parse + keymap wiring: the soc half of discovery.c is __3DS__-
# guarded, so the host build compiles the same file and pins the SN parse
# against the on-air payload.  Needs swv2.c for the sweep's packet builder.
test_discovery: test_discovery.c ../src/discovery.c ../src/discovery.h ../src/input.c ../src/swv2.c ../src/duml/crc.c
	$(CC) $(CFLAGS) -o $@ test_discovery.c ../src/discovery.c ../src/input.c ../src/swv2.c ../src/duml/crc.c -lm

golden.h: gen_golden.py
	python3 gen_golden.py > golden.h

golden_swv2.h: gen_golden_swv2.py rx_fixture.hex v2_golden.txt
	python3 gen_golden_swv2.py > golden_swv2.h

golden_sps.h: gen_golden_sps.py
	python3 gen_golden_sps.py > golden_sps.h

clean:
	rm -f test_duml test_swv2 test_input test_h264sps
