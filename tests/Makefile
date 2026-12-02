# Host-side codec tests — run the exact C the 3DS builds against golden
# frames from the hardware-verified Python reference codecs:
#   golden.h      <- gen_golden.py      (dji_robomaster_re/tools/duml_codec.py, v1)
#   golden_swv2.h <- gen_golden_swv2.py (dji_robomaster_re/tools/sw_v2_client.py, sw_v2)
CC ?= cc
CFLAGS := -Wall -Wextra -O1 -I../src

DUML_SRC := ../src/duml/crc.c ../src/duml/frame.c ../src/duml/commands.c ../src/duml/telemetry.c

test: test_duml test_swv2 test_input
	./test_duml
	./test_swv2
	./test_input

test_duml: test_duml.c golden.h $(DUML_SRC)
	$(CC) $(CFLAGS) -o $@ test_duml.c $(DUML_SRC) -lm

test_swv2: test_swv2.c golden_swv2.h ../src/swv2.c ../src/duml/crc.c
	$(CC) $(CFLAGS) -o $@ test_swv2.c ../src/swv2.c ../src/duml/crc.c

# Mapping + touch aim: ctru-free by design, so the decisions that reach the
# robot are testable without a console.
test_input: test_input.c ../src/input.c ../src/input.h
	$(CC) $(CFLAGS) -o $@ test_input.c ../src/input.c -lm

golden.h: gen_golden.py
	python3 gen_golden.py > golden.h

golden_swv2.h: gen_golden_swv2.py rx_fixture.hex v2_golden.txt
	python3 gen_golden_swv2.py > golden_swv2.h

clean:
	rm -f test_duml test_swv2 test_input
