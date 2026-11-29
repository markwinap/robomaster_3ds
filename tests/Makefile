# Host-side codec tests — run the exact C the 3DS builds against golden
# frames from the hardware-verified Python reference codec.
CC ?= cc
CFLAGS := -Wall -Wextra -O1 -I../src

test: test_duml
	./test_duml

test_duml: test_duml.c golden.h ../src/duml/crc.c ../src/duml/frame.c ../src/duml/commands.c ../src/duml/telemetry.c
	$(CC) $(CFLAGS) -o $@ test_duml.c ../src/duml/crc.c ../src/duml/frame.c ../src/duml/commands.c ../src/duml/telemetry.c -lm

golden.h: gen_golden.py
	python3 gen_golden.py > golden.h

clean:
	rm -f test_duml
