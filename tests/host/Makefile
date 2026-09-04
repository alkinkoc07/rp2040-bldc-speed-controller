# Host-side C tests for the pure-C firmware modules (no Pico SDK).
# Usage:
#   make          # build + run all host tests
#   make clean

CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -Wno-error=unused-parameter
LDLIBS  ?= -lm

TESTS   := test_pid test_units test_commutation

.PHONY: all run clean
all: run

run: $(TESTS)
	@rc=0; for t in $(TESTS); do echo "== ./$$t =="; ./$$t || rc=1; done; exit $$rc

test_pid: test_pid.c ../../firmware/src/pid.c ../../firmware/src/pid.h
	$(CC) $(CFLAGS) -o $@ test_pid.c $(LDLIBS)

test_units: test_units.c ../../firmware/src/units.h
	$(CC) $(CFLAGS) -o $@ test_units.c $(LDLIBS)

test_commutation: test_commutation.c ../../firmware/src/commutation.c ../../firmware/src/commutation.h
	$(CC) $(CFLAGS) -o $@ test_commutation.c $(LDLIBS)

clean:
	rm -f $(TESTS)
