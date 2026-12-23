# Host-side C tests for the pure-C firmware modules (no Pico SDK).
# Usage:
#   make          # build + run all host tests
#   make clean

CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -Wno-error=unused-parameter
LDLIBS  ?= -lm

TESTS   := test_pid test_units test_commutation test_pwm_phase test_hall test_safety test_tx_ring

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

test_pwm_phase: test_pwm_phase.c ../../firmware/src/pwm_phase.h ../../firmware/src/drive_cmd.h
	$(CC) $(CFLAGS) -o $@ test_pwm_phase.c $(LDLIBS)

test_hall: test_hall.c ../../firmware/src/hall.c ../../firmware/src/hall.h ../../firmware/src/config.h
	$(CC) $(CFLAGS) -Istubs -I../../firmware/src -o $@ test_hall.c $(LDLIBS)

test_safety: test_safety.c ../../firmware/src/safety.c ../../firmware/src/safety.h ../../firmware/src/config.h
	$(CC) $(CFLAGS) -o $@ test_safety.c $(LDLIBS)

test_tx_ring: test_tx_ring.c ../../firmware/src/tx_ring.h
	$(CC) $(CFLAGS) -o $@ test_tx_ring.c $(LDLIBS)

clean:
	rm -f $(TESTS)
