CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror
LDLIBS  += -lm
PYTHON  ?= python3

MODEL   := src/kinematics.c
HEADERS := src/kinematics.h

.PHONY: all test check clean
all: test_kinematics

test_kinematics: $(MODEL) tests/test_kinematics.c $(HEADERS) tests/check.h
	$(CC) $(CFLAGS) -o $@ $(MODEL) tests/test_kinematics.c $(LDLIBS)

# Unit tests of the models against theory.
test: test_kinematics
	./test_kinematics

# Build and tests.
check: all test

clean:
	rm -f test_kinematics theory_figs
