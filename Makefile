CC ?= cc
CFLAGS ?= -O3 -march=native -Wall -Wextra

all: core/marscore

core/marscore: core/marscore.c
	$(CC) $(CFLAGS) -o $@ $< -lm

demo: core/marscore
	python3 examples/gen_demo.py
	python3 -m mars route examples/demo.toml

test: core/marscore
	python3 -m pytest -q

clean:
	rm -f core/marscore
	rm -rf examples/demo build *.egg-info mars/_bin

.PHONY: all demo test clean
