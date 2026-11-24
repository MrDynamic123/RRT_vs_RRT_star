CC ?= gcc
CFLAGS ?= -std=c11 -Wall -Wextra -Wpedantic -O2
SRC = main.c algorithms/node.c algorithms/tree.c algorithms/geometry.c algorithms/collision.c algorithms/rrt.c algorithms/rrt_star.c
planner: $(SRC)
	$(CC) $(CFLAGS) -Ialgorithms $(SRC) -lm -o $@
test: tests/test_planners
	./tests/test_planners
tests/test_planners: tests/test_planners.c algorithms/node.c algorithms/tree.c algorithms/geometry.c algorithms/collision.c algorithms/rrt.c algorithms/rrt_star.c
	$(CC) $(CFLAGS) -Ialgorithms $^ -lm -o $@
clean:
	rm -f planner tests/test_planners
.PHONY: clean test
