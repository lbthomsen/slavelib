CC ?= gcc
CFLAGS = -std=c11 -Wall -Wextra -Wpedantic -Wconversion -g -fsanitize=address,undefined -I../src

test_slave: test_slave.c ../src/slave.c ../src/slave_i2c.c ../src/slave.h ../src/slave_i2c.h
	$(CC) $(CFLAGS) test_slave.c ../src/slave.c ../src/slave_i2c.c -o $@

test: test_slave
	./test_slave

clean:
	rm -f test_slave

.PHONY: test clean
