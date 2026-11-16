CC ?= gcc
CFLAGS = -std=c11 -Wall -Wextra -Wpedantic -Wconversion -g -fsanitize=address,undefined -I../src

CORE = ../src/slave.c ../src/slave.h

test_slave: test_slave.c $(CORE) ../src/slave_i2c.c ../src/slave_i2c.h
	$(CC) $(CFLAGS) test_slave.c ../src/slave.c ../src/slave_i2c.c -o $@

test_slave_spi: test_slave_spi.c $(CORE) ../src/slave_spi.c ../src/slave_spi.h
	$(CC) $(CFLAGS) test_slave_spi.c ../src/slave.c ../src/slave_spi.c -o $@

test: test_slave test_slave_spi
	./test_slave
	./test_slave_spi

clean:
	rm -f test_slave test_slave_spi

.PHONY: test clean
