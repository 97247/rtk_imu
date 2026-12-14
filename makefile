CC      ?= gcc
CFLAGS  ?= -Wall -Wextra -Wpedantic -O2 -std=c11 -D_DEFAULT_SOURCE
LDFLAGS ?= -lm
OBJS    = main.o uart_frame.o ringbuf.o nmea.o

uart_reader: $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# 用法：make run
#       make run PORT=/dev/ttyUSB0 BAUD=115200
#       make run ARGS='--frame --raw'
PORT ?= /dev/ttyUSB3
BAUD ?= 115200
ARGS ?=

run: uart_reader
	./uart_reader $(PORT) --baud $(BAUD) $(ARGS)

clean:
	rm -f $(OBJS) uart_reader

.PHONY: clean run
