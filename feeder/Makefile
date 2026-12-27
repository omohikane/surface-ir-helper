CC ?= cc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Wpedantic
LDFLAGS ?=
TARGET := surface_ir_feeder
OBJS := surface_ir_feeder.o ip3y_unpack.o

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(OBJS)

surface_ir_feeder.o: surface_ir_feeder.c ip3y_unpack.h
	$(CC) $(CFLAGS) -c -o $@ surface_ir_feeder.c

ip3y_unpack.o: ip3y_unpack.c ip3y_unpack.h
	$(CC) $(CFLAGS) -c -o $@ ip3y_unpack.c

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean
