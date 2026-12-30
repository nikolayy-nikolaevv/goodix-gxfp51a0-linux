CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -Werror

all: gxfp51a0_probe

gxfp51a0_probe: gxfp51a0_probe.c ../kernel/gxfp51a0_uapi.h
	$(CC) $(CFLAGS) -o $@ gxfp51a0_probe.c

clean:
	rm -f gxfp51a0_probe
