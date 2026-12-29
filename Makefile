CC      = cc
CFLAGS  = -std=c11 -O2 -Wall -Wextra -Wno-unused-parameter -g
OBJS    = main.o mem.o mmu.o cpu.o gic.o timer.o loader.o sdhci.o

all: op2emu

op2emu: $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) -lm

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f op2emu $(OBJS)

.PHONY: all clean
