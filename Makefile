CC      ?= gcc
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Werror
QCC     ?= qcc
QFLAGS  := -Vgcc_ntox86_64 -std=c11 -O2 -Wall -Wextra

all: pulsertos_med

pulsertos_med: src/qnx_med_supervisor.c
	$(CC) $(CFLAGS) $< -o $@ -lm

qnx8: src/qnx_med_supervisor.c
	$(QCC) $(QFLAGS) $< -o pulsertos_med_qnx8 -lm

clean:
	rm -f pulsertos_med pulsertos_med_qnx8
