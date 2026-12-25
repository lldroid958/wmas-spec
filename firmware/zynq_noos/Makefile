# Host C99 build & test for M4 Zynq-7020 no-OS driver and M5 mesh host runtime.
ifeq ($(origin CC),default)
CC := gcc
endif
CFLAGS := -std=c99 -Wall -Wextra -Werror -Wpedantic -O2

SRCS := wmas_ad936x_ctrl.c \
        wmas_ul_ctrl_if.c \
        wmas_mesh_host.c \
        wmas_m4_app.c \
        test_wmas_m4_app.c

BIN := test_wmas_m4_app

.PHONY: all test clean

all: $(BIN)

$(BIN): $(SRCS) wmas_params.h wmas_ad936x_ctrl.h wmas_ul_ctrl_if.h wmas_mesh_host.h wmas_m4_app.h
	$(CC) $(CFLAGS) -o $(BIN) $(SRCS)

test: $(BIN)
	./$(BIN)

clean:
	rm -f $(BIN) $(BIN).exe
