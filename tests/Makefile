CC ?= gcc
CFLAGS := -std=c11 -Wall -Wextra -Werror -O2 -g -I../components/common/include -I../components/storage/include

# Enable ASan/UBSan if supported
SAN_FLAGS := -fsanitize=address,undefined

SRCS := test_crc16_ringbuf.c ../components/common/crc16.c ../components/storage/ringbuf.c

.PHONY: test clean

test: test_runner
	./test_runner

test_runner: $(SRCS) ../components/common/include/protocol.h ../components/common/include/defaults.h ../components/common/include/crc16.h ../components/storage/include/storage.h
	$(CC) $(CFLAGS) $(SAN_FLAGS) -o $@ $(SRCS)

clean:
	rm -f test_runner
