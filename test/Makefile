CC ?= gcc
CFLAGS ?= -Wall -Wextra -std=c99 -Werror=implicit-function-declaration -Iunity -Iinclude
LDFLAGS ?= -lm

SRCS = unity/unity.c \
       src/mock_implementations.c \
       test_gps_neo6m.c \
       test_imu_filter.c \
       test_bmi160.c \
       test_uart_relay.c \
       test_mqtt_publish.c \
       test_telemetry_integration.c \
       test_runner.c

TARGET = run_tests

all: $(TARGET)
	@echo "Running tests..."
	./$(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

clean:
	rm -f $(TARGET) $(TARGET).exe *.o

.PHONY: all clean
