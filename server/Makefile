BINARY_NAME = lora-gateway
ARM_BINARY = lora-gateway-arm64

.PHONY: all build cross clean run

all: clean build

build:
	@echo "Building optimized local binary..."
	CGO_ENABLED=0 go build -ldflags="-s -w" -o $(BINARY_NAME) main.go

cross:
	@echo "Cross-compiling for Raspberry Pi (ARM64)..."
	CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -ldflags="-s -w" -o $(ARM_BINARY) main.go

run: build
	@echo "Running local gateway..."
	./$(BINARY_NAME)

clean:
	@echo "Cleaning up binaries and local databases..."
	rm -f $(BINARY_NAME) $(ARM_BINARY) telemetry.db
