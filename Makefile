BUILD_DIR  	:=$(CURDIR)/build
APP_DIR 	:=$(CURDIR)/app

all: dk415

clean:
	@${RM} -rf build

dk415:
	@"$(MAKE)" -C target/415dk BUILD_DIR=$(BUILD_DIR)/415dk APP_PATH=$(APP_DIR)

dk415-program:
	@"$(MAKE)" -C target/415dk BUILD_DIR=$(BUILD_DIR)/415dk APP_PATH=$(APP_DIR) program-jlink

.PHONY: