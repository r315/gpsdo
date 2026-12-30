PROJECT_DIR :=$(CURDIR)


all: dk415

clean:
	@${RM} -rf build

dk415:
	@"$(MAKE)" -C target/415dk PROJECT_DIR=$(PROJECT_DIR)

dk415-program:
	@"$(MAKE)" -C target/415dk PROJECT_DIR=$(PROJECT_DIR) program-jlink

.PHONY: