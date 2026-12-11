# Thin wrapper around CMake presets.
PRESET ?= release
JOBS ?= $(shell nproc 2>/dev/null || sysctl -n hw.ncpu)

.PHONY: build test test-all asan tsan native clean
build:
	cmake --preset $(PRESET) >/dev/null && cmake --build --preset $(PRESET) -j $(JOBS)
test: build
	ctest --test-dir build/$(PRESET) -LE slow --output-on-failure -j $(JOBS)
test-all: build
	ctest --test-dir build/$(PRESET) --output-on-failure -j $(JOBS)
asan:
	$(MAKE) test PRESET=asan-ubsan
tsan:
	$(MAKE) test PRESET=tsan
native:
	$(MAKE) test PRESET=release-native
clean:
	rm -rf build
