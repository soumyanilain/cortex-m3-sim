CXX      ?= g++
CXXFLAGS ?= -O3 -g
CXXFLAGS += -std=c++17 -Wall -Wextra -Wshadow
CROSS    ?= arm-none-eabi-

CORE    := src/bus.cpp src/cpu.cpp src/cpu_exceptions.cpp src/machine.cpp src/disasm.cpp
HEADERS := $(wildcard src/*.hpp)
OBJS    := $(CORE:src/%.cpp=build/%.o) build/main.o build/gdbstub.o

all: build/m3sim

build/m3sim: $(OBJS)
	$(CXX) $(CXXFLAGS) $^ -o $@

build/%.o: src/%.cpp $(HEADERS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

# ---- target-side test programs ----
TARGET_FLAGS := -mcpu=cortex-m3 -mthumb -O2 -g -ffreestanding -nostdlib -Wall -Wextra
CASES ?= 200000
SEED  ?= 1

build/%.elf: tests/%.c firmware/startup.c firmware/startup.h firmware/board.ld
	@mkdir -p build
	$(CROSS)gcc $(TARGET_FLAGS) -T firmware/board.ld firmware/startup.c $< -lgcc -o $@

build/cases.bin: tests/difftest_gen.py FORCE
	@mkdir -p build
	python3 tests/difftest_gen.py $(CASES) $(SEED)
build/difftest.elf: build/cases.bin

build/mandelbrot.elf: firmware/mandelbrot.c firmware/startup.c firmware/startup.h firmware/board.ld
	@mkdir -p build
	$(CROSS)gcc $(TARGET_FLAGS) -T firmware/board.ld $(filter %.c,$^) -lgcc -o $@

test: build/m3sim build/difftest.elf build/exceptions.elf build/timing.elf build/mandelbrot.elf
	sh tests/compare.sh build/difftest.elf build/exceptions.elf build/timing.elf build/mandelbrot.elf
	python3 tests/disasm_vs_objdump.py $(CASES) build/exceptions.elf
	sh tests/gdb_test.sh

clean:
	rm -rf build
FORCE:
.PHONY: all test clean FORCE

# ---- browser build ----
EMCC ?= emcc
web: web/m3sim.js web/programs.js
web/programs.js: tools/pack_elf.py build/mandelbrot.elf build/exceptions.elf firmware/ember-rtos-demo.elf
	python3 tools/pack_elf.py $@ mandelbrot=build/mandelbrot.elf exceptions=build/exceptions.elf rtos=firmware/ember-rtos-demo.elf
web/m3sim.js: $(CORE) src/wasm_api.cpp $(HEADERS)
	$(EMCC) -std=c++17 -O3 -Wall $(CORE) src/wasm_api.cpp -o $@ \
	  -s MODULARIZE=1 -s EXPORT_NAME=createSim -s SINGLE_FILE=1 -s ENVIRONMENT=web,node \
	  -s INITIAL_MEMORY=33554432 -s FILESYSTEM=0 -s EXPORTED_FUNCTIONS=_malloc,_free \
	  -s EXPORTED_RUNTIME_METHODS=ccall,cwrap,UTF8ToString
.PHONY: web
