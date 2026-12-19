CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic
CPPFLAGS ?= -Iinclude
.PHONY: all test clean
all: build/simulator
build:
	mkdir -p build
build/simulator: src/main.cpp src/simulator.cpp include/simulator.hpp | build
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) src/main.cpp src/simulator.cpp -o $@
build/test_simulator: tests/test_simulator.cpp src/simulator.cpp include/simulator.hpp | build
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) tests/test_simulator.cpp src/simulator.cpp -o $@
test: build/test_simulator
	./build/test_simulator
clean:
	rm -rf build
