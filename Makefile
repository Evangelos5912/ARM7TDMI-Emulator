CXX      := g++
CXXFLAGS := -std=c++17 -O3 -Wall -Wextra
INCLUDES := -Isrc/core/bus -Isrc/core/cpu -Isrc/core/bios

SRCS := src/main.cpp \
        src/core/bus/bus.cpp \
        src/core/cpu/cpu.cpp \
        src/core/bios/bios.cpp

TARGET := build/arm7tdmi

all: $(TARGET)

$(TARGET): $(SRCS)
	@mkdir -p build
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(SRCS) -o $(TARGET)

clean:
	rm -rf build