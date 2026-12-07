# AutoNav Sim build
#   Windows (MSYS2):  mingw32-make        build
#                     mingw32-make run    build and run
#   Linux:            make / make run

SRC  := $(wildcard src/*.cpp)
HDR  := $(wildcard src/*.h)
CXXFLAGS := -std=c++17 -Wall -Wextra -O2

ifeq ($(OS),Windows_NT)
    CXX    := g++
    TARGET := autonav.exe
    RUN    := $(TARGET)
    LIBS   := -lraylib -lopengl32 -lgdi32 -lwinmm
    CLEAN  := -del /Q $(TARGET) 2>NUL
else
    TARGET := autonav
    RUN    := ./$(TARGET)
    LIBS   := -lraylib -lGL -lm -lpthread -ldl -lrt -lX11
    CLEAN  := rm -f $(TARGET)
endif

all: $(TARGET)

$(TARGET): $(SRC) $(HDR)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(TARGET) $(LIBS)

run: $(TARGET)
	$(RUN)

clean:
	$(CLEAN)

.PHONY: all run clean
