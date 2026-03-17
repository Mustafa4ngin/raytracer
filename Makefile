CXX = g++
CXXFLAGS = -O3 -std=c++17 -Wall -Wextra

TARGET = raytracer
SRC = raytracer.cpp

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRC) stb_image_write.h
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRC)

clean:
	rm -f $(TARGET) output.png