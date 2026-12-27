CXX ?= g++
CXXFLAGS ?= -std=c++11 -Wall -Wextra -O2

all: jpeg-decoder

jpeg-decoder: jpeg-decoder.cpp bitmap-image.hpp
	$(CXX) $(CXXFLAGS) jpeg-decoder.cpp -o jpeg-decoder

clean:
	rm -f jpeg-decoder

.PHONY: all clean