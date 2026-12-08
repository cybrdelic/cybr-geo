CXX ?= g++
CXXFLAGS ?= -O3 -DNDEBUG -std=c++20 -pthread
EMBREE_LIBRARY ?= -lembree4
BUILD ?= .

.PHONY: build
build:
	mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -I. renderer_embree.cpp render_main.cpp $(EMBREE_LIBRARY) -o $(BUILD)/cybr_render_embree
