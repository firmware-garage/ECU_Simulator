SRC := $(wildcard ../../lib/obdsim/src/*.cpp) test_main.cpp
CXXFLAGS := -std=c++17 -O1 -g -Wall -Wextra -Wno-missing-field-initializers -I../../lib/obdsim/src

obdsim_test: $(SRC) $(wildcard ../../lib/obdsim/src/*.h)
	$(CXX) $(CXXFLAGS) $(SRC) -o $@
	./obdsim_test

clean:
	rm -f obdsim_test
