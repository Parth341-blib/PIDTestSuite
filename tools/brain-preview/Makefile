# Builds with the C++ compiler already on a Mac or Linux computer. No VEX or PROS tools needed.
CXX ?= c++
CXXFLAGS ?= -O1 -Wall
BUILD = build
# "fake" comes first so its main.h replaces the robot's PROS headers.
INCLUDES = -Ifake -I. -I../../include
HEADERS = $(wildcard ../../include/pidtestsuite/*.h) $(wildcard *.h fake/*.h)

shots: $(BUILD)/brain-preview
	rm -rf $(BUILD)/shots
	$(BUILD)/brain-preview shots $(BUILD)/shots

live: $(BUILD)/brain-preview
	$(BUILD)/brain-preview live

$(BUILD)/brain-preview: preview.cpp screen.cpp $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) -std=gnu++20 $(CXXFLAGS) $(INCLUDES) preview.cpp screen.cpp -o $@ -pthread

clean:
	rm -rf $(BUILD)

.PHONY: shots live clean
