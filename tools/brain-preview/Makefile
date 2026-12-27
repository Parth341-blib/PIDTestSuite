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

# One HTML file that runs anywhere, Windows included. Needs Emscripten to build
# it, but nothing to open it.
web: $(BUILD)/brain-preview.html

$(BUILD)/brain-preview.html: preview.cpp screen.cpp page.html $(HEADERS)
	mkdir -p $(BUILD)
	sed "s/'WEB_BUILD'/'yes'/" page.html > $(BUILD)/shell.html
	em++ -std=gnu++20 -O2 $(INCLUDES) preview.cpp screen.cpp -o $@ --shell-file $(BUILD)/shell.html \
		-sASYNCIFY -sASYNCIFY_STACK_SIZE=65536 -sSINGLE_FILE -sALLOW_MEMORY_GROWTH \
		-sENVIRONMENT=web -sMINIFY_HTML=0 -sEXPORTED_RUNTIME_METHODS=UTF8ToString

$(BUILD)/brain-preview: preview.cpp screen.cpp $(HEADERS)
	mkdir -p $(BUILD)
	$(CXX) -std=gnu++20 $(CXXFLAGS) $(INCLUDES) preview.cpp screen.cpp -o $@ -pthread

clean:
	rm -rf $(BUILD)

.PHONY: shots live web clean
