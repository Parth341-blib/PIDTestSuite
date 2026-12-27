#pragma once
// Picture of the brain screen, plus a record of what is on it so that layout
// mistakes can be found without a person looking at every image.
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace preview {

// Pixels a program can draw on. The 32 pixel VEX status bar sits above these.
constexpr int WIDTH = 480, HEIGHT = 240;

struct Box {
    int x0, y0, x1, y1;  // inclusive
    bool contains(const Box& o) const { return o.x0 >= x0 && o.x1 <= x1 && o.y0 >= y0 && o.y1 <= y1; }
    int overlapX(const Box& o) const { return std::min(x1, o.x1) - std::max(x0, o.x0) + 1; }
    int overlapY(const Box& o) const { return std::min(y1, o.y1) - std::max(y0, o.y0) + 1; }
    bool touches(const Box& o) const { return overlapX(o) > 0 && overlapY(o) > 0; }
};

struct Text { Box box; std::string text; };

// If false, text is drawn without filling the area behind it. The layout has
// to look right both ways.
extern bool opaqueText;

const std::vector<Text>& visibleText();
const std::vector<std::string>& problems();  // problems on the current screen
std::string layoutKey();                      // same screen, different numbers -> same key
bool changedSince(uint64_t& marker);
void onErase(void (*callback)());             // called just before the screen is cleared
std::vector<uint8_t> png();
std::vector<uint8_t> rgba();                  // 4 bytes per pixel, for a web page canvas
bool savePng(const std::string& path);

}  // namespace preview
