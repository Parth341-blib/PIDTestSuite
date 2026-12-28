#include "main.h"
#include "screen.h"
#include "font.h"
#include <cstdarg>

namespace preview {

bool opaqueText = true;

namespace {
uint32_t pixels[WIDTH * HEIGHT];
uint32_t pen = 0xFFFFFF, eraser = 0x000000;
struct Fill { Box box; uint32_t color; };
std::vector<Text> texts;
std::vector<Fill> fills;      // colored areas, such as buttons
std::vector<Box> outlines;    // rectangles drawn as borders
std::vector<std::string> found;
uint64_t version = 0;
void (*eraseCallback)() = nullptr;

void put(int x, int y, uint32_t c) {
    if (x >= 0 && x < WIDTH && y >= 0 && y < HEIGHT) pixels[y * WIDTH + x] = c;
}
void fillPixels(const Box& b, uint32_t c) {
    for (int y = std::max(0, b.y0); y <= std::min(HEIGHT - 1, b.y1); y++)
        for (int x = std::max(0, b.x0); x <= std::min(WIDTH - 1, b.x1); x++) pixels[y * WIDTH + x] = c;
}
void report(const std::string& what) {
    if (std::find(found.begin(), found.end(), what) == found.end()) found.push_back(what);
}
std::string quoted(const std::string& s) { return "\"" + s + "\""; }
// Boxes include a little empty space around the letters, so ignore a tiny overlap.
bool collides(const Box& a, const Box& b) { return a.overlapX(b) > 1 && a.overlapY(b) > 1; }

void cover(const Box& b, const char* by) {
    for (size_t i = 0; i < texts.size();) {
        if (b.contains(texts[i].box)) { texts.erase(texts.begin() + i); continue; }
        if (collides(b, texts[i].box)) report("text " + quoted(texts[i].text) + " is cut off by " + by);
        i++;
    }
}
}  // namespace

const std::vector<Text>& visibleText() { return texts; }
const std::vector<std::string>& problems() { return found; }
void onErase(void (*callback)()) { eraseCallback = callback; }
bool changedSince(uint64_t& marker) {
    bool changed = marker != version;
    marker = version;
    return changed;
}

std::string layoutKey() {
    std::string key;
    for (const Text& t : texts) {
        key += std::to_string(t.box.x0) + "," + std::to_string(t.box.y0) + ":";
        for (char c : t.text) {
            if (c == '-' || c == '.' || c == ' ') continue;
            bool digit = c >= '0' && c <= '9';
            if (!digit || key.back() != '#') key += digit ? '#' : c;
        }
        key += "|";
    }
    if (!outlines.empty()) key += std::to_string(outlines.back().x0) + "," + std::to_string(outlines.back().y0);
    return key;
}

static void put32(std::vector<uint8_t>& v, uint32_t n) {
    for (int s = 24; s >= 0; s -= 8) v.push_back((n >> s) & 0xFF);
}
static void chunk(std::vector<uint8_t>& out, const char* type, const std::vector<uint8_t>& data) {
    static uint32_t table[256];
    if (!table[1])
        for (uint32_t n = 0; n < 256; n++) {
            uint32_t c = n;
            for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            table[n] = c;
        }
    put32(out, (uint32_t)data.size());
    size_t start = out.size();
    out.insert(out.end(), type, type + 4);
    out.insert(out.end(), data.begin(), data.end());
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = start; i < out.size(); i++) crc = table[(crc ^ out[i]) & 0xFF] ^ (crc >> 8);
    put32(out, crc ^ 0xFFFFFFFFu);
}

std::vector<uint8_t> rgba() {
    std::vector<uint8_t> out;
    out.reserve(WIDTH * HEIGHT * 4);
    for (uint32_t p : pixels)
        for (uint8_t v : {uint8_t(p >> 16), uint8_t(p >> 8), uint8_t(p), uint8_t(255)}) out.push_back(v);
    return out;
}

// PNG without compression, so the preview needs no image library.
std::vector<uint8_t> png() {
    std::vector<uint8_t> raw;
    for (int y = 0; y < HEIGHT; y++) {
        raw.push_back(0);
        for (int x = 0; x < WIDTH; x++)
            for (int s = 16; s >= 0; s -= 8) raw.push_back((pixels[y * WIDTH + x] >> s) & 0xFF);
    }
    std::vector<uint8_t> z = {0x78, 0x01};
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    for (size_t i = 0; i < raw.size(); i += 65535) {
        size_t n = std::min<size_t>(65535, raw.size() - i);
        z.push_back(i + n == raw.size());
        for (uint32_t v : {(uint32_t)n, (uint32_t)n >> 8, ~(uint32_t)n, ~(uint32_t)n >> 8}) z.push_back(v & 0xFF);
        z.insert(z.end(), raw.begin() + i, raw.begin() + i + n);
    }
    put32(z, (b << 16) | a);
    std::vector<uint8_t> out = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'}, head;
    put32(head, WIDTH);
    put32(head, HEIGHT);
    for (uint8_t v : {8, 2, 0, 0, 0}) head.push_back(v);
    chunk(out, "IHDR", head);
    chunk(out, "IDAT", z);
    chunk(out, "IEND", {});
    return out;
}

bool savePng(const std::string& path) {
    std::vector<uint8_t> data = png();
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    bool ok = fwrite(data.data(), 1, data.size(), f) == data.size();
    return fclose(f) == 0 && ok;
}

}  // namespace preview

using namespace preview;

namespace pros::screen {

void set_pen(uint32_t color) { pen = color; }
void set_eraser(uint32_t color) { eraser = color; }
uint32_t get_pen() { return pen; }
uint32_t get_eraser() { return eraser; }

void erase() {
    if (eraseCallback) eraseCallback();
    std::fill(pixels, pixels + WIDTH * HEIGHT, eraser);
    if (eraser != 0) report("screen cleared to a color other than black");
    texts.clear();
    fills.clear();
    outlines.clear();
    found.clear();
    version++;
}

void draw_line(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0), dy = -std::abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, err = dx + dy;
    while (true) {
        put(x0, y0, pen);
        if (x0 == x1 && y0 == y1) break;
        int e = 2 * err;
        if (e >= dy) { err += dy; x0 += sx; }
        if (e <= dx) { err += dx; y0 += sy; }
    }
    version++;
}

void draw_rect(int x0, int y0, int x1, int y1) {
    for (int x = x0; x <= x1; x++) { put(x, y0, pen); put(x, y1, pen); }
    for (int y = y0; y <= y1; y++) { put(x0, y, pen); put(x1, y, pen); }
    if (x0 < 0 || y0 < 0 || x1 >= WIDTH || y1 >= HEIGHT) report("a border runs off the screen");
    for (const Box& side : {Box{x0, y0, x1, y0}, Box{x0, y1, x1, y1}, Box{x0, y0, x0, y1}, Box{x1, y0, x1, y1}})
        for (const Text& t : texts)
            if (pen != 0 && t.box.touches(side)) report("a border is drawn across the text " + quoted(t.text));
    outlines.push_back({x0, y0, x1, y1});
    version++;
}

static void fillArea(const Box& b, uint32_t color) {
    fillPixels(b, color);
    cover(b, color == 0 ? "a cleared area" : "a colored area");
    for (size_t i = 0; i < fills.size();) {
        if (b.contains(fills[i].box)) fills.erase(fills.begin() + i);
        else i++;
    }
    for (size_t i = 0; i < outlines.size();) {
        if (b.contains(outlines[i])) outlines.erase(outlines.begin() + i);
        else i++;
    }
    if (color != 0) fills.push_back({b, color});
    if (b.x0 < 0 || b.y0 < 0 || b.x1 >= WIDTH || b.y1 >= HEIGHT) {
        if (color != 0) report("a colored area runs off the screen");
    }
    version++;
}
void fill_rect(int x0, int y0, int x1, int y1) { fillArea({x0, y0, x1, y1}, pen); }
void erase_rect(int x0, int y0, int x1, int y1) { fillArea({x0, y0, x1, y1}, eraser); }

void draw_circle(int cx, int cy, int r) {
    for (int i = 0; i < 720; i++)
        put(cx + (int)std::lround(r * std::cos(i * M_PI / 360)), cy + (int)std::lround(r * std::sin(i * M_PI / 360)), pen);
    version++;
}
void fill_circle(int cx, int cy, int r) {
    for (int y = -r; y <= r; y++)
        for (int x = -r; x <= r; x++)
            if (x * x + y * y <= r * r) put(cx + x, cy + y, pen);
    cover({cx - r, cy - r, cx + r, cy + r}, "a circle");
    version++;
}

void print(text_format_e_t size, int x, int y, const char* fmt, ...) {
    char buffer[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    // Anything outside ASCII may not exist in the brain's font: show one box each.
    std::string text;
    bool nonAscii = false;
    for (const char* p = buffer; *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c >= 32 && c < 127) text += (char)c;
        else if ((c & 0xC0) != 0x80) { text += '\x7F'; nonAscii = true; }
    }
    if (text.empty()) return;

    bool small = size == E_TEXT_SMALL, large = size == E_TEXT_LARGE || size == E_TEXT_LARGE_CENTER;
    int scale = large ? 2 : 1;
    int glyphW = small ? FONT_SMALL_W : FONT_MEDIUM_W, glyphH = small ? FONT_SMALL_H : FONT_MEDIUM_H;
    double advance = small ? 7.5 : 10.0 * scale;
    if (size == E_TEXT_MEDIUM_CENTER || size == E_TEXT_LARGE_CENTER) x -= (int)(text.size() * advance / 2);
    Box box = {x, y, x + (int)std::ceil(text.size() * advance) - 1, y + glyphH * scale - 1};

    if (text.size() > 40 && text.compare(text.size() - 2, 2, "..") == 0 && text.back() == '.' && text[text.size() - 3] != '.')
        report("text " + quoted(buffer) + " was too long and got shortened");
    if (nonAscii) report("text " + quoted(buffer) + " has characters the brain may not be able to show");
    size_t last = text.find_last_not_of(' ');
    size_t first = text.find_first_not_of(' ');
    if (last == std::string::npos) { first = 0; last = 0; }
    Box ink = {x + (int)(first * advance), y, x + (int)std::ceil((last + 1) * advance) - 1, box.y1};
    if (ink.x0 < 0 || ink.y0 < 0 || ink.x1 >= WIDTH || ink.y1 >= HEIGHT) report("text " + quoted(buffer) + " runs off the screen");
    if (opaqueText) {
        fillPixels(box, eraser);
        for (size_t i = 0; i < texts.size();) {
            if (box.contains(texts[i].box)) texts.erase(texts.begin() + i);
            else i++;
        }
    }
    for (const Text& t : texts)
        if (collides(ink, t.box)) report("text " + quoted(buffer) + " is on top of " + quoted(t.text));
    uint32_t behind = 0;
    for (const Fill& f : fills) {
        if (f.box.contains(ink)) behind = f.color;
        else if (collides(f.box, ink)) report("text " + quoted(buffer) + " crosses the edge of a button or bar");
    }
    if (opaqueText && behind != eraser) report("text " + quoted(buffer) + " has a black box behind it");
    for (const Box& o : outlines)
        if (o.touches(ink) && !o.contains(ink)) report("text " + quoted(buffer) + " crosses a border");

    for (size_t i = 0; i < text.size(); i++) {
        int gx = x + (int)std::lround(i * advance);
        if (text[i] == '\x7F') {
            for (int py = 3; py < glyphH - 3; py++)
                for (int px = 1; px < glyphW - 1; px++)
                    if (py == 3 || py == glyphH - 4 || px == 1 || px == glyphW - 2) put(gx + px, y + py, pen);
            continue;
        }
        const char* rows = (small ? FONT_SMALL : FONT_MEDIUM)[text[i] - 32];
        for (int py = 0; py < glyphH * scale; py++)
            for (int px = 0; px < glyphW * scale; px++) {
                char h = rows[(py / scale) * glyphW + px / scale];
                int alpha = h <= '9' ? h - '0' : h - 'A' + 10;
                int sx = gx + px, sy = y + py;
                if (!alpha || sx < 0 || sx >= WIDTH || sy < 0 || sy >= HEIGHT) continue;
                uint32_t under = pixels[sy * WIDTH + sx], mixed = 0;
                for (int s = 16; s >= 0; s -= 8)
                    mixed |= ((((pen >> s) & 0xFF) * alpha + ((under >> s) & 0xFF) * (15 - alpha)) / 15) << s;
                pixels[sy * WIDTH + sx] = mixed;
            }
    }
    texts.push_back({ink, std::string(buffer)});
    version++;
}

uint32_t copy_area(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint32_t* buf, int32_t stride) {
    if (x0 < 0 || y0 < 0 || x1 >= WIDTH || y1 >= HEIGHT) report("a picture runs off the screen");
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) put(x, y, buf[(y - y0) * stride + x - x0]);
    version++;
    return 1;
}

}  // namespace pros::screen

// brain_ui.h calls this after every text. The box is redrawn as a whole, the ink is only
// as wide as the letters.
void preview::textDrawn(int boxX, int boxY, int boxW, int boxH, int inkX, int inkW, uint32_t back, const char* raw) {
    std::string text(raw);
    for (size_t i = 0; (i = text.find('\x7F', i)) != std::string::npos;) text.replace(i, 1, "deg");
    for (unsigned char c : text)
        if (c >= 0x80) report("text " + quoted(text) + " has characters the font does not have");
    if (inkX < boxX || inkX + inkW > boxX + boxW) report("text " + quoted(text) + " is cut off");
    if (boxY + boxH > HEIGHT || boxX < 0 || boxY < 0 || boxX + boxW > WIDTH) report("text " + quoted(text) + " runs off the screen");
    Box box = {boxX, boxY, boxX + boxW - 1, boxY + boxH - 1};
    for (size_t i = 0; i < texts.size();) {
        if (box.contains(texts[i].box)) { texts.erase(texts.begin() + i); continue; }
        if (collides(box, texts[i].box)) report("text " + quoted(text) + " covers part of " + quoted(texts[i].text));
        i++;
    }
    uint32_t behind = 0;
    for (const Fill& f : fills) {
        if (f.box.contains(box)) behind = f.color;
        else if (collides(f.box, box)) report("text " + quoted(text) + " crosses the edge of a button or bar");
    }
    if (behind != back) report("text " + quoted(text) + " has a box of the wrong color behind it");
    // The ink box leaves out the empty strip above and below the letters
    if (!text.empty()) texts.push_back({{inkX, boxY + boxH / 7, inkX + std::max(1, inkW) - 1, boxY + boxH - boxH / 7}, text});
    version++;
}
