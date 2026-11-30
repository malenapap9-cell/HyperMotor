#include "hypermotor/diagrams.hpp"
#include "hypermotor/units.hpp"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include "stb_image_write.h"
#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace hypermotor {

namespace {

struct Color {
    uint8_t r = 0, g = 0, b = 0, a = 255;
};

constexpr Color rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
    return {r, g, b, a};
}

Color lerpColor(Color c0, Color c1, double t) {
    t = std::clamp(t, 0.0, 1.0);
    return {
        static_cast<uint8_t>(std::lround(c0.r + (c1.r - c0.r) * t)),
        static_cast<uint8_t>(std::lround(c0.g + (c1.g - c0.g) * t)),
        static_cast<uint8_t>(std::lround(c0.b + (c1.b - c0.b) * t)),
        static_cast<uint8_t>(std::lround(c0.a + (c1.a - c0.a) * t))
    };
}

Color sampleStops(const std::vector<Color>& stops, double t) {
    t = std::clamp(t, 0.0, 1.0);
    if (stops.empty()) return rgba(0, 0, 0);
    if (stops.size() == 1) return stops[0];
    double scaled = t * static_cast<double>(stops.size() - 1);
    size_t i0 = static_cast<size_t>(scaled);
    size_t i1 = std::min(i0 + 1, stops.size() - 1);
    return lerpColor(stops[i0], stops[i1], scaled - static_cast<double>(i0));
}

Color colormapInferno(double t) {
    static const std::vector<Color> stops = {
        rgba(10, 8, 28),
        rgba(66, 10, 104),
        rgba(147, 38, 103),
        rgba(221, 81, 58),
        rgba(252, 165, 10),
        rgba(252, 255, 164)
    };
    return sampleStops(stops, t);
}

Color colormapViridis(double t) {
    static const std::vector<Color> stops = {
        rgba(68, 1, 84),
        rgba(59, 82, 139),
        rgba(33, 145, 140),
        rgba(94, 201, 98),
        rgba(253, 231, 37)
    };
    return sampleStops(stops, t);
}

Color colormapTurbo(double t) {
    static const std::vector<Color> stops = {
        rgba(48, 18, 59),
        rgba(62, 109, 234),
        rgba(27, 208, 213),
        rgba(116, 254, 93),
        rgba(241, 202, 58),
        rgba(244, 101, 22),
        rgba(122, 4, 3)
    };
    return sampleStops(stops, t);
}

Color colormapMach(double mach, double maxMach) {
    // Subsonic (<1.0): deep blue -> cyan/emerald; Sonic (1.0): bright cyan-green; Supersonic: yellow->orange->red
    if (mach <= 1.0) {
        double u = std::clamp(mach, 0.0, 1.0);
        static const std::vector<Color> subStops = {
            rgba(18, 42, 118),
            rgba(28, 102, 205),
            rgba(32, 196, 185),
            rgba(88, 235, 130)
        };
        return sampleStops(subStops, u);
    }
    double denom = std::max(0.5, maxMach - 1.0);
    double u = std::clamp((mach - 1.0) / denom, 0.0, 1.0);
    static const std::vector<Color> supStops = {
        rgba(88, 235, 130),
        rgba(235, 228, 65),
        rgba(252, 132, 32),
        rgba(225, 36, 48),
        rgba(170, 22, 95)
    };
    return sampleStops(supStops, u);
}

// Compact 5x7 bitmap font for ASCII 32..126 (5 columns, 7 rows; bit 0 = top row, bit 6 = bottom row)
const uint8_t* getGlyph5x7(char ch) {
    static const uint8_t space[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
    struct Entry { char c; uint8_t col[5]; };
    static const Entry table[] = {
        {' ', {0x00,0x00,0x00,0x00,0x00}},
        {'!', {0x00,0x00,0x5F,0x00,0x00}},
        {'"', {0x00,0x07,0x00,0x07,0x00}},
        {'#', {0x14,0x7F,0x14,0x7F,0x14}},
        {'$', {0x24,0x2A,0x7F,0x2A,0x12}},
        {'%', {0x23,0x13,0x08,0x64,0x62}},
        {'&', {0x36,0x49,0x55,0x22,0x50}},
        {'\'',{0x00,0x05,0x03,0x00,0x00}},
        {'(', {0x00,0x1C,0x22,0x41,0x00}},
        {')', {0x00,0x41,0x22,0x1C,0x00}},
        {'*', {0x14,0x08,0x3E,0x08,0x14}},
        {'+', {0x08,0x08,0x3E,0x08,0x08}},
        {',', {0x00,0x50,0x30,0x00,0x00}},
        {'-', {0x08,0x08,0x08,0x08,0x08}},
        {'.', {0x00,0x60,0x60,0x00,0x00}},
        {'/', {0x20,0x10,0x08,0x04,0x02}},
        {'0', {0x3E,0x51,0x49,0x45,0x3E}},
        {'1', {0x00,0x42,0x7F,0x40,0x00}},
        {'2', {0x42,0x61,0x51,0x49,0x46}},
        {'3', {0x21,0x41,0x45,0x4B,0x31}},
        {'4', {0x18,0x14,0x12,0x7F,0x10}},
        {'5', {0x27,0x45,0x45,0x45,0x39}},
        {'6', {0x3C,0x4A,0x49,0x49,0x30}},
        {'7', {0x01,0x71,0x09,0x05,0x03}},
        {'8', {0x36,0x49,0x49,0x49,0x36}},
        {'9', {0x06,0x49,0x49,0x29,0x1E}},
        {':', {0x00,0x36,0x36,0x00,0x00}},
        {';', {0x00,0x56,0x36,0x00,0x00}},
        {'<', {0x08,0x14,0x22,0x41,0x00}},
        {'=', {0x14,0x14,0x14,0x14,0x14}},
        {'>', {0x00,0x41,0x22,0x14,0x08}},
        {'?', {0x02,0x01,0x51,0x09,0x06}},
        {'@', {0x32,0x49,0x79,0x41,0x3E}},
        {'A', {0x7E,0x11,0x11,0x11,0x7E}},
        {'B', {0x7F,0x49,0x49,0x49,0x36}},
        {'C', {0x3E,0x41,0x41,0x41,0x22}},
        {'D', {0x7F,0x41,0x41,0x22,0x1C}},
        {'E', {0x7F,0x49,0x49,0x49,0x41}},
        {'F', {0x7F,0x09,0x09,0x09,0x01}},
        {'G', {0x3E,0x41,0x49,0x49,0x7A}},
        {'H', {0x7F,0x08,0x08,0x08,0x7F}},
        {'I', {0x00,0x41,0x7F,0x41,0x00}},
        {'J', {0x20,0x40,0x41,0x3F,0x01}},
        {'K', {0x7F,0x08,0x14,0x22,0x41}},
        {'L', {0x7F,0x40,0x40,0x40,0x40}},
        {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
        {'N', {0x7F,0x04,0x08,0x10,0x7F}},
        {'O', {0x3E,0x41,0x41,0x41,0x3E}},
        {'P', {0x7F,0x09,0x09,0x09,0x06}},
        {'Q', {0x3E,0x41,0x51,0x21,0x5E}},
        {'R', {0x7F,0x09,0x19,0x29,0x46}},
        {'S', {0x46,0x49,0x49,0x49,0x31}},
        {'T', {0x01,0x01,0x7F,0x01,0x01}},
        {'U', {0x3F,0x40,0x40,0x40,0x3F}},
        {'V', {0x1F,0x20,0x40,0x20,0x1F}},
        {'W', {0x3F,0x40,0x38,0x40,0x3F}},
        {'X', {0x63,0x14,0x08,0x14,0x63}},
        {'Y', {0x07,0x08,0x70,0x08,0x07}},
        {'Z', {0x61,0x51,0x49,0x45,0x43}},
        {'[', {0x00,0x7F,0x41,0x41,0x00}},
        {'\\',{0x02,0x04,0x08,0x10,0x20}},
        {']', {0x00,0x41,0x41,0x7F,0x00}},
        {'^', {0x04,0x02,0x01,0x02,0x04}},
        {'_', {0x40,0x40,0x40,0x40,0x40}},
        {'`', {0x00,0x01,0x02,0x04,0x00}},
        {'a', {0x20,0x54,0x54,0x54,0x78}},
        {'b', {0x7F,0x48,0x44,0x44,0x38}},
        {'c', {0x38,0x44,0x44,0x44,0x20}},
        {'d', {0x38,0x44,0x44,0x48,0x7F}},
        {'e', {0x38,0x54,0x54,0x54,0x18}},
        {'f', {0x08,0x7E,0x09,0x01,0x02}},
        {'g', {0x0C,0x52,0x52,0x52,0x3E}},
        {'h', {0x7F,0x08,0x04,0x04,0x78}},
        {'i', {0x00,0x44,0x7D,0x40,0x00}},
        {'j', {0x20,0x40,0x44,0x3D,0x00}},
        {'k', {0x7F,0x10,0x28,0x44,0x00}},
        {'l', {0x00,0x41,0x7F,0x40,0x00}},
        {'m', {0x7C,0x04,0x18,0x04,0x78}},
        {'n', {0x7C,0x08,0x04,0x04,0x78}},
        {'o', {0x38,0x44,0x44,0x44,0x38}},
        {'p', {0x7C,0x14,0x14,0x14,0x08}},
        {'q', {0x08,0x14,0x14,0x18,0x7C}},
        {'r', {0x7C,0x08,0x04,0x04,0x08}},
        {'s', {0x48,0x54,0x54,0x54,0x20}},
        {'t', {0x04,0x3F,0x44,0x40,0x20}},
        {'u', {0x3C,0x40,0x40,0x20,0x7C}},
        {'v', {0x1C,0x20,0x40,0x20,0x1C}},
        {'w', {0x3C,0x40,0x30,0x40,0x3C}},
        {'x', {0x44,0x28,0x10,0x28,0x44}},
        {'y', {0x0C,0x50,0x50,0x50,0x3C}},
        {'z', {0x44,0x64,0x54,0x4C,0x44}},
        {'{', {0x00,0x08,0x36,0x41,0x00}},
        {'|', {0x00,0x00,0x7F,0x00,0x00}},
        {'}', {0x00,0x41,0x36,0x08,0x00}},
        {'~', {0x08,0x04,0x08,0x10,0x08}}
    };
    for (const auto& e : table) {
        if (e.c == ch) return e.col;
    }
    return space;
}

class Canvas {
public:
    RgbaImage img;

    Canvas(int w, int h, Color bg = rgba(10, 16, 28)) {
        img.width = std::max(1, w);
        img.height = std::max(1, h);
        img.pixels.resize(static_cast<size_t>(img.width) * img.height * 4);
        clear(bg);
    }

    void clear(Color c) {
        for (int i = 0; i < img.width * img.height; ++i) {
            img.pixels[i * 4 + 0] = c.r;
            img.pixels[i * 4 + 1] = c.g;
            img.pixels[i * 4 + 2] = c.b;
            img.pixels[i * 4 + 3] = c.a;
        }
    }

    inline void blendPixel(int x, int y, Color src) {
        if (x < 0 || y < 0 || x >= img.width || y >= img.height || src.a == 0) return;
        size_t idx = (static_cast<size_t>(y) * img.width + x) * 4;
        if (src.a == 255) {
            img.pixels[idx + 0] = src.r;
            img.pixels[idx + 1] = src.g;
            img.pixels[idx + 2] = src.b;
            img.pixels[idx + 3] = 255;
            return;
        }
        double a = src.a / 255.0;
        double inv = 1.0 - a;
        img.pixels[idx + 0] = static_cast<uint8_t>(std::clamp(src.r * a + img.pixels[idx + 0] * inv, 0.0, 255.0));
        img.pixels[idx + 1] = static_cast<uint8_t>(std::clamp(src.g * a + img.pixels[idx + 1] * inv, 0.0, 255.0));
        img.pixels[idx + 2] = static_cast<uint8_t>(std::clamp(src.b * a + img.pixels[idx + 2] * inv, 0.0, 255.0));
        img.pixels[idx + 3] = 255;
    }

    inline void blendPixelAlpha(int x, int y, Color src, double cov) {
        if (cov <= 0.0) return;
        cov = std::clamp(cov, 0.0, 1.0);
        Color c = src;
        c.a = static_cast<uint8_t>(std::lround(src.a * cov));
        blendPixel(x, y, c);
    }

    void fillRect(int x, int y, int w, int h, Color c) {
        int x0 = std::max(0, x);
        int y0 = std::max(0, y);
        int x1 = std::min(img.width, x + w);
        int y1 = std::min(img.height, y + h);
        for (int py = y0; py < y1; ++py) {
            for (int px = x0; px < x1; ++px) {
                blendPixel(px, py, c);
            }
        }
    }

    void fillRectVGradient(int x, int y, int w, int h, Color top, Color bot) {
        int x0 = std::max(0, x);
        int y0 = std::max(0, y);
        int x1 = std::min(img.width, x + w);
        int y1 = std::min(img.height, y + h);
        for (int py = y0; py < y1; ++py) {
            double t = (h > 1) ? static_cast<double>(py - y) / (h - 1) : 0.0;
            Color c = lerpColor(top, bot, t);
            for (int px = x0; px < x1; ++px) {
                blendPixel(px, py, c);
            }
        }
    }

    void strokeRect(int x, int y, int w, int h, Color c, int thickness = 1) {
        fillRect(x, y, w, thickness, c);
        fillRect(x, y + h - thickness, w, thickness, c);
        fillRect(x, y, thickness, h, c);
        fillRect(x + w - thickness, y, thickness, h, c);
    }

    void fillRoundedRect(int x, int y, int w, int h, int radius, Color c) {
        int r = std::min({radius, w / 2, h / 2});
        if (r <= 0) {
            fillRect(x, y, w, h, c);
            return;
        }
        int x0 = std::max(0, x);
        int y0 = std::max(0, y);
        int x1 = std::min(img.width - 1, x + w - 1);
        int y1 = std::min(img.height - 1, y + h - 1);
        for (int py = y0; py <= y1; ++py) {
            for (int px = x0; px <= x1; ++px) {
                double dx = 0.0, dy = 0.0;
                if (px < x + r) dx = (x + r) - px;
                else if (px > x + w - 1 - r) dx = px - (x + w - 1 - r);
                if (py < y + r) dy = (y + r) - py;
                else if (py > y + h - 1 - r) dy = py - (y + h - 1 - r);
                if (dx > 0.0 && dy > 0.0) {
                    double d = std::hypot(dx, dy);
                    double cov = std::clamp(r + 0.5 - d, 0.0, 1.0);
                    blendPixelAlpha(px, py, c, cov);
                } else {
                    blendPixel(px, py, c);
                }
            }
        }
    }

    void strokeRoundedRect(int x, int y, int w, int h, int radius, Color c, double thickness = 1.2) {
        int r = std::min({radius, w / 2, h / 2});
        int x0 = std::max(0, x - 1);
        int y0 = std::max(0, y - 1);
        int x1 = std::min(img.width - 1, x + w);
        int y1 = std::min(img.height - 1, y + h);
        for (int py = y0; py <= y1; ++py) {
            for (int px = x0; px <= x1; ++px) {
                double cx = std::clamp<double>(px, x + r, x + w - 1 - r);
                double cy = std::clamp<double>(py, y + r, y + h - 1 - r);
                double d = std::hypot(px - cx, py - cy) - r;
                double cov = std::clamp(thickness * 0.5 + 0.5 - std::abs(d), 0.0, 1.0);
                if (cov > 0.0) blendPixelAlpha(px, py, c, cov);
            }
        }
    }

    void fillCircleAA(double cx, double cy, double r, Color c) {
        int x0 = std::max(0, static_cast<int>(std::floor(cx - r - 1)));
        int x1 = std::min(img.width - 1, static_cast<int>(std::ceil(cx + r + 1)));
        int y0 = std::max(0, static_cast<int>(std::floor(cy - r - 1)));
        int y1 = std::min(img.height - 1, static_cast<int>(std::ceil(cy + r + 1)));
        for (int py = y0; py <= y1; ++py) {
            for (int px = x0; px <= x1; ++px) {
                double d = std::hypot(px - cx, py - cy);
                double cov = std::clamp(r + 0.5 - d, 0.0, 1.0);
                if (cov > 0.0) blendPixelAlpha(px, py, c, cov);
            }
        }
    }

    void strokeCircleAA(double cx, double cy, double r, Color c, double thickness = 1.5) {
        double half = thickness * 0.5;
        int x0 = std::max(0, static_cast<int>(std::floor(cx - r - half - 2)));
        int x1 = std::min(img.width - 1, static_cast<int>(std::ceil(cx + r + half + 2)));
        int y0 = std::max(0, static_cast<int>(std::floor(cy - r - half - 2)));
        int y1 = std::min(img.height - 1, static_cast<int>(std::ceil(cy + r + half + 2)));
        for (int py = y0; py <= y1; ++py) {
            for (int px = x0; px <= x1; ++px) {
                double d = std::abs(std::hypot(px - cx, py - cy) - r);
                double cov = std::clamp(half + 0.5 - d, 0.0, 1.0);
                if (cov > 0.0) blendPixelAlpha(px, py, c, cov);
            }
        }
    }

    void drawLineAA(double x0, double y0, double x1, double y1, Color c, double thickness = 1.5) {
        double half = thickness * 0.5;
        int bx0 = std::max(0, static_cast<int>(std::floor(std::min(x0, x1) - half - 2)));
        int bx1 = std::min(img.width - 1, static_cast<int>(std::ceil(std::max(x0, x1) + half + 2)));
        int by0 = std::max(0, static_cast<int>(std::floor(std::min(y0, y1) - half - 2)));
        int by1 = std::min(img.height - 1, static_cast<int>(std::ceil(std::max(y0, y1) + half + 2)));
        double dx = x1 - x0;
        double dy = y1 - y0;
        double len2 = dx * dx + dy * dy;
        if (len2 < 1e-9) {
            fillCircleAA(x0, y0, half, c);
            return;
        }
        for (int py = by0; py <= by1; ++py) {
            for (int px = bx0; px <= bx1; ++px) {
                double t = std::clamp(((px - x0) * dx + (py - y0) * dy) / len2, 0.0, 1.0);
                double projX = x0 + t * dx;
                double projY = y0 + t * dy;
                double d = std::hypot(px - projX, py - projY);
                double cov = std::clamp(half + 0.5 - d, 0.0, 1.0);
                if (cov > 0.0) blendPixelAlpha(px, py, c, cov);
            }
        }
    }

    void drawDashedLine(double x0, double y0, double x1, double y1, Color c, double thickness = 1.2,
                        double dashLen = 8.0, double gapLen = 5.0) {
        double total = std::hypot(x1 - x0, y1 - y0);
        if (total < 1.0) return;
        double ux = (x1 - x0) / total;
        double uy = (y1 - y0) / total;
        double pos = 0.0;
        while (pos < total) {
            double endPos = std::min(total, pos + dashLen);
            drawLineAA(x0 + ux * pos, y0 + uy * pos, x0 + ux * endPos, y0 + uy * endPos, c, thickness);
            pos = endPos + gapLen;
        }
    }

    void fillPolygon(const std::vector<std::pair<double, double>>& pts, Color c) {
        if (pts.size() < 3) return;
        double minY = pts[0].second, maxY = pts[0].second;
        for (const auto& p : pts) {
            minY = std::min(minY, p.second);
            maxY = std::max(maxY, p.second);
        }
        int yStart = std::max(0, static_cast<int>(std::floor(minY)));
        int yEnd = std::min(img.height - 1, static_cast<int>(std::ceil(maxY)));
        std::vector<double> nodes;
        for (int py = yStart; py <= yEnd; ++py) {
            double y = py + 0.5;
            nodes.clear();
            size_t j = pts.size() - 1;
            for (size_t i = 0; i < pts.size(); ++i) {
                double yi = pts[i].second;
                double yj = pts[j].second;
                if ((yi < y && yj >= y) || (yj < y && yi >= y)) {
                    double x = pts[i].first + (y - yi) / (yj - yi) * (pts[j].first - pts[i].first);
                    nodes.push_back(x);
                }
                j = i;
            }
            std::sort(nodes.begin(), nodes.end());
            for (size_t k = 0; k + 1 < nodes.size(); k += 2) {
                int x0 = std::max(0, static_cast<int>(std::ceil(nodes[k] - 0.5)));
                int x1 = std::min(img.width - 1, static_cast<int>(std::floor(nodes[k + 1] - 0.5)));
                for (int px = x0; px <= x1; ++px) {
                    blendPixel(px, py, c);
                }
            }
        }
    }

    int textWidth(const std::string& s, int scale = 2) const {
        if (s.empty()) return 0;
        return static_cast<int>(s.size()) * (6 * scale) - scale;
    }

    void drawText(int x, int y, const std::string& s, Color c, int scale = 2) {
        int curX = x;
        for (char ch : s) {
            const uint8_t* g = getGlyph5x7(ch);
            for (int col = 0; col < 5; ++col) {
                uint8_t bits = g[col];
                for (int row = 0; row < 7; ++row) {
                    if (bits & (1u << row)) {
                        fillRect(curX + col * scale, y + row * scale, scale, scale, c);
                    }
                }
            }
            curX += 6 * scale;
        }
    }

    void drawTextCentered(int cx, int y, const std::string& s, Color c, int scale = 2) {
        drawText(cx - textWidth(s, scale) / 2, y, s, c, scale);
    }

    void drawTextRight(int rx, int y, const std::string& s, Color c, int scale = 2) {
        drawText(rx - textWidth(s, scale), y, s, c, scale);
    }

    void drawTextRotatedCCW(int x, int cy, const std::string& s, Color c, int scale = 2) {
        int totalH = textWidth(s, scale);
        int curY = cy + totalH / 2;
        for (char ch : s) {
            const uint8_t* g = getGlyph5x7(ch);
            for (int col = 0; col < 5; ++col) {
                uint8_t bits = g[col];
                for (int row = 0; row < 7; ++row) {
                    if (bits & (1u << row)) {
                        fillRect(x + row * scale, curY - col * scale - scale, scale, scale, c);
                    }
                }
            }
            curY -= 6 * scale;
        }
    }
};

std::string fmtD(double v, int prec = 2) {
    if (!std::isfinite(v)) return "0";
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

double inferChamberDiaLocal(const Motor& motor) {
    double maxD = 0.0;
    for (const auto& g : motor.grains) maxD = std::max(maxD, g.params.diameter);
    return (maxD > 0.0) ? maxD : std::max(0.05, motor.nozzle.throat * motor.nozzle.convEntranceRatio);
}

double inferGammaLocal(const Motor& motor, double pChamber) {
    return motor.propellant.tabs.empty() ? 1.22 : motor.propellant.getCombustionProperties(pChamber).k;
}

void drawColorbar(Canvas& cv, int x, int y, int w, int h,
                  const std::function<Color(double)>& cmap,
                  const std::string& title, double minVal, double maxVal,
                  const std::string& unitLabel, int prec = 2) {
    for (int py = 0; py < h; ++py) {
        double t = 1.0 - static_cast<double>(py) / std::max(1, h - 1);
        Color c = cmap(t);
        cv.fillRect(x, y + py, w, 1, c);
    }
    cv.strokeRect(x, y, w, h, rgba(160, 195, 230), 1);
    cv.drawText(x - 6, y - 22, title, rgba(220, 235, 250), 2);
    for (int k = 0; k <= 4; ++k) {
        double frac = k / 4.0;
        int ty = y + h - static_cast<int>(std::lround(frac * h));
        double val = minVal + frac * (maxVal - minVal);
        cv.fillRect(x + w, ty, 5, 1, rgba(180, 205, 230));
        std::string lbl = fmtD(val, prec) + (k == 4 && !unitLabel.empty() ? " " + unitLabel : "");
        cv.drawText(x + w + 8, ty - 6, lbl, rgba(210, 225, 240), 1 + (w >= 20 ? 1 : 0));
    }
}

} // namespace

RgbaImage renderGrainRegressionImage(const Grain& grain, int width, int height,
                                     double highlightRegM, int mapDim) {
    Canvas cv(width, height, rgba(10, 16, 28));

    // Subtle background border & header
    cv.fillRectVGradient(0, 0, width, 54, rgba(18, 34, 56), rgba(12, 22, 38));
    cv.fillRect(0, 54, width, 2, rgba(64, 165, 245));
    cv.drawText(20, 12, "GRAIN REGRESSION FIELD // " + grainTypeToString(grain.params.type), rgba(240, 248, 255), 2);
    cv.drawText(20, 34, grain.getDetailsString(UnitSystem::SI), rgba(145, 205, 250), 1);

    const auto cs = grain.generateCrossSectionData(mapDim, 14);
    const double webM = grain.getWebLeft(0.0);
    const double maxRegM = std::max(1e-5, cs.maxNormDist * grain.params.diameter);

    // Circle region
    int cbReserve = 125;
    int availW = std::max(120, width - cbReserve - 40);
    int availH = std::max(120, height - 115);
    double Rpx = 0.45 * std::min(availW, availH);
    double cx = 24.0 + availW * 0.5;
    double cy = 62.0 + availH * 0.5;

    // Casing outer ring
    cv.fillCircleAA(cx, cy, Rpx + 10.0, rgba(45, 62, 82));
    cv.strokeCircleAA(cx, cy, Rpx + 10.0, rgba(130, 195, 245), 2.0);
    cv.fillCircleAA(cx, cy, Rpx + 2.0, rgba(22, 28, 38));

    const int dim = cs.dim;
    const double pixelTolM = grain.params.diameter / std::max(32, dim) * 1.4;
    const bool hasHighlight = (highlightRegM >= 0.0);

    if (dim > 1 && cs.regressionMap.size() == static_cast<size_t>(dim * dim)) {
        int x0 = std::max(0, static_cast<int>(std::floor(cx - Rpx - 2)));
        int x1 = std::min(width - 1, static_cast<int>(std::ceil(cx + Rpx + 2)));
        int y0 = std::max(0, static_cast<int>(std::floor(cy - Rpx - 2)));
        int y1 = std::min(height - 1, static_cast<int>(std::ceil(cy + Rpx + 2)));

        for (int py = y0; py <= y1; ++py) {
            double ny = (py - cy) / Rpx;
            for (int px = x0; px <= x1; ++px) {
                double nx = (px - cx) / Rpx;
                double r2 = nx * nx + ny * ny;
                if (r2 > 1.0) continue;

                double gx = (nx + 1.0) * 0.5 * (dim - 1);
                double gy = (ny + 1.0) * 0.5 * (dim - 1);
                int ix = std::clamp(static_cast<int>(std::lround(gx)), 0, dim - 1);
                int iy = std::clamp(static_cast<int>(std::lround(gy)), 0, dim - 1);
                size_t idx = static_cast<size_t>(iy) * dim + ix;

                if (cs.mask[idx] != 0) continue;

                if (cs.coreMap[idx] == 0) {
                    // Initial core port
                    cv.blendPixel(px, py, rgba(8, 12, 20));
                    continue;
                }

                // Bilinear sample regressionMap
                int xA = std::clamp(static_cast<int>(std::floor(gx)), 0, dim - 1);
                int yA = std::clamp(static_cast<int>(std::floor(gy)), 0, dim - 1);
                int xB = std::min(dim - 1, xA + 1);
                int yB = std::min(dim - 1, yA + 1);
                double fx = gx - xA;
                double fy = gy - yA;
                double v00 = cs.regressionMap[static_cast<size_t>(yA) * dim + xA];
                double v10 = cs.regressionMap[static_cast<size_t>(yA) * dim + xB];
                double v01 = cs.regressionMap[static_cast<size_t>(yB) * dim + xA];
                double v11 = cs.regressionMap[static_cast<size_t>(yB) * dim + xB];
                double normVal = (v00 * (1 - fx) + v10 * fx) * (1 - fy) + (v01 * (1 - fx) + v11 * fx) * fy;
                double regM = normVal * grain.params.diameter;

                if (hasHighlight) {
                    double diff = regM - highlightRegM;
                    if (diff < -pixelTolM) {
                        // Already burned propellant cavity (dark with subtle ember glow near front)
                        double glow = std::exp(diff / std::max(1e-4, maxRegM * 0.08));
                        Color cavity = lerpColor(rgba(10, 14, 22), rgba(75, 22, 16), glow * 0.55);
                        cv.blendPixel(px, py, cavity);
                    } else if (std::abs(diff) <= pixelTolM) {
                        // Active glowing flame front
                        cv.blendPixel(px, py, rgba(255, 248, 185));
                    } else {
                        double t = std::clamp((regM - highlightRegM) / std::max(1e-5, maxRegM - highlightRegM), 0.0, 1.0);
                        cv.blendPixel(px, py, colormapInferno(0.15 + 0.85 * (1.0 - t)));
                    }
                } else {
                    double t = std::clamp(normVal / std::max(1e-6, cs.maxNormDist), 0.0, 1.0);
                    cv.blendPixel(px, py, colormapInferno(t));
                }
            }
        }
    }

    // Crisp isochrone contour lines
    for (size_t ci = 0; ci < cs.contours.size(); ++ci) {
        Color lineCol = (ci == 0) ? rgba(255, 235, 160, 230) : rgba(255, 255, 255, 70);
        double thick = (ci == 0) ? 1.8 : 0.9;
        for (const auto& poly : cs.contours[ci]) {
            for (size_t k = 1; k < poly.size(); ++k) {
                double px0 = cx + poly[k - 1].x * Rpx;
                double py0 = cy + poly[k - 1].y * Rpx;
                double px1 = cx + poly[k].x * Rpx;
                double py1 = cy + poly[k].y * Rpx;
                cv.drawLineAA(px0, py0, px1, py1, lineCol, thick);
            }
        }
    }

    // Colorbar on right
    int cbX = width - 108;
    int cbY = 95;
    int cbH = std::max(120, height - 180);
    drawColorbar(cv, cbX, cbY, 22, cbH,
                 [](double t) { return colormapInferno(t); },
                 "WEB (mm)", 0.0, maxRegM * 1000.0, "mm", 1);

    // Bottom info bar
    cv.fillRect(0, height - 46, width, 46, rgba(13, 22, 36));
    cv.fillRect(0, height - 46, width, 1, rgba(50, 90, 130));
    std::string bottomInfo = "OD: " + fmtD(grain.params.diameter * 1000.0, 1) + " mm   |   "
                           + "Length: " + fmtD(grain.params.length * 1000.0, 1) + " mm   |   "
                           + "Total Web: " + fmtD(webM * 1000.0, 2) + " mm";
    if (hasHighlight) {
        double remWeb = std::max(0.0, webM - highlightRegM);
        bottomInfo += "   |   Regressed: " + fmtD(highlightRegM * 1000.0, 2) + " mm (Rem: " + fmtD(remWeb * 1000.0, 2) + " mm)";
    }
    cv.drawText(20, height - 30, bottomInfo, rgba(220, 236, 250), 2);

    return cv.img;
}

RgbaImage renderNozzleMachFieldImage(const Motor& motor, const SimResult& sim,
                                     int width, int height) {
    Canvas cv(width, height, rgba(9, 14, 24));

    cv.fillRectVGradient(0, 0, width, 54, rgba(16, 30, 50), rgba(11, 20, 34));
    cv.fillRect(0, 54, width, 2, rgba(72, 180, 240));
    cv.drawText(20, 12, "NOZZLE INTERNAL MACH FIELD & SUPERSONIC EXHAUST PLUME", rgba(240, 248, 255), 2);

    const double chamberDia = inferChamberDiaLocal(motor);
    const double pChamber = (sim.maxPressure > 1e5) ? sim.maxPressure : 4.0e6;
    const double pAmb = (motor.config.ambPressure > 1e3) ? motor.config.ambPressure : P_ATM;
    const double gamma = inferGammaLocal(motor, pChamber);
    const auto stations = motor.nozzle.generateAxisymmetricProfile(180, chamberDia, gamma, pChamber);

    const double nozLen = stations.empty() ? std::max(0.05, motor.nozzle.getTotalLength(chamberDia)) : stations.back().x;
    const double plumeLen = nozLen * 0.95;
    const double totalX = nozLen + plumeLen;
    double maxR = std::max(chamberDia * 0.5, motor.nozzle.exit * 0.5) * 1.15;
    for (const auto& st : stations) maxR = std::max(maxR, st.radius * 1.15);

    const double exitMach = stations.empty() ? 2.5 : stations.back().mach;
    const double exitPres = stations.empty() ? pAmb : stations.back().pressureRatio * pChamber;
    const double peRatio = std::clamp(exitPres / std::max(1000.0, pAmb), 0.25, 3.0);
    const double maxDispMach = std::max(3.2, exitMach * 1.25);

    std::string subHdr = "Contour: " + std::string(motor.nozzle.contourType == NozzleContourType::BellRao ? "Rao Bell" : "Conical")
                       + "  |  Dt=" + fmtD(motor.nozzle.throat * 1000.0, 1) + "mm"
                       + "  De=" + fmtD(motor.nozzle.exit * 1000.0, 1) + "mm"
                       + "  eps=" + fmtD(motor.nozzle.expansionRatio(), 2)
                       + "  Me=" + fmtD(exitMach, 2)
                       + "  Pe/Pamb=" + fmtD(peRatio, 2);
    cv.drawText(20, 36, subHdr, rgba(155, 210, 245), 1);

    const int plotL = 32;
    const int plotR = width - 135;
    const int plotT = 74;
    const int plotB = height - 58;
    const double cy = 0.5 * (plotT + plotB);

    double scaleX = (plotR - plotL) / std::max(1e-4, totalX);
    double scaleY = (plotB - plotT) * 0.44 / std::max(1e-4, maxR);
    double scale = std::min(scaleX, scaleY);
    double x0 = plotL + 16.0;

    auto sampleStation = [&](double xm) -> NozzleStation {
        if (stations.empty()) return {};
        if (xm <= stations.front().x) return stations.front();
        if (xm >= stations.back().x) return stations.back();
        auto it = std::lower_bound(stations.begin(), stations.end(), xm,
                                   [](const NozzleStation& a, double v) { return a.x < v; });
        if (it == stations.begin()) return *it;
        const auto& b = *it;
        const auto& a = *(it - 1);
        double denom = std::max(1e-9, b.x - a.x);
        double t = std::clamp((xm - a.x) / denom, 0.0, 1.0);
        NozzleStation s;
        s.x = xm;
        s.radius = a.radius + (b.radius - a.radius) * t;
        s.areaRatio = a.areaRatio + (b.areaRatio - a.areaRatio) * t;
        s.mach = a.mach + (b.mach - a.mach) * t;
        s.pressureRatio = a.pressureRatio + (b.pressureRatio - a.pressureRatio) * t;
        s.tempRatio = a.tempRatio + (b.tempRatio - a.tempRatio) * t;
        return s;
    };

    const double exitR = stations.empty() ? motor.nozzle.exit * 0.5 : stations.back().radius;
    const double diamondWaveLen = std::max(0.015, 2.2 * exitR * std::sqrt(std::max(0.2, exitMach * exitMach - 1.0)));

    int pxStart = std::max(0, static_cast<int>(std::floor(x0)));
    int pxEnd = std::min(plotR, static_cast<int>(std::ceil(x0 + totalX * scale)));
    for (int px = pxStart; px <= pxEnd; ++px) {
        double xm = (px - x0) / scale;
        if (xm < 0.0) continue;

        if (xm <= nozLen) {
            NozzleStation st = sampleStation(xm);
            double wallR = st.radius;
            double outerR = std::max(wallR + 0.008, std::min(maxR, chamberDia * 0.5 + 0.006));
            int yTopWall = static_cast<int>(std::floor(cy - outerR * scale));
            int yBotWall = static_cast<int>(std::ceil(cy + outerR * scale));
            for (int py = std::max(plotT, yTopWall); py <= std::min(plotB, yBotWall); ++py) {
                double rm = std::abs(py - cy) / scale;
                if (rm <= wallR) {
                    double rFrac = rm / std::max(1e-6, wallR);
                    // Subtle radial core profile for boundary layer feel
                    double mLocal = st.mach * (1.0 - 0.07 * std::pow(rFrac, 4.0));
                    cv.blendPixel(px, py, colormapMach(mLocal, maxDispMach));
                } else if (rm <= outerR) {
                    // Metallic / graphite nozzle wall with subtle diagonal hatch
                    bool hatch = (((px + py) / 6) % 2 == 0);
                    double shade = 1.0 - 0.35 * ((rm - wallR) / std::max(1e-6, outerR - wallR));
                    Color wallC = hatch ? rgba(static_cast<uint8_t>(92 * shade), static_cast<uint8_t>(112 * shade), static_cast<uint8_t>(132 * shade))
                                        : rgba(static_cast<uint8_t>(68 * shade), static_cast<uint8_t>(84 * shade), static_cast<uint8_t>(100 * shade));
                    cv.blendPixel(px, py, wallC);
                }
            }
        } else {
            // Supersonic exhaust plume with standing Mach shock diamonds
            double dx = xm - nozLen;
            double decay = std::exp(-dx / std::max(0.02, plumeLen * 0.85));
            double expand = (peRatio > 1.0) ? (1.0 + 0.28 * (peRatio - 1.0) * std::sin(std::min(1.5, dx / diamondWaveLen * 2.0)))
                                            : (1.0 - 0.14 * (1.0 - peRatio) * std::sin(dx / diamondWaveLen * 2.0 * PI));
            double shearSpread = dx * 0.10;
            double plumeR = std::max(exitR * 0.4, exitR * expand + shearSpread);
            double wave = std::cos(PI * dx / diamondWaveLen);
            double shockFactor = wave * wave; // peaks at shock diamond nodes

            int yTop = std::max(plotT, static_cast<int>(std::floor(cy - plumeR * scale)));
            int yBot = std::min(plotB, static_cast<int>(std::ceil(cy + plumeR * scale)));
            for (int py = yTop; py <= yBot; ++py) {
                double rm = std::abs(py - cy) / scale;
                if (rm > plumeR) continue;
                double rFrac = rm / std::max(1e-6, plumeR);
                double radialEnvelope = std::pow(std::max(0.0, 1.0 - rFrac * rFrac), 0.7);
                double mPlume = exitMach * (0.72 + 0.38 * shockFactor * (1.0 - 0.5 * rFrac)) * (0.55 + 0.45 * decay) * (0.4 + 0.6 * radialEnvelope);
                Color pc = colormapMach(mPlume, maxDispMach);
                // Brighten shock diamond cores
                double diamondCore = shockFactor * std::exp(-rFrac * rFrac * 5.0) * decay;
                pc = lerpColor(pc, rgba(255, 250, 210), diamondCore * 0.65);
                pc.a = static_cast<uint8_t>(std::clamp(245.0 * radialEnvelope * (0.35 + 0.65 * decay), 0.0, 255.0));
                cv.blendPixel(px, py, pc);
            }
        }
    }

    // Crisp wall contour outline + throat / exit markers
    if (stations.size() > 1) {
        for (size_t i = 1; i < stations.size(); ++i) {
            double xA = x0 + stations[i - 1].x * scale;
            double xB = x0 + stations[i].x * scale;
            cv.drawLineAA(xA, cy - stations[i - 1].radius * scale, xB, cy - stations[i].radius * scale, rgba(210, 238, 255), 2.0);
            cv.drawLineAA(xA, cy + stations[i - 1].radius * scale, xB, cy + stations[i].radius * scale, rgba(210, 238, 255), 2.0);
        }
        // Centerline
        cv.drawDashedLine(x0 - 10, cy, x0 + totalX * scale, cy, rgba(160, 210, 255, 130), 1.0, 10.0, 6.0);
        // Exit plane line
        double xExitPx = x0 + nozLen * scale;
        cv.drawDashedLine(xExitPx, plotT + 8, xExitPx, plotB - 8, rgba(255, 215, 100, 180), 1.2, 6.0, 4.0);
        cv.drawTextCentered(static_cast<int>(xExitPx), plotT + 2, "EXIT PLANE", rgba(255, 220, 120), 1);
    }

    // Mach colorbar
    drawColorbar(cv, width - 105, 86, 22, height - 165,
                 [&](double t) { return colormapMach(t * maxDispMach, maxDispMach); },
                 "MACH", 0.0, maxDispMach, "", 2);

    // Bottom footer
    cv.fillRect(0, height - 42, width, 42, rgba(13, 22, 36));
    cv.fillRect(0, height - 42, width, 1, rgba(50, 90, 130));
    std::string foot = "Flow Separation Fraction: " + fmtD(sim.flowSeparationFraction * 100.0, 1) + "%   |   "
                     + "P_chamber: " + fmtD(pChamber / 1e6, 2) + " MPa   |   "
                     + "P_exit: " + fmtD(exitPres / 1000.0, 1) + " kPa   |   "
                     + "Avg Cf: " + fmtD(sim.avgCf, 3);
    cv.drawText(20, height - 27, foot, rgba(215, 230, 245), 2);

    return cv.img;
}

RgbaImage renderMotorCutawayImage(const Motor& motor, const SimResult& sim,
                                  int width, int height) {
    Canvas cv(width, height, rgba(10, 15, 25));

    // Title header
    cv.fillRectVGradient(0, 0, width, 56, rgba(18, 34, 56), rgba(11, 20, 34));
    cv.fillRect(0, 56, width, 2, rgba(75, 175, 250));
    cv.drawText(22, 12, "MOTOR ASSEMBLY CUTAWAY // " + motor.name, rgba(242, 248, 255), 2);
    cv.drawText(22, 36, "Propellant: " + motor.propellant.name + "   |   Class: "
                + (sim.impulseClass.empty() ? std::string("N/A") : sim.impulseClass), rgba(255, 208, 100), 1);

    const double chamberDia = inferChamberDiaLocal(motor);
    const double wallT = std::max(0.002, motor.config.casingWallThicknessM);
    const double casingOD = chamberDia + 2.0 * wallT;
    const double fwdLen = std::max(0.018, chamberDia * 0.22);
    const double gap = (motor.grains.size() > 1) ? 0.003 : 0.0;

    double propLen = 0.0;
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        propLen += std::max(0.005, motor.grains[i].params.length);
        if (i + 1 < motor.grains.size()) propLen += gap;
    }
    if (propLen <= 0.0) propLen = 0.15;

    const double pChamber = (sim.maxPressure > 1e5) ? sim.maxPressure : 4.0e6;
    const double gamma = inferGammaLocal(motor, pChamber);
    const auto stations = motor.nozzle.generateAxisymmetricProfile(80, chamberDia, gamma, pChamber);
    const double nozLen = stations.empty() ? motor.nozzle.getTotalLength(chamberDia) : stations.back().x;
    const double totalLen = fwdLen + propLen + nozLen;

    const int marginX = 60;
    const double cy = height * 0.48;
    const double maxR = std::max(casingOD * 0.5, motor.nozzle.exit * 0.5 + wallT);
    double scaleX = (width - 2.0 * marginX) / std::max(0.05, totalLen);
    double scaleY = (height * 0.52) * 0.5 / std::max(0.01, maxR);
    double scale = std::min(scaleX, scaleY);
    double x0 = 0.5 * (width - totalLen * scale);

    auto sx = [&](double xm) { return x0 + xm * scale; };
    auto sy = [&](double rm) { return cy - rm * scale; };

    double rCasOut = casingOD * 0.5;
    double rChamb = chamberDia * 0.5;
    double casEnd = fwdLen + propLen + std::min(nozLen * 0.55, nozLen) + 0.006;

    // Outer casing cylinder background shading (3D metallic look)
    int xC0 = static_cast<int>(std::lround(sx(0.0)));
    int xC1 = static_cast<int>(std::lround(sx(casEnd)));
    int yCasTop = static_cast<int>(std::lround(sy(rCasOut)));
    int yCasBot = static_cast<int>(std::lround(sy(-rCasOut)));
    int wallPx = std::max(3, static_cast<int>(std::lround(wallT * scale)));

    // Interior combustion cavity glow
    cv.fillRect(static_cast<int>(sx(fwdLen)), static_cast<int>(sy(rChamb)),
                static_cast<int>(sx(fwdLen + propLen + nozLen * 0.5) - sx(fwdLen)),
                static_cast<int>(2.0 * rChamb * scale), rgba(22, 16, 20));

    // Metallic casing walls (top & bottom)
    cv.fillRectVGradient(xC0, yCasTop, xC1 - xC0, wallPx, rgba(165, 185, 205), rgba(85, 102, 122));
    cv.fillRectVGradient(xC0, yCasBot - wallPx, xC1 - xC0, wallPx, rgba(85, 102, 122), rgba(165, 185, 205));
    cv.strokeRect(xC0, yCasTop, xC1 - xC0, wallPx, rgba(200, 222, 245), 1);
    cv.strokeRect(xC0, yCasBot - wallPx, xC1 - xC0, wallPx, rgba(200, 222, 245), 1);

    // Forward closure
    int xFwd1 = static_cast<int>(std::lround(sx(fwdLen)));
    cv.fillRectVGradient(xC0, yCasTop + wallPx, xFwd1 - xC0, (yCasBot - wallPx) - (yCasTop + wallPx),
                         rgba(90, 110, 132), rgba(52, 66, 82));
    cv.strokeRect(xC0, yCasTop + wallPx, xFwd1 - xC0, (yCasBot - wallPx) - (yCasTop + wallPx), rgba(150, 190, 225), 1);
    // O-rings
    int oX = (xC0 + xFwd1) / 2;
    cv.fillCircleAA(oX, yCasTop + wallPx + 2, 3.5, rgba(235, 70, 70));
    cv.fillCircleAA(oX, yCasBot - wallPx - 2, 3.5, rgba(235, 70, 70));

    // Grains
    double curX = fwdLen;
    for (size_t i = 0; i < motor.grains.size(); ++i) {
        const auto& gp = motor.grains[i].params;
        double gLen = std::max(0.005, gp.length);
        double gRad = std::max(0.005, gp.diameter * 0.5);
        double gx1 = sx(curX);
        double gx2 = sx(curX + gLen);

        double rFwdTop = 0.0, rAftTop = 0.0, rFwdBot = 0.0, rAftBot = 0.0;
        if (gp.type == GrainType::EndBurner) {
            rFwdTop = rAftTop = rFwdBot = rAftBot = 0.0;
        } else if (gp.type == GrainType::Conical) {
            rFwdTop = rFwdBot = std::min(gRad * 0.92, gp.forwardCoreDiameter * 0.5);
            rAftTop = rAftBot = std::min(gRad * 0.92, gp.aftCoreDiameter * 0.5);
        } else if (gp.type == GrainType::MoonBurner) {
            double rC = std::min(gRad * 0.85, gp.coreDiameter * 0.5);
            double off = std::clamp(gp.coreOffset, -gRad + rC, gRad - rC);
            rFwdTop = rAftTop = std::max(0.0, rC + off);
            rFwdBot = rAftBot = std::max(0.0, rC - off);
        } else {
            double rC = std::min(gRad * 0.92, gp.coreDiameter * 0.5);
            rFwdTop = rAftTop = rFwdBot = rAftBot = rC;
        }

        Color propTopC = rgba(218, 128, 48);
        Color propBotC = rgba(178, 92, 30);
        if (gp.type == GrainType::EndBurner) {
            cv.fillPolygon({{gx1, sy(gRad)}, {gx2, sy(gRad)}, {gx2, sy(-gRad)}, {gx1, sy(-gRad)}}, propTopC);
        } else {
            cv.fillPolygon({{gx1, sy(gRad)}, {gx2, sy(gRad)}, {gx2, sy(rAftTop)}, {gx1, sy(rFwdTop)}}, propTopC);
            cv.fillPolygon({{gx1, sy(-rFwdBot)}, {gx2, sy(-rAftBot)}, {gx2, sy(-gRad)}, {gx1, sy(-gRad)}}, propBotC);
            cv.drawLineAA(gx1, sy(rFwdTop), gx2, sy(rAftTop), rgba(255, 200, 120), 1.4);
            cv.drawLineAA(gx1, sy(-rFwdBot), gx2, sy(-rAftBot), rgba(255, 200, 120), 1.4);
        }

        if (gp.type == GrainType::RodTube && gp.rodDiameter > 0.0) {
            double rRod = std::min(rFwdTop * 0.85, gp.rodDiameter * 0.5);
            cv.fillPolygon({{gx1, sy(rRod)}, {gx2, sy(rRod)}, {gx2, sy(-rRod)}, {gx1, sy(-rRod)}}, rgba(232, 165, 58));
        }

        // End inhibition red bars
        if (gp.inhibitedEnds == InhibitedEnds::Top || gp.inhibitedEnds == InhibitedEnds::Both) {
            cv.drawLineAA(gx1, sy(gRad), gx1, sy(rFwdTop), rgba(245, 72, 72), 3.0);
            cv.drawLineAA(gx1, sy(-rFwdBot), gx1, sy(-gRad), rgba(245, 72, 72), 3.0);
        }
        if (gp.inhibitedEnds == InhibitedEnds::Bottom || gp.inhibitedEnds == InhibitedEnds::Both) {
            cv.drawLineAA(gx2, sy(gRad), gx2, sy(rAftTop), rgba(245, 72, 72), 3.0);
            cv.drawLineAA(gx2, sy(-rAftBot), gx2, sy(-gRad), rgba(245, 72, 72), 3.0);
        }

        curX += gLen + gap;
    }

    // Nozzle walls
    if (!stations.empty()) {
        double xNozBase = fwdLen + propLen;
        std::vector<std::pair<double, double>> topPoly, botPoly;
        for (const auto& st : stations) {
            topPoly.emplace_back(sx(xNozBase + st.x), sy(st.radius));
            botPoly.emplace_back(sx(xNozBase + st.x), sy(-st.radius));
        }
        double rOuterExit = std::min(rChamb, std::max(stations.back().radius + 0.005, motor.nozzle.throat * 0.5 + 0.010));
        topPoly.emplace_back(sx(xNozBase + stations.back().x), sy(rOuterExit));
        topPoly.emplace_back(sx(xNozBase + stations.front().x), sy(rChamb));
        botPoly.emplace_back(sx(xNozBase + stations.back().x), sy(-rOuterExit));
        botPoly.emplace_back(sx(xNozBase + stations.front().x), sy(-rChamb));

        cv.fillPolygon(topPoly, rgba(72, 94, 118));
        cv.fillPolygon(botPoly, rgba(60, 80, 102));
        for (size_t i = 1; i < stations.size(); ++i) {
            cv.drawLineAA(sx(xNozBase + stations[i - 1].x), sy(stations[i - 1].radius),
                          sx(xNozBase + stations[i].x), sy(stations[i].radius), rgba(145, 225, 220), 2.0);
            cv.drawLineAA(sx(xNozBase + stations[i - 1].x), sy(-stations[i - 1].radius),
                          sx(xNozBase + stations[i].x), sy(-stations[i].radius), rgba(145, 225, 220), 2.0);
        }
    }

    // Centerline
    cv.drawDashedLine(sx(0.0) - 18, cy, sx(totalLen) + 22, cy, rgba(100, 190, 250, 140), 1.0, 12.0, 5.0);

    // Callout Badges at bottom
    struct Badge { std::string label; std::string val; Color accent; };
    std::vector<Badge> badges = {
        {"TOTAL IMPULSE", fmtD(sim.totalImpulse, 0) + " N*s", rgba(79, 195, 247)},
        {"PEAK PRESSURE", fmtD(sim.maxPressure / 1e6, 2) + " MPa", rgba(255, 171, 64)},
        {"BURN TIME", fmtD(sim.burnTime, 2) + " s", rgba(129, 199, 132)},
        {"SPEC. IMPULSE", fmtD(sim.specificImpulse, 1) + " s", rgba(186, 104, 200)},
        {"CASING OD", fmtD(casingOD * 1000.0, 1) + " mm", rgba(144, 202, 249)},
        {"HOOP SF", sim.hoopSafetyFactor > 0 ? fmtD(sim.hoopSafetyFactor, 2) + "x" : "N/A",
         (sim.hoopSafetyFactor >= 1.5 || sim.hoopSafetyFactor <= 0.0) ? rgba(102, 187, 106) : rgba(239, 83, 80)}
    };
    int nb = static_cast<int>(badges.size());
    int bGap = 14;
    int bW = (width - 44 - (nb - 1) * bGap) / nb;
    int bY = height - 86;
    for (int i = 0; i < nb; ++i) {
        int bx = 22 + i * (bW + bGap);
        cv.fillRoundedRect(bx, bY, bW, 66, 8, rgba(17, 27, 43));
        cv.strokeRoundedRect(bx, bY, bW, 66, 8, badges[i].accent, 1.4);
        cv.drawText(bx + 12, bY + 12, badges[i].label, rgba(160, 185, 210), 1);
        cv.drawText(bx + 12, bY + 32, badges[i].val, rgba(242, 248, 255), 2);
    }

    return cv.img;
}

RgbaImage renderPerformanceDashboardImage(const Motor& motor, const SimResult& sim,
                                          int width, int height, UnitSystem units) {
    Canvas cv(width, height, rgba(10, 14, 24));

    // Top Header Banner
    cv.fillRectVGradient(0, 0, width, 64, rgba(18, 34, 58), rgba(11, 20, 34));
    cv.fillRect(0, 64, width, 2, rgba(72, 175, 245));
    cv.drawText(24, 14, "HYPERMOTOR ENGINEERING DASHBOARD // " + motor.name, rgba(245, 250, 255), 2);
    std::string sub = "Class: " + (sim.impulseClass.empty() ? std::string("N/A") : sim.impulseClass)
                    + "   |   Propellant: " + motor.propellant.name
                    + "   |   Grains: " + std::to_string(motor.grains.size()) + "x "
                    + (motor.grains.empty() ? std::string("None") : grainTypeToString(motor.grains[0].params.type))
                    + "   |   Units: " + (units == UnitSystem::SI ? "SI" : "Imperial");
    cv.drawText(24, 40, sub, rgba(155, 210, 250), 1);

    int pad = 20;
    int topY = 80;
    int panW = (width - 3 * pad) / 2;
    int panH = (height - topY - 2 * pad) / 2;

    auto drawChartPanel = [&](int px, int py, int pw, int ph,
                              const std::string& title,
                              const std::string& yLabel,
                              const std::vector<double>& xs,
                              const std::vector<std::vector<double>>& ysList,
                              const std::vector<Color>& colors,
                              const std::vector<std::string>& legNames,
                              double refLineY,
                              const std::string& refLabel) {
        cv.fillRoundedRect(px, py, pw, ph, 10, rgba(15, 23, 38));
        cv.strokeRoundedRect(px, py, pw, ph, 10, rgba(44, 78, 116), 1.4);
        cv.drawText(px + 16, py + 12, title, rgba(235, 245, 255), 2);

        int cl = px + 76;
        int cr = px + pw - 22;
        int ct = py + 44;
        int cb = py + ph - 44;
        cv.fillRect(cl, ct, cr - cl, cb - ct, rgba(10, 16, 28));
        cv.strokeRect(cl, ct, cr - cl, cb - ct, rgba(55, 85, 120), 1);

        double xMin = 0.0, xMax = 1.0;
        if (!xs.empty()) {
            xMin = xs.front();
            xMax = std::max(xs.back(), xMin + 1e-4);
        }

        double yMax = 1e-6;
        for (const auto& ys : ysList) {
            for (double v : ys) if (std::isfinite(v)) yMax = std::max(yMax, v);
        }
        if (refLineY > 0.0) yMax = std::max(yMax, refLineY * 1.08);
        yMax *= 1.12;
        double yMin = 0.0;

        // Gridlines & Y ticks
        for (int g = 0; g <= 4; ++g) {
            double frac = g / 4.0;
            int gy = cb - static_cast<int>(std::lround(frac * (cb - ct)));
            cv.drawDashedLine(cl, gy, cr, gy, rgba(35, 55, 82), 1.0, 4.0, 4.0);
            double val = yMin + frac * (yMax - yMin);
            int prec = (yMax >= 100.0) ? 0 : (yMax >= 10.0 ? 1 : 2);
            cv.drawTextRight(cl - 8, gy - 4, fmtD(val, prec), rgba(165, 190, 215), 1);
        }
        // X ticks
        for (int g = 0; g <= 5; ++g) {
            double frac = g / 5.0;
            int gx = cl + static_cast<int>(std::lround(frac * (cr - cl)));
            cv.drawDashedLine(gx, ct, gx, cb, rgba(35, 55, 82), 1.0, 4.0, 4.0);
            double tv = xMin + frac * (xMax - xMin);
            cv.drawTextCentered(gx, cb + 8, fmtD(tv, 2), rgba(165, 190, 215), 1);
        }
        cv.drawTextCentered((cl + cr) / 2, py + ph - 18, "Time (s)", rgba(175, 205, 235), 1);
        cv.drawTextRotatedCCW(px + 12, (ct + cb) / 2, yLabel, rgba(175, 205, 235), 1);

        // Curves
        for (size_t s = 0; s < ysList.size(); ++s) {
            const auto& ys = ysList[s];
            Color col = colors[s % colors.size()];
            size_t n = std::min(xs.size(), ys.size());
            if (n < 2) continue;

            // Translucent fill under first curve
            if (s == 0) {
                Color fillCol = col;
                fillCol.a = 38;
                std::vector<std::pair<double, double>> poly;
                poly.reserve(n + 2);
                poly.emplace_back(cl, cb);
                for (size_t i = 0; i < n; ++i) {
                    double pxV = cl + ((xs[i] - xMin) / (xMax - xMin)) * (cr - cl);
                    double pyV = cb - ((ys[i] - yMin) / (yMax - yMin)) * (cb - ct);
                    poly.emplace_back(pxV, std::clamp<double>(pyV, ct, cb));
                }
                poly.emplace_back(cr, cb);
                cv.fillPolygon(poly, fillCol);
            }

            for (size_t i = 1; i < n; ++i) {
                double xA = cl + ((xs[i - 1] - xMin) / (xMax - xMin)) * (cr - cl);
                double yA = cb - ((ys[i - 1] - yMin) / (yMax - yMin)) * (cb - ct);
                double xB = cl + ((xs[i] - xMin) / (xMax - xMin)) * (cr - cl);
                double yB = cb - ((ys[i] - yMin) / (yMax - yMin)) * (cb - ct);
                cv.drawLineAA(xA, std::clamp<double>(yA, ct, cb),
                              xB, std::clamp<double>(yB, ct, cb), col, 2.2);
            }
        }

        // Reference limit line
        if (refLineY > 0.0 && refLineY <= yMax) {
            double ry = cb - ((refLineY - yMin) / (yMax - yMin)) * (cb - ct);
            cv.drawDashedLine(cl, ry, cr, ry, rgba(244, 82, 82), 1.5, 7.0, 5.0);
            if (!refLabel.empty()) {
                cv.drawTextRight(cr - 6, static_cast<int>(ry) - 12, refLabel, rgba(255, 130, 130), 1);
            }
        }

        // Legend in top-right of plot
        int lx = cr - 10;
        for (size_t s = 0; s < legNames.size(); ++s) {
            if (legNames[s].empty()) continue;
            int wText = cv.textWidth(legNames[s], 1);
            lx -= wText + 22;
            cv.fillRect(lx, ct + 10, 12, 4, colors[s % colors.size()]);
            cv.drawText(lx + 16, ct + 8, legNames[s], rgba(220, 235, 250), 1);
        }
    };

    // Panel 1: Thrust vs Time
    std::vector<double> dispForce(sim.force.size());
    for (size_t i = 0; i < sim.force.size(); ++i) dispForce[i] = forceToDisplay(sim.force[i], units);
    drawChartPanel(pad, topY, panW, panH,
                   "1. THRUST CURVE",
                   "Thrust (" + forceUnitLabel(units) + ")",
                   sim.time, {dispForce}, {rgba(79, 195, 247)}, {"Thrust"},
                   forceToDisplay(sim.avgThrust, units),
                   "Avg: " + fmtD(forceToDisplay(sim.avgThrust, units), 1));

    // Panel 2: Chamber & Exit Pressure vs Time
    std::vector<double> dispP(sim.pressure.size()), dispPe(sim.exitPressure.size());
    for (size_t i = 0; i < sim.pressure.size(); ++i) dispP[i] = pressureToDisplay(sim.pressure[i], units);
    for (size_t i = 0; i < sim.exitPressure.size(); ++i) dispPe[i] = pressureToDisplay(sim.exitPressure[i], units);
    drawChartPanel(2 * pad + panW, topY, panW, panH,
                   "2. CHAMBER & EXIT PRESSURE",
                   "Pressure (" + pressureUnitLabel(units) + ")",
                   sim.time, {dispP, dispPe}, {rgba(255, 171, 64), rgba(128, 203, 196)}, {"P_chamber", "P_exit"},
                   pressureToDisplay(motor.config.maxPressure, units),
                   "Max Limit: " + fmtD(pressureToDisplay(motor.config.maxPressure, units), units == UnitSystem::SI ? 2 : 0));

    // Panel 3: Kn & Core Mach vs Time
    // Scale Mach by 100 or plot both normalized cleanly? Better: plot Kn and Mach*100? No, let's plot Kn directly and Mach*100 with clear label OR plot Kn and Mach scaled with dual note. Let's check typical values: Kn ~ 100..400, Mach ~ 0.1..0.7. Scaling Mach * 100 makes them visually comparable, or let's draw two separate curves with right-hand labels! Let's use `drawChartPanel` for Kn and overlay Mach on a right Y axis right on top of Panel 3!
    int p3x = pad;
    int p3y = topY + panH + pad;
    drawChartPanel(p3x, p3y, panW, panH,
                   "3. PORT KN & CORE MACH NUMBER",
                   "Kn (Ab / At)",
                   sim.time, {sim.kn}, {rgba(102, 187, 106)}, {"Kn"}, -1.0, "");
    // Overlay Core Mach on Panel 3 with right axis
    {
        int cl = p3x + 76, cr = p3x + panW - 22, ct = p3y + 44, cb = p3y + panH - 44;
        double xMin = sim.time.empty() ? 0.0 : sim.time.front();
        double xMax = sim.time.empty() ? 1.0 : std::max(sim.time.back(), xMin + 1e-4);
        double machMax = std::max(1.0, motor.config.maxMachNumber * 1.25);
        for (double m : sim.peakMach) if (std::isfinite(m)) machMax = std::max(machMax, m * 1.15);

        size_t n = std::min(sim.time.size(), sim.peakMach.size());
        for (size_t i = 1; i < n; ++i) {
            double xA = cl + ((sim.time[i - 1] - xMin) / (xMax - xMin)) * (cr - cl);
            double yA = cb - (sim.peakMach[i - 1] / machMax) * (cb - ct);
            double xB = cl + ((sim.time[i] - xMin) / (xMax - xMin)) * (cr - cl);
            double yB = cb - (sim.peakMach[i] / machMax) * (cb - ct);
            cv.drawLineAA(xA, std::clamp<double>(yA, ct, cb),
                          xB, std::clamp<double>(yB, ct, cb), rgba(255, 213, 79), 2.0);
        }
        double limitY = cb - (motor.config.maxMachNumber / machMax) * (cb - ct);
        cv.drawDashedLine(cl, limitY, cr, limitY, rgba(255, 120, 90), 1.3, 6.0, 4.0);
        cv.drawTextRight(cr - 6, static_cast<int>(limitY) - 12,
                         "Mach Limit (" + fmtD(motor.config.maxMachNumber, 2) + ")", rgba(255, 160, 120), 1);
        cv.fillRect(cl + 12, ct + 10, 12, 4, rgba(255, 213, 79));
        cv.drawText(cl + 28, ct + 8, "Peak Core Mach (max=" + fmtD(sim.peakMachOverall, 3) + ")", rgba(255, 228, 120), 1);
    }

    // Panel 4: Summary KPI Scorecard
    int p4x = 2 * pad + panW;
    int p4y = topY + panH + pad;
    cv.fillRoundedRect(p4x, p4y, panW, panH, 10, rgba(15, 23, 38));
    cv.strokeRoundedRect(p4x, p4y, panW, panH, 10, rgba(44, 78, 116), 1.4);
    cv.drawText(p4x + 16, p4y + 12, "4. PERFORMANCE & SAFETY SCORECARD", rgba(235, 245, 255), 2);

    struct KpiItem { std::string k; std::string v; Color c; };
    int errCnt = 0, warnCnt = 0;
    for (const auto& a : sim.alerts) {
        if (a.level == AlertLevel::Error) ++errCnt;
        else if (a.level == AlertLevel::Warning) ++warnCnt;
    }
    std::vector<KpiItem> kpis = {
        {"Total Impulse", fmtD(sim.totalImpulse, 1) + " N*s (" + sim.impulseClass + ")", rgba(79, 195, 247)},
        {"Burn Time", fmtD(sim.burnTime, 2) + " s", rgba(235, 245, 255)},
        {"Avg / Peak Thrust", fmtD(forceToDisplay(sim.avgThrust, units), 1) + " / " + fmtD(forceToDisplay(sim.maxThrust, units), 1) + " " + forceUnitLabel(units), rgba(79, 195, 247)},
        {"Peak Pressure", fmtD(pressureToDisplay(sim.maxPressure, units), units == UnitSystem::SI ? 2 : 0) + " " + pressureUnitLabel(units),
         sim.maxPressure <= motor.config.maxPressure ? rgba(129, 199, 132) : rgba(239, 83, 80)},
        {"Specific Impulse / c*", fmtD(sim.specificImpulse, 1) + " s  |  " + fmtD(sim.cStar, 0) + " m/s", rgba(235, 245, 255)},
        {"Initial / Peak Kn", fmtD(sim.initialKn, 1) + "  |  " + fmtD(sim.peakKn, 1), rgba(235, 245, 255)},
        {"Propellant Mass / Vol", fmtD(massToDisplay(sim.propellantMass, units), 3) + " " + massUnitLabel(units) + "  |  " + fmtD(sim.initialVolumeLoading, 1) + "%", rgba(235, 245, 255)},
        {"Port/Throat & Peak Mach", fmtD(sim.portToThroatRatio, 2) + "  |  M " + fmtD(sim.peakMachOverall, 3),
         (sim.portToThroatRatio >= motor.config.minPortThroat && sim.peakMachOverall <= motor.config.maxMachNumber) ? rgba(129, 199, 132) : rgba(255, 183, 77)},
        {"Hoop Safety Factor", sim.hoopSafetyFactor > 0 ? fmtD(sim.hoopSafetyFactor, 2) + "x" : "N/A",
         sim.hoopSafetyFactor >= 1.5 ? rgba(129, 199, 132) : rgba(239, 83, 80)},
        {"Neutrality / Flow Sep", fmtD(sim.thrustNeutralityScore, 3) + "  |  " + fmtD(sim.flowSeparationFraction * 100.0, 1) + "%", rgba(235, 245, 255)},
        {"1-DOF Flight Apogee", motor.config.enableFlightSim ? (fmtD(sim.apogeeAltitudeM, 0) + " m  (Max " + fmtD(sim.maxVelocityMS, 0) + " m/s)") : "Disabled", rgba(186, 104, 200)},
        {"Design Alerts", std::to_string(errCnt) + " Errors, " + std::to_string(warnCnt) + " Warnings",
         (errCnt > 0) ? rgba(239, 83, 80) : (warnCnt > 0 ? rgba(255, 183, 77) : rgba(129, 199, 132))}
    };

    int cols = 2;
    int cellW = (panW - 42) / cols;
    int cellH = (panH - 58) / 6;
    for (size_t i = 0; i < kpis.size(); ++i) {
        int r = static_cast<int>(i) / cols;
        int c = static_cast<int>(i) % cols;
        int bx = p4x + 16 + c * (cellW + 10);
        int by = p4y + 44 + r * cellH;
        cv.fillRoundedRect(bx, by, cellW, cellH - 6, 6, rgba(20, 32, 50));
        cv.fillRect(bx, by + 4, 4, cellH - 14, kpis[i].c);
        cv.drawText(bx + 12, by + 7, kpis[i].k, rgba(150, 180, 210), 1);
        cv.drawText(bx + 12, by + 24, kpis[i].v, rgba(242, 248, 255), 1 + (kpis[i].v.size() < 18 ? 1 : 0));
    }

    return cv.img;
}

RgbaImage renderSweepHeatmapImage(const SweepResult2D& sweep, int metricIndex,
                                    int width, int height) {
    Canvas cv(width, height, rgba(10, 14, 24));

    struct MetricMeta {
        std::string title;
        std::string unit;
        const std::vector<double>* data;
        double scale;
        int prec;
    };
    std::array<MetricMeta, 5> metrics = {{
        {"TOTAL IMPULSE", "N*s", &sweep.totalImpulse, 1.0, 0},
        {"PEAK PRESSURE", "MPa", &sweep.maxPressureMPa, 1.0, 2},
        {"BURN TIME", "s", &sweep.burnTime, 1.0, 2},
        {"SPECIFIC IMPULSE", "s", &sweep.specificImpulse, 1.0, 1},
        {"PORT / THROAT RATIO", "", &sweep.portToThroat, 1.0, 2}
    }};
    int mi = std::clamp(metricIndex, 0, 4);
    const auto& meta = metrics[mi];
    const auto& vals = *meta.data;

    cv.fillRectVGradient(0, 0, width, 54, rgba(18, 34, 56), rgba(11, 20, 34));
    cv.fillRect(0, 54, width, 2, rgba(72, 175, 245));
    cv.drawText(20, 14, "2D PARAMETRIC SWEEP // " + meta.title, rgba(242, 248, 255), 2);
    cv.drawText(20, 36, "X: " + sweepParameterName(sweep.axisX.param)
                + "   vs   Y: " + sweepParameterName(sweep.axisY.param)
                + "   (Hatched = Constraint Violation)", rgba(160, 205, 245), 1);

    int nx = static_cast<int>(sweep.xValues.size());
    int ny = static_cast<int>(sweep.yValues.size());
    if (nx <= 0 || ny <= 0 || vals.size() < static_cast<size_t>(nx * ny)) {
        cv.drawTextCentered(width / 2, height / 2, "NO SWEEP DATA AVAILABLE", rgba(255, 171, 64), 2);
        return cv.img;
    }

    double minV = 1e30, maxV = -1e30;
    for (int i = 0; i < nx * ny; ++i) {
        double v = vals[i] * meta.scale;
        if (std::isfinite(v)) {
            minV = std::min(minV, v);
            maxV = std::max(maxV, v);
        }
    }
    if (minV > maxV) { minV = 0.0; maxV = 1.0; }
    if (std::abs(maxV - minV) < 1e-9) maxV = minV + 1.0;

    int pl = 108, pr = width - 140, pt = 78, pb = height - 74;
    int pw = pr - pl, ph = pb - pt;
    double cw = static_cast<double>(pw) / nx;
    double ch = static_cast<double>(ph) / ny;

    for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
            size_t idx = static_cast<size_t>(iy) * nx + ix;
            double v = vals[idx] * meta.scale;
            double t = std::clamp((v - minV) / (maxV - minV), 0.0, 1.0);
            Color c = (mi == 1) ? colormapTurbo(t) : colormapViridis(t);

            int rx = pl + static_cast<int>(std::lround(ix * cw));
            int ry = pb - static_cast<int>(std::lround((iy + 1) * ch));
            int rw = std::max(1, static_cast<int>(std::lround((ix + 1) * cw)) - (rx - pl));
            int rh = std::max(1, pb - static_cast<int>(std::lround(iy * ch)) - ry);

            cv.fillRect(rx, ry, rw, rh, c);
            bool feasible = (idx < sweep.feasibleMask.size()) ? (sweep.feasibleMask[idx] != 0) : true;
            if (!feasible) {
                // Darken & draw diagonal hatch / X over infeasible cells
                cv.fillRect(rx, ry, rw, rh, rgba(10, 12, 18, 130));
                cv.drawLineAA(rx + 2, ry + 2, rx + rw - 2, ry + rh - 2, rgba(255, 95, 95, 200), 1.4);
                cv.drawLineAA(rx + rw - 2, ry + 2, rx + 2, ry + rh - 2, rgba(255, 95, 95, 200), 1.4);
            }
            cv.strokeRect(rx, ry, rw, rh, rgba(16, 22, 34, 150), 1);

            if (nx <= 10 && ny <= 10 && rw >= 44 && rh >= 24) {
                std::string cellTxt = fmtD(v, meta.prec);
                cv.drawTextCentered(rx + rw / 2, ry + rh / 2 - 4, cellTxt, rgba(255, 255, 255), 1);
            }
        }
    }
    cv.strokeRect(pl, pt, pw, ph, rgba(170, 205, 235), 1);

    // Axis ticks
    int xStep = std::max(1, nx / 8);
    for (int ix = 0; ix < nx; ix += xStep) {
        int tx = pl + static_cast<int>(std::lround((ix + 0.5) * cw));
        cv.fillRect(tx, pb, 1, 5, rgba(190, 215, 240));
        double xv = sweep.xValues[ix];
        int p = (std::abs(xv) < 1.0) ? 3 : 1;
        cv.drawTextCentered(tx, pb + 9, fmtD(xv, p), rgba(200, 220, 240), 1);
    }
    int yStep = std::max(1, ny / 8);
    for (int iy = 0; iy < ny; iy += yStep) {
        int ty = pb - static_cast<int>(std::lround((iy + 0.5) * ch));
        cv.fillRect(pl - 5, ty, 5, 1, rgba(190, 215, 240));
        double yv = sweep.yValues[iy];
        int p = (std::abs(yv) < 1.0) ? 3 : 1;
        cv.drawTextRight(pl - 9, ty - 4, fmtD(yv, p), rgba(200, 220, 240), 1);
    }

    cv.drawTextCentered((pl + pr) / 2, height - 30, sweepParameterName(sweep.axisX.param), rgba(220, 236, 250), 2);
    cv.drawTextRotatedCCW(18, (pt + pb) / 2, sweepParameterName(sweep.axisY.param), rgba(220, 236, 250), 2);

    drawColorbar(cv, width - 110, pt, 22, ph,
                 [&](double t) { return (mi == 1) ? colormapTurbo(t) : colormapViridis(t); },
                 meta.unit.empty() ? "VAL" : meta.unit, minV, maxV, "", meta.prec);

    return cv.img;
}

bool writePngRGBA(const std::string& path, const RgbaImage& img) {
    if (img.width <= 0 || img.height <= 0 ||
        img.pixels.size() < static_cast<size_t>(img.width) * img.height * 4) {
        return false;
    }
    int ok = stbi_write_png(path.c_str(), img.width, img.height, 4,
                            img.pixels.data(), img.width * 4);
    return ok != 0;
}

bool exportGrainRegressionPNG(const Grain& grain, const std::string& path, int size) {
    return writePngRGBA(path, renderGrainRegressionImage(grain, size, size, -1.0, 320));
}

bool exportNozzleMachFieldPNG(const Motor& motor, const SimResult& sim, const std::string& path) {
    return writePngRGBA(path, renderNozzleMachFieldImage(motor, sim, 1000, 520));
}

bool exportMotorCutawayPNG(const Motor& motor, const SimResult& sim, const std::string& path) {
    return writePngRGBA(path, renderMotorCutawayImage(motor, sim, 1400, 520));
}

bool exportPerformanceDashboardPNG(const Motor& motor, const SimResult& sim, const std::string& path,
                                   UnitSystem units) {
    return writePngRGBA(path, renderPerformanceDashboardImage(motor, sim, 1400, 960, units));
}

bool exportSweepHeatmapPNG(const SweepResult2D& sweep, const std::string& path, int metricIndex) {
    return writePngRGBA(path, renderSweepHeatmapImage(sweep, metricIndex, 960, 720));
}

} // namespace hypermotor
