#pragma once

#include <stdint.h>

// Single-stroke vector font on a 4 (width) x 6 (height) grid.
// Origin (0, 0) is bottom-left of each character; (4, 6) is top-right.
// Each point is packed into one byte: high nibble = x (0..4), low nibble = y (0..6).
// Special markers:
//   PEN_UP    (0xFE): lift pen before moving to the next point
//   END_GLYPH (0xFF): end of glyph strokes

namespace StrokeFont {

constexpr uint8_t PEN_UP    = 0xFE;
constexpr uint8_t END_GLYPH = 0xFF;

constexpr float GRID_W = 4.0f;
constexpr float GRID_H = 6.0f;
constexpr float CHAR_ADVANCE = 5.2f;  // Horizontal step per character (in grid units)
constexpr float LINE_ADVANCE = 8.5f;  // Vertical step per newline (in grid units)

constexpr uint8_t P(uint8_t x, uint8_t y) {
  return static_cast<uint8_t>((x << 4) | (y & 0x0F));
}

inline uint8_t pointX(uint8_t packed) { return packed >> 4; }
inline uint8_t pointY(uint8_t packed) { return packed & 0x0F; }

struct Glyph {
  char ch;
  const uint8_t* data;
};

// Uppercase A-Z
static const uint8_t G_A[] = { P(0,0), P(2,6), P(4,0), PEN_UP, P(1,2), P(3,2), END_GLYPH };
static const uint8_t G_B[] = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3),
                               PEN_UP, P(3,3), P(4,2), P(4,1), P(3,0), P(0,0), END_GLYPH };
static const uint8_t G_C[] = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_D[] = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,1), P(3,0), P(0,0), END_GLYPH };
static const uint8_t G_E[] = { P(4,6), P(0,6), P(0,0), P(4,0), PEN_UP, P(0,3), P(3,3), END_GLYPH };
static const uint8_t G_F[] = { P(0,0), P(0,6), P(4,6), PEN_UP, P(0,3), P(3,3), END_GLYPH };
static const uint8_t G_G[] = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), P(4,3), P(2,3), END_GLYPH };
static const uint8_t G_H[] = { P(0,0), P(0,6), PEN_UP, P(4,6), P(4,0), PEN_UP, P(0,3), P(4,3), END_GLYPH };
static const uint8_t G_I[] = { P(1,6), P(3,6), PEN_UP, P(2,6), P(2,0), PEN_UP, P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_J[] = { P(1,6), P(4,6), PEN_UP, P(3,6), P(3,1), P(2,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_K[] = { P(0,0), P(0,6), PEN_UP, P(4,6), P(0,3), P(4,0), END_GLYPH };
static const uint8_t G_L[] = { P(0,6), P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_M[] = { P(0,0), P(0,6), P(2,3), P(4,6), P(4,0), END_GLYPH };
static const uint8_t G_N[] = { P(0,0), P(0,6), P(4,0), P(4,6), END_GLYPH };
static const uint8_t G_O[] = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0), END_GLYPH };
static const uint8_t G_P[] = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3), END_GLYPH };
static const uint8_t G_Q[] = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0),
                               PEN_UP, P(2,2), P(4,0), END_GLYPH };
static const uint8_t G_R[] = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3),
                               PEN_UP, P(2,3), P(4,0), END_GLYPH };
static const uint8_t G_S[] = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,4), P(1,3), P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_T[] = { P(0,6), P(4,6), PEN_UP, P(2,6), P(2,0), END_GLYPH };
static const uint8_t G_U[] = { P(0,6), P(0,1), P(1,0), P(3,0), P(4,1), P(4,6), END_GLYPH };
static const uint8_t G_V[] = { P(0,6), P(2,0), P(4,6), END_GLYPH };
static const uint8_t G_W[] = { P(0,6), P(1,0), P(2,3), P(3,0), P(4,6), END_GLYPH };
static const uint8_t G_X[] = { P(0,6), P(4,0), PEN_UP, P(4,6), P(0,0), END_GLYPH };
static const uint8_t G_Y[] = { P(0,6), P(2,3), P(4,6), PEN_UP, P(2,3), P(2,0), END_GLYPH };
static const uint8_t G_Z[] = { P(0,6), P(4,6), P(0,0), P(4,0), END_GLYPH };

// Lowercase a-z (x-height = 4, ascenders = 6)
static const uint8_t G_a[] = { P(1,4), P(3,4), P(4,3), P(4,0), PEN_UP, P(4,2), P(1,2), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_b[] = { P(0,6), P(0,0), P(3,0), P(4,1), P(4,3), P(3,4), P(0,4), END_GLYPH };
static const uint8_t G_c[] = { P(4,3), P(3,4), P(1,4), P(0,3), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_d[] = { P(4,6), P(4,0), P(1,0), P(0,1), P(0,3), P(1,4), P(4,4), END_GLYPH };
static const uint8_t G_e[] = { P(0,2), P(4,2), P(4,3), P(3,4), P(1,4), P(0,3), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_f[] = { P(4,5), P(3,6), P(2,6), P(1,5), P(1,0), PEN_UP, P(0,4), P(3,4), END_GLYPH };
static const uint8_t G_g[] = { P(4,4), P(1,4), P(0,3), P(1,2), P(4,2), PEN_UP, P(4,4), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_h[] = { P(0,6), P(0,0), PEN_UP, P(0,3), P(1,4), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_i[] = { P(2,4), P(2,0), PEN_UP, P(2,6), P(2,5), END_GLYPH };
static const uint8_t G_j[] = { P(3,4), P(3,1), P(2,0), P(1,0), P(0,1), PEN_UP, P(3,6), P(3,5), END_GLYPH };
static const uint8_t G_k[] = { P(0,6), P(0,0), PEN_UP, P(4,4), P(0,2), P(4,0), END_GLYPH };
static const uint8_t G_l[] = { P(1,6), P(2,6), P(2,1), P(3,0), END_GLYPH };
static const uint8_t G_m[] = { P(0,4), P(0,0), PEN_UP, P(0,3), P(1,4), P(2,3), P(2,0), PEN_UP, P(2,3), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_n[] = { P(0,4), P(0,0), PEN_UP, P(0,3), P(1,4), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_o[] = { P(1,4), P(3,4), P(4,3), P(4,1), P(3,0), P(1,0), P(0,1), P(0,3), P(1,4), END_GLYPH };
static const uint8_t G_p[] = { P(0,0), P(0,5), P(3,5), P(4,4), P(4,3), P(3,2), P(0,2), END_GLYPH };
static const uint8_t G_q[] = { P(4,0), P(4,5), P(1,5), P(0,4), P(0,3), P(1,2), P(4,2), END_GLYPH };
static const uint8_t G_r[] = { P(1,4), P(1,0), PEN_UP, P(1,3), P(2,4), P(4,4), END_GLYPH };
static const uint8_t G_s[] = { P(4,3), P(3,4), P(1,4), P(0,3), P(1,2), P(3,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_t[] = { P(2,6), P(2,1), P(3,0), P(4,0), PEN_UP, P(1,4), P(4,4), END_GLYPH };
static const uint8_t G_u[] = { P(0,4), P(0,1), P(1,0), P(3,0), P(4,1), P(4,4), PEN_UP, P(4,1), P(4,0), END_GLYPH };
static const uint8_t G_v[] = { P(0,4), P(2,0), P(4,4), END_GLYPH };
static const uint8_t G_w[] = { P(0,4), P(1,0), P(2,2), P(3,0), P(4,4), END_GLYPH };
static const uint8_t G_x[] = { P(0,4), P(4,0), PEN_UP, P(4,4), P(0,0), END_GLYPH };
static const uint8_t G_y[] = { P(0,4), P(2,2), P(4,4), PEN_UP, P(2,2), P(1,0), P(0,0), END_GLYPH };
static const uint8_t G_z[] = { P(0,4), P(4,4), P(0,0), P(4,0), END_GLYPH };

// Digits 0-9
static const uint8_t G_0[] = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0),
                               PEN_UP, P(0,1), P(4,5), END_GLYPH };
static const uint8_t G_1[] = { P(1,5), P(2,6), P(2,0), PEN_UP, P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_2[] = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_3[] = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(3,3), P(2,3),
                               PEN_UP, P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_4[] = { P(3,0), P(3,6), P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_5[] = { P(4,6), P(0,6), P(0,3), P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_6[] = { P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), P(4,2), P(3,3), P(0,3), END_GLYPH };
static const uint8_t G_7[] = { P(0,6), P(4,6), P(1,0), END_GLYPH };
static const uint8_t G_8[] = { P(1,3), P(0,4), P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(3,3),
                               P(1,3), P(0,2), P(0,1), P(1,0), P(3,0), P(4,1), P(4,2), P(3,3), END_GLYPH };
static const uint8_t G_9[] = { P(4,3), P(1,3), P(0,4), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0), END_GLYPH };

// Punctuation & Symbols
static const uint8_t G_DOT[]   = { P(2,0), P(2,1), END_GLYPH };
static const uint8_t G_COMMA[] = { P(2,1), P(1,0), END_GLYPH };
static const uint8_t G_BANG[]  = { P(2,6), P(2,2), PEN_UP, P(2,1), P(2,0), END_GLYPH };
static const uint8_t G_QUEST[] = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(2,3), P(2,2), PEN_UP, P(2,1), P(2,0), END_GLYPH };
static const uint8_t G_DASH[]  = { P(1,3), P(3,3), END_GLYPH };
static const uint8_t G_PLUS[]  = { P(2,1), P(2,5), PEN_UP, P(0,3), P(4,3), END_GLYPH };
static const uint8_t G_COLON[] = { P(2,4), P(2,5), PEN_UP, P(2,1), P(2,2), END_GLYPH };
static const uint8_t G_SEMI[]  = { P(2,4), P(2,5), PEN_UP, P(2,1), P(1,0), END_GLYPH };
static const uint8_t G_SLASH[] = { P(0,0), P(4,6), END_GLYPH };
static const uint8_t G_LPAR[]  = { P(3,6), P(1,4), P(1,2), P(3,0), END_GLYPH };
static const uint8_t G_RPAR[]  = { P(1,6), P(3,4), P(3,2), P(1,0), END_GLYPH };
static const uint8_t G_LBRK[]  = { P(3,6), P(1,6), P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_RBRK[]  = { P(1,6), P(3,6), P(3,0), P(1,0), END_GLYPH };
static const uint8_t G_UNDER[] = { P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_EQ[]    = { P(0,4), P(4,4), PEN_UP, P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_APOS[]  = { P(2,6), P(2,4), END_GLYPH };
static const uint8_t G_QUOT[]  = { P(1,6), P(1,4), PEN_UP, P(3,6), P(3,4), END_GLYPH };
static const uint8_t G_STAR[]  = { P(2,1), P(2,5), PEN_UP, P(0,2), P(4,4), PEN_UP, P(0,4), P(4,2), END_GLYPH };
static const uint8_t G_LT[]    = { P(3,5), P(1,3), P(3,1), END_GLYPH };
static const uint8_t G_GT[]    = { P(1,5), P(3,3), P(1,1), END_GLYPH };
static const uint8_t G_HASH[]  = { P(1,6), P(1,0), PEN_UP, P(3,6), P(3,0), PEN_UP, P(0,4), P(4,4), PEN_UP, P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_PCT[]   = { P(0,0), P(4,6), PEN_UP, P(0,5), P(1,6), P(1,5), P(0,5), PEN_UP, P(3,1), P(4,1), P(4,0), P(3,0), P(3,1), END_GLYPH };
static const uint8_t G_AT[]    = { P(3,2), P(2,2), P(1,3), P(2,4), P(3,4), P(3,2), P(4,2), P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(4,0), END_GLYPH };
static const uint8_t G_AMP[]   = { P(4,0), P(0,4), P(0,5), P(1,6), P(2,6), P(3,5), P(0,2), P(0,1), P(1,0), P(2,0), P(4,2), END_GLYPH };

static const Glyph kGlyphs[] = {
  {'A', G_A}, {'B', G_B}, {'C', G_C}, {'D', G_D}, {'E', G_E}, {'F', G_F},
  {'G', G_G}, {'H', G_H}, {'I', G_I}, {'J', G_J}, {'K', G_K}, {'L', G_L},
  {'M', G_M}, {'N', G_N}, {'O', G_O}, {'P', G_P}, {'Q', G_Q}, {'R', G_R},
  {'S', G_S}, {'T', G_T}, {'U', G_U}, {'V', G_V}, {'W', G_W}, {'X', G_X},
  {'Y', G_Y}, {'Z', G_Z},
  {'a', G_a}, {'b', G_b}, {'c', G_c}, {'d', G_d}, {'e', G_e}, {'f', G_f},
  {'g', G_g}, {'h', G_h}, {'i', G_i}, {'j', G_j}, {'k', G_k}, {'l', G_l},
  {'m', G_m}, {'n', G_n}, {'o', G_o}, {'p', G_p}, {'q', G_q}, {'r', G_r},
  {'s', G_s}, {'t', G_t}, {'u', G_u}, {'v', G_v}, {'w', G_w}, {'x', G_x},
  {'y', G_y}, {'z', G_z},
  {'0', G_0}, {'1', G_1}, {'2', G_2}, {'3', G_3}, {'4', G_4},
  {'5', G_5}, {'6', G_6}, {'7', G_7}, {'8', G_8}, {'9', G_9},
  {'.', G_DOT},  {',', G_COMMA}, {'!', G_BANG},  {'?', G_QUEST},
  {'-', G_DASH}, {'+', G_PLUS},  {':', G_COLON}, {';', G_SEMI},
  {'/', G_SLASH},{'(', G_LPAR},  {')', G_RPAR},  {'[', G_LBRK},
  {']', G_RBRK}, {'_', G_UNDER}, {'=', G_EQ},    {'\'', G_APOS},
  {'"', G_QUOT}, {'*', G_STAR},  {'<', G_LT},    {'>', G_GT},
  {'#', G_HASH}, {'%', G_PCT},   {'@', G_AT},    {'&', G_AMP},
};

inline const uint8_t* lookup(char c) {
  for (const auto& g : kGlyphs) {
    if (g.ch == c) return g.data;
  }
  return nullptr;
}

}  // namespace StrokeFont
