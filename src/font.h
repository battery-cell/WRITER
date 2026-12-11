#pragma once

#include <stddef.h>
#include <stdint.h>
#if defined(__AVR__)
#include <avr/pgmspace.h>
#define STROKEFONT_PROGMEM PROGMEM
#else
#define STROKEFONT_PROGMEM
#endif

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

inline uint8_t readGlyphByte(const uint8_t* glyph, int index) {
#if defined(__AVR__)
  return pgm_read_byte(glyph + index);
#else
  return glyph[index];
#endif
}

struct Glyph {
  char ch;
  const uint8_t* data;
};

// Uppercase A-Z
static const uint8_t G_A[] STROKEFONT_PROGMEM = { P(0,0), P(2,6), P(4,0), PEN_UP, P(1,2), P(3,2), END_GLYPH };
static const uint8_t G_B[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3),
                               PEN_UP, P(3,3), P(4,2), P(4,1), P(3,0), P(0,0), END_GLYPH };
static const uint8_t G_C[] STROKEFONT_PROGMEM = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_D[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,1), P(3,0), P(0,0), END_GLYPH };
static const uint8_t G_E[] STROKEFONT_PROGMEM = { P(4,6), P(0,6), P(0,0), P(4,0), PEN_UP, P(0,3), P(3,3), END_GLYPH };
static const uint8_t G_F[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(4,6), PEN_UP, P(0,3), P(3,3), END_GLYPH };
static const uint8_t G_G[] STROKEFONT_PROGMEM = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), P(4,3), P(2,3), END_GLYPH };
static const uint8_t G_H[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), PEN_UP, P(4,6), P(4,0), PEN_UP, P(0,3), P(4,3), END_GLYPH };
static const uint8_t G_I[] STROKEFONT_PROGMEM = { P(1,6), P(3,6), PEN_UP, P(2,6), P(2,0), PEN_UP, P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_J[] STROKEFONT_PROGMEM = { P(1,6), P(4,6), PEN_UP, P(3,6), P(3,1), P(2,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_K[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), PEN_UP, P(4,6), P(0,3), P(4,0), END_GLYPH };
static const uint8_t G_L[] STROKEFONT_PROGMEM = { P(0,6), P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_M[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(2,3), P(4,6), P(4,0), END_GLYPH };
static const uint8_t G_N[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(4,0), P(4,6), END_GLYPH };
static const uint8_t G_O[] STROKEFONT_PROGMEM = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0), END_GLYPH };
static const uint8_t G_P[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3), END_GLYPH };
static const uint8_t G_Q[] STROKEFONT_PROGMEM = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0),
                               PEN_UP, P(2,2), P(4,0), END_GLYPH };
static const uint8_t G_R[] STROKEFONT_PROGMEM = { P(0,0), P(0,6), P(3,6), P(4,5), P(4,4), P(3,3), P(0,3),
                               PEN_UP, P(2,3), P(4,0), END_GLYPH };
static const uint8_t G_S[] STROKEFONT_PROGMEM = { P(4,5), P(3,6), P(1,6), P(0,5), P(0,4), P(1,3), P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_T[] STROKEFONT_PROGMEM = { P(0,6), P(4,6), PEN_UP, P(2,6), P(2,0), END_GLYPH };
static const uint8_t G_U[] STROKEFONT_PROGMEM = { P(0,6), P(0,1), P(1,0), P(3,0), P(4,1), P(4,6), END_GLYPH };
static const uint8_t G_V[] STROKEFONT_PROGMEM = { P(0,6), P(2,0), P(4,6), END_GLYPH };
static const uint8_t G_W[] STROKEFONT_PROGMEM = { P(0,6), P(1,0), P(2,3), P(3,0), P(4,6), END_GLYPH };
static const uint8_t G_X[] STROKEFONT_PROGMEM = { P(0,6), P(4,0), PEN_UP, P(4,6), P(0,0), END_GLYPH };
static const uint8_t G_Y[] STROKEFONT_PROGMEM = { P(0,6), P(2,3), P(4,6), PEN_UP, P(2,3), P(2,0), END_GLYPH };
static const uint8_t G_Z[] STROKEFONT_PROGMEM = { P(0,6), P(4,6), P(0,0), P(4,0), END_GLYPH };

// Lowercase a-z (x-height = 4, ascenders = 6)
static const uint8_t G_a[] STROKEFONT_PROGMEM = { P(1,4), P(3,4), P(4,3), P(4,0), PEN_UP, P(4,2), P(1,2), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_b[] STROKEFONT_PROGMEM = { P(0,6), P(0,0), P(3,0), P(4,1), P(4,3), P(3,4), P(0,4), END_GLYPH };
static const uint8_t G_c[] STROKEFONT_PROGMEM = { P(4,3), P(3,4), P(1,4), P(0,3), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_d[] STROKEFONT_PROGMEM = { P(4,6), P(4,0), P(1,0), P(0,1), P(0,3), P(1,4), P(4,4), END_GLYPH };
static const uint8_t G_e[] STROKEFONT_PROGMEM = { P(0,2), P(4,2), P(4,3), P(3,4), P(1,4), P(0,3), P(0,1), P(1,0), P(3,0), P(4,1), END_GLYPH };
static const uint8_t G_f[] STROKEFONT_PROGMEM = { P(4,5), P(3,6), P(2,6), P(1,5), P(1,0), PEN_UP, P(0,4), P(3,4), END_GLYPH };
static const uint8_t G_g[] STROKEFONT_PROGMEM = { P(4,4), P(1,4), P(0,3), P(1,2), P(4,2), PEN_UP, P(4,4), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_h[] STROKEFONT_PROGMEM = { P(0,6), P(0,0), PEN_UP, P(0,3), P(1,4), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_i[] STROKEFONT_PROGMEM = { P(2,4), P(2,0), PEN_UP, P(2,6), P(2,5), END_GLYPH };
static const uint8_t G_j[] STROKEFONT_PROGMEM = { P(3,4), P(3,1), P(2,0), P(1,0), P(0,1), PEN_UP, P(3,6), P(3,5), END_GLYPH };
static const uint8_t G_k[] STROKEFONT_PROGMEM = { P(0,6), P(0,0), PEN_UP, P(4,4), P(0,2), P(4,0), END_GLYPH };
static const uint8_t G_l[] STROKEFONT_PROGMEM = { P(1,6), P(2,6), P(2,1), P(3,0), END_GLYPH };
static const uint8_t G_m[] STROKEFONT_PROGMEM = { P(0,4), P(0,0), PEN_UP, P(0,3), P(1,4), P(2,3), P(2,0), PEN_UP, P(2,3), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_n[] STROKEFONT_PROGMEM = { P(0,4), P(0,0), PEN_UP, P(0,3), P(1,4), P(3,4), P(4,3), P(4,0), END_GLYPH };
static const uint8_t G_o[] STROKEFONT_PROGMEM = { P(1,4), P(3,4), P(4,3), P(4,1), P(3,0), P(1,0), P(0,1), P(0,3), P(1,4), END_GLYPH };
static const uint8_t G_p[] STROKEFONT_PROGMEM = { P(0,0), P(0,5), P(3,5), P(4,4), P(4,3), P(3,2), P(0,2), END_GLYPH };
static const uint8_t G_q[] STROKEFONT_PROGMEM = { P(4,0), P(4,5), P(1,5), P(0,4), P(0,3), P(1,2), P(4,2), END_GLYPH };
static const uint8_t G_r[] STROKEFONT_PROGMEM = { P(1,4), P(1,0), PEN_UP, P(1,3), P(2,4), P(4,4), END_GLYPH };
static const uint8_t G_s[] STROKEFONT_PROGMEM = { P(4,3), P(3,4), P(1,4), P(0,3), P(1,2), P(3,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_t[] STROKEFONT_PROGMEM = { P(2,6), P(2,1), P(3,0), P(4,0), PEN_UP, P(1,4), P(4,4), END_GLYPH };
static const uint8_t G_u[] STROKEFONT_PROGMEM = { P(0,4), P(0,1), P(1,0), P(3,0), P(4,1), P(4,4), PEN_UP, P(4,1), P(4,0), END_GLYPH };
static const uint8_t G_v[] STROKEFONT_PROGMEM = { P(0,4), P(2,0), P(4,4), END_GLYPH };
static const uint8_t G_w[] STROKEFONT_PROGMEM = { P(0,4), P(1,0), P(2,2), P(3,0), P(4,4), END_GLYPH };
static const uint8_t G_x[] STROKEFONT_PROGMEM = { P(0,4), P(4,0), PEN_UP, P(4,4), P(0,0), END_GLYPH };
static const uint8_t G_y[] STROKEFONT_PROGMEM = { P(0,4), P(2,2), P(4,4), PEN_UP, P(2,2), P(1,0), P(0,0), END_GLYPH };
static const uint8_t G_z[] STROKEFONT_PROGMEM = { P(0,4), P(4,4), P(0,0), P(4,0), END_GLYPH };

// Digits 0-9
static const uint8_t G_0[] STROKEFONT_PROGMEM = { P(1,0), P(0,1), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0),
                               PEN_UP, P(0,1), P(4,5), END_GLYPH };
static const uint8_t G_1[] STROKEFONT_PROGMEM = { P(1,5), P(2,6), P(2,0), PEN_UP, P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_2[] STROKEFONT_PROGMEM = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_3[] STROKEFONT_PROGMEM = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(3,3), P(2,3),
                               PEN_UP, P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_4[] STROKEFONT_PROGMEM = { P(3,0), P(3,6), P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_5[] STROKEFONT_PROGMEM = { P(4,6), P(0,6), P(0,3), P(3,3), P(4,2), P(4,1), P(3,0), P(1,0), P(0,1), END_GLYPH };
static const uint8_t G_6[] STROKEFONT_PROGMEM = { P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(3,0), P(4,1), P(4,2), P(3,3), P(0,3), END_GLYPH };
static const uint8_t G_7[] STROKEFONT_PROGMEM = { P(0,6), P(4,6), P(1,0), END_GLYPH };
static const uint8_t G_8[] STROKEFONT_PROGMEM = { P(1,3), P(0,4), P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(3,3),
                               P(1,3), P(0,2), P(0,1), P(1,0), P(3,0), P(4,1), P(4,2), P(3,3), END_GLYPH };
static const uint8_t G_9[] STROKEFONT_PROGMEM = { P(4,3), P(1,3), P(0,4), P(0,5), P(1,6), P(3,6), P(4,5), P(4,1), P(3,0), P(1,0), END_GLYPH };

// Punctuation & Symbols
static const uint8_t G_DOT[]   STROKEFONT_PROGMEM = { P(2,0), P(2,1), END_GLYPH };
static const uint8_t G_COMMA[] STROKEFONT_PROGMEM = { P(2,1), P(1,0), END_GLYPH };
static const uint8_t G_BANG[]  STROKEFONT_PROGMEM = { P(2,6), P(2,2), PEN_UP, P(2,1), P(2,0), END_GLYPH };
static const uint8_t G_QUEST[] STROKEFONT_PROGMEM = { P(0,5), P(1,6), P(3,6), P(4,5), P(4,4), P(2,3), P(2,2), PEN_UP, P(2,1), P(2,0), END_GLYPH };
static const uint8_t G_DASH[]  STROKEFONT_PROGMEM = { P(1,3), P(3,3), END_GLYPH };
static const uint8_t G_PLUS[]  STROKEFONT_PROGMEM = { P(2,1), P(2,5), PEN_UP, P(0,3), P(4,3), END_GLYPH };
static const uint8_t G_COLON[] STROKEFONT_PROGMEM = { P(2,4), P(2,5), PEN_UP, P(2,1), P(2,2), END_GLYPH };
static const uint8_t G_SEMI[]  STROKEFONT_PROGMEM = { P(2,4), P(2,5), PEN_UP, P(2,1), P(1,0), END_GLYPH };
static const uint8_t G_SLASH[] STROKEFONT_PROGMEM = { P(0,0), P(4,6), END_GLYPH };
static const uint8_t G_LPAR[]  STROKEFONT_PROGMEM = { P(3,6), P(1,4), P(1,2), P(3,0), END_GLYPH };
static const uint8_t G_RPAR[]  STROKEFONT_PROGMEM = { P(1,6), P(3,4), P(3,2), P(1,0), END_GLYPH };
static const uint8_t G_LBRK[]  STROKEFONT_PROGMEM = { P(3,6), P(1,6), P(1,0), P(3,0), END_GLYPH };
static const uint8_t G_RBRK[]  STROKEFONT_PROGMEM = { P(1,6), P(3,6), P(3,0), P(1,0), END_GLYPH };
static const uint8_t G_UNDER[] STROKEFONT_PROGMEM = { P(0,0), P(4,0), END_GLYPH };
static const uint8_t G_EQ[]    STROKEFONT_PROGMEM = { P(0,4), P(4,4), PEN_UP, P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_APOS[]  STROKEFONT_PROGMEM = { P(2,6), P(2,4), END_GLYPH };
static const uint8_t G_QUOT[]  STROKEFONT_PROGMEM = { P(1,6), P(1,4), PEN_UP, P(3,6), P(3,4), END_GLYPH };
static const uint8_t G_STAR[]  STROKEFONT_PROGMEM = { P(2,1), P(2,5), PEN_UP, P(0,2), P(4,4), PEN_UP, P(0,4), P(4,2), END_GLYPH };
static const uint8_t G_LT[]    STROKEFONT_PROGMEM = { P(3,5), P(1,3), P(3,1), END_GLYPH };
static const uint8_t G_GT[]    STROKEFONT_PROGMEM = { P(1,5), P(3,3), P(1,1), END_GLYPH };
static const uint8_t G_HASH[]  STROKEFONT_PROGMEM = { P(1,6), P(1,0), PEN_UP, P(3,6), P(3,0), PEN_UP, P(0,4), P(4,4), PEN_UP, P(0,2), P(4,2), END_GLYPH };
static const uint8_t G_PCT[]   STROKEFONT_PROGMEM = { P(0,0), P(4,6), PEN_UP, P(0,5), P(1,6), P(1,5), P(0,5), PEN_UP, P(3,1), P(4,1), P(4,0), P(3,0), P(3,1), END_GLYPH };
static const uint8_t G_AT[]    STROKEFONT_PROGMEM = { P(3,2), P(2,2), P(1,3), P(2,4), P(3,4), P(3,2), P(4,2), P(4,5), P(3,6), P(1,6), P(0,5), P(0,1), P(1,0), P(4,0), END_GLYPH };
static const uint8_t G_AMP[]   STROKEFONT_PROGMEM = { P(4,0), P(0,4), P(0,5), P(1,6), P(2,6), P(3,5), P(0,2), P(0,1), P(1,0), P(2,0), P(4,2), END_GLYPH };

static const Glyph kGlyphs[] STROKEFONT_PROGMEM = {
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
  constexpr size_t count = sizeof(kGlyphs) / sizeof(kGlyphs[0]);
  for (size_t i = 0; i < count; ++i) {
#if defined(__AVR__)
    if (static_cast<char>(pgm_read_byte(&kGlyphs[i].ch)) == c) {
      return reinterpret_cast<const uint8_t*>(pgm_read_ptr(&kGlyphs[i].data));
    }
#else
    if (kGlyphs[i].ch == c) return kGlyphs[i].data;
#endif
  }
  return nullptr;
}

}  // namespace StrokeFont
