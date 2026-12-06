#pragma once

#include <cstdint>

// Returns a 12-byte bitmap (8 pixels wide x 12 rows tall, MSB left) for ASCII 0x20..0x7E.
const uint8_t* font8x12_glyph(char ch);
