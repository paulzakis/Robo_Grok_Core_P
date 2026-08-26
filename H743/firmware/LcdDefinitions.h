#pragma once

#define PORTRAIT          0
#define PORTRAIT_ROT180   1
#define LANDSCAPE         2
#define LANDSCAPE_ROT180  3

#define ST7789_LCD        2

#define LCD_LINESIZE      18
#define PADDING           1
#define LEFT_PADDING      5
#define RIGHT_PADDING     5
#define VALUE_POS         80
#define SSD_VALUE_COL     12
#define GUI_FONT_SIZE     16

#define MYLCD_CONTROLLER  ST7789_LCD
#define MYLCD_XOFFSET     0
#define MYLCD_YOFFSET     0
#define MYLCD_WIDTH       240
#define MYLCD_HEIGHT      320
#define MYLCD_ORIENTATION PORTRAIT_ROT180

#define MAX_LCD_SIZE      (MYLCD_WIDTH > MYLCD_HEIGHT ? MYLCD_WIDTH : MYLCD_HEIGHT)
#define LCD_WIDTH         MYLCD_WIDTH
#define LCD_HEIGHT        MYLCD_HEIGHT
#define LCD_LINE_MAX_NUMBER  20
#define LCD_LINE_TEXT_LEN    45
#define LCD_LINE_SEND_LINES_AT_ONE_TIME  4

typedef enum {
	COLOR_BLACK = 0,
	COLOR_WHITE = 1,
	COLOR_RED = 2,
	COLOR_LIME = 3,
	COLOR_BLUE = 4,
	COLOR_YELLOW = 5,
	COLOR_CYAN = 6,
	COLOR_MAGENTA = 7,
	COLOR_SILVER = 8,
	COLOR_GRAY = 9,
	COLOR_INDEX_SIZE = 32
} ColorIndex_t;

typedef enum {
	COLOR_MODE_NORMAL,
	COLOR_MODE_INVERT,
} color_mode_t;
