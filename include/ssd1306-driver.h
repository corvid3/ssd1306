#pragma once

#include <i2c_bus.h>
#include <limits.h>
#include <stdint.h>

#include "driver/i2c_types.h"

enum
{
  SSD1306_NUM_PAGES = 8,
  SSD1306_ROWS_PER_PAGE = 8,
  SSD1306_NUM_COLUMNS = 128,
  SSD1306_NUM_ROWS = SSD1306_NUM_PAGES * SSD1306_ROWS_PER_PAGE,
  SSD1306_DIRTYBUF_SIZE = SSD1306_NUM_PAGES * SSD1306_NUM_COLUMNS / UINT_WIDTH,
};

struct ssd1306_init
{
  i2c_master_bus_handle_t i2c_master;

  /* 7 bit address, ignoring r/w bit */
  uint8_t i2c_addr;
};

struct ssd1306
{
  i2c_master_dev_handle_t dev;
  uint8_t buf[SSD1306_NUM_PAGES * SSD1306_NUM_COLUMNS];
  unsigned dirtybuf[SSD1306_DIRTYBUF_SIZE];
};

struct ssd1306 ssd1306_init(struct ssd1306_init);

void
ssd1306_clear(struct ssd1306* restrict);
void
ssd1306_set_pixel(struct ssd1306* restrict, int x, int y, bool val);
void
ssd1306_draw(struct ssd1306* restrict,
             int w,
             int h,
             int x,
             int y,
             uint8_t const* restrict buf);
void
ssd1306_commit(struct ssd1306* restrict);
