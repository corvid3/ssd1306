#include "driver/i2c_master.h"
#include "esp_err.h"
#include "ssd1306-driver.h"
#include <limits.h>
#include <stdint.h>

#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define CLAMP(a, min, max) MAX(MIN(a, max), min)

enum
{
  SSD1306_CO_BIT = 0b1000'0000,
  SSD1306_DC_BIT = 0b0100'0000,

  SSD1306_CMD_MARK = 0,
  SSD1306_DATA_MARK = 0b0100'0000,

  SSD1306_SETCOL_LOWER = 0x00,
  SSD1306_SETCOL_HIGHER = 0x10,

  SSD1306_DISPLAY_REGULAR = 0xA4,
  SSD1306_DISPLAY_ENTIRE_ON = 0xA5,
  SSD1306_DISPLAY_OFF = 0xAE,
  SSD1306_DISPLAY_ON = 0xAF,

  SSD1306_NON_INVERTED = 0xA6,

  SSD1306_DISPLAY_OFFSET = 0xD3,
  SSD1306_SET_CONTRAST = 0x81,

  SSD1306_SET_PRECHARGE_PERIOD = 0xD9,
  SSD1306_SET_MUX = 0xA8,
  SSD1306_SET_VCOMH = 0xDB,

  SSD1306_SET_CHARGE_PUMP = 0x8D,
  SSD1306_SET_OSC_FREQ = 0xD5,
  SSD1306_SET_PAGE_ADDR = 0xB0,
};

static void
initcmds(struct ssd1306* ssd)
{
  static uint8_t const buf[] = {
    0x00,
    SSD1306_DISPLAY_OFF,
    SSD1306_SET_CHARGE_PUMP,
    0x14,
    SSD1306_SET_VCOMH,
    0x0,

    SSD1306_SET_PRECHARGE_PERIOD,
    0b0001'0001,

    SSD1306_SET_MUX,
    0x3F,

    SSD1306_SET_OSC_FREQ,
    0b1000'0000,

    SSD1306_SET_CONTRAST,
    0x30,

    SSD1306_DISPLAY_OFFSET,
    0x00,

    SSD1306_DISPLAY_REGULAR,
    SSD1306_NON_INVERTED,
    SSD1306_DISPLAY_ON,

    0xB0,
    0x00,
    0x10,
  };

  ESP_ERROR_CHECK(i2c_master_transmit(ssd->dev, buf, sizeof buf, 100));
}

struct ssd1306
ssd1306_init(struct ssd1306_init const init)
{
  i2c_device_config_t const device_config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = init.i2c_addr,
    .scl_speed_hz = 115200,
    .scl_wait_us = 0,
  };

  struct ssd1306 out = {};
  ESP_ERROR_CHECK(i2c_master_probe(init.i2c_master, init.i2c_addr, 50));
  ESP_ERROR_CHECK(
    i2c_master_bus_add_device(init.i2c_master, &device_config, &out.dev));
  initcmds(&out);
  return out;
}

void
ssd1306_clear(struct ssd1306* restrict ssd)
{
  __builtin_memset(ssd->buf, 0, sizeof ssd->buf);
  __builtin_memset(ssd->dirtybuf, CHAR_MAX, sizeof ssd->dirtybuf);
}

#define MAKEBIT(off, val) (((val) ? 1U : 0U) << (off))
#define CLEARBIT(what, off) ((what) & ~MAKEBIT(off, 1))
#define SETBIT(what, off, val) CLEARBIT(what, off) | MAKEBIT(off, val)

static int
bufidx(int const x, int const y)
{
  uint_fast8_t const page = y / 8;
  return (page * SSD1306_NUM_COLUMNS) + x;
}

static int
bufidx_to_x(int const bufidx)
{
  return bufidx % SSD1306_NUM_COLUMNS;
}

static int
bufidx_to_y(int const bufidx)
{
  return bufidx / SSD1306_NUM_COLUMNS * 8;
}

static void
setdirty(struct ssd1306* restrict ssd, int const bufidx)
{
  unsigned const byteidx = bufidx / UINT_WIDTH;
  unsigned const bitidx = bufidx % UINT_WIDTH;
  ssd->dirtybuf[byteidx] = SETBIT(ssd->dirtybuf[byteidx], bitidx, true);
}

static uint8_t
setbuf_(struct ssd1306* restrict ssd, int const x, int const y, bool const val)
{
  uint_fast8_t const yoff = y % 8;
  uint_fast8_t const idx = bufidx(x, y);
  uint8_t* target = &ssd->buf[idx];
  *target = SETBIT(*target, yoff, val);
  setdirty(ssd, idx);
  return *target;
}

static void
resetdirty(struct ssd1306* restrict ssd)
{
  __builtin_memset(ssd->dirtybuf, 0, sizeof ssd->dirtybuf);
}

void
ssd1306_set_pixel(struct ssd1306* restrict ssd, int x, int y, bool val)
{
  x = CLAMP(x, 0, SSD1306_NUM_COLUMNS - 1);
  y = CLAMP(y, 0, (SSD1306_NUM_PAGES * SSD1306_ROWS_PER_PAGE) - 1);

  setbuf_(ssd, x, y, val);
}

enum
{
  cmdbuf_cap = 256,
  tmpbuf_size = 6
};

struct cmdbuf
{
  uint8_t buf[cmdbuf_cap];
  uint8_t size;
};

static void
cmdbuf_init(struct cmdbuf* buf)
{
  buf->size = 0;
}

static void
cmdbuf_commit(struct ssd1306 const* restrict ssd, struct cmdbuf* buf)
{
  if (buf->size == 0)
    return;

  ESP_ERROR_CHECK(i2c_master_transmit(ssd->dev, buf->buf, buf->size, 20));
  buf->size = 0;
}

typedef uint8_t(tmpbuf)[tmpbuf_size];

static void
cmdbuf_write_cmd(struct ssd1306 const* restrict ssd,
                 struct cmdbuf* buf,
                 tmpbuf const* restrict what,
                 unsigned what_size)
{
  if (buf->size + what_size >= cmdbuf_cap)
    cmdbuf_commit(ssd, buf);

  __builtin_memcpy(buf->buf + buf->size, *what, what_size);
  buf->size += what_size;
}

static void
make_setcurs_cmd(tmpbuf* buf, signed* outsize, int x, int y)
{
  enum : unsigned
  {
    LONIBBLE = 0x0F,
    HINIBBLE = 0xF0,
  };

  (*buf)[0] = SSD1306_CO_BIT,
  (*buf)[1] = SSD1306_SET_PAGE_ADDR + (y / SSD1306_ROWS_PER_PAGE);
  (*buf)[2] = SSD1306_CO_BIT,
  (*buf)[3] = SSD1306_SETCOL_HIGHER + (((unsigned)x & HINIBBLE) >> 4U);
  (*buf)[4] = SSD1306_CO_BIT,
  (*buf)[5] = SSD1306_SETCOL_LOWER + ((unsigned)x & LONIBBLE);
  *outsize = 6;
}

static void
make_writecmd(tmpbuf* buf, signed* outsize, uint8_t const byte)
{
  (*buf)[0] = SSD1306_CO_BIT | SSD1306_DC_BIT;
  (*buf)[1] = byte;
  *outsize = 2;
}

void
ssd1306_commit(struct ssd1306* restrict ssd)
{
  __builtin_prefetch(ssd->dirtybuf, 0, 0);
  __builtin_prefetch(ssd->buf, 0, 0);

  struct cmdbuf buf;
  cmdbuf_init(&buf);
  tmpbuf tmp = { 0 };
  signed tmp_size = 0;

  /* used to skip unnecessary cursor commands */
  bool cont = false;

  for (unsigned i = 0; i < sizeof ssd->dirtybuf / sizeof *ssd->dirtybuf; i++) {
    uint_fast8_t register const bits = ssd->dirtybuf[i];
    if (!bits)
      continue;

    /* reset the cursor also on row boundaries */
    if ((i * UINT_WIDTH) % SSD1306_NUM_COLUMNS == 0)
      cont = false;

    for (unsigned j = 0; j < UINT_WIDTH; j++) {
      if (!(bits & (1U << j))) {
        cont = false;
        continue;
      }

      signed const idx = (signed)((i * UINT_WIDTH) + j);
      if (!cont) {
        make_setcurs_cmd(&tmp, &tmp_size, bufidx_to_x(idx), bufidx_to_y(idx));
        cmdbuf_write_cmd(ssd, &buf, &tmp, tmp_size);
      }

      make_writecmd(&tmp, &tmp_size, ssd->buf[idx]);
      cmdbuf_write_cmd(ssd, &buf, &tmp, tmp_size);
      cont = true;
    }
  }

  cmdbuf_commit(ssd, &buf);
  resetdirty(ssd);
}

void
ssd1306_draw(struct ssd1306* restrict ssd,
             int w,
             int h,
             int orig_x,
             int orig_y,
             uint8_t const* restrict buf)
{
  int const bytewidth = ((w + 7) / 8);

  for (signed y = 0; y < h; y++) {
    for (signed x = 0; x < w; x++) {
      uint8_t const byte = buf[(y * bytewidth) + (x / 8)];
      unsigned const xbit = x % CHAR_BIT;
      unsigned const mask = (1U << ((CHAR_BIT - 1U) - xbit));
      bool const yes = (bool)(byte & mask);
      ssd1306_set_pixel(ssd, x + orig_x, y + orig_y, yes);
    }
  }
}
