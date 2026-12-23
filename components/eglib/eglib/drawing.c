#include "drawing.h"
#include "display.h"

#include "math/fast_math_cstub.h"

#include <math.h>
#include <stdlib.h>
#include <esp_log.h>
#include <string.h>

static void buffer_one_pixel(eglib_t *eglib, coordinate_t x, coordinate_t y, color_t color);
static void buffer_scan_line(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len);
static void buffer_scan_column(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len);
static int myfast_iroundf(float a) {
    return (int)((a >= 0.0f) ? (a + 0.5f) : (a - 0.5f));
}


// static const char* FNAME = "drawing.c";
#define degrees_to_radians(degrees) ((degrees) * M_PI / 180.0)
/**
 * Clipping
 * =====
 *
 * Define a clipping range or box. All subsequent operations will be restricted to that area
 *
 * Area is defined by top left corner (x,y) and width and height. 
 * Pixel belonging to the area are those with coordinates in the range [x, x+w-1] and [y, y+h-1]
 *
 * Stack the current clipping range as global vs. local c.r.
 * A stacked area never can enlarge the previous one!
 */

void eglib_setClipRange(
    eglib_t *eglib,
    coordinate_t x,
    coordinate_t y,
    coordinate_t w,
    coordinate_t h
) {
    if (eglib->drawing.clip_level >= EGLIG_CLIP_STACK_SIZE) {
        ESP_LOGE("eglib", "clip stack overflow");
        return;
    }
    eglib->drawing.clip_stack[eglib->drawing.clip_level++] = eglib->drawing.current;

    clip_region_t *c = &eglib->drawing.current;
    if (x > c->xmin) c->xmin = x;
    if (x + w < c->xmax) c->xmax = x + w;
    if (y > c->ymin) c->ymin = y;
    if (y + h < c->ymax) c->ymax = y + h;
    if (c->xmax < c->xmin) c->xmax = c->xmin;
    if (c->ymax < c->ymin) c->ymax = c->ymin;
};

/**
 * Clipping
 * =====
 *
 * Recall the previous c.r., or the full screen when the stack is empty
 */

void eglib_undoClipRange( eglib_t *eglib) {
    if (eglib->drawing.clip_level > 0) {
        eglib->drawing.current = eglib->drawing.clip_stack[--eglib->drawing.clip_level];
    } else {
        eglib->drawing.clip_xmax = eglib_GetWidth(eglib);
        eglib->drawing.clip_xmin = 0;
        eglib->drawing.clip_ymax = eglib_GetHeight(eglib);
        eglib->drawing.clip_ymin = 0;
    }
};

static inline uint8_t *buffer_at(eglib_t *eglib, coordinate_t x, coordinate_t y) {
    return eglib->frame_buffer
        + ((y - eglib->drawing.buffer_y) * eglib->drawing.frame_width + (x - eglib->drawing.buffer_x)) * EGLIB_PIXEL_BYTES;
}


//
// Color
//

void eglib_SetIndexColor(
  eglib_t *eglib,
  size_t idx,
  color_channel_t r,
  color_channel_t g,
  color_channel_t b
) {
  eglib->drawing.color_index[idx].r = r;
  eglib->drawing.color_index[idx].g = g;
  eglib->drawing.color_index[idx].b = b;
}

//
// Pixel
//

// includes pixels of bounding box
bool eglib_inClipArea(eglib_t * eglib, coordinate_t x, coordinate_t y ){
	if( x >=  eglib->drawing.clip_xmin &&
		x < eglib->drawing.clip_xmax &&
		y >=  eglib->drawing.clip_ymin &&
		y < eglib->drawing.clip_ymax ){
		return true;
	}
	return false;
}

void eglib_DrawPixelColor(eglib_t *eglib, coordinate_t x, coordinate_t y, color_t color) {
  if( !eglib_inClipArea( eglib, x,y ) )
    return;
  if ( eglib->do_buffer ) {
    buffer_one_pixel(eglib, x, y, color);
  }
  else {
    eglib->display.driver->draw_pixel_color(eglib, x, y, color);
  }
}

void eglib_DrawPixel(eglib_t *eglib, coordinate_t x, coordinate_t y) {
    eglib_DrawPixelColor(eglib, x, y, eglib->drawing.color_index[0]);
}

//
// Gradient
//

static void gradient_channel_begin(
  struct _gradient_channel_t *gradient_channel,
  color_channel_t color_channel_start,
  color_channel_t color_channel_end,
  coordinate_t steps
) {
  gradient_channel->color_channel = color_channel_start;
  gradient_channel->count = 0;
  gradient_channel->step = ((float)color_channel_end - (float)color_channel_start) / (float)steps;
}

static void gradient_begin(
  struct _gradient_t *gradient,
  color_t color_start,
  color_t color_end,
  coordinate_t steps
) {
  gradient_channel_begin(&gradient->r, color_start.r, color_end.r, steps);
  gradient_channel_begin(&gradient->g, color_start.g, color_end.g, steps);
  gradient_channel_begin(&gradient->b, color_start.b, color_end.b, steps);
}

static color_channel_t get_gradient_channel_color(
  struct _gradient_channel_t *gradient_channel
) {
  return gradient_channel->color_channel + gradient_channel->step * ++gradient_channel->count;
}

static color_t get_next_gradient_color(struct _gradient_t *gradient) {
  color_t color;

  color.r = get_gradient_channel_color(&gradient->r);
  color.g = get_gradient_channel_color(&gradient->g);
  color.b = get_gradient_channel_color(&gradient->b);

  return color;
}

static inline color_t get_color_index_0(eglib_t *eglib) {
  return eglib->drawing.color_index[0];
}

static color_t get_next_gradient_color_eglib(eglib_t *eglib) {
  color_t color;

  color.r = get_gradient_channel_color(&eglib->drawing.gradient.r);
  color.g = get_gradient_channel_color(&eglib->drawing.gradient.g);
  color.b = get_gradient_channel_color(&eglib->drawing.gradient.b);

  return color;
}

//
// Line
//

static void draw_fast_90_line(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2,
  color_t (*get_next_color)(eglib_t *eglib)
) {
    enum display_line_direction_t direction;
    coordinate_t length;

    if(x1==x2) {         // vertical
      if(y2 < y1) {
        coordinate_t tmp = y1;
        y1 = y2;
        y2 = tmp;
      }
      direction = DISPLAY_LINE_DIRECTION_DOWN;
    }
    else if(y1==y2) {  // horizontal
      if(x2 < x1) {
        coordinate_t tmp = x1;
        x1 = x2;
        x2 = tmp;
      }
      direction = DISPLAY_LINE_DIRECTION_RIGHT;
    }else
    	return;

    if (direction == DISPLAY_LINE_DIRECTION_RIGHT) {
        if ((y1 >= eglib->drawing.clip_ymax) || (y1 < eglib->drawing.clip_ymin))
            return;
        if (x2 >= eglib->drawing.clip_xmax)
            x2 = eglib->drawing.clip_xmax - 1;
        if (x1 < eglib->drawing.clip_xmin)
            x1 = eglib->drawing.clip_xmin;
        length = x2 - x1 + 1;
    }
    else if (direction == DISPLAY_LINE_DIRECTION_DOWN) {
        if ((x1 >= eglib->drawing.clip_xmax) || (x1 < eglib->drawing.clip_xmin))
            return;
        if (y2 >= eglib->drawing.clip_ymax)
            y2 = eglib->drawing.clip_ymax - 1;
        if (y1 < eglib->drawing.clip_ymin)
            y1 = eglib->drawing.clip_ymin;
        length = y2 - y1 + 1;
    }
    if (length < 1)
        return;

    // ESP_LOGI( "dl1", "x:%d y:%d, len:%d", x1, y1, length );
    if (eglib->do_buffer) {
      if(direction == DISPLAY_LINE_DIRECTION_RIGHT)
        buffer_scan_line(eglib, x1, y1, length);
      else
        buffer_scan_column(eglib, x1, y1, length);
    }
    else {
      eglib->display.driver->draw_line(eglib, x1, y1, direction, length, get_next_color );
    }
}

void buffer_one_pixel(eglib_t *eglib, coordinate_t x, coordinate_t y, color_t color) {
    if( !eglib_inClipArea( eglib, x,y ) )
        return;

    eglib_PackPixel(buffer_at(eglib, x, y), color);
}

// precondition: DISPLAY_LINE_DIRECTION_RIGHT (pg filling algorithm relies on this)
void buffer_scan_line(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len) {
    if((y >= eglib->drawing.clip_ymax) || (y < eglib->drawing.clip_ymin))
      return;
    if( (x + len) > eglib->drawing.clip_xmax )
      len = eglib->drawing.clip_xmax - x;
    if (x < eglib->drawing.clip_xmin) {
      len -= eglib->drawing.clip_xmin - x;
      x = eglib->drawing.clip_xmin;
    }
    
    if(len < 1)
      return;

    eglib_FillPixels(buffer_at(eglib, x, y), eglib->drawing.color_index[0], len);
}
// precondition: DISPLAY_LINE_DIRECTION_DOWN
void buffer_scan_column(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len) {
    if((x >= eglib->drawing.clip_xmax) || (x < eglib->drawing.clip_xmin))
      return;
    if( (y + len) > eglib->drawing.clip_ymax )
      len = eglib->drawing.clip_ymax - y;
    if (y < eglib->drawing.clip_ymin) {
      len -= eglib->drawing.clip_ymin - y;
      y = eglib->drawing.clip_ymin;
    }
    
    if(len < 1)
      return;

    uint8_t pixel[EGLIB_PIXEL_BYTES];
    eglib_PackPixel(pixel, eglib->drawing.color_index[0]);
    const int stride = eglib->drawing.frame_width * EGLIB_PIXEL_BYTES;
    uint8_t *buffer = buffer_at(eglib, x, y);
    for(coordinate_t i=0 ; i < len ; i++) {
      eglib_CopyPixel(buffer, pixel);
      buffer += stride;
    }
}

// keep in sync with draw_generic_line()
static coordinate_t get_line_pixel_count(
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2
) {
  coordinate_t tmp;
  coordinate_t dx, dy;

  dx = abs(x2 - x1);
  dy = abs(y2 - y1);

  if (dy > dx) {
    tmp = dx; dx = dy; dy = tmp;
    tmp = x1; x1 = y1; y1 = tmp;
    tmp = x2; x2 = y2; y2 = tmp;
  }
  if (x1 > x2) {
    tmp = x1; x1 =x2; x2 = tmp;
    tmp = y1; y1 =y2; y2 = tmp;
  }

  return x2 - x1 + 1;
}

// keep in sync with get_line_pixel_count()
static void draw_generic_line(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2,
  color_t (*get_next_color)(eglib_t *eglib)
) {
  coordinate_t tmp;
  coordinate_t x,y;
  coordinate_t dx, dy;
  coordinate_t err;
  coordinate_t ystep;
  bool swapxy = false;
  bool reversed = false;
  
  dx = abs(x2 - x1);
  dy = abs(y2 - y1);

  if(dy > dx) {
    swapxy = 1;
    tmp = dx; dx =dy; dy = tmp;
    tmp = x1; x1 =y1; y1 = tmp;
    tmp = x2; x2 =y2; y2 = tmp;
  }

  if(x1 > x2) {
    reversed = true;
    tmp = x1; x1 =x2; x2 = tmp;
    tmp = y1; y1 =y2; y2 = tmp;
  }

  err = dx >> 1;

  ystep = y2 > y1 ? 1 : -1;
  y = y1;

  if(reversed) {
    for(x = x2; x >= x1; x--) {
      if(swapxy == 0)
        eglib_DrawPixelColor(eglib, x, y2 + y1 - y, get_next_color(eglib));
      else
        eglib_DrawPixelColor(eglib, y2 + y1 - y, x, get_next_color(eglib));
      err -= dy;
      if(err < 0) {
        y += ystep;
        err += dx;
      }
    }
  } else {
    for(x = x1; x <= x2; x++) {
      if(swapxy == 0)
        eglib_DrawPixelColor(eglib, x, y, get_next_color(eglib));
      else
        eglib_DrawPixelColor(eglib, y, x, get_next_color(eglib));
      err -= dy;
      if(err < 0) {
        y += ystep;
        err += dx;
      }
    }
  }
}

static void draw_line(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2,
  color_t (*get_next_color)(eglib_t *eglib)
) {
  if(x1 == x2 || y1 == y2)
    draw_fast_90_line(eglib, x1, y1, x2, y2, get_next_color);
  else
    draw_generic_line(eglib, x1, y1, x2, y2, get_next_color);
}

void eglib_DrawLine(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2
) {
  draw_line(eglib, x1, y1, x2, y2, get_color_index_0);
}

void eglib_DrawHLine(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len) {
  if (len < 0) {
    x += len;
    len = -len;
  }

  if((y >= eglib->drawing.clip_ymax) || (y < eglib->drawing.clip_ymin))
    return;
  if (x < eglib->drawing.clip_xmin) {
    len -= eglib->drawing.clip_xmin - x;
    x = eglib->drawing.clip_xmin;
  }
  if( x + len > eglib->drawing.clip_xmax )
    len = eglib->drawing.clip_xmax - x;

  // ESP_LOGI( "dhl", "x:%d y:%d, len:%d", x, y, len );
  if (eglib->do_buffer) {
    buffer_scan_line(eglib, x, y, len);
  } else {
    eglib->display.driver->draw_line(eglib, x, y, DISPLAY_LINE_DIRECTION_RIGHT, len, get_color_index_0);
  }
}

void eglib_DrawVLine(eglib_t *eglib, coordinate_t x, coordinate_t y, coordinate_t len) {
  if (len < 0) {
    y += len;
    len = -len;
  }

  if((x >= eglib->drawing.clip_xmax) || (x < eglib->drawing.clip_xmin))
    return;
  if (y < eglib->drawing.clip_ymin) {
    len -= eglib->drawing.clip_ymin - y;
    y = eglib->drawing.clip_ymin;
  }
  if( y + len > eglib->drawing.clip_ymax )
    len = eglib->drawing.clip_ymax - y;

  // ESP_LOGI( "dvl", "x:%d y:%d, len:%d", x, y, len );
  if (eglib->do_buffer) {
    buffer_scan_column(eglib, x, y, len);
  } else {
    eglib->display.driver->draw_line(eglib, x, y, DISPLAY_LINE_DIRECTION_DOWN, len, get_color_index_0);
  }
}

void eglib_DrawGradientLine(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2
) {
  gradient_begin(
    &eglib->drawing.gradient,
    eglib->drawing.color_index[0], eglib->drawing.color_index[1],
    get_line_pixel_count(x1, y1, x2, y2)
  );
  draw_line(eglib, x1, y1, x2, y2, get_next_gradient_color_eglib);
}

//pg_Polygon Functions

/*===========================================*/
/* procedures, which should not be inlined (save as much flash ROM as possible) */

static uint8_t pge_Next(struct pg_edge_struct *pge) PG_NOINLINE;
static uint8_t pg_inc(pg_struct *pg, uint8_t i) PG_NOINLINE;
static uint8_t pg_dec(pg_struct *pg, uint8_t i) PG_NOINLINE;
static void pg_expand_min_y(pg_struct *pg, pg_word_t min_y, uint8_t pge_idx) PG_NOINLINE;
static void pg_line_init(pg_struct * const pg, uint8_t pge_index) PG_NOINLINE;

/*===========================================*/
/* line draw algorithm */

static uint8_t pge_Next(struct pg_edge_struct *pge)
{
  if ( pge->current_y >= pge->max_y )
    return 0;
  
  pge->current_x += pge->current_x_offset;
  pge->error += pge->error_offset;
  if ( pge->error > 0 )
  {
    pge->current_x += pge->x_direction;
    pge->error -= pge->height;
  }  
  
  pge->current_y++;
  return 1;
}

/* assumes y2 > y1 */
static void pge_Init(struct pg_edge_struct *pge, pg_word_t x1, pg_word_t y1, pg_word_t x2, pg_word_t y2)
{
  pg_word_t dx = x2 - x1;
  pg_word_t width;

  pge->height = y2 - y1;
  pge->max_y = y2;
  pge->current_y = y1;
  pge->current_x = x1;

  if ( dx >= 0 )
  {
    pge->x_direction = 1;
    width = dx;
    pge->error = 0;
  }
  else
  {
    pge->x_direction = -1;
    width = -dx;
    pge->error = 1 - pge->height;
  }
  
  pge->current_x_offset = dx / pge->height;
  pge->error_offset = width % pge->height;
}

/*===========================================*/
/* convex polygon algorithm */

static uint8_t pg_inc(pg_struct *pg, uint8_t i)
{
    i++;
    if ( i >= pg->cnt )
      i = 0;
    return i;
}

static uint8_t pg_dec(pg_struct *pg, uint8_t i)
{
    i--;
    if ( i >= pg->cnt )
      i = pg->cnt-1;
    return i;
}

static void pg_expand_min_y(pg_struct *pg, pg_word_t min_y, uint8_t pge_idx)
{
  uint8_t i = pg->pge[pge_idx].curr_idx;
  for(;;)
  {
    i = pg->pge[pge_idx].next_idx_fn(pg, i);
    if ( pg->list[i].y != min_y )
      break;	
    pg->pge[pge_idx].curr_idx = i;
  }
}

static uint8_t pg_prepare(pg_struct *pg)
{
  pg_word_t max_y;
  pg_word_t min_y;
  uint8_t i;

  /* setup the next index procedures */
  pg->pge[PG_RIGHT].next_idx_fn = pg_inc;
  pg->pge[PG_LEFT].next_idx_fn = pg_dec;
  
  /* search for highest and lowest point */
  max_y = pg->list[0].y;
  min_y = pg->list[0].y;
  pg->pge[PG_LEFT].curr_idx = 0;
  for( i = 1; i < pg->cnt; i++ )
  {
    if ( max_y < pg->list[i].y )
    {
      max_y = pg->list[i].y;
    }
    if ( min_y > pg->list[i].y )
    {
      pg->pge[PG_LEFT].curr_idx = i;
      min_y = pg->list[i].y;
    }
  }

  /* calculate total number of scan lines */
  pg->total_scan_line_cnt = max_y;
  pg->total_scan_line_cnt -= min_y;
  
  /* exit if polygon height is zero */
  if ( pg->total_scan_line_cnt == 0 )
    return 0;
  
  /* if the minimum y side is flat, try to find the lowest and highest x points */
  pg->pge[PG_RIGHT].curr_idx = pg->pge[PG_LEFT].curr_idx;  
  pg_expand_min_y(pg, min_y, PG_RIGHT);
  pg_expand_min_y(pg, min_y, PG_LEFT);
  
  /* check if the min side is really flat (depends on the x values) */
  pg->is_min_y_not_flat = 1;
  if ( pg->list[pg->pge[PG_LEFT].curr_idx].x != pg->list[pg->pge[PG_RIGHT].curr_idx].x )
  {
    pg->is_min_y_not_flat = 0;
  }
  else
  {
    pg->total_scan_line_cnt--;
    if ( pg->total_scan_line_cnt == 0 )
      return 0;
  }

  return 1;
}

static void pg_hline(pg_struct *pg, eglib_t *eglib)
{
  pg_word_t x1, x2, y, tmp;
  x1 = pg->pge[PG_LEFT].current_x;
  x2 = pg->pge[PG_RIGHT].current_x;
  y = pg->pge[PG_RIGHT].current_y;
  
  if ( y < 0 )
    return;
  if ( y >= eglib->drawing.clip_ymax )
    return;
  if ( x2 < x1 ) {
    tmp = x2;
    x2 = x1;
    x1 = tmp;
  }
  if ( x2 < 0 )
    return;
  if ( x1 >= eglib->drawing.clip_xmax )
    return;
  if ( x1 < 0 )
    x1 = 0;
  if ( x2 >= eglib->drawing.clip_xmax )
    x2 = eglib->drawing.clip_xmax;
  if ( eglib->do_buffer ) {
    buffer_scan_line(eglib, x1, y, x2 - x1);
  } else {
    eglib_DrawHLine(eglib, x1, y, x2 - x1);
  }
}

static void pg_line_init(pg_struct * pg, uint8_t pge_index)
{
  struct pg_edge_struct  *pge = pg->pge+pge_index;
  uint8_t idx;  
  pg_word_t x1;
  pg_word_t y1;
  pg_word_t x2;
  pg_word_t y2;

  idx = pge->curr_idx;
  y1 = pg->list[idx].y;
  x1 = pg->list[idx].x;
  idx = pge->next_idx_fn(pg, idx);
  y2 = pg->list[idx].y;
  x2 = pg->list[idx].x;
  pge->curr_idx = idx;
  
  if ( y2 == y1 ) return;

  if (y2 < y1)
  {
    pg_word_t tmp = x1;
    x1 = x2;
    x2 = tmp;
    tmp = y1;
    y1 = y2;
    y2 = tmp;
  }
  pge_Init(pge, x1, y1, x2, y2);
}

static void pg_exec(pg_struct *pg, eglib_t *eglib)
{
  pg_word_t i = pg->total_scan_line_cnt;

  /* first line is skipped if the min y line is not flat */
  pg_line_init(pg, PG_LEFT);
  pg_line_init(pg, PG_RIGHT);
  
  if ( pg->is_min_y_not_flat != 0 )
  {
    pge_Next(&(pg->pge[PG_LEFT]));
    pge_Next(&(pg->pge[PG_RIGHT]));
  }

  do
  {
    pg_hline(pg, eglib);
    while ( pge_Next(&(pg->pge[PG_LEFT])) == 0 )
    {
      pg_line_init(pg, PG_LEFT);
    }
    while ( pge_Next(&(pg->pge[PG_RIGHT])) == 0 )
    {
      pg_line_init(pg, PG_RIGHT);
    }
    i--;
  } while( i > 0 );
}

/*===========================================*/
/* API procedures */

void pg_ClearPolygonXY(pg_struct *pg)
{
  pg->cnt = 0;
}

void pg_AddPolygonXY(pg_struct *pg, eglib_t *eglib, int16_t x, int16_t y)
{
  if ( pg->cnt < PG_MAX_POINTS )
  {
    pg->list[pg->cnt].x = x;
    pg->list[pg->cnt].y = y;
    pg->cnt++;
  }
}

void pg_DrawPolygon(pg_struct *pg, eglib_t *eglib)
{
  if ( pg_prepare(pg) == 0 )
    return;
  pg_exec(pg, eglib);
}


//
// Triangle
//

void eglib_DrawTriangle(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2,
  coordinate_t x3, coordinate_t y3
) {
  eglib_DrawLine(eglib, x1, y1, x2, y2);
  eglib_DrawLine(eglib, x2, y2, x3, y3);
  eglib_DrawLine(eglib, x3, y3, x1, y1);
}

//
// Filled Triangle
//

void eglib_DrawFilledTriangle(
  eglib_t *eglib,
  coordinate_t x1, coordinate_t y1,
  coordinate_t x2, coordinate_t y2,
  coordinate_t x3, coordinate_t y3
) {
  pg_struct eglib_pg;

  pg_ClearPolygonXY(&eglib_pg);
  pg_AddPolygonXY(&eglib_pg, eglib, x1, y1);
  pg_AddPolygonXY(&eglib_pg, eglib, x2, y2);
  pg_AddPolygonXY(&eglib_pg, eglib, x3, y3);
  
  pg_DrawPolygon(&eglib_pg, eglib);
}

// RGB565 blend with alpha 0..32: red and blue spread apart from green in one 32 bit word, blended at once
static inline void blend_pixel(uint8_t *p, uint16_t fg, uint32_t alpha) {
    const uint16_t bg = (p[0] << 8) | p[1];
    const uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07e0f81f;
    const uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07e0f81f;
    const uint32_t m = ((((f - b) * alpha) >> 5) + b) & 0x07e0f81f;
    const uint16_t out = (uint16_t)((m >> 16) | m);
    p[0] = out >> 8;
    p[1] = out & 0xff;
}

// fg over the pixel with alpha 0..32
static inline void put_alpha(uint8_t *p, uint16_t fg, uint32_t alpha) {
    if (alpha >= 32) {
        p[0] = fg >> 8;
        p[1] = fg & 0xff;
    }
    else if (alpha) {
        blend_pixel(p, fg, alpha);
    }
}

static inline void put_covered(uint8_t *p, uint16_t fg, float cover) {
    put_alpha(p, fg, cover >= 1.f ? 32 : (cover > 0.f ? (uint32_t)(cover * 32.f + 0.5f) : 0));
}

// inline, the libm versions are calls on this CPU
static inline float min_f(float a, float b) { return a < b ? a : b; }
static inline float max_f(float a, float b) { return a > b ? a : b; }
static inline float clamp01(float v) { return v < 0.f ? 0.f : (v > 1.f ? 1.f : v); }
static inline int floor_i(float v) { const int i = (int)v; return i - (v < i); }
static inline int ceil_i(float v) { const int i = (int)v; return i + (v > i); }

typedef struct {
    coordinate_t x0, y0, x1, y1;
} aa_pixels_t;

// the pixels from min to max within the clip range, false if there are none
static bool aa_clip(const eglib_t *eglib, float minx, float miny, float maxx, float maxy, aa_pixels_t *px) {
    px->x0 = floor_i(minx);
    px->y0 = floor_i(miny);
    px->x1 = ceil_i(maxx);
    px->y1 = ceil_i(maxy);
    if (px->x0 < eglib->drawing.clip_xmin) px->x0 = eglib->drawing.clip_xmin;
    if (px->y0 < eglib->drawing.clip_ymin) px->y0 = eglib->drawing.clip_ymin;
    if (px->x1 > eglib->drawing.clip_xmax - 1) px->x1 = eglib->drawing.clip_xmax - 1;
    if (px->y1 > eglib->drawing.clip_ymax - 1) px->y1 = eglib->drawing.clip_ymax - 1;
    return px->x0 <= px->x1 && px->y0 <= px->y1;
}

typedef float (*aa_cover_t)(const void *shape, coordinate_t x, coordinate_t y);

// one row from start to end: the run fill_start..fill_end solid, the pixels around it blended by their coverage
static void aa_row(eglib_t *eglib, coordinate_t y, coordinate_t start, coordinate_t end, coordinate_t fill_start, coordinate_t fill_end,
    aa_cover_t cover, const void *shape) {
    const color_t color = eglib->drawing.color_index[0];
    uint8_t packed[EGLIB_PIXEL_BYTES];
    eglib_PackPixel(packed, color);
    const uint16_t fg = (packed[0] << 8) | packed[1];
    if (fill_start < start)
        fill_start = start;
    if (fill_end > end)
        fill_end = end;
    if (fill_start > fill_end) {
        fill_start = end + 1;
        fill_end = end;
    }
    for (coordinate_t x = start; x < fill_start; x++)
        put_covered(buffer_at(eglib, x, y), fg, cover(shape, x, y));
    if (fill_start <= fill_end)
        eglib_FillPixels(buffer_at(eglib, fill_start, y), color, fill_end - fill_start + 1);
    for (coordinate_t x = fill_end + 1; x <= end; x++)
        put_covered(buffer_at(eglib, x, y), fg, cover(shape, x, y));
}

typedef struct {
    int n;
    float a[EGLIB_AA_MAX_VERTICES];
    float row[EGLIB_AA_MAX_VERTICES];
} aa_polygon_t;

static float polygon_cover(const void *shape, coordinate_t x, coordinate_t y) {
    const aa_polygon_t *pg = (const aa_polygon_t *)shape;
    float cover = pg->a[0] * x + pg->row[0];
    for (int i = 1; i < pg->n; i++)
        cover = min_f(cover, pg->a[i] * x + pg->row[i]);
    return cover;
}

void eglib_FillConvexPolygonAA(eglib_t *eglib, const float *xs, const float *ys, int n, const float *inset) {
    if (!eglib->do_buffer || n < 3 || n > EGLIB_AA_MAX_VERTICES)
        return;
    float area = 0;
    float minx = xs[0], maxx = xs[0], miny = ys[0], maxy = ys[0];
    for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        area += xs[i] * ys[j] - xs[j] * ys[i];
        minx = min_f(minx, xs[i]); maxx = max_f(maxx, xs[i]);
        miny = min_f(miny, ys[i]); maxy = max_f(maxy, ys[i]);
    }
    aa_pixels_t px;
    if (!aa_clip(eglib, minx - 1, miny - 1, maxx + 1, maxy + 1, &px))
        return;

    // signed distance to each edge, positive inside, shifted so that 0.5 is a pixel center on the edge
    const float side = area >= 0 ? 1.f : -1.f;
    aa_polygon_t pg = { .n = n };
    float b[EGLIB_AA_MAX_VERTICES], c[EGLIB_AA_MAX_VERTICES], inv_a[EGLIB_AA_MAX_VERTICES];
    for (int i = 0; i < n; i++) {
        const int j = (i + 1) % n;
        const float dx = xs[j] - xs[i], dy = ys[j] - ys[i];
        const float len = sqrtf(dx * dx + dy * dy);
        if (len < 1e-3f) {
            pg.a[i] = b[i] = inv_a[i] = 0;
            c[i] = 1e6f;
            continue;
        }
        const float inv_len = side / len;
        pg.a[i] = -dy * inv_len;
        b[i] = dx * inv_len;
        c[i] = 0.5f - pg.a[i] * xs[i] - b[i] * ys[i] - (inset ? inset[i] : 0);
        inv_a[i] = (pg.a[i] > 1e-6f || pg.a[i] < -1e-6f) ? 1.f / pg.a[i] : 0.f;
    }

    for (coordinate_t y = px.y0; y <= px.y1; y++) {
        // per row each edge bounds x where it covers a pixel at all (d > 0) and fully (d >= 1)
        float lo = px.x0, hi = px.x1, full_lo = px.x0, full_hi = px.x1;
        bool empty = false;
        for (int i = 0; i < n; i++) {
            pg.row[i] = b[i] * y + c[i];
            if (inv_a[i] == 0.f) {
                if (pg.row[i] <= 0.f)
                    empty = true;
                else if (pg.row[i] < 1.f)
                    full_lo = px.x1 + 1;
                continue;
            }
            const float at0 = -pg.row[i] * inv_a[i], at1 = (1.f - pg.row[i]) * inv_a[i];
            if (pg.a[i] > 0) {
                lo = max_f(lo, at0);
                full_lo = max_f(full_lo, at1);
            } else {
                hi = min_f(hi, at0);
                full_hi = min_f(full_hi, at1);
            }
        }
        if (!empty && lo <= hi)
            aa_row(eglib, y, floor_i(lo), ceil_i(hi), ceil_i(full_lo), floor_i(full_hi), polygon_cover, &pg);
    }
}

typedef struct {
    float cx, cy, outer;
} aa_disc_t;

static float disc_cover(const void *shape, coordinate_t x, coordinate_t y) {
    const aa_disc_t *d = (const aa_disc_t *)shape;
    const float dx = x - d->cx, dy = y - d->cy;
    return d->outer - sqrtf(dx * dx + dy * dy);
}

void eglib_FillDiscAA(eglib_t *eglib, float cx, float cy, float r) {
    const aa_disc_t disc = { cx, cy, r + 0.5f };
    const float inner = r - 0.5f;
    aa_pixels_t px;
    if (!eglib->do_buffer || r <= 0.f || !aa_clip(eglib, cx - disc.outer, cy - disc.outer, cx + disc.outer, cy + disc.outer, &px))
        return;
    // per row the full run lies within r - 0.5 of the center, the rim pixels up to r + 0.5 are blended
    for (coordinate_t y = px.y0; y <= px.y1; y++) {
        const float dy = y - cy, dy2 = dy * dy;
        if (dy2 >= disc.outer * disc.outer)
            continue;
        const float half_out = sqrtf(disc.outer * disc.outer - dy2);
        const coordinate_t start = max_f(px.x0, floor_i(cx - half_out)), end = min_f(px.x1, ceil_i(cx + half_out));
        coordinate_t fill_start = end + 1, fill_end = end;
        if (inner > 0.f && dy2 < inner * inner) {
            const float half_in = sqrtf(inner * inner - dy2);
            fill_start = ceil_i(cx - half_in);
            fill_end = floor_i(cx + half_in);
        }
        aa_row(eglib, y, start, end, fill_start, fill_end, disc_cover, &disc);
    }
}

typedef struct {
    float cx, cy, hx, hy, r, stroke;
    uint8_t option;
} aa_round_rect_t;

// from the signed distance to the rounded outline, negative inside; the square root only where it decides
static float round_rect_cover(const void *shape, coordinate_t x, coordinate_t y) {
    const aa_round_rect_t *rr = (const aa_round_rect_t *)shape;
    const float dx = x - rr->cx, dy = y - rr->cy;
    const uint8_t quadrant = dy < 0 ? (dx < 0 ? EGLIB_DRAW_UPPER_LEFT : EGLIB_DRAW_UPPER_RIGHT)
                                    : (dx < 0 ? EGLIB_DRAW_LOWER_LEFT : EGLIB_DRAW_LOWER_RIGHT);
    if (!(rr->option & quadrant))
        return 0.f;
    const float qx = (dx < 0 ? -dx : dx) - rr->hx, qy = (dy < 0 ? -dy : dy) - rr->hy;
    float d;
    if (qx > 0.f && qy > 0.f) {
        const float q2 = qx * qx + qy * qy;
        const float outside = rr->r + 0.5f;
        if (q2 >= outside * outside)
            return 0.f;
        const float hole = rr->r - rr->stroke - 0.5f;
        if (rr->stroke > 0.f && hole > 0.f && q2 <= hole * hole)
            return 0.f;
        d = sqrtf(q2) - rr->r;
    }
    else {
        d = max_f(qx, qy) - rr->r;
    }
    float cover = clamp01(0.5f - d);
    if (rr->stroke > 0.f)
        cover -= clamp01(0.5f - d - rr->stroke);
    return cover;
}

static void fill_round_rect(eglib_t *eglib, const aa_round_rect_t *rr, float x0, float y0, float x1, float y1) {
    aa_pixels_t px;
    if (!eglib->do_buffer || !aa_clip(eglib, x0, y0, x1, y1, &px))
        return;
    const bool solid = rr->stroke <= 0.f && rr->option == EGLIB_DRAW_ALL;
    const float inner = rr->r - 0.5f;
    for (coordinate_t y = px.y0; y <= px.y1; y++) {
        // a filled shape is solid where the distance stays below -0.5
        coordinate_t fill_start = px.x1 + 1, fill_end = px.x1;
        if (solid) {
            const float dy = y - rr->cy;
            const float qy = (dy < 0 ? -dy : dy) - rr->hy;
            float half = -1.f;
            if (qy <= 0.f)
                half = rr->hx + inner;
            else if (qy < inner)
                half = rr->hx + sqrtf(inner * inner - qy * qy);
            if (half >= 0.f) {
                fill_start = ceil_i(rr->cx - half);
                fill_end = floor_i(rr->cx + half);
            }
        }
        aa_row(eglib, y, px.x0, px.x1, fill_start, fill_end, round_rect_cover, rr);
    }
}

void eglib_FillRoundRectAA(eglib_t *eglib, float x0, float y0, float x1, float y1, float r, float stroke) {
    const aa_round_rect_t rr = { (x0 + x1) * 0.5f, (y0 + y1) * 0.5f, (x1 - x0) * 0.5f - r, (y1 - y0) * 0.5f - r, r, stroke, EGLIB_DRAW_ALL };
    fill_round_rect(eglib, &rr, x0, y0, x1, y1);
}

void eglib_FillRingAA(eglib_t *eglib, float cx, float cy, float r_in, float r_out, uint8_t option) {
    const aa_round_rect_t ring = { cx, cy, 0.f, 0.f, r_out, r_out - r_in, option };
    fill_round_rect(eglib, &ring, cx - r_out - 1, cy - r_out - 1, cx + r_out + 1, cy + r_out + 1);
}

void eglib_DrawTetragon(eglib_t *eglib, int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, int16_t x3, int16_t y3)
{
  pg_struct eglib_pg;
  pg_ClearPolygonXY(&eglib_pg);
  pg_AddPolygonXY(&eglib_pg, eglib, x0, y0);
  pg_AddPolygonXY(&eglib_pg, eglib, x1, y1);
  pg_AddPolygonXY(&eglib_pg, eglib, x2, y2);
  pg_AddPolygonXY(&eglib_pg, eglib, x3, y3);
  pg_DrawPolygon(&eglib_pg, eglib);
}
//
// Frames
//

void eglib_DrawFrame(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t width, coordinate_t height
) {
  eglib_DrawHLine(eglib, x, y, width);
  eglib_DrawHLine(eglib, x, y + height, width);
  eglib_DrawVLine(eglib, x, y, height);
  eglib_DrawVLine(eglib, x + width, y, height);
}

void eglib_DrawGradientFrame(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t width, coordinate_t height
) {
  color_t previous_color_index_0;
  color_t previous_color_index_1;

  previous_color_index_0 = eglib->drawing.color_index[0];
  previous_color_index_1 = eglib->drawing.color_index[1];

  eglib_DrawGradientHLine(eglib, x, y, width);
  eglib->drawing.color_index[0] = eglib->drawing.color_index[2];
  eglib->drawing.color_index[1] = eglib->drawing.color_index[3];
  eglib_DrawGradientHLine(eglib, x, y + height - 1, width);
  eglib->drawing.color_index[0] = previous_color_index_0;
  eglib->drawing.color_index[1] = eglib->drawing.color_index[2];
  eglib_DrawGradientVLine(eglib, x, y, height);
  eglib->drawing.color_index[0] = previous_color_index_1;
  eglib->drawing.color_index[1] = eglib->drawing.color_index[3];
  eglib_DrawGradientVLine(eglib, x + width - 1, y, height);

  eglib->drawing.color_index[0] = previous_color_index_0;
  eglib->drawing.color_index[1] = previous_color_index_1;
}

void eglib_DrawRoundFrame(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t width, coordinate_t height,
  coordinate_t radius
) {
  coordinate_t diameter;

  diameter = 2 * radius;

  eglib_DrawArc(eglib, x + radius, y + radius, radius, 270, 360);
  eglib_DrawHLine(eglib, x + radius, y, width - diameter);
  eglib_DrawArc(eglib, x + width - radius, y + radius, radius, 0, 90);
  eglib_DrawVLine(eglib, x + width, y + radius, height - diameter);
  eglib_DrawArc(eglib, x + width - radius, y + height - radius, radius, 90, 180);
  eglib_DrawHLine(eglib, x + radius, y + height, width - diameter);
  eglib_DrawArc(eglib, x + radius, y + height - radius, radius, 180, 270);
  eglib_DrawVLine(eglib, x, y + radius, height - diameter);
}

//
// Boxes
//

void eglib_DrawBox(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t width, coordinate_t height
) {
    if (width !=0)
  for( ; height ; height--, y++)
    eglib_DrawHLine(eglib, x, y, width);
}

void eglib_DrawGradientBox(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t width, coordinate_t height
) {
  color_t previous_color_index_0;
  color_t previous_color_index_1;
  struct _gradient_t gradient_left;
  struct _gradient_t gradient_right;

  previous_color_index_0 = eglib->drawing.color_index[0];
  previous_color_index_1 = eglib->drawing.color_index[1];

  gradient_begin(
    &gradient_left,
    eglib->drawing.color_index[0], eglib->drawing.color_index[2],
    height
  );
  gradient_begin(
    &gradient_right,
    eglib->drawing.color_index[1], eglib->drawing.color_index[3],
    height
  );

  for( ; height ; height--, y++) {
    eglib->drawing.color_index[0] = get_next_gradient_color(&gradient_left);
    eglib->drawing.color_index[1] = get_next_gradient_color(&gradient_right);
    eglib_DrawGradientHLine(eglib, x, y, width);
  }

  eglib->drawing.color_index[0] = previous_color_index_0;
  eglib->drawing.color_index[1] = previous_color_index_1;
}

void eglib_DrawRoundBox(
		eglib_t *eglib,
		coordinate_t x, coordinate_t y,
		coordinate_t width, coordinate_t height,
		coordinate_t radius
) {
	coordinate_t diameter;
	coordinate_t v;

	diameter = 2 * radius;
	eglib_DrawDisc(eglib, x + radius, y + radius, radius, EGLIB_DRAW_UPPER_LEFT );
	for(v=y ; v <= y + radius ; v++)
		eglib_DrawHLine(eglib, x + radius, v, width - diameter);
	eglib_DrawDisc(eglib, x + width - radius-1, y + radius, radius, EGLIB_DRAW_UPPER_RIGHT );
	for(v=y + radius ; v <= y + height - radius ; v++)
		eglib_DrawHLine(eglib, x, v, width);
	eglib_DrawDisc(eglib, x + radius, y + height - radius /*+1*/, radius, EGLIB_DRAW_LOWER_LEFT);
	for(v=y + height - radius ; v <= y + height ; v++)
		eglib_DrawHLine(eglib, x + radius, v, width - diameter);
	eglib_DrawDisc(eglib, x + width - radius-1, y + height - radius /*+1*/, radius, EGLIB_DRAW_LOWER_RIGHT);
}

void eglib_ClearScreen(eglib_t *eglib) {
  eglib_DrawBox(eglib, 0, 0, eglib_GetWidth(eglib), eglib_GetHeight(eglib));
}

//
// Arc
//

// keep in sync with get_arc_pixel_count()
static void draw_arc(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle,
  color_t (*get_next_color)(eglib_t *eglib)
) {
  float angle_step;
  coordinate_t last_x=-1, last_y=-1;

  radius--;

  if(radius < 1)
    return;

  angle_step = 0.5f / radius; // half a pixel along the arc
  start_angle = degrees_to_radians(start_angle - 90);
  end_angle = degrees_to_radians(end_angle - 90);

  for(float angle=start_angle ; angle <= end_angle ; angle+= angle_step) {
    coordinate_t curr_x, curr_y;

    curr_x = x + myfast_iroundf(fast_cos_rad(angle) * radius);
    curr_y = y + myfast_iroundf(fast_sin_rad(angle) * radius);

    if(curr_x == last_x && curr_y == last_y)
      continue;

    eglib_DrawPixelColor(eglib, curr_x, curr_y, get_next_color(eglib));

    last_x = curr_x;
    last_y = curr_y;
  }
}

// Keep in sync with draw_arc()
static coordinate_t get_arc_pixel_count(
  coordinate_t x,
  coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle
) {
  float angle_step;
  coordinate_t last_x=-1, last_y=-1;
  coordinate_t steps=0;

  radius--;

  if(radius < 1)
    return 0;

  angle_step = 0.5f / radius; // half a pixel along the arc
  start_angle = degrees_to_radians(start_angle - 90);
  end_angle = degrees_to_radians(end_angle - 90);

  for(float angle=start_angle ; angle <= end_angle ; angle+= angle_step) {
    coordinate_t curr_x, curr_y;

    curr_x = x + myfast_iroundf(fast_cos_rad(angle) * radius);
    curr_y = y + myfast_iroundf(fast_sin_rad(angle) * radius);

    if(curr_x == last_x && curr_y == last_y)
      continue;

    steps++;

    last_x = curr_x;
    last_y = curr_y;
  }

  return steps;
}

void eglib_DrawArc(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle
) {
  draw_arc(eglib, x, y, radius, start_angle, end_angle, get_color_index_0);
}

void eglib_DrawGradientArc(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle
) {
  gradient_begin(
    &eglib->drawing.gradient,
    eglib->drawing.color_index[0], eglib->drawing.color_index[1],
    get_arc_pixel_count(x, y, radius, start_angle, end_angle)
  );

  draw_arc(eglib, x, y, radius, start_angle, end_angle, get_next_gradient_color_eglib);
}

void eglib_DrawFilledArc(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle
) {
  eglib_DrawPixel(eglib, x, y);

  for(coordinate_t r=1 ; r <= radius ; r++)
    eglib_DrawArc(eglib, x, y, r, start_angle, end_angle);
}

void eglib_DrawGradientFilledArc(
  eglib_t *eglib,
  coordinate_t x, coordinate_t y,
  coordinate_t radius,
  float start_angle,
  float end_angle
) {
  color_t previous_color_index_0;

  previous_color_index_0 = eglib->drawing.color_index[0];

  gradient_begin(
    &eglib->drawing.gradient,
    eglib->drawing.color_index[0], eglib->drawing.color_index[1],
    radius + 1
  );

  eglib_DrawPixelColor(eglib, x, y, get_next_gradient_color_eglib(eglib));

  for(coordinate_t r=1 ; r <= radius ; r++) {
    eglib->drawing.color_index[0] = get_next_gradient_color_eglib(eglib);
    draw_arc(eglib, x, y, r, start_angle, end_angle, get_color_index_0);
  }

  eglib->drawing.color_index[0] = previous_color_index_0;
}

//
// Bitmap
//

static inline bool get_bit(const uint8_t *data, uint16_t bit) {
  return (*(data + bit / 8)) & (1<<(7-(bit % 8)));
}

static inline bool get_bit2( const struct glyph_t *g, uint16_t x, uint16_t y) {
	return get_bit( g->data, y*g->width + x );
}

// coverage 0..15 of a 4 bit glyph pixel, high nibble first
static inline uint8_t get_nibble(const struct glyph_t *g, uint16_t x, uint16_t y) {
    const uint32_t i = y * g->width + x;
    const uint8_t byte = g->data[i >> 1];
    return (i & 1) ? (byte & 0x0f) : (byte >> 4);
}

// coverage 0..3 of a 2 bit glyph pixel, high bits first
static inline uint8_t get_crumb(const struct glyph_t *g, uint16_t x, uint16_t y) {
    const uint32_t i = y * g->width + x;
    return (g->data[i >> 2] >> (6 - 2 * (i & 3))) & 0x03;
}
/*
* Disc and Circle functions
*/


static void eglib_draw_circle_section(eglib_t *eglib, int16_t x, int16_t y, int16_t x0, int16_t y0, uint8_t option) PG_NOINLINE;

static void eglib_draw_circle_section(eglib_t *eglib, int16_t x, int16_t y, int16_t x0, int16_t y0, uint8_t option)
{
    /* upper right */
    if ( option & EGLIB_DRAW_UPPER_RIGHT )
    {
      eglib_DrawPixel(eglib, x0 + x, y0 - y);
      eglib_DrawPixel(eglib, x0 + y, y0 - x);
    }
    
    /* upper left */
    if ( option & EGLIB_DRAW_UPPER_LEFT )
    {
      eglib_DrawPixel(eglib, x0 - x, y0 - y);
      eglib_DrawPixel(eglib, x0 - y, y0 - x);
    }
    
    /* lower right */
    if ( option & EGLIB_DRAW_LOWER_RIGHT )
    {
      eglib_DrawPixel(eglib, x0 + x, y0 + y);
      eglib_DrawPixel(eglib, x0 + y, y0 + x);
    }
    
    /* lower left */
    if ( option & EGLIB_DRAW_LOWER_LEFT )
    {
      eglib_DrawPixel(eglib, x0 - x, y0 + y);
      eglib_DrawPixel(eglib, x0 - y, y0 + x);
    }
}



void eglib_DrawCircle(eglib_t *eglib, int16_t x0, int16_t y0, int16_t rad, uint8_t option)
{
    int16_t f;
    int16_t ddF_x;
    int16_t ddF_y;
    int16_t x;
    int16_t y;

    f = 1;
    f -= rad;
    ddF_x = 1;
    ddF_y = 0;
    ddF_y -= rad;
    ddF_y *= 2;
    x = 0;
    y = rad;

    eglib_draw_circle_section(eglib, x, y, x0, y0, option);
    
    while ( x < y )
    {
      if (f >= 0) 
      {
        y--;
        ddF_y += 2;
        f += ddF_y;
      }
      x++;
      ddF_x += 2;
      f += ddF_x;

      eglib_draw_circle_section(eglib, x, y, x0, y0, option);
    }
}

static void eglib_draw_disc_section(eglib_t *eglib, int16_t x, int16_t y, int16_t x0, int16_t y0, uint8_t option) PG_NOINLINE;

static void eglib_draw_disc_section(eglib_t *eglib, int16_t x, int16_t y, int16_t x0, int16_t y0, uint8_t option)
{
    /* upper right */
    if ( option & EGLIB_DRAW_UPPER_RIGHT )
    {
      eglib_DrawVLine(eglib, x0+x, y0-y, y);
      eglib_DrawVLine(eglib, x0+y, y0-x, x);
    }
    
    /* upper left */
    if ( option & EGLIB_DRAW_UPPER_LEFT )
    {
      eglib_DrawVLine(eglib, x0-x, y0-y, y);
      eglib_DrawVLine(eglib, x0-y, y0-x, x);
    }
    
    /* lower right */
    if ( option & EGLIB_DRAW_LOWER_RIGHT )
    {
      eglib_DrawVLine(eglib, x0+x, y0, y);
      eglib_DrawVLine(eglib, x0+y, y0, x);
    }
    
    /* lower left */
    if ( option & EGLIB_DRAW_LOWER_LEFT )
    {
      eglib_DrawVLine(eglib, x0-x, y0, y);
      eglib_DrawVLine(eglib, x0-y, y0, x);
    }
}



void eglib_DrawDisc(eglib_t *eglib, int16_t x0, int16_t y0, int16_t rad, uint8_t option)
{
  int16_t f;
  int16_t ddF_x;
  int16_t ddF_y;
  int16_t x;
  int16_t y;

  f = 1;
  f -= rad;
  ddF_x = 1;
  ddF_y = 0;
  ddF_y -= rad;
  ddF_y *= 2;
  x = 0;
  y = rad;

  eglib_draw_disc_section(eglib, x, y, x0, y0, option);
  
  while ( x < y )
  {
    if (f >= 0) 
    {
      y--;
      ddF_y += 2;
      f += ddF_y;
    }
    x++;
    ddF_x += 2;
    f += ddF_x;

    eglib_draw_disc_section(eglib, x, y, x0, y0, option);
  }
}



void eglib_DrawBitmap(
  eglib_t *eglib,
  coordinate_t x,
  coordinate_t y,
  const struct bitmap_t *bitmap
) {
  coordinate_t u, v;
  color_t black = {0x00, 0x00, 0x00};
  color_t white = {0xff, 0xff, 0xff};
  uint8_t *data_ptr;

  switch(bitmap->format) {
    case BITMAP_BW:
      for(v=0 ; v < bitmap->height ; v++)
        for(u=0 ; u < bitmap->width ; u++) {
          eglib_DrawPixelColor(
            eglib,
            x + u, y + v,
            get_bit(bitmap->data, (v * bitmap->width) + u) ? white : black
          );
        }
      break;
    case BITMAP_RGB24:
      data_ptr = bitmap->data;
      for(v=0 ; v < bitmap->height ; v++)
        for(u=0 ; u < bitmap->width ; u++) {
          color_t color;

          color.r = *data_ptr;
          data_ptr++;
          color.g = *data_ptr;
          data_ptr++;
          color.b = *data_ptr;
          data_ptr++;

          eglib_DrawPixelColor(eglib, x + u, y + v, color);
        }
      break;
  }
}

//
// Font
//

void eglib_SetFont(eglib_t *eglib, const struct font_t *font) {
  eglib->drawing.font = font;
}

bool eglib_AddUnicodeBlockToFont(
  struct font_t *font,
  const struct glyph_unicode_block_t *unicode_block
) {
  if(font->unicode_blocks_count == FONT_MAX_UNICODE_BLOCKS)
    return true;

  font->unicode_blocks[font->unicode_blocks_count] = unicode_block;
  font->unicode_blocks_count++;

  return false;
}

const struct glyph_t *eglib_GetGlyph(eglib_t *eglib, wchar_t unicode_char) {
  const struct font_t *font;

  font = eglib->drawing.font;

  for(int i = 0 ; i < font->unicode_blocks_count ; i++) {
    if(
      unicode_char >= (wchar_t)font->unicode_blocks[i]->charcode_start
      && unicode_char <= (wchar_t)font->unicode_blocks[i]->charcode_end
    ) {
      return font->unicode_blocks[i]->glyphs[unicode_char - font->unicode_blocks[i]->charcode_start];
    }
  }
  return NULL;
}

/*
struct glyph_t {
        uint8_t width : 7;   // Bitmap width
        uint8_t height : 7;  // Bitmap height.
        int8_t left : 6;     // Left padding before bitmap.
        uint8_t advance : 7; // Distance to increment the pen position after rendering this glyph.
        int8_t top;          // Distance from baseline to glyph's highest pixel.
        const uint8_t *data; // Bitmap data.
};

struct font_t {
        uint8_t pixel_size;   // Font pixel size
        int16_t ascent;       // The distance from the baseline to the highest or upper grid coordinate used to place an outline point
        int16_t descent;      // The distance from the baseline to the lowest grid coordinate used to place an outline point
        uint16_t line_space;  // The distance that must be placed between two lines of text
        const struct glyph_unicode_block_t *unicode_blocks[FONT_MAX_UNICODE_BLOCKS];   // Array of glyph unicode blocks
        uint8_t unicode_blocks_count;   // Number of ``unicode_blocks``
};
*/

void eglib_DrawGlyph(eglib_t* eglib, coordinate_t x, coordinate_t y, const struct glyph_t* glyph) {
    if (glyph == NULL)
        return;
    uint8_t* buffer = eglib->frame_buffer;
    int16_t ascent = eglib->drawing.font->ascent;
    int16_t descent = eglib->drawing.font->descent;
    int16_t ascheight = ascent - descent;
    int16_t alignment = -ascheight;      // FONT_BOTTOM
    int16_t head = ascent - glyph->top;  // empty space on top of the glyph
    int16_t left = glyph->left;          // empty space on the left of the glyph (might be negative)
                                 // ESP_LOGI("eglib_DrawGlyph 1", "gly width:%d adv:%d hei:%d head:%d asc:%d dec:%d", width, glyph->advance,
                                 // height, head, ascent, descent );

    if (eglib->drawing.font_origin == FONT_MIDDLE) {
        alignment = -ascheight / 2;  //  descent - (ascent+1) / 2;
    } else if (eglib->drawing.font_origin == FONT_TOP)
        alignment = 0;

    int16_t width = glyph->width;  // in non filled mode, only the glyph is rendered
    int16_t height = glyph->height;
    coordinate_t startcol = left;  // means first column of the glyph bitmap is rendered
    coordinate_t startrow = head;  // in non filled mode, the empty space on top of the glyph is not rendered
    if (eglib->drawing.filled_mode) {
        // render the whole bounding box of the glyph if filled mode is active
        // also render the trailing space of the glyph (advance - width) if any, to make sure the background is properly rendered
        // |    left         |    glyph width |   trailing space | non filled mode only renders the glyph width
        // +-----------------+----------------+------------------+
        // |           advance                                   | filled mode renders the whole advance
        // |                 + x_frame:=x
        // + x_frame:=x+left (no fill)
        width = glyph->advance;
        startcol = 0;  // in filled mode, the left padding is also rendered

        // +-  ascent                     --- (FONT_TOP y_frame:=y)
        // |     |   |
        // |     |  head
        // |     |   |   |---|-- glyph width
        // |     |   +-- ,°°°.            -+- (FONT_MIDDLE y_frame:=y-(ascent-descent)/2)
        // |     |  top  .   ;             |
        // +--baseline----°°°---------  glyph height
        // |     |          /              |
        // +  descent     °° (negative)   -+- (FONT_BOTTOM y_frame:=y-(ascent-descent))
        // |     |
        // |  line_space
        // +  ...
        height = ascheight;
        startrow = 0;  // in filled mode, the whole height of the font is rendered, so start from the top of the bounding box
    }
    // ESP_LOGI("eglib_DrawGlyph 1.3", "left: %d width:%d adv: %d ashei: %d ghei:%d, gtop:%d", glyph->left, glyph->width, glyph->advance,
    // ascheight, glyph->height, glyph->top);

    // respect the clipping area
    if (x + startcol < eglib->drawing.clip_xmin) {
        width -= eglib->drawing.clip_xmin - (x + startcol);
        startcol = eglib->drawing.clip_xmin - x;
    } else if (x + startcol >= eglib->drawing.clip_xmax) {
        return;  // glyph is off clip area
    }
    if (x + startcol + width >= eglib->drawing.clip_xmax) {
        width = eglib->drawing.clip_xmax - (x + startcol);
    } else if (x + startcol + width < eglib->drawing.clip_xmin) {
        return;  // glyph is off clip area
    }
    // check vertical clipping
    if (y + alignment + startrow < eglib->drawing.clip_ymin) {
        height -= eglib->drawing.clip_ymin - (y + alignment + startrow);
        startrow = eglib->drawing.clip_ymin - (y + alignment);
    } else if (y + alignment + startrow >= eglib->drawing.clip_ymax) {
        return;  // glyph is off clip area
    }
    if (y + alignment + startrow + height >= eglib->drawing.clip_ymax) {
        height = eglib->drawing.clip_ymax - (y + alignment + startrow);
    } else if (y + alignment + startrow + height < eglib->drawing.clip_ymin) {
        return;  // glyph is off clip area
    }

    if (width <= 0 || height <= 0)
        return;
    // the minimal bounding box is now defined by startcol, startrow, width and height
    // ESP_LOGI("eglib_DrawGlyph 1.5", "startcol:%d startrow:%d width:%d height:%d", startcol, startrow, width, height );

    uint8_t fg[EGLIB_PIXEL_BYTES], bg[EGLIB_PIXEL_BYTES];
    eglib_PackPixel(fg, eglib->drawing.color_index[0]);
    eglib_PackPixel(bg, eglib->drawing.color_index[1]);
    const uint16_t fg16 = (fg[0] << 8) | fg[1];
    const uint8_t bpp = eglib->drawing.font->bits_per_pixel;
    const bool buffered = eglib->do_buffer;
    const coordinate_t glyph_width = glyph->width, glyph_height = glyph->height;
    int pos3 = 0;
    for (coordinate_t v1 = startrow; v1 < (height + startrow); v1++) {
        int16_t screen_y = y + alignment + v1;
        coordinate_t v = v1 - head;  // glyph access coordinate
        if (buffered) {
            buffer = buffer_at(eglib, x + startcol, screen_y);
            pos3 = 0;
        }
        for (coordinate_t u1 = startcol; u1 < (width + startcol); u1++) {
            int16_t u = u1 - left;  // glyph access coordinate
            if (!buffered)
                eglib_CopyPixel(buffer + pos3, bg);  // preinitialize with background
            if ((u < glyph_width) && (v < glyph_height) && u >= 0 && v >= 0) {
                if (bpp == 4) {
                    // blended over the buffer, or over the background just written without buffering
                    put_alpha(buffer + pos3, fg16, (get_nibble(glyph, u, v) * 32 + 7) / 15);
                }
                else if (bpp == 2) {
                    put_alpha(buffer + pos3, fg16, (get_crumb(glyph, u, v) * 32 + 1) / 3);
                }
                else if (get_bit2(glyph, u, v)) {
                    eglib_CopyPixel(buffer + pos3, fg);
                }
            }
            pos3 += EGLIB_PIXEL_BYTES;
        }
        // line[width] = 0;
        // ESP_LOGI("Bitmap","L-%02d: %s", v1, line);   // debug bitmap
    }

    if (!eglib->do_buffer) {
        eglib->display.driver->send_buffer(eglib, buffer, x + startcol, y + alignment + startrow, width, height);
    }
    // eglib_SetIndexColor(eglib, 0, 255, 0, 0);
    // eglib_DrawLine(eglib, x-1, y, x+1, y);
    // eglib_DrawFrame(eglib, x+startcol-1, y+alignment+startrow-1, width+1, height+1);
}

#define MISSING_GLYPH_ADVANCE eglib->drawing.font->pixel_size

size_t draw_missing_glyph(eglib_t *eglib, wchar_t w, coordinate_t x, coordinate_t y);

size_t draw_missing_glyph(eglib_t *eglib, wchar_t w, coordinate_t x, coordinate_t y) {
  if( w == 0x0a || w == 0x0d ) // no reason to draw CR/LF
	  return 0;
  const struct font_t *font;
  coordinate_t box_x, box_y, box_width, box_height;

  font = eglib->drawing.font;

  box_x = x;
  box_y = y - font->ascent;
  box_width = MISSING_GLYPH_ADVANCE;
  box_height = font->ascent - font->descent;

  eglib_DrawFrame(eglib, box_x, box_y, box_width, box_height);
  eglib_DrawLine(eglib, box_x, box_y, box_x + box_width, box_y + box_height);
  eglib_DrawLine(eglib, box_x, box_y + box_height, box_x + box_width, box_y);
  return MISSING_GLYPH_ADVANCE;
}

size_t eglib_DrawWChar(eglib_t *eglib, coordinate_t x, coordinate_t y, wchar_t unicode_char) {
  const struct glyph_t *glyph;
  glyph = eglib_GetGlyph(eglib, unicode_char);
  if(glyph != NULL) {
    eglib_DrawGlyph(eglib, x, y, glyph);
    return glyph->advance;
  } else {
    return draw_missing_glyph(eglib, unicode_char, x, y);
  }
}


#define isutf(c) (((c)&0xC0)!=0x80)

static wchar_t utf8_nextchar(const char *utf8_text, uint16_t *index) {
    wchar_t c;
    int length;
    static const uint32_t offsets_from_utf8[] = {
        0x00000000UL, 0x00003080UL, 0x000E2080UL,
        0x03C82080UL, 0xFA082080UL, 0x82082080UL
    };

    c = 0;
    length = 0;

    do {
        c <<= 6;
        c += (uint8_t)utf8_text[(*index)++];
        length++;
    } while (utf8_text[*index] && !isutf(utf8_text[*index]));
    c -= offsets_from_utf8[length-1];

    return c;
}

size_t eglib_DrawText(eglib_t *eglib, coordinate_t x, coordinate_t y, const char *utf8_text) {
  const struct glyph_t *glyph;
  // ESP_LOGI( "DrawText()",">%s<  X:%d Y:%d",utf8_text, x,y );
  size_t total_advance = 0;
  for(uint16_t index=0 ; utf8_text[index] ; ) {
	wchar_t w = utf8_nextchar(utf8_text, &index);
    glyph = eglib_GetGlyph(eglib, w );
    if(glyph == NULL) {
      const size_t advance = draw_missing_glyph(eglib, w, x, y);
      x += advance;
      total_advance += advance;
    } else {
      eglib_DrawGlyph(eglib, x, y, glyph);
      x += glyph->advance;
      total_advance += glyph->advance;
    }
  }
  return total_advance;
}

coordinate_t eglib_GetCharWidth(eglib_t *eglib, const char c) {
  const struct glyph_t *glyph;
  glyph = eglib_GetGlyph(eglib, c );
  if(glyph == NULL){
    return eglib->drawing.font->pixel_size;
  }
  else{
    return glyph->advance;
  }
}

coordinate_t eglib_GetTextWidth(eglib_t *eglib, const char *utf8_text) {
  // ESP_LOGI( "getWidth",">%s<",utf8_text );
  coordinate_t width;
  width = 0;
  for(uint16_t index=0 ; utf8_text[index]; ) {
    const struct glyph_t *glyph;
    glyph = eglib_GetGlyph(eglib, utf8_nextchar(utf8_text, &index));
    if(glyph == NULL){
      width += eglib->drawing.font->pixel_size;
      // ESP_LOGI( "getWidth","NULL Glyph W: %c, w:%d", utf8_text[index], eglib->drawing.font->pixel_size  );
    }
    else{
    	// ESP_LOGI( "getWidth","Glyph W: %c, w:%d", utf8_text[index], glyph->advance  );
      width += glyph->advance;
    }
  }
  // ESP_LOGI( "getWidth","RET: w:%d", width );
  return width;
}

coordinate_t eglib_IdxToTextWidth(eglib_t *eglib, const char *utf8_text, coordinate_t width_limit) {
  coordinate_t width = 0;
  for(uint16_t index=0 ; utf8_text[index]; ) {
    const struct glyph_t *glyph;
    const uint16_t start = index; // byte index of the character
    glyph = eglib_GetGlyph(eglib, utf8_nextchar(utf8_text, &index));
    if(glyph == NULL){
      width += eglib->drawing.font->pixel_size;
    }
    else{
      width += glyph->advance;
    }
    if ( width > width_limit ) {
      return start;
    }
  }
  return 0;
}

void eglib_setFilledMode(eglib_t *eglib, bool fill ) {
	eglib->drawing.filled_mode = fill;
};

void eglib_setFontOrigin( eglib_t *eglib, e_font_origin origin ) {
	eglib->drawing.font_origin = origin;
};

void eglib_setScrollMargins( eglib_t *eglib, coordinate_t top, coordinate_t bottom ){
	eglib->display.driver->set_scroll_margins( eglib, top, bottom );
};

void eglib_scrollScreen( eglib_t *eglib, coordinate_t num_lines ){
	eglib->display.driver->scroll( eglib, num_lines );
};


