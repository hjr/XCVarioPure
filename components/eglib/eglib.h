#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "eglib/types.h"
#include "eglib/drawing.h"

#include <string.h>

#define EGLIB_FRAMEBUFFER_SIZE 14000
#define EGLIB_PIXEL_BYTES 2

// RGB565 with the high byte first, as the ILI9341 takes it in 16 bit mode
static inline void eglib_PackPixel(uint8_t *p, color_t c) {
    p[0] = (c.r & 0xf8) | (c.g >> 5);
    p[1] = ((c.g & 0x1c) << 3) | (c.b >> 3);
}

static inline void eglib_CopyPixel(uint8_t *dst, const uint8_t *src) {
    dst[0] = src[0];
    dst[1] = src[1];
}

// n pixels of one color in a row, copied in doubling blocks
static inline void eglib_FillPixels(uint8_t *p, color_t c, int n) {
    if (n <= 0) {
        return;
    }
    eglib_PackPixel(p, c);
    if (n <= 8) {
        for (int i = 1; i < n; i++)
            eglib_CopyPixel(p + i * EGLIB_PIXEL_BYTES, p);
        return;
    }
    for (int done = 1; done < n; ) {
        const int k = done < n - done ? done : n - done;
        memcpy(p + done * EGLIB_PIXEL_BYTES, p, k * EGLIB_PIXEL_BYTES);
        done += k;
    }
}

/**
 * These functions initialize :c:type:`eglib_t` and control sleep status of
 * the hardware.
 */

struct _eglib_struct {
	struct {
		const hal_t *driver;
		void *config_ptr;
		// Set in between hal_begin and hal_end
		bool comm_active : 1;
		// Whether hal_t send() must send slave address for I2C
		// uint8_t i2c_send_slave_addr : 2;
	} hal;

	struct {
		const display_t *driver;
		void *config_ptr;
		bool refreshing : 1;
	} display;
    bool do_buffer : 1; // whether to use the buffer for drawing, or write directly to display
	drawing_t drawing;
    uint8_t *frame_buffer;
};

/**
 * Initializer for :c:type:`eglib_t`. The given HAL driver must be of a bus that
 * the display driver supports.
 *
 * :param eglib: Pointer to :c:type:`eglib_t` to be initialized.
 * :param hal_driver: Pointer to the :doc:`HAL driver<hal/index>` (:c:type:`hal_t`) to use.
 * :param hal_driver_config_ptr: Pointer to the HAL driver configuration.
 *   Please refer each HAL driver documentation for details.
 * :param display_driver: Pointer to the :doc:`display driver<display/index>` (:c:type:`display_t`) to use.
 * :param display_config_ptr: Pointer to the display driver configuration.
 *   Please refer each display driver documentation for details.
 *
 * :See also: :c:func:`eglib_Init_FrameBuffer`.
 */
void eglib_Init(
	eglib_t *eglib,
	const hal_t *hal_driver,
	void *hal_driver_config_ptr,
	const display_t *display_driver,
	void *display_config_ptr
);

/** Puts both HAL and display to sleep. See :c:func:`eglib_SleepOut`. */
void eglib_SleepIn(eglib_t *eglib);

/** Takes both HAL and display out of sleep. See :c:func:`eglib_SleepIn` */
void eglib_SleepOut(eglib_t *eglib);

// Define scroll area, usually there is some space for a footer (bottom) or a header (top) on the screen to indicate what's inside
void eglib_setScrollMargins( eglib_t *eglib, coordinate_t top, coordinate_t bottom );

// scroll by number of lines (pixels)
void eglib_scrollScreen( eglib_t *eglib, coordinate_t num_lines );

#ifdef __cplusplus
}
#endif
