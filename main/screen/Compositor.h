#pragma once

#include "IpsDisplay.h"

#include <cstdint>

class ScreenElement;

// where the compositor paints a tile: an off-screen area that is sent to the display at the end
class Canvas
{
public:
    virtual ~Canvas() = default;
    virtual bool begin(const BoundingBox &tile) = 0;
    virtual void end() = 0;
};

// Screen elements register their area as layers, the first one at the bottom.
// A change damages the old and the new area of an element. On flush every damaged area is
// repainted in tiles that fit the canvas: background first, then each layer that intersects
// the tile, back to front.
class Compositor
{
public:
    static constexpr int MAX_LAYERS = 32;
    static constexpr int MAX_DAMAGE = 16;
    // measured on the device: a tile costs about 420 us plus 1.9 us per pixel
    static constexpr int TILE_OVERHEAD_PIXELS = 220;

    Compositor(Canvas &canvas, BoundingBox screen, int max_tile_pixels);

    void add(ScreenElement *e);
    void remove(ScreenElement *e);
    void clear();
    bool isEmpty() const { return _nr_layers == 0; }

    void damage(const BoundingBox &area);
    void invalidateAll() { damage(_screen); }
    void flush();

    int damageCount() const { return _nr_damage; }
    const BoundingBox &damageAt(int i) const { return _damage[i]; }

private:
    void dropDamage(int i);
    int16_t tileRows(const BoundingBox &area) const;
    int cost(const BoundingBox &area) const;
    void paintArea(const BoundingBox &area);
    void paintTile(const BoundingBox &tile);

    Canvas &_canvas;
    const BoundingBox _screen;
    const int _max_tile_pixels;
    ScreenElement *_layers[MAX_LAYERS] = {};
    int _nr_layers = 0;
    BoundingBox _damage[MAX_DAMAGE];
    int _nr_damage = 0;
};
