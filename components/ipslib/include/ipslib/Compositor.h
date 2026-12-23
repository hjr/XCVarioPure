#pragma once

#include "Geometry.h"

#include <cstdint>

class Layer;

// where the compositor paints a tile: an off-screen area, filled with the background, that is sent to the display at the end
class TileCanvas
{
public:
    virtual ~TileCanvas() = default;
    virtual bool beginTile(const BoundingBox &area) = 0;
    virtual void endTile() = 0;
};

// Stacks layers, the first one at the bottom. A change damages the old and the new area of a layer. On flush every damaged area is
// repainted in tiles that fit the canvas: background first, then each layer that intersects
// the tile, back to front.
class Compositor
{
public:
    static constexpr int MAX_LAYERS = 32;
    static constexpr int MAX_DAMAGE = 16;
    // measured on the device: a tile costs about 420 us plus 1.9 us per pixel
    static constexpr int TILE_OVERHEAD_PIXELS = 220;

    Compositor(TileCanvas &canvas, BoundingBox screen, int max_tile_pixels);

    void add(Layer *l);
    void remove(Layer *l);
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

    TileCanvas &_canvas;
    const BoundingBox _screen;
    const int _max_tile_pixels;
    Layer *_layers[MAX_LAYERS] = {};
    int _nr_layers = 0;
    BoundingBox _damage[MAX_DAMAGE];
    int _nr_damage = 0;
};
