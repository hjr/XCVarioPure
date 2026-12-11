#include "Compositor.h"

#include "element/ScreenElement.h"

#include <algorithm>


Compositor::Compositor(Canvas &canvas, BoundingBox screen, int max_tile_pixels) :
    _canvas(canvas),
    _screen(screen),
    _max_tile_pixels(max_tile_pixels)
{
}

void Compositor::add(ScreenElement *e)
{
    if (e->_compositor) {
        e->_compositor->remove(e);
    }
    if (_nr_layers >= MAX_LAYERS) {
        return;
    }
    _layers[_nr_layers++] = e;
    e->_compositor = this;
    e->attached(true);
    if (e->isVisible()) {
        damage(e->getBoundingBox());
    }
}

void Compositor::remove(ScreenElement *e)
{
    for (int i = 0; i < _nr_layers; i++) {
        if (_layers[i] == e) {
            std::copy(_layers + i + 1, _layers + _nr_layers, _layers + i);
            _nr_layers--;
            e->_compositor = nullptr;
            if (e->isVisible()) {
                damage(e->getBoundingBox());
            }
            e->attached(false);
            return;
        }
    }
}

void Compositor::clear()
{
    while (_nr_layers > 0) {
        ScreenElement *e = _layers[--_nr_layers];
        e->_compositor = nullptr;
        e->attached(false);
    }
    _nr_damage = 0;
}

// Merge with an entry when painting the union costs no more than painting both apart,
// on a full list with the entry whose union costs least extra.
void Compositor::damage(const BoundingBox &area)
{
    BoundingBox box = area.intersection(_screen);
    if (box.isEmpty()) {
        return;
    }
    for (int i = 0; i < _nr_damage; i++) {
        BoundingBox u = _damage[i].unite(box);
        if (cost(u) <= cost(_damage[i]) + cost(box)) {
            dropDamage(i);
            damage(u);
            return;
        }
    }
    if (_nr_damage < MAX_DAMAGE) {
        _damage[_nr_damage++] = box;
        return;
    }
    int best = 0;
    int best_growth = INT32_MAX;
    for (int i = 0; i < _nr_damage; i++) {
        int growth = cost(_damage[i].unite(box)) - cost(_damage[i]);
        if (growth < best_growth) {
            best_growth = growth;
            best = i;
        }
    }
    BoundingBox u = _damage[best].unite(box);
    dropDamage(best);
    damage(u);
}

void Compositor::dropDamage(int i)
{
    _damage[i] = _damage[--_nr_damage];
}

int16_t Compositor::tileRows(const BoundingBox &area) const
{
    return std::max(1, std::min<int>(area.size.y, _max_tile_pixels / area.size.x));
}

int Compositor::cost(const BoundingBox &area) const
{
    const int16_t rows = tileRows(area);
    return (area.size.y + rows - 1) / rows * TILE_OVERHEAD_PIXELS + area.area();
}

void Compositor::flush()
{
    while (_nr_damage > 0) {
        BoundingBox area = _damage[--_nr_damage];
        paintArea(area);
    }
}

void Compositor::paintArea(const BoundingBox &area)
{
    const int16_t rows = tileRows(area);
    for (int16_t y = area.origin.y; y < area.bottom(); y += rows) {
        paintTile(BoundingBox(area.origin.x, y, area.size.x, std::min<int>(rows, area.bottom() - y)));
    }
}

void Compositor::paintTile(const BoundingBox &tile)
{
    if (!_canvas.begin(tile)) {
        return;
    }
    for (int i = 0; i < _nr_layers; i++) {
        const ScreenElement *e = _layers[i];
        if (e->isVisible() && e->getBoundingBox().intersects(tile)) {
            e->paint(tile);
        }
    }
    _canvas.end();
}
