// The compositor repaints exactly the damaged areas: in tiles that fit the buffer, background first,
// then the visible layers that intersect a tile, back to front.
#include "screen/Compositor.h"
#include "screen/element/ScreenElement.h"
#include "test_util.h"

#include <cstdio>
#include <vector>

namespace {

constexpr int16_t W = 240;
constexpr int16_t H = 320;
constexpr int MAX_TILE = 14000 / 2;

struct Painted {
    int id;
    BoundingBox area;
};

std::vector<BoundingBox> tiles;
std::vector<Painted> painted;
bool tile_too_big = false;

class RecordingCanvas : public Canvas
{
public:
    bool begin(const BoundingBox &tile) override {
        tile_too_big |= tile.area() > MAX_TILE;
        tiles.push_back(tile);
        return true;
    }
    void end() override {}
};

class Layer : public ScreenElement
{
public:
    Layer(int id, BoundingBox box) : ScreenElement(box.origin.x, box.origin.y), _id(id) { _bbox = box; }
    void paint(const BoundingBox &area) const override { painted.push_back({_id, area}); }
    void attached(bool on) override { _attached = on; }
    int _id;
    bool _attached = false;
};

void reset()
{
    tiles.clear();
    painted.clear();
    tile_too_big = false;
}

// how often each pixel of the screen was in a painted tile
std::vector<int> coverage()
{
    std::vector<int> c(W * H, 0);
    for (const BoundingBox &t : tiles) {
        for (int y = t.origin.y; y < t.bottom(); ++y) {
            for (int x = t.origin.x; x < t.right(); ++x) {
                c[y * W + x]++;
            }
        }
    }
    return c;
}

bool covered(const std::vector<int> &c, const BoundingBox &b)
{
    for (int y = b.origin.y; y < b.bottom(); ++y) {
        for (int x = b.origin.x; x < b.right(); ++x) {
            if (c[y * W + x] == 0) {
                return false;
            }
        }
    }
    return true;
}

int paintedCount(int id)
{
    int n = 0;
    for (const Painted &p : painted) {
        n += p.id == id;
    }
    return n;
}

RecordingCanvas canvas;
const BoundingBox SCREEN(0, 0, W, H);

void testWholeScreen()
{
    reset();
    Compositor c(canvas, SCREEN, MAX_TILE);
    Layer back(1, SCREEN);
    c.add(&back);
    c.invalidateAll();
    c.flush();
    const std::vector<int> cov = coverage();
    bool once = true;
    for (int n : cov) {
        once &= n == 1;
    }
    check(once, "the whole screen is painted exactly once");
    check(!tile_too_big, "every tile fits the buffer");
    check(paintedCount(1) == (int)tiles.size(), "the background layer paints into every tile");
    check(c.damageCount() == 0, "nothing is left to paint after the flush");
}

void testOnlyIntersectingLayersInOrder()
{
    Compositor c(canvas, SCREEN, MAX_TILE);
    Layer back(1, SCREEN);
    Layer needle(2, BoundingBox(100, 100, 30, 30));
    Layer far(3, BoundingBox(10, 280, 40, 20));
    Layer top(4, BoundingBox(110, 110, 50, 50));
    c.add(&back);
    c.add(&needle);
    c.add(&far);
    c.add(&top);
    c.flush();
    reset();

    needle.invalidate();
    c.flush();
    bool order = !painted.empty();
    int last = 0;
    for (const Painted &p : painted) {
        order &= p.id >= last || p.id == 1;
        last = p.id;
    }
    check(paintedCount(3) == 0, "a layer outside the damage is not painted");
    check(paintedCount(1) > 0 && paintedCount(2) > 0 && paintedCount(4) > 0, "the layers under and over the damage are painted");
    check(order, "the layers paint back to front");
    bool area_is_tile = true;
    for (const Painted &p : painted) {
        bool found = false;
        for (const BoundingBox &t : tiles) {
            found |= t == p.area;
        }
        area_is_tile &= found;
    }
    check(area_is_tile, "a layer paints with the tile as its area");
    check(covered(coverage(), needle.getBoundingBox()), "the damaged area is repainted");
    int pixels = 0;
    for (const BoundingBox &t : tiles) {
        pixels += t.area();
    }
    check(pixels == needle.getBoundingBox().area(), "only the damaged area is repainted");
}

void testMoveDamagesOldAndNew()
{
    Compositor c(canvas, SCREEN, MAX_TILE);
    Layer needle(2, BoundingBox(20, 20, 10, 10));
    c.add(&needle);
    c.flush();
    reset();

    const BoundingBox from = needle.getBoundingBox();
    const BoundingBox to(200, 300, 10, 10);
    needle.setBounds(to);
    check(c.damageCount() == 2, "a far move damages two areas");
    c.flush();
    const std::vector<int> cov = coverage();
    check(covered(cov, from) && covered(cov, to), "a move repaints the old and the new area");

    reset();
    needle.setBounds(BoundingBox(205, 302, 10, 10));
    check(c.damageCount() == 1, "a short move damages one merged area");
    c.flush();
    check(covered(coverage(), to), "a short move repaints the old area");
}

void testMerging()
{
    Compositor c(canvas, SCREEN, MAX_TILE);
    c.damage(BoundingBox(10, 10, 20, 20));
    c.damage(BoundingBox(15, 15, 5, 5));
    check(c.damageCount() == 1 && c.damageAt(0) == BoundingBox(10, 10, 20, 20), "a contained damage is absorbed");
    c.damage(BoundingBox(20, 10, 20, 20));
    check(c.damageCount() == 1 && c.damageAt(0) == BoundingBox(10, 10, 30, 20), "an overlapping damage merges");
    c.damage(BoundingBox(200, 300, 5, 5));
    check(c.damageCount() == 2, "a distant damage stays apart");
    c.damage(BoundingBox(-10, 310, 30, 30));
    check(c.damageCount() == 3 && c.damageAt(2) == BoundingBox(0, 310, 20, 10), "a damage is clipped to the screen");
    c.damage(BoundingBox(300, 10, 5, 5));
    check(c.damageCount() == 3, "a damage off the screen is dropped");
    c.damage(BoundingBox(100, 100, 8, 8));
    c.damage(BoundingBox(120, 104, 8, 8));
    check(c.damageCount() == 4 && c.damageAt(3) == BoundingBox(100, 100, 28, 12), "nearby small damages share one tile");
    reset();
    c.flush();
}

void testOverflow()
{
    reset();
    Compositor c(canvas, SCREEN, MAX_TILE);
    std::vector<BoundingBox> boxes;
    for (int i = 0; i < Compositor::MAX_DAMAGE + 4; ++i) {
        boxes.push_back(BoundingBox((i % 5) * 48, (i / 5) * 64, 4, 4));
        c.damage(boxes.back());
    }
    check(c.damageCount() <= Compositor::MAX_DAMAGE, "the damage list does not overflow");
    c.flush();
    const std::vector<int> cov = coverage();
    bool all = true;
    for (const BoundingBox &b : boxes) {
        all &= covered(cov, b);
    }
    check(all, "every damage is repainted after an overflow");
    check(!tile_too_big, "every tile fits the buffer after an overflow");
}

void testVisibilityAndRemoval()
{
    Compositor c(canvas, SCREEN, MAX_TILE);
    Layer back(1, SCREEN);
    Layer rose(2, BoundingBox(50, 50, 40, 40));
    c.add(&back);
    c.add(&rose);
    c.flush();
    reset();

    rose.setVisible(false);
    check(c.damageCount() == 1, "hiding a layer damages its area");
    c.flush();
    check(paintedCount(2) == 0 && covered(coverage(), rose.getBoundingBox()), "a hidden layer is painted over, not painted");
    reset();
    rose.invalidate();
    check(c.damageCount() == 0, "a hidden layer does not damage");
    rose.setVisible(true);
    c.flush();
    check(paintedCount(2) > 0, "a shown layer is painted again");

    reset();
    {
        Layer gone(3, BoundingBox(100, 100, 10, 10));
        c.add(&gone);
        c.flush();
        reset();
    }
    check(c.damageCount() == 1, "a deleted layer damages its area");
    c.flush();
    check(paintedCount(3) == 0, "a deleted layer is not painted");

    reset();
    c.clear();
    check(c.isEmpty() && !back._attached && !rose._attached && !rose.isAttached(), "clear detaches every layer");
    rose.invalidate();
    check(c.damageCount() == 0, "a detached layer does not damage");
    c.add(&rose);
    check(rose._attached && c.damageCount() == 1, "adding a layer attaches it and damages its area");
    c.clear();
}

}

int main()
{
    testWholeScreen();
    testOnlyIntersectingLayersInOrder();
    testMoveDamagesOldAndNew();
    testMerging();
    testOverflow();
    testVisibilityAndRemoval();
    std::printf("%d failure(s)\n", failures);
    return failures;
}
