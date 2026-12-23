#pragma once

#include "Geometry.h"

class Compositor;

// Something visible within its bounds. Registered with a compositor it paints its current state on request, it never erases.
// Any change of what it shows is reported as damage, so the compositor repaints that area.
class Layer
{
    friend class Compositor;

public:
    Layer() = default;
    explicit Layer(const BoundingBox &bounds) : _bbox(bounds) {}
    Layer(const Layer &) = delete;
    Layer &operator=(const Layer &) = delete;
    virtual ~Layer();

    const BoundingBox &getBoundingBox() const { return _bbox; }
    void setBounds(const BoundingBox &b);
    // the old and the new area are repainted, also when the area stays
    void redrawAt(const BoundingBox &b);
    void damage(const BoundingBox &area) const;
    void invalidate() const { damage(_bbox); }
    void setVisible(bool v);
    bool isVisible() const { return _visible; }
    bool isAttached() const { return _compositor != nullptr; }

    virtual void paint(const BoundingBox &area) const {}
    virtual void attached(bool on) {}

protected:
    BoundingBox _bbox;

private:
    Compositor *_compositor = nullptr;
    bool _visible = true;
};
