#include "ipslib/Layer.h"

#include "ipslib/Compositor.h"

Layer::~Layer()
{
    if (_compositor) {
        _compositor->remove(this);
    }
}

void Layer::setBounds(const BoundingBox &b)
{
    if (b == _bbox) {
        return;
    }
    invalidate();
    _bbox = b;
    invalidate();
}

void Layer::redrawAt(const BoundingBox &b)
{
    if (b == _bbox) {
        invalidate();
    }
    else {
        setBounds(b);
    }
}

void Layer::damage(const BoundingBox &area) const
{
    if (_compositor && _visible) {
        _compositor->damage(area.intersection(_bbox));
    }
}

void Layer::setVisible(bool v)
{
    if (v == _visible) {
        return;
    }
    if (_visible) {
        invalidate();
    }
    _visible = v;
    invalidate();
}
