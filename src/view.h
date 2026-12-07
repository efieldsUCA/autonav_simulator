#pragma once
#include "raylib.h"

// Converts between world coordinates (meters, y up, standard math frame)
// and screen coordinates (pixels, y down, raylib frame).
struct View {
    float pxPerMeter;
    float screenHeight;

    Vector2 toScreen(float x, float y) const {
        return { x * pxPerMeter, screenHeight - y * pxPerMeter };
    }

    Vector2 toWorld(Vector2 screen) const {
        return { screen.x / pxPerMeter, (screenHeight - screen.y) / pxPerMeter };
    }
};
