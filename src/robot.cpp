#include "robot.h"
#include <algorithm>
#include <cmath>

namespace {

constexpr float kPi = 3.14159265358979f;

float wrapAngle(float a) {
    while (a > kPi) a -= 2.0f * kPi;
    while (a < -kPi) a += 2.0f * kPi;
    return a;
}

// Blend two colors, t from 0 to 1
Color lerpColor(Color a, Color b, float t) {
    auto mix = [t](unsigned char x, unsigned char y) {
        return (unsigned char)(x + (y - x) * t);
    };
    return { mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), 255 };
}

// Move `current` toward `target` by at most `maxStep`.
float approach(float current, float target, float maxStep) {
    float diff = target - current;
    if (std::fabs(diff) <= maxStep) return target;
    return current + (diff > 0 ? maxStep : -maxStep);
}

}  // namespace

Robot::Robot(float x, float y, float theta) {
    reset(x, y, theta);
}

void Robot::reset(float x, float y, float theta) {
    pose_ = { x, y, theta };
    vL_ = vR_ = vLTarget_ = vRTarget_ = 0.0f;
    trail_.clear();
}

void Robot::setCommand(float v, float omega) {
    // Inverse kinematics: body velocity -> wheel speeds
    float vL = v - omega * kWheelBase / 2.0f;
    float vR = v + omega * kWheelBase / 2.0f;
    setWheelTargets(vL, vR);
}

void Robot::setWheelTargets(float vLeft, float vRight) {
    // If either wheel exceeds its limit, scale both down equally
    // so the robot keeps the same curvature instead of distorting the path.
    float biggest = std::max(std::fabs(vLeft), std::fabs(vRight));
    if (biggest > kMaxWheelSpeed) {
        float scale = kMaxWheelSpeed / biggest;
        vLeft *= scale;
        vRight *= scale;
    }
    vLTarget_ = vLeft;
    vRTarget_ = vRight;
}

float Robot::linearVelocity() const {
    return (vR_ + vL_) / 2.0f;
}

float Robot::angularVelocity() const {
    return (vR_ - vL_) / kWheelBase;
}

void Robot::update(float dt) {
    // Motor model: wheels can't change speed instantly
    float maxStep = kMaxWheelAccel * dt;
    vL_ = approach(vL_, vLTarget_, maxStep);
    vR_ = approach(vR_, vRTarget_, maxStep);

    // Forward kinematics: wheel speeds -> body motion
    float v = linearVelocity();
    float omega = angularVelocity();

    // Midpoint integration: use the heading halfway through the step
    float midTheta = pose_.theta + omega * dt / 2.0f;
    pose_.x += v * std::cos(midTheta) * dt;
    pose_.y += v * std::sin(midTheta) * dt;
    pose_.theta = wrapAngle(pose_.theta + omega * dt);

    // Record the path every 0.05 s
    trailTimer_ += dt;
    if (trailTimer_ >= 0.05f) {
        trailTimer_ = 0.0f;
        trail_.push_back({ pose_.x, pose_.y });
        if (trail_.size() > 2000) trail_.erase(trail_.begin());
    }
}

void Robot::draw(const View& view) const {
    // Trail
    for (size_t i = 1; i < trail_.size(); ++i) {
        Vector2 a = view.toScreen(trail_[i - 1].x, trail_[i - 1].y);
        Vector2 b = view.toScreen(trail_[i].x, trail_[i].y);
        DrawLineV(a, b, Fade(SKYBLUE, 0.6f));
    }

    float c = std::cos(pose_.theta);
    float s = std::sin(pose_.theta);
    float r = kRadius * view.pxPerMeter;

    // Body
    Vector2 center = view.toScreen(pose_.x, pose_.y);
    DrawCircleV(center, r, DARKBLUE);

    // Wheels: small rectangles on each side, colored by speed
    float half = kWheelBase / 2.0f;
    float wheelLen = 0.12f, wheelW = 0.04f;
    struct { float side; float speed; } wheels[2] = { { +1.0f, vL_ }, { -1.0f, vR_ } };
    for (auto& w : wheels) {
        // Left wheel is at +y in the robot frame, right wheel at -y
        float wx = pose_.x - s * half * w.side;
        float wy = pose_.y + c * half * w.side;
        Vector2 wc = view.toScreen(wx, wy);
        Rectangle rect = { wc.x, wc.y, wheelLen * view.pxPerMeter, wheelW * view.pxPerMeter };
        Vector2 origin = { rect.width / 2.0f, rect.height / 2.0f };
        float t = std::min(std::fabs(w.speed) / kMaxWheelSpeed, 1.0f);
        Color col = w.speed >= 0 ? lerpColor(GRAY, GREEN, t) : lerpColor(GRAY, RED, t);
        // Screen y is flipped, so rotation is negated
        DrawRectanglePro(rect, origin, -pose_.theta * RAD2DEG, col);
    }

    // Heading line
    Vector2 nose = view.toScreen(pose_.x + c * kRadius * 1.4f, pose_.y + s * kRadius * 1.4f);
    DrawLineEx(center, nose, 3.0f, RED);
}
