#pragma once
#include "raylib.h"
#include "view.h"
#include <vector>

// Robot position and heading in the world frame.
struct Pose {
    float x;      // meters
    float y;      // meters
    float theta;  // radians, 0 = facing +x, counterclockwise positive
};

// Differential-drive robot: two independently driven wheels on a shared axle.
// You command wheel speeds; the body motion comes from the kinematics.
class Robot {
public:
    Robot(float x, float y, float theta);

    // Command the body directly (forward speed, turn rate).
    // Converted to wheel speeds with inverse kinematics.
    void setCommand(float v, float omega);

    // Command each wheel directly (m/s).
    void setWheelTargets(float vLeft, float vRight);

    // Advance the simulation by dt seconds.
    void update(float dt);

    void draw(const View& view) const;
    void reset(float x, float y, float theta);

    const Pose& pose() const { return pose_; }
    float leftSpeed() const { return vL_; }
    float rightSpeed() const { return vR_; }
    float leftTarget() const { return vLTarget_; }
    float rightTarget() const { return vRTarget_; }
    float linearVelocity() const;
    float angularVelocity() const;

    // Physical parameters
    static constexpr float kWheelBase = 0.30f;     // distance between wheels (m)
    static constexpr float kRadius = 0.20f;        // body radius for drawing (m)
    static constexpr float kMaxWheelSpeed = 1.0f;  // m/s
    static constexpr float kMaxWheelAccel = 2.0f;  // m/s^2, simple motor model

private:
    Pose pose_;
    float vL_ = 0.0f, vR_ = 0.0f;              // actual wheel speeds
    float vLTarget_ = 0.0f, vRTarget_ = 0.0f;  // commanded wheel speeds
    std::vector<Vector2> trail_;               // past positions (world frame)
    float trailTimer_ = 0.0f;
};
