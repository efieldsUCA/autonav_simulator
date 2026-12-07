#include "raylib.h"
#include "robot.h"
#include "view.h"

// Milestone 1: differential-drive kinematics with manual control.
//
// Controls:
//   W / S   forward / backward
//   A / D   turn left / right
//   R       reset robot to center
//   ESC     quit

namespace {

constexpr int kScreenW = 1000;
constexpr int kScreenH = 700;
constexpr float kPxPerMeter = 100.0f;  // 10 m x 7 m world

constexpr float kDriveSpeed = 0.8f;  // m/s commanded when W/S held
constexpr float kTurnRate = 2.5f;    // rad/s commanded when A/D held

void drawGrid(const View& view) {
    // 1 m grid lines
    for (int x = 0; x <= kScreenW / kPxPerMeter; ++x) {
        Vector2 a = view.toScreen((float)x, 0.0f);
        DrawLine((int)a.x, 0, (int)a.x, kScreenH, Fade(LIGHTGRAY, 0.5f));
    }
    for (int y = 0; y <= kScreenH / kPxPerMeter; ++y) {
        Vector2 a = view.toScreen(0.0f, (float)y);
        DrawLine(0, (int)a.y, kScreenW, (int)a.y, Fade(LIGHTGRAY, 0.5f));
    }
}

void drawSpeedBar(int x, int y, const char* label, float actual, float target) {
    const int w = 160, h = 14;
    float maxV = Robot::kMaxWheelSpeed;
    int mid = x + w / 2;
    DrawRectangleLines(x, y, w, h, GRAY);
    int len = (int)(actual / maxV * (w / 2));
    if (len >= 0) DrawRectangle(mid, y + 1, len, h - 2, GREEN);
    else          DrawRectangle(mid + len, y + 1, -len, h - 2, RED);
    int tx = mid + (int)(target / maxV * (w / 2));
    DrawLine(tx, y - 3, tx, y + h + 3, BLACK);  // commanded speed marker
    DrawText(TextFormat("%s %+.2f m/s", label, actual), x + w + 10, y, 14, DARKGRAY);
}

void drawHud(const Robot& robot) {
    const Pose& p = robot.pose();
    DrawRectangle(5, 5, 360, 130, Fade(RAYWHITE, 0.85f));
    DrawText("AutoNav Sim  |  Milestone 1: Kinematics", 12, 10, 16, DARKBLUE);
    DrawText(TextFormat("x: %.2f m   y: %.2f m   theta: %+.1f deg",
                        p.x, p.y, p.theta * RAD2DEG), 12, 34, 14, DARKGRAY);
    DrawText(TextFormat("v: %+.2f m/s   omega: %+.2f rad/s",
                        robot.linearVelocity(), robot.angularVelocity()), 12, 54, 14, DARKGRAY);
    drawSpeedBar(12, 80, "L", robot.leftSpeed(), robot.leftTarget());
    drawSpeedBar(12, 104, "R", robot.rightSpeed(), robot.rightTarget());
    DrawText("WASD drive   R reset   ESC quit", 10, kScreenH - 24, 16, GRAY);
}

}  // namespace

int main() {
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(kScreenW, kScreenH, "AutoNav Sim");
    SetTargetFPS(60);

    View view{ kPxPerMeter, (float)kScreenH };
    const float startX = kScreenW / kPxPerMeter / 2.0f;
    const float startY = kScreenH / kPxPerMeter / 2.0f;
    Robot robot(startX, startY, 0.0f);

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 0.05f) dt = 0.05f;  // avoid huge jumps if the window stalls

        // Input -> body command
        float v = 0.0f, omega = 0.0f;
        if (IsKeyDown(KEY_W)) v += kDriveSpeed;
        if (IsKeyDown(KEY_S)) v -= kDriveSpeed;
        if (IsKeyDown(KEY_A)) omega += kTurnRate;
        if (IsKeyDown(KEY_D)) omega -= kTurnRate;
        if (IsKeyPressed(KEY_R)) robot.reset(startX, startY, 0.0f);

        robot.setCommand(v, omega);
        robot.update(dt);

        BeginDrawing();
        ClearBackground(RAYWHITE);
        drawGrid(view);
        robot.draw(view);
        drawHud(robot);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
