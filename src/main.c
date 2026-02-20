#include "physics.h"
#include "raylib.h"

#define MAX_BODIES 32

int main(void) {
  const int W = 1000, H = 700;
  InitWindow(W, H, "Own Physics - C");
  SetTargetFPS(120);

  Body bodies[MAX_BODIES];
  int count = 0;

  // create some circles
  body_init(&bodies[count++], 250, 120, 22, 1.0f, 0.75f);
  body_init(&bodies[count++], 360, 80, 28, 1.2f, 0.70f);
  body_init(&bodies[count++], 500, 160, 18, 0.8f, 0.80f);

  const float groundY = H - 80.0f;
  const Vec2 gravity = {0.0f, 980.0f}; // px/s^2
  const float dt = 1.0f / 120.0f;

  float accumulator = 0.0f;
  while (!WindowShouldClose()) {
    float frame = GetFrameTime();
    if (frame > 0.05f)
      frame = 0.05f;
    accumulator += frame;

    // spawn new body
    if (IsMouseButtonPressed(MOUSE_LEFT_BUTTON) && count < MAX_BODIES) {
      Vector2 m = GetMousePosition();
      body_init(&bodies[count++], m.x, m.y, 16 + (count % 5) * 3, 1.0f, 0.78f);
    }

    // push first body
    if (IsKeyPressed(KEY_SPACE) && count > 0) {
      bodies[count - 1].vel.x += 220.0f;
      bodies[count - 1].vel.y -= 350.0f;
    }

    while (accumulator >= dt) {
      for (int i = 0; i < count;) {
        body_integrate(&bodies[i], dt, gravity);

        float x = bodies[i].pos.x;
        float r = bodies[i].radius;

        if (x + r < 0 || x - r > W) {
          bodies[i] = bodies[count - 1];
          count--;
        } else {
          i++;
        }
      }

      // collisions body-body
      for (int i = 0; i < count; i++) {
        for (int j = i + 1; j < count; j++) {
          solve_circle_circle(&bodies[i], &bodies[j]);
        }
      }

      // ground
      for (int i = 0; i < count; i++)
        solve_ground(&bodies[i], groundY);

      accumulator -= dt;
    }

    BeginDrawing();
    ClearBackground((Color){18, 18, 26, 255});

    DrawLine(0, (int)groundY, W, (int)groundY, LIGHTGRAY);
    DrawText("LMB: spawn ball | SPACE: impulse to last ball", 20, 20, 20,
             RAYWHITE);

    for (int i = 0; i < count; i++) {
      DrawCircle((int)bodies[i].pos.x, (int)bodies[i].pos.y, bodies[i].radius,
                 (Color){170, 120, 255, 255});
      DrawCircleLines((int)bodies[i].pos.x, (int)bodies[i].pos.y,
                      bodies[i].radius, WHITE);
    }

    EndDrawing();
  }

  CloseWindow();
  return 0;
}
