#include "physics.h"
#include <math.h>

Vec2 v2(float x, float y) {
  Vec2 r = {x, y};
  return r;
}

Vec2 v2_add(Vec2 a, Vec2 b) { return v2(a.x + b.x, a.y + b.y); }
Vec2 v2_sub(Vec2 a, Vec2 b) { return v2(a.x - b.x, a.y - b.y); }
Vec2 v2_scale(Vec2 a, float s) { return v2(a.x * s, a.y * s); }
float v2_dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
float v2_len(Vec2 a) { return sqrtf(v2_dot(a, a)); }

Vec2 v2_norm(Vec2 a) {
  float l = v2_len(a);
  if (l < 1e-6f)
    return v2(0, 0);
  return v2_scale(a, 1.0f / l);
}

void body_init(Body *b, float x, float y, float radius, float mass,
               float restitution) {
  b->pos = v2(x, y);
  b->vel = v2(0, 0);
  b->force = v2(0, 0);
  b->radius = radius;
  b->mass = mass;
  b->invMass = (mass > 0.0f) ? 1.0f / mass : 0.0f;
  b->restitution = restitution;
}

void body_apply_force(Body *b, Vec2 f) { b->force = v2_add(b->force, f); }

void body_integrate(Body *b, float dt, Vec2 gravity) {
  if (b->invMass == 0.0f)
    return;

  Vec2 acc = v2_add(gravity, v2_scale(b->force, b->invMass));

  // semi-implicit Euler
  b->vel = v2_add(b->vel, v2_scale(acc, dt));
  b->pos = v2_add(b->pos, v2_scale(b->vel, dt));

  b->force = v2(0, 0);
}

void solve_ground(Body *b, float groundY) {
  float bottom = b->pos.y + b->radius;
  if (bottom > groundY) {
    b->pos.y = groundY - b->radius;
    if (b->vel.y > 0.0f)
      b->vel.y = -b->vel.y * b->restitution;
  }
}

void solve_circle_circle(Body *a, Body *b) {
  Vec2 ab = v2_sub(b->pos, a->pos);
  float dist = v2_len(ab);
  float r = a->radius + b->radius;

  if (dist <= 0.0f || dist >= r)
    return;

  Vec2 n = v2_scale(ab, 1.0f / dist);
  float penetration = r - dist;

  // positional correction
  float invSum = a->invMass + b->invMass;
  if (invSum <= 0.0f)
    return;

  Vec2 corr = v2_scale(n, penetration / invSum);
  a->pos = v2_sub(a->pos, v2_scale(corr, a->invMass));
  b->pos = v2_add(b->pos, v2_scale(corr, b->invMass));

  // relative velocity
  Vec2 rv = v2_sub(b->vel, a->vel);
  float velAlongNormal = v2_dot(rv, n);
  if (velAlongNormal > 0.0f)
    return;

  float e = (a->restitution < b->restitution) ? a->restitution : b->restitution;
  float j = -(1.0f + e) * velAlongNormal / invSum;
  Vec2 impulse = v2_scale(n, j);

  a->vel = v2_sub(a->vel, v2_scale(impulse, a->invMass));
  b->vel = v2_add(b->vel, v2_scale(impulse, b->invMass));
}
