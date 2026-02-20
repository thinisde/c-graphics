#ifndef PHYSICS_H
#define PHYSICS_H

typedef struct {
  float x, y;
} Vec2;

typedef struct {
  Vec2 pos;
  Vec2 vel;
  Vec2 force;
  float radius;
  float mass;
  float invMass;
  float restitution;
} Body;

Vec2 v2(float x, float y);
Vec2 v2_add(Vec2 a, Vec2 b);
Vec2 v2_sub(Vec2 a, Vec2 b);
Vec2 v2_scale(Vec2 a, float s);
float v2_dot(Vec2 a, Vec2 b);
float v2_len(Vec2 a);
Vec2 v2_norm(Vec2 a);

void body_init(Body *b, float x, float y, float radius, float mass,
               float restituation);
void body_apply_force(Body *b, Vec2 f);
void body_integrate(Body *b, float dt, Vec2 gravity);
void solve_circle_circle(Body *a, Body *b);
void solve_ground(Body *b, float groundY);

#endif
