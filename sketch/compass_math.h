#pragma once

#include <math.h>

struct CompassVector {
  float x, y, z;
};

inline float compass_dot(CompassVector a, CompassVector b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline CompassVector compass_horizontal(CompassVector v, CompassVector up) {
  float fraction = compass_dot(v, up) / compass_dot(up, up);
  return {v.x - fraction * up.x, v.y - fraction * up.y, v.z - fraction * up.z};
}

inline bool compass_heading(CompassVector magnetic, CompassVector up, CompassVector forward, float &degrees) {
  float gravity = sqrtf(compass_dot(up, up));
  if (gravity < 0.85f || gravity > 1.15f) return false;
  up = {up.x / gravity, up.y / gravity, up.z / gravity};
  CompassVector north = compass_horizontal(magnetic, up);
  CompassVector front = compass_horizontal(forward, up);
  float field = sqrtf(compass_dot(magnetic, magnetic));
  if (field < 15.0f || field > 100.0f || compass_dot(north, north) < 4.0f ||
      compass_dot(front, front) < 0.04f) return false;

  CompassVector east = {north.y * up.z - north.z * up.y,
                        north.z * up.x - north.x * up.z,
                        north.x * up.y - north.y * up.x};
  degrees = atan2f(compass_dot(front, east), compass_dot(front, north)) * 57.2957795f;
  if (degrees < 0.0f) degrees += 360.0f;
  return true;
}
