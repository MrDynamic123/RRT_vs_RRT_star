#include "geometry.h"

#include <math.h>
#include <stdlib.h>

float distance(float x1, float y1, float x2, float y2) {
    return hypotf(x2 - x1, y2 - y1);
}

void steer(float from_x, float from_y, float to_x, float to_y,
           float step_size, float *new_x, float *new_y) {
    float target_distance = distance(from_x, from_y, to_x, to_y);

    if (target_distance == 0.0f || target_distance <= step_size) {
        *new_x = to_x;
        *new_y = to_y;
        return;
    }

    *new_x = from_x + (to_x - from_x) * step_size / target_distance;
    *new_y = from_y + (to_y - from_y) * step_size / target_distance;
}

void random_point(float width, float height, float *x, float *y) {
    *x = (float)rand() / (float)RAND_MAX * width;
    *y = (float)rand() / (float)RAND_MAX * height;
}
