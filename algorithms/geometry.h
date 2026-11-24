#ifndef GEOMETRY_H
#define GEOMETRY_H

float distance(float x1, float y1, float x2, float y2);
void steer(float from_x, float from_y, float to_x, float to_y,
           float step_size, float *new_x, float *new_y);
void random_point(float width, float height, float *x, float *y);

#endif
