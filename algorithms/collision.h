#ifndef COLLISION_H
#define COLLISION_H
#include <stddef.h>
typedef enum { OBSTACLE_CIRCLE, OBSTACLE_RECTANGLE, OBSTACLE_POLYGON } ObstacleType;
typedef struct { ObstacleType type; float x, y, radius, width, height; float rotation; size_t vertex_count; float vertices[64][2]; } Obstacle;
int point_collision(float x, float y, const Obstacle *obstacles, size_t obstacle_count);
int edge_collision(float x1, float y1, float x2, float y2, const Obstacle *obstacles, size_t obstacle_count);
int in_bounds(float x, float y, float width, float height);
int clearance_collision(float x1, float y1, float x2, float y2, const Obstacle *obstacles, size_t count, float clearance);
#endif
