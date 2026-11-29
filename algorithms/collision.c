#include "collision.h"
#include <math.h>

#define EPSILON 0.0001f

int in_bounds(float x, float y, float width, float height) {
    return x >= 0 && y >= 0 && x <= width && y <= height;
}

static float point_segment(float x, float y, float ax, float ay, float bx, float by) {
    float dx = bx - ax, dy = by - ay;
    float length = dx * dx + dy * dy;
    float t = length == 0 ? 0 : ((x - ax) * dx + (y - ay) * dy) / length;
    t = fmaxf(0, fminf(1, t));
    return hypotf(x - ax - t * dx, y - ay - t * dy);
}

static float cross(float ax, float ay, float bx, float by, float cx, float cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

static float segment_distance(float ax, float ay, float bx, float by,
                              float cx, float cy, float dx, float dy) {
    float c1 = cross(ax, ay, bx, by, cx, cy);
    float c2 = cross(ax, ay, bx, by, dx, dy);
    float c3 = cross(cx, cy, dx, dy, ax, ay);
    float c4 = cross(cx, cy, dx, dy, bx, by);
    if (((c1 > 0 && c2 < 0) || (c1 < 0 && c2 > 0)) &&
        ((c3 > 0 && c4 < 0) || (c3 < 0 && c4 > 0))) return 0;
    return fminf(fminf(point_segment(ax, ay, cx, cy, dx, dy),
                       point_segment(bx, by, cx, cy, dx, dy)),
                 fminf(point_segment(cx, cy, ax, ay, bx, by),
                       point_segment(dx, dy, ax, ay, bx, by)));
}

static int inside(float x, float y, float vertices[64][2], size_t count) {
    int result = 0;
    for (size_t i = 0, j = count - 1; i < count; j = i++) {
        float ax = vertices[i][0], ay = vertices[i][1];
        float bx = vertices[j][0], by = vertices[j][1];
        if ((ay > y) != (by > y) && x < (bx-ax)*(y-ay)/(by-ay)+ax)
            result = !result;
    }
    return result;
}

int clearance_collision(float x1, float y1, float x2, float y2,
                        const Obstacle *obstacles, size_t count, float clearance) {
    for (size_t index = 0; index < count; index++) {
        const Obstacle *o = &obstacles[index];
        if (o->type == OBSTACLE_CIRCLE) {
            if (point_segment(o->x, o->y, x1, y1, x2, y2) <=
                o->radius + clearance + EPSILON) return 1;
            continue;
        }
        float vertices[64][2];
        size_t n = o->type == OBSTACLE_RECTANGLE ? 4 : o->vertex_count;
        if (n < 3 || n > 64) return 1;
        for (size_t i = 0; i < n; i++) {
            if (o->type == OBSTACLE_RECTANGLE) {
                float dx = (i == 1 || i == 2 ? .5f : -.5f) * o->width;
                float dy = (i >= 2 ? .5f : -.5f) * o->height;
                vertices[i][0] = o->x + o->width/2 + cosf(o->rotation)*dx - sinf(o->rotation)*dy;
                vertices[i][1] = o->y + o->height/2 + sinf(o->rotation)*dx + cosf(o->rotation)*dy;
            } else {
                vertices[i][0] = o->vertices[i][0];
                vertices[i][1] = o->vertices[i][1];
            }
        }
        if (inside(x1, y1, vertices, n) || inside(x2, y2, vertices, n)) return 1;
        for (size_t i = 0; i < n; i++) {
            size_t j = (i + 1) % n;
            if (segment_distance(x1, y1, x2, y2, vertices[i][0], vertices[i][1],
                                 vertices[j][0], vertices[j][1]) <= clearance + EPSILON)
                return 1;
        }
    }
    return 0;
}

int point_collision(float x, float y, const Obstacle *obstacles, size_t count) {
    return clearance_collision(x, y, x, y, obstacles, count, 0);
}

int edge_collision(float x1, float y1, float x2, float y2,
                   const Obstacle *obstacles, size_t count) {
    return clearance_collision(x1, y1, x2, y2, obstacles, count, 0);
}
