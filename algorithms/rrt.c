#include "rrt.h"

#include <stdlib.h>
#include <math.h>
#include <time.h>

#include "geometry.h"

int append_event(PlannerResult *result, PlannerEvent event) {
    if (result->event_count == result->event_capacity) {
        size_t capacity = result->event_capacity == 0 ? 256 : result->event_capacity * 2;
        PlannerEvent *events = realloc(result->events, capacity * sizeof(*events));
        if (events == NULL) return 0;
        result->events = events;
        result->event_capacity = capacity;
    }
    result->events[result->event_count++] = event;
    return 1;
}

int planner_edge_clear(const PlannerConfig *config, float x1, float y1,
                       float x2, float y2) {
    float radius = config->clearance;
    return x1 >= radius && y1 >= radius &&
           x2 >= radius && y2 >= radius &&
           x1 <= config->width - radius && y1 <= config->height - radius &&
           x2 <= config->width - radius && y2 <= config->height - radius &&
           !clearance_collision(x1, y1, x2, y2, config->obstacles,
                                config->obstacle_count, radius);
}

int validate_config(const PlannerConfig *config) {
    if (config == NULL || !isfinite(config->clearance) ||
        config->clearance < 0 || config->width <= 0 || config->height <= 0 ||
        config->step_size <= 0 || config->goal_threshold < 0 ||
        config->max_iterations == 0) return 0;
    for (size_t i = 0; i < config->obstacle_count; i++) {
        const Obstacle *o = &config->obstacles[i];
        if (!isfinite(o->x) || !isfinite(o->y) || !isfinite(o->rotation)) return 0;
        if (o->type == OBSTACLE_CIRCLE && (!isfinite(o->radius) || o->radius < 0)) return 0;
        if (o->type == OBSTACLE_RECTANGLE &&
            (!isfinite(o->width) || !isfinite(o->height) || o->width <= 0 || o->height <= 0))
            return 0;
        if (o->type == OBSTACLE_POLYGON) {
            if (o->vertex_count < 3 || o->vertex_count > 64) return 0;
            for (size_t j = 0; j < o->vertex_count; j++)
                if (!isfinite(o->vertices[j][0]) || !isfinite(o->vertices[j][1])) return 0;
        }
    }
    return planner_edge_clear(config, config->start_x, config->start_y,
                              config->start_x, config->start_y) &&
           planner_edge_clear(config, config->goal_x, config->goal_y,
                              config->goal_x, config->goal_y);
}

PlannerResult run_rrt(const PlannerConfig *config) {
    PlannerResult result = {0};
    if (!validate_config(config)) return result;

    clock_t start_time = clock();
    result.tree = create_tree(config->start_x, config->start_y);
    if (result.tree == NULL) return result;

    srand(config->seed);

    for (size_t iteration = 0; iteration < config->max_iterations; iteration++) {
        float sample_x;
        float sample_y;
        float new_x;
        float new_y;
        random_point(config->width, config->height, &sample_x, &sample_y);

        Node *nearest = nearest_node(result.tree, sample_x, sample_y);
        steer(nearest->x, nearest->y, sample_x, sample_y,
              config->step_size, &new_x, &new_y);
        result.iterations = iteration + 1;

        if (!planner_edge_clear(config, nearest->x, nearest->y, new_x, new_y)) {
            append_event(&result, (PlannerEvent){EVENT_EDGE_REJECTED, iteration + 1, -1, nearest->id, -1, new_x, new_y, 0});
            continue;
        }

        Node *new_node = create_node(new_x, new_y, nearest);
        if (new_node == NULL || !insert_node(result.tree, new_node)) {
            free_node(new_node);
            break;
        }
        append_event(&result, (PlannerEvent){EVENT_NODE_INSERTED, iteration + 1, new_node->id, nearest->id, -1, new_x, new_y, new_node->cost});

        float goal_distance = distance(new_x, new_y, config->goal_x, config->goal_y);
        if (goal_distance > config->goal_threshold ||
            !planner_edge_clear(config, new_x, new_y, config->goal_x, config->goal_y)) continue;

        Node *goal_node = create_node(config->goal_x, config->goal_y, new_node);
        if (goal_node != NULL && insert_node(result.tree, goal_node)) {
            result.goal_node = goal_node;
            result.success = 1;
            append_event(&result, (PlannerEvent){EVENT_GOAL_CONNECTED, iteration + 1, goal_node->id, new_node->id, -1, goal_node->x, goal_node->y, goal_node->cost});
            break;
        }
        free_node(goal_node);
    }

    result.elapsed_ms = (double)(clock() - start_time) * 1000.0 / CLOCKS_PER_SEC;
    append_event(&result, (PlannerEvent){EVENT_SIMULATION_COMPLETED, result.iterations, -1, -1, -1, 0, 0, 0});
    return result;
}

void free_planner_result(PlannerResult *result) {
    if (result == NULL) return;
    free_tree(result->tree);
    result->tree = NULL;
    result->goal_node = NULL;
    free(result->events);
    result->events = NULL;
}
