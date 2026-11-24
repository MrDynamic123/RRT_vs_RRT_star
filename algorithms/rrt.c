#include "rrt.h"

#include <stdlib.h>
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

int validate_config(const PlannerConfig *config) {
    if (config == NULL || config->width <= 0.0f || config->height <= 0.0f ||
        config->step_size <= 0.0f || config->goal_threshold < 0.0f ||
        config->max_iterations == 0) return 0;

    if (!in_bounds(config->start_x, config->start_y, config->width, config->height) ||
        !in_bounds(config->goal_x, config->goal_y, config->width, config->height)) return 0;

    return !point_collision(config->start_x, config->start_y,
                            config->obstacles, config->obstacle_count) &&
           !point_collision(config->goal_x, config->goal_y,
                            config->obstacles, config->obstacle_count);
}

static int is_clear_edge(const PlannerConfig *config,
                         float from_x, float from_y, float to_x, float to_y) {
    return in_bounds(to_x, to_y, config->width, config->height) &&
           !point_collision(to_x, to_y, config->obstacles, config->obstacle_count) &&
           !edge_collision(from_x, from_y, to_x, to_y,
                           config->obstacles, config->obstacle_count);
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

        if (!is_clear_edge(config, nearest->x, nearest->y, new_x, new_y)) {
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
            !is_clear_edge(config, new_x, new_y, config->goal_x, config->goal_y)) continue;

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
