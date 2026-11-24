#include "rrt_star.h"

#include <stdlib.h>
#include <time.h>

#include "geometry.h"

static int is_clear_edge(const PlannerConfig *config,
                         float from_x, float from_y,
                         float to_x, float to_y) {
    return in_bounds(to_x, to_y, config->width, config->height) &&
           !point_collision(to_x, to_y, config->obstacles, config->obstacle_count) &&
           !edge_collision(from_x, from_y, to_x, to_y,
                           config->obstacles, config->obstacle_count);
}

static int is_descendant_of(const Node *candidate, const Node *ancestor) {
    for (const Node *current = candidate;
         current != NULL;
         current = current->parent) {
        if (current == ancestor) return 1;
    }
    return 0;
}

static void update_descendant_costs(Tree *tree, Node *parent, size_t depth) {
    if (tree == NULL || parent == NULL || depth > tree->count) return;
    for (size_t index = 0; index < tree->count; index++) {
        Node *child = tree->nodes[index];
        if (child == parent || child->parent != parent) continue;
        child->cost = parent->cost + distance(parent->x, parent->y, child->x, child->y);
        update_descendant_costs(tree, child, depth + 1);
    }
}

static void record_event(PlannerResult *result, EventType type, size_t iteration,
                         int node_id, int parent_id, int previous_parent_id,
                         float x, float y, float cost) {
    PlannerEvent event = { type, iteration, node_id, parent_id,
                           previous_parent_id, x, y, cost };
    append_event(result, event);
}

PlannerResult run_rrt_star(const PlannerConfig *config) {
    PlannerResult result = {0};
    if (!validate_config(config)) return result;

    clock_t start_time = clock();
    result.tree = create_tree(config->start_x, config->start_y);
    if (result.tree == NULL) return result;

    srand(config->seed);
    float neighbor_radius = config->step_size * 4.0f;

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
            record_event(&result, EVENT_EDGE_REJECTED, result.iterations,
                         -1, nearest->id, -1, new_x, new_y, 0.0f);
            continue;
        }

        Node *best_parent = nearest;
        float best_cost = nearest->cost + distance(nearest->x, nearest->y, new_x, new_y);
        for (size_t index = 0; index < result.tree->count; index++) {
            Node *candidate = result.tree->nodes[index];
            float edge_length = distance(candidate->x, candidate->y, new_x, new_y);
            float candidate_cost = candidate->cost + edge_length;
            if (edge_length <= neighbor_radius && candidate_cost < best_cost &&
                is_clear_edge(config, candidate->x, candidate->y, new_x, new_y)) {
                best_parent = candidate;
                best_cost = candidate_cost;
            }
        }

        Node *new_node = create_node(new_x, new_y, best_parent);
        if (new_node == NULL || !insert_node(result.tree, new_node)) {
            free_node(new_node);
            break;
        }

        new_node->cost = best_cost;
        record_event(&result, EVENT_NODE_INSERTED, result.iterations,
                     new_node->id, best_parent->id, -1,
                     new_node->x, new_node->y, new_node->cost);

        for (size_t index = 0; index + 1 < result.tree->count; index++) {
            Node *nearby_node = result.tree->nodes[index];
            float edge_length = distance(new_node->x, new_node->y,
                                         nearby_node->x, nearby_node->y);
            float rewired_cost = new_node->cost + edge_length;
            if (nearby_node == best_parent || edge_length > neighbor_radius ||
                rewired_cost >= nearby_node->cost ||
                is_descendant_of(new_node, nearby_node) ||
                !is_clear_edge(config, new_node->x, new_node->y,
                               nearby_node->x, nearby_node->y)) continue;

            int previous_parent_id = nearby_node->parent->id;
            nearby_node->parent = new_node;
            nearby_node->cost = rewired_cost;
            update_descendant_costs(result.tree, nearby_node, 0);
            record_event(&result, EVENT_NODE_REWIRED, result.iterations,
                         nearby_node->id, new_node->id, previous_parent_id,
                         nearby_node->x, nearby_node->y, nearby_node->cost);
        }

        float goal_distance = distance(new_x, new_y, config->goal_x, config->goal_y);
        if (goal_distance > config->goal_threshold ||
            !is_clear_edge(config, new_x, new_y, config->goal_x, config->goal_y)) continue;

        float goal_cost = new_node->cost + goal_distance;
        if (result.goal_node == NULL) {
            Node *goal_node = create_node(config->goal_x, config->goal_y, new_node);
            if (goal_node != NULL && insert_node(result.tree, goal_node)) {
                goal_node->cost = goal_cost;
                result.goal_node = goal_node;
                result.success = 1;
                record_event(&result, EVENT_GOAL_CONNECTED, result.iterations,
                             goal_node->id, new_node->id, -1,
                             goal_node->x, goal_node->y, goal_node->cost);
            } else {
                free_node(goal_node);
            }
        } else if (goal_cost < result.goal_node->cost) {
            int previous_parent_id = result.goal_node->parent->id;
            result.goal_node->parent = new_node;
            result.goal_node->cost = goal_cost;
            record_event(&result, EVENT_NODE_REWIRED, result.iterations,
                         result.goal_node->id, new_node->id, previous_parent_id,
                         result.goal_node->x, result.goal_node->y,
                         result.goal_node->cost);
        }
    }

    result.elapsed_ms = (double)(clock() - start_time) * 1000.0 / CLOCKS_PER_SEC;
    record_event(&result, EVENT_SIMULATION_COMPLETED, result.iterations,
                 -1, -1, -1, 0.0f, 0.0f, 0.0f);
    return result;
}
