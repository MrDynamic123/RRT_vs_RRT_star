#include "algorithms/rrt.h"
#include "algorithms/rrt_star.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char *read_standard_input(void) {
    size_t length = 0, capacity = 4096;
    char *input = malloc(capacity);
    char buffer[1024];
    if (input == NULL) return NULL;
    while (fgets(buffer, sizeof(buffer), stdin) != NULL) {
        size_t buffer_length = strlen(buffer);
        if (length + buffer_length + 1 > capacity) {
            capacity = (length + buffer_length + 1) * 2;
            char *resized_input = realloc(input, capacity);
            if (resized_input == NULL) { free(input); return NULL; }
            input = resized_input;
        }
        memcpy(input + length, buffer, buffer_length);
        length += buffer_length;
    }
    input[length] = '\0';
    return input;
}

static int parse_float(const char *json, const char *key, float *value) {
    const char *key_position = strstr(json, key);
    const char *colon = key_position == NULL ? NULL : strchr(key_position, ':');
    return colon != NULL && sscanf(colon + 1, "%f", value) == 1;
}

static int parse_unsigned(const char *json, const char *key, unsigned int *value) {
    const char *key_position = strstr(json, key);
    const char *colon = key_position == NULL ? NULL : strchr(key_position, ':');
    return colon != NULL && sscanf(colon + 1, "%u", value) == 1;
}

static int parse_pair(const char *json, const char *key, float *x, float *y) {
    const char *key_position = strstr(json, key);
    const char *bracket = key_position == NULL ? NULL : strchr(key_position, '[');
    return bracket != NULL && sscanf(bracket + 1, "%f,%f", x, y) == 2;
}

static Obstacle *parse_obstacles(const char *json, size_t *count) {
    const char *cursor = strstr(json, "\"obstacles\"");
    Obstacle *obstacles = NULL;
    *count = 0;
    if (!cursor) return NULL;
    while ((cursor = strchr(cursor, '{')) != NULL) {
        const char *end = strchr(cursor, '}');
        if (!end) break;
        size_t length = (size_t)(end - cursor + 1);
        char *object = calloc(length + 1, 1);
        if (!object) { free(obstacles); *count = 1; return NULL; }
        memcpy(object, cursor, length);
        Obstacle obstacle = {0};
        if (strstr(object, "\"polygon\"") || strstr(object, "\"triangle\"")) {
            obstacle.type = OBSTACLE_POLYGON;
            const char *vertex = strstr(object, "\"vertices\"");
            if (vertex) vertex = strchr(vertex, '[');
            while (vertex && (vertex = strchr(vertex + 1, '[')) != NULL &&
                   obstacle.vertex_count < 64) {
                if (sscanf(vertex + 1, "%f , %f",
                           &obstacle.vertices[obstacle.vertex_count][0],
                           &obstacle.vertices[obstacle.vertex_count][1]) != 2) break;
                obstacle.vertex_count++;
            }
        } else {
            parse_float(object, "\"x\"", &obstacle.x);
            parse_float(object, "\"y\"", &obstacle.y);
            if (strstr(object, "\"radius\"")) {
                obstacle.type = OBSTACLE_CIRCLE;
                parse_float(object, "\"radius\"", &obstacle.radius);
            } else {
                obstacle.type = OBSTACLE_RECTANGLE;
                parse_float(object, "\"width\"", &obstacle.width);
                parse_float(object, "\"height\"", &obstacle.height);
                parse_float(object, "\"rotation\"", &obstacle.rotation);
            }
        }
        free(object);
        Obstacle *resized = realloc(obstacles, (*count + 1) * sizeof(*obstacles));
        if (!resized) { free(obstacles); *count = 1; return NULL; }
        obstacles = resized;
        obstacles[(*count)++] = obstacle;
        cursor = end + 1;
    }
    return obstacles;
}

static void write_events(const PlannerResult *result) {
    printf(",\"events\":[");
    for (size_t index = 0; index < result->event_count; index++) {
        const PlannerEvent *event = &result->events[index];
        const char *names[] = {"NODE_INSERTED", "EDGE_REJECTED", "NODE_REWIRED", "GOAL_CONNECTED", "SIMULATION_COMPLETED"};
        printf("%s{\"type\":\"%s\",\"iteration\":%zu,\"node_id\":%d,\"parent_id\":%d,\"old_parent_id\":%d,\"x\":%.3f,\"y\":%.3f,\"cost\":%.3f}",
               index == 0 ? "" : ",", names[event->type], event->iteration, event->node_id,
               event->parent_id, event->previous_parent_id, event->x, event->y, event->cost);
    }
    printf("]");
}

static void write_result(const PlannerResult *result) {
    printf("{\"success\":%s,\"iterations\":%zu,\"runtime_ms\":%.3f,",
           result->success ? "true" : "false", result->iterations, result->elapsed_ms);
    printf("\"node_count\":%zu,\"path_length\":",
           result->tree == NULL ? 0 : result->tree->count);
    if (result->success) printf("%.3f", result->goal_node->cost); else printf("null");
    printf(",\"nodes\":[");
    if (result->tree != NULL) {
        for (size_t index = 0; index < result->tree->count; index++) {
            Node *node = result->tree->nodes[index];
            printf("%s{\"id\":%d,\"x\":%.3f,\"y\":%.3f,\"parent_id\":",
                   index == 0 ? "" : ",", node->id, node->x, node->y);
            if (node->parent == NULL) printf("null"); else printf("%d", node->parent->id);
            printf("}");
        }
    }
    printf("],\"path_node_ids\":[");
    if (result->success) {
        size_t path_length;
        Node **path = extract_path(result->goal_node, &path_length);
        for (size_t index = 0; path != NULL && index < path_length; index++) {
            printf("%s%d", index == 0 ? "" : ",", path[index]->id);
        }
        free(path);
    }
    printf("]");
    write_events(result);
    printf("}" "\n");
}

int main(void) {
    char *input = read_standard_input();
    PlannerConfig config = {0};
    unsigned int iterations, seed;
    if (input == NULL) return 2;
    int is_rrt_star = strstr(input, "\"rrt_star\"") != NULL;
    int valid = parse_float(input, "\"width\"", &config.width) &&
                parse_float(input, "\"height\"", &config.height) &&
                parse_pair(input, "\"start\"", &config.start_x, &config.start_y) &&
                parse_pair(input, "\"goal\"", &config.goal_x, &config.goal_y) &&
                parse_float(input, "\"step_size\"", &config.step_size) &&
                parse_float(input, "\"goal_threshold\"", &config.goal_threshold) &&
                parse_unsigned(input, "\"max_iterations\"", &iterations) &&
                parse_unsigned(input, "\"seed\"", &seed);
    if (!valid) { free(input); fprintf(stderr, "invalid input\n"); return 2; }
    parse_float(input, "\"clearance\"", &config.clearance);
    config.max_iterations = iterations;
    config.seed = seed;
    config.obstacles = parse_obstacles(input, &config.obstacle_count);
    if (config.obstacle_count > 0 && config.obstacles == NULL) { free(input); return 2; }
    if (strstr(input, "\"validate_edge\"")) {
        float ax, ay, bx, by;
        int clear = validate_config(&config) && parse_pair(input, "\"edge_start\"", &ax, &ay) &&
                    parse_pair(input, "\"edge_end\"", &bx, &by) &&
                    planner_edge_clear(&config, ax, ay, bx, by);
        printf("{\"valid\":%s}\n", clear ? "true" : "false");
        free((void *)config.obstacles);
        free(input);
        return 0;
    }
    free(input);
    PlannerResult result = is_rrt_star ? run_rrt_star(&config) : run_rrt(&config);
    write_result(&result);
    free((void *)config.obstacles);
    free_planner_result(&result);
    return 0;
}
