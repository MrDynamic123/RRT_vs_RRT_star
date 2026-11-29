#ifndef RRT_H
#define RRT_H
#include <stddef.h>
#include "collision.h"
#include "tree.h"
typedef enum { EVENT_NODE_INSERTED, EVENT_EDGE_REJECTED, EVENT_NODE_REWIRED, EVENT_GOAL_CONNECTED, EVENT_SIMULATION_COMPLETED } EventType;
typedef struct { EventType type; size_t iteration; int node_id, parent_id, previous_parent_id; float x, y, cost; } PlannerEvent;
typedef struct { float start_x,start_y,goal_x,goal_y,width,height,step_size,goal_threshold; size_t max_iterations; unsigned int seed; const Obstacle *obstacles; size_t obstacle_count; float clearance; } PlannerConfig;
typedef struct { Tree *tree; Node *goal_node; int success; size_t iterations; double elapsed_ms; PlannerEvent *events; size_t event_count,event_capacity; } PlannerResult;
int planner_edge_clear(const PlannerConfig *config, float x1, float y1, float x2, float y2);
int validate_config(const PlannerConfig *config);
int append_event(PlannerResult *result, PlannerEvent event);
PlannerResult run_rrt(const PlannerConfig *config);
void free_planner_result(PlannerResult *result);
#endif
