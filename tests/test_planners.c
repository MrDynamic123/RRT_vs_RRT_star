#include "geometry.h"
#include "rrt.h"
#include "rrt_star.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

int main(void) {
    assert(distance(0, 0, 3, 4) == 5.0f);

    float steered_x;
    float steered_y;
    steer(0, 0, 10, 0, 3, &steered_x, &steered_y);
    assert(steered_x == 3.0f);
    assert(steered_y == 0.0f);

    Obstacle obstacle = {.type=OBSTACLE_CIRCLE, .x=5, .radius=1};
    assert(edge_collision(0, 0, 10, 0, &obstacle, 1));

    Obstacle rectangle = {.type=OBSTACLE_RECTANGLE, .x=4, .y=4, .width=3, .height=3};
    assert(edge_collision(0, 5, 10, 5, &rectangle, 1));

    Tree *tree = create_tree(0, 0);
    Node *child = create_node(1, 0, tree->root);
    assert(insert_node(tree, child));

    size_t path_length;
    Node **path = extract_path(child, &path_length);
    assert(path_length == 2);
    assert(path[0] == tree->root);
    free(path);
    free_tree(tree);

    PlannerConfig config = {0, 0, 90, 90, 100, 100, 10, 16, 3000, 7, NULL, 0, 0};
    PlannerResult rrt_result = run_rrt(&config);
    PlannerResult rrt_star_result = run_rrt_star(&config);
    assert(rrt_result.success);
    assert(rrt_star_result.success);

    free_planner_result(&rrt_result);
    free_planner_result(&rrt_star_result);
    puts("planner tests passed");
    return 0;
}
