#include "tree.h"

#include <stdlib.h>

#include "geometry.h"

Tree *create_tree(float start_x, float start_y) {
    Tree *tree = calloc(1, sizeof(*tree));

    if (tree == NULL) return NULL;

    tree->capacity = 64;
    tree->nodes = malloc(tree->capacity * sizeof(*tree->nodes));
    tree->root = create_node(start_x, start_y, NULL);

    if (tree->nodes == NULL || tree->root == NULL) {
        free(tree->nodes);
        free(tree->root);
        free(tree);
        return NULL;
    }

    tree->root->id = 0;
    tree->nodes[tree->count++] = tree->root;
    return tree;
}

int insert_node(Tree *tree, Node *node) {
    if (tree == NULL || node == NULL || node->parent == NULL) return 0;

    if (tree->count == tree->capacity) {
        size_t new_capacity = tree->capacity * 2;
        Node **resized_nodes = realloc(tree->nodes,
                                       new_capacity * sizeof(*resized_nodes));

        if (resized_nodes == NULL) return 0;

        tree->nodes = resized_nodes;
        tree->capacity = new_capacity;
    }

    node->id = (int)tree->count;
    tree->nodes[tree->count++] = node;
    return 1;
}

Node *nearest_node(const Tree *tree, float x, float y) {
    if (tree == NULL || tree->count == 0) return NULL;

    Node *closest_node = tree->nodes[0];
    float closest_distance = distance(closest_node->x, closest_node->y, x, y);

    for (size_t index = 1; index < tree->count; index++) {
        Node *candidate = tree->nodes[index];
        float candidate_distance = distance(candidate->x, candidate->y, x, y);

        if (candidate_distance < closest_distance) {
            closest_node = candidate;
            closest_distance = candidate_distance;
        }
    }

    return closest_node;
}

Node **extract_path(const Node *goal, size_t *path_length) {
    size_t node_count = 0;
    for (const Node *current = goal; current != NULL; current = current->parent) {
        node_count++;
    }

    Node **path = malloc(node_count * sizeof(*path));
    if (path == NULL) {
        *path_length = 0;
        return NULL;
    }

    size_t output_index = node_count;
    for (const Node *current = goal; current != NULL; current = current->parent) {
        path[--output_index] = (Node *)current;
    }

    *path_length = node_count;
    return path;
}

void free_tree(Tree *tree) {
    if (tree == NULL) return;

    for (size_t index = 0; index < tree->count; index++) {
        free_node(tree->nodes[index]);
    }

    free(tree->nodes);
    free(tree);
}
