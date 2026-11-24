#include "node.h"

#include <stdlib.h>

#include "geometry.h"

Node *create_node(float x, float y, Node *parent) {
    Node *node = malloc(sizeof(*node));

    if (node == NULL) {
        return NULL;
    }

    node->x = x;
    node->y = y;
    node->parent = parent;
    node->id = -1;
    node->cost = parent == NULL
        ? 0.0f
        : parent->cost + distance(parent->x, parent->y, x, y);

    return node;
}

void free_node(Node *node) {
    free(node);
}
