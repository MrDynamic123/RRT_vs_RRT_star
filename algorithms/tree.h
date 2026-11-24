#ifndef TREE_H
#define TREE_H

#include <stddef.h>
#include "node.h"

typedef struct {
    Node **nodes;
    size_t count;
    size_t capacity;
    Node *root;
} Tree;

Tree *create_tree(float start_x, float start_y);
int insert_node(Tree *tree, Node *node);
Node *nearest_node(const Tree *tree, float x, float y);
Node **extract_path(const Node *goal, size_t *path_length);
void free_tree(Tree *tree);

#endif
