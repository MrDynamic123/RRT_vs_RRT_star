#ifndef NODE_H
#define NODE_H

typedef struct Node {
    float x;
    float y;
    float cost;
    int id;
    struct Node *parent;
} Node;

Node *create_node(float x, float y, Node *parent);
void free_node(Node *node);

#endif
