#pragma once
#include <cstddef>
#include <glm/ext/vector_float2.hpp>
#include <vector>
#include <SDL3/SDL.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

struct Point {
    float mass;
    float invMass;
    glm::vec3 pos;
    glm::vec3 newPos;
    glm::vec3 vel;
};

struct Index {
    uint object;
    uint vertex;
};

struct Constraint {
    std::vector<Index> indices;
    uint cardinality;
    std::function<std::pair<float,std::vector<glm::vec3>>(const std::vector<glm::vec3>&)> func;
    bool equality; // C_j(x_i_1, ..., x_i_n_j) = 0 as opposed to C_j() >= 0
    float stiffness; // in the range of [0,1]
};

struct Object {
    std::vector<Point> points;
    uint boundaryCount = 0; // 0 == all points form the boundary (default)
};

struct System {
    std::vector<Object> objects;
    std::vector<Constraint> constraints;
};

struct BoundingBox {
    float minX;
    float minY;
    float maxX;
    float maxY;
};

void initialisePhysics(System &system);
void step(System &system);
BoundingBox polygonBoundingBox(std::vector<Point> &points);
