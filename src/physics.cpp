#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <glm/common.hpp>
#include <glm/exponential.hpp>
#include <glm/ext/scalar_common.hpp>
#include <glm/ext/vector_float2.hpp>
#include <glm/ext/vector_float3.hpp>
#include <glm/geometric.hpp>
#include <glm/matrix.hpp>
#include <limits>
#include <strings.h>
#include <vector>
#include <iostream>
#include "physics.h"

#define GLM_ENABLE_EXPERIMENTAL true
#include <glm/gtx/norm.hpp>
#include <glm/gtx/normal.hpp>

#define dT (1.0f/60.0f)
#define solverIterations 10
#define k_damping 0.1f
#define EPSILON 1e-4
#define RESTITUTION 0.3
#define FRICTION 0.5

using namespace std;

glm::vec3 f_ext(Point &point);
void dampVelocities(vector<Point> &points);
void generateCollisionConstraints(Point &point, Index index, Object &object, uint objectIndex,
        vector<Constraint> &constraints, vector<pair<glm::vec3, Index>> &collisionSurfaceNormals);
void projectConstraints(vector<Constraint> &constraints, vector<Object> &objects);
void velocityUpdate(vector<Object> &objects, vector<pair<glm::vec3, Index>> &collisionSurfaceNormals);

void addObject(vector<Object> &objects, vector<Point> &points, uint boundaryCount = 0);
void addPoint(vector<Point> &points, glm::vec3 pos, glm::vec3 vel = {0,0,0}, float mass = 1.0f/690, float invMass = 1);
void addConstraint(vector<Constraint> &constraints, vector<Index> indices, uint cardinality,
        function<vector<float>(const vector<glm::vec3>&)> func, bool equality = true, float stiffness = 1);
void addCube(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float length = 50,
        float mass = 1, float invMass = 1, glm::vec3 vel = {0,0,0}, float stiffness = 1);
void addDistanceConstraint(vector<Constraint> &constraints, vector<Object> &objects,
        vector<Index> indices, float stiffness = 1);
void addKn(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float radius = 25, uint degree = 4,
        float mass = 1, float invMass = 1, float initialRotation = 0, glm::vec3 vel = {0,0,0}, float stiffness = 1);
void addCloth(vector<Object> &objects, vector<Constraint> &constraints, glm::vec2  size = {200, 200},
        glm::vec3 pos = {0,0,0}, int seperation = 18);
void addBalloon(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float radius = 25,
        uint degree = 4, float mass = 1, float invMass = 1, float initialRotation = 0,
        glm::vec3 vel = {0,0,0}, float stiffness = 1, float pressure = 1);

function<pair<float, vector<glm::vec3>>(const vector<glm::vec3>&)> makeBoundaryConstraint(float dist)
{
    return [dist](const vector<glm::vec3>& array) -> pair<float, vector<glm::vec3>> {
        float seperation = glm::length(array[0] - glm::vec3{0,200,0});
        return {dist - seperation, {(glm::vec3{0,200,0} - array[0]) / seperation}};
    };
}

void initialisePhysics(System &system)
{
    // addSquare(system.objects, system.constraints, {-35,45}, 50, 2, 0);
    // addSquare(system.objects, system.constraints, { 25,70}, 60, 5);
    // addSquare(system.objects, system.constraints, {-45,-25}, 50, 5);
    // addSquare(system.objects, system.constraints, { 25,-20}, 70, 9);

    addCloth(system.objects, system.constraints, {414,270}, {-150,50,0}, 18);
    // addCloth(system.objects, system.constraints, {270,414}, {150,50});

    addKn(system.objects, system.constraints, {360,100,0}, 16.50f, 9, 0.43f, 9/0.43f, 0, {-450, 150,0});
    addBalloon(system.objects, system.constraints, {-360,-100,0}, 33.75f, 16, 0.1f, 16/0.1f, 0, {250, 350,0}, 1, 1.01);

    // wall boundaries
    addCube(system.objects, system.constraints, {0,-700,0}, 800, 1e10, 0);
    addCube(system.objects, system.constraints, {0,700,0}, 800, 1e10, 0);
    addCube(system.objects, system.constraints, {-700,0,0}, 600, 1e10, 0);
    addCube(system.objects, system.constraints, {700,0,0}, 600, 1e10, 0);

    // circle boundary
    Constraint constraint;
    for (uint i = 0; i < system.objects.size(); i++) {
        for (uint j = 0; j < system.objects[i].points.size(); j++) {
            constraint.stiffness = 0.99;
            constraint.indices = {{
                .object = i,
                .vertex = j
            }};
            constraint.func = makeBoundaryConstraint(500);
            constraint.cardinality = 1;
            constraint.equality = false;
            // system.constraints.push_back(constraint);
        }
    }

    int numPoints = 0;
    for (Object &object : system.objects) {
        numPoints += object.points.size();
    }
    cout << "Num Objects:     " << system.objects.size() << endl;
    cout << "Num Points:      " << numPoints << endl;
    cout << "Num Constraints: " << system.constraints.size() << endl;
}

void step(System &system)
{
    // (5) forall vertices i do v_i ← v_i +∆t*w_i*f_ext(x_i)
    for (Object &object : system.objects) {
        // applying forces external to the system (gravity in this case)
        for (Point &point : object.points) {
            point.vel += dT * point.invMass * f_ext(point);
        }
    }

    // (6) dampVelocities(v_1,...,v_N)
    for (Object &object : system.objects) {
        dampVelocities(object.points);
    }

    // (7) forall vertices i do p_i ← x_i +∆t*v_i
    for (Object &object : system.objects) {
        for (Point &point : object.points) {
            point.newPos = point.pos + dT * point.vel;
        }
    }

    // (8) forall vertices i do generateCollisionConstraints(x_i → p_i)
    uint numConstraints = system.constraints.size();
    vector<pair<glm::vec3, Index>> collisionSurfaceNormals = {};
    for (uint i = 0; i < system.objects.size(); i++) {
        vector<Point>* points = &system.objects[i].points;
        for (uint j = 0; j < points->size(); j++) {
            for (uint k = 0; k < system.objects.size(); k++) {
                Object &objectCompared = system.objects[k];
                if (i == k) { // skip itself
                    continue;
                }
                generateCollisionConstraints(
                    (*points)[j],
                    {.object = i, .vertex = j},
                    objectCompared,
                    k,
                    system.constraints,
                    collisionSurfaceNormals
                );
            }
        }
    }

    // (9) - (11) loop solverIterations times, projectConstraints(C_1,...,C_M+Mcoll ,p_1,...,p_N)
    for (uint i = 0; i < solverIterations; i++) {
        projectConstraints(system.constraints, system.objects);
    }
    system.constraints.resize(numConstraints);

    for (Object &object : system.objects) {
        for (Point &point : object.points) {
            point.vel = (point.newPos - point.pos) / (dT);
            point.pos = point.newPos;
        }
    }

    velocityUpdate(system.objects, collisionSurfaceNormals);
}

glm::vec3 f_ext(Point &point)
{
    return glm::vec3{0,-1471.5f,0} * point.mass; // gravity
}

void dampVelocities(vector<Point> &points)
{
    glm::vec3 massPosSum(0);
    glm::vec3 massVelSum(0);
    float massSum = 0;
    for (Point &point : points) {
        if (point.invMass == 0) {
            continue;
        }
        massSum += point.mass;
        massPosSum += point.mass * point.pos;
        massVelSum += point.mass * point.vel;
    }
    glm::vec3 posCM = massPosSum / massSum;
    glm::vec3 velCM = massVelSum / massSum;

    glm::vec3 relative;
    glm::mat3 relativeMatrix;
    glm::vec3 angularMomentum(0);
    glm::mat3 momentInertia(0);
    for (Point &point : points) {
        if (point.invMass == 0) {
            continue;
        }
        relative = point.pos - posCM;
        relativeMatrix = {
            0         ,-relative.z, relative.y,
            relative.z, 0         ,-relative.x,
           -relative.y, relative.x, 0
        };
        angularMomentum += glm::cross(relative, point.mass * point.vel);
        momentInertia += relativeMatrix * glm::transpose(relativeMatrix) * point.mass;
    }
    glm::vec3 angularVel;
    if (momentInertia == glm::mat3(0)) {
        angularVel = glm::vec3(0);
    } else {
        angularVel = glm::inverse(momentInertia) * angularMomentum;
    }

    glm::vec3 dVel;
    for (Point &point : points) {
        if (point.invMass == 0) {
            continue;
        }
        relative = point.pos - posCM;
        dVel = velCM + glm::cross(angularVel, relative) - point.vel;
        point.vel += k_damping * dVel;
    }
}

void projectConstraints(vector<Constraint> &constraints, vector<Object> &objects)
{
    Point* point_i;
    pair<float, vector<glm::vec3>> CValues;
    float C;
    float sumWeightedGradSq;
    vector<glm::vec3> posArray;
    float scalingFactor;
    glm::vec3 correction;
    vector<glm::vec3> gradCs;

    for (Constraint &constraint : constraints) {
        sumWeightedGradSq = 0;
        posArray = {};
        gradCs = {};
        for (Index index : constraint.indices) {
            point_i = &objects[index.object].points[index.vertex];
            posArray.push_back(point_i->newPos);
        }
        CValues = constraint.func(posArray);
        C = CValues.first;
        gradCs = CValues.second; // should have size == cardinality

        if (!constraint.equality && C >= 0) {
            continue;
        }
        for (uint i = 0; i < constraint.cardinality; i++) {
            point_i = &objects[constraint.indices[i].object].points[constraint.indices[i].vertex];
            sumWeightedGradSq += point_i->invMass * glm::length2(gradCs[i]);
        }
        if (!sumWeightedGradSq) { // skip objects with invMass = 0
            continue;
        }
        for (uint i = 0; i < constraint.cardinality; i++) {
            point_i = &objects[constraint.indices[i].object].points[constraint.indices[i].vertex];
            scalingFactor = C / sumWeightedGradSq;
            correction = scalingFactor * point_i->invMass * gradCs[i];
            point_i->newPos -= correction * (float) (1 - glm::pow(1 - constraint.stiffness, 1 / (float) solverIterations));
        }
    }
}

void addPoint(vector<Point> &points, glm::vec3 pos, glm::vec3 vel, float mass, float invMass)
{
    if (mass != 1 && invMass == 1)
        invMass = 1/mass;
    Point point = {
        .mass = mass,
        .invMass = invMass,
        .pos = pos,
        .vel = vel,
    };
    points.push_back(point);
}

void addConstraint(vector<Constraint> &constraints, vector<Index> indices, uint cardinality,
        function<pair<float, vector<glm::vec3>>(const vector<glm::vec3>&)> func,
        bool equality, float stiffness)
{
    Constraint constraint = {
        .indices = indices,
        .cardinality = cardinality,
        .func = func,
        .equality = equality,
        .stiffness = stiffness
    };
    constraints.push_back(constraint);
}

function<pair<float, vector<glm::vec3>>(const vector<glm::vec3>&)> makeDistanceConstraint(float dist)
{
    return [dist](vector<glm::vec3> array) -> pair<float, vector<glm::vec3>> {
        float seperation = glm::length(array[0] - array[1]);
        if (seperation < EPSILON) {
            return {0, {{0,0,0}, {0,0,0}}};
        }
        glm::vec3 n = (array[0] - array[1]) / seperation;
        return {seperation - dist,{n, -n}};
    };
}

void addCube(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float length,
        float mass, float invMass, glm::vec3 vel, float stiffness)
{
    mass = mass/8;
    if (invMass == 1) {
        invMass = 1/mass;
    }
    vector<Point> points = {};
    addPoint(points, glm::vec3{ length/2, length/2, length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{ length/2, length/2,-length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{ length/2,-length/2, length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{ length/2,-length/2,-length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{-length/2, length/2, length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{-length/2, length/2,-length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{-length/2,-length/2, length/2} + pos, vel, mass, invMass);
    addPoint(points, glm::vec3{-length/2,-length/2,-length/2} + pos, vel, mass, invMass);

    uint objectIndex = objects.size();
    for (uint i = 0; i < 4; i++) {
        addConstraint(constraints, {{
                .object = objectIndex,
                .vertex = i
            }, {
                .object = objectIndex,
                .vertex = (i+1)%4
            }}, 2, makeDistanceConstraint(length), true, stiffness);
    }
    addConstraint(constraints, {{
            .object = objectIndex,
            .vertex = 0
        }, {
            .object = objectIndex,
            .vertex = 2
        }}, 2, makeDistanceConstraint(glm::sqrt(2*glm::pow(length,2))), true, stiffness);
    addConstraint(constraints, {{
            .object = objectIndex,
            .vertex = 1
        }, {
            .object = objectIndex,
            .vertex = 3
        }}, 2, makeDistanceConstraint(glm::sqrt(2*glm::pow(length,2))), true, stiffness);
    objects.push_back({.points = points});
}

void addDistanceConstraint(vector<Constraint> &constraints, vector<Object> &objects, vector<Index> indices, float stiffness)
{
    constraints.push_back({
        .indices = indices,
        .cardinality = 2,
        .func = makeDistanceConstraint(
            glm::length(objects[indices[0].object].points[indices[0].vertex].pos - 
                        objects[indices[1].object].points[indices[1].vertex].pos)),
        .equality = true,
        .stiffness = stiffness
    });
}

void addObject(vector<Object> &objects, vector<Point> &points, uint boundaryCount)
{
    objects.push_back({
        .points = points,
        .boundaryCount = boundaryCount
    });
}

void addKn(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float radius,
        uint degree, float mass, float invMass, float initialRotation, glm::vec3 vel, float stiffness)
{
    vector<Point> points = {};
    mass = mass/degree;
    if (invMass == 1) {
        invMass = 1/mass;
    }
    float angle = initialRotation;
    for (uint i = 0; i < degree; i++) {
            addPoint(points, glm::vec3{radius*sinf(angle), radius*cosf(angle)} + pos, vel, mass, invMass);
            angle += 2*SDL_PI_F/degree;
    }
    uint objectIndex = objects.size();
    addObject(objects, points);
    for (uint i = 0; i < degree; i++) {
        for (uint j = i+1; j < degree; j++) {
            addDistanceConstraint(
                constraints,
                objects,
                {{
                    .object = objectIndex,
                    .vertex = i
                }, {
                    .object = objectIndex,
                    .vertex = j
                }},
                stiffness
            );
        }
    }
}

void addBendConstraint(vector<Constraint> &constraints, vector<Object> &objects, vector<Index> indices, float stiffness)
{
    glm::vec3 normal1 = glm::triangleNormal(
        objects[indices[0].object].points[indices[0].vertex],
        objects[indices[1].object].points[indices[1].vertex],
        objects[indices[2].object].points[indices[2].vertex]
    );
    glm::vec3 normal2 = glm::triangleNormal(
        objects[indices[0].object].points[indices[0].vertex],
        objects[indices[1].object].points[indices[1].vertex],
        objects[indices[3].object].points[indices[3].vertex]
    );
    float originalDihedralAngle = glm::acos(glm::dot(normal1, normal2));
    float pi = SDL_PI_F;
    constraints.push_back({
        .indices = indices,
        .cardinality = 4,
        .func = [originalDihedralAngle, pi](vector<glm::vec3> array) -> pair<float, vector<glm::vec3>> {
            glm::vec3 normal1 = glm::triangleNormal(array[0], array[1], array[2]);
            glm::vec3 normal2 = glm::triangleNormal(array[0], array[1], array[3]);
            float phi = glm::acos(glm::dot(normal1, normal2));
            float d = glm::dot(normal1, normal2);
            glm::vec3 gradP3 = (glm::cross(array[1], normal2) + glm::cross(normal1, array[1]) * d)
                / glm::length(glm::cross(array[1], array[2]));
            glm::vec3 gradP4 = (glm::cross(array[1], normal1) + glm::cross(normal2, array[1]) * d)
                / glm::length(glm::cross(array[1], array[3]));
            glm::vec3 gradP2 = (glm::cross(array[2], normal2) + glm::cross(normal1, array[2]) * d)
                    / glm::length(glm::cross(array[1], array[2]))
                - (glm::cross(array[3], normal1) + glm::cross(normal2, array[3]) * d)
                    / glm::length(glm::cross(array[1], array[3]));
            glm::vec3 gradP1 = - gradP2 - gradP3 - gradP4;
            return {glm::mod(phi - originalDihedralAngle + pi, 2 * pi) - pi, {gradP1, gradP2, gradP3, gradP4}}; // wrap angles to be within (-pi,pi]
        },
        .equality = true,
        .stiffness = stiffness
    });
}

void addPressureConstraint(vector<Constraint> &constraints, vector<Object> &objects, vector<Index> indices, float stiffness)
{
    // NOTE: Need to remember to only add boundary indices
    float originalArea = 0;
    for (uint i = 0, j = indices.size() - 1; i < indices.size(); j = i++) {
        originalArea += 
    }
    originalArea /= 2;
    constraints.push_back({
        .indices = indices,
        .cardinality = (uint) indices.size(),
        .func = [originalArea, stiffness](vector<glm::vec3> array) -> pair<float, vector<glm::vec3>> {
            float area = 0;
            vector<glm::vec3> grads = {};
            for (uint i = 0, j = array.size() - 1; i < array.size(); j = i++) {
                area += glm::cross(array[j], array[i]);
                grads.push_back(-perpish(array[(i+1)%array.size()] - array[j]) / 2.0f);
            }
            area /= 2;

            return {area - stiffness * originalArea, grads};
        },
        .equality = true,
        .stiffness = 1
    });
}

void addBalloon(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3 pos, float radius,
        uint degree, float mass, float invMass, float initialRotation, glm::vec3 vel, float stiffness, float pressure)
{
    vector<Point> points = {};
    mass = mass/degree;
    if (invMass == 1) {
        invMass = 1/mass;
    }
    float angle = initialRotation;
    for (uint i = 0; i < degree; i++) {
            addPoint(points, glm::vec3{radius*sinf(angle), radius*cosf(angle)} + pos, vel, mass, invMass);
            angle += 2*SDL_PI_F/degree;
    }
    uint objectIndex = objects.size();
    addObject(objects, points);
    vector<Index> indices = {};
    for (uint i = 0, j = degree - 1; i < degree; j = i++) {
        addDistanceConstraint(
            constraints,
            objects,
            {{
                .object = objectIndex,
                .vertex = i
            }, {
                .object = objectIndex,
                .vertex = j
            }},
            stiffness
        );
        indices.push_back({
            .object = objectIndex,
            .vertex = i
        });
    }
    addPressureConstraint(constraints, objects, indices, pressure);
}

void addCloth(vector<Object> &objects, vector<Constraint> &constraints, glm::vec3  size, glm::vec3 pos, int seperation)
{
    vector<Point> points = {};
    glm::ivec2 pointsPerDimension = size / (float) seperation;
    int nx = pointsPerDimension.x, ny = pointsPerDimension.y;
    vector<vector<uint>> gridToIndex(nx, vector<uint>(ny, -1)); // clever casting 2d list onto 1d list

    function<void(int, int)> addGridPoint = [&](int i, int j) {
        float x = -size.x/2 + pos.x + i*seperation;
        float y = -size.y/2 + pos.y + j*seperation;
        gridToIndex[i][j] = (int)points.size();
        // pin top 2 corners
        // bool pinned = (i == 0 || i == nx - 1) && (j == ny - 1);
        bool pinned = (i == 0) && (j == ny - 1 || j == 0);
        if (pinned) {
            addPoint(points, {x, y}, {0,0}, 1, 0);
        } else {
            addPoint(points, {x, y});
        }
    };

    for (int i = 0; i <  nx; i++)      addGridPoint(i,     ny - 1); // top
    for (int j = ny - 2; j >= 0; j--)  addGridPoint(nx - 1, j    ); // right
    for (int i = nx - 2; i >= 0; i--)  addGridPoint(i,      0    ); // bottom
    for (int j = 1; j <= ny - 2; j++)  addGridPoint(0,      j    ); // left

    uint boundaryCount = points.size();

    // interior points
    for (int i = 1; i < nx - 1; i++)
        for (int j = 1; j < ny - 1; j++)
            addGridPoint(i, j);

    uint objectIndex = objects.size();
    addObject(objects, points, boundaryCount);
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < ny; j++) {
            uint centreIndex = gridToIndex[i][j];
            if (i < pointsPerDimension.x - 1)
                addDistanceConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i+1][j]}}, 1.0);
            if (j < pointsPerDimension.y - 1)
                addDistanceConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i][j+1]}}, 1.0);
            if (i < pointsPerDimension.x - 1 && j < pointsPerDimension.y - 1)
                addDistanceConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i+1][j+1]}}, 1.0);
            if (i < pointsPerDimension.x - 2)
                addBendConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i+1][j]},
                        {.object = objectIndex, .vertex = gridToIndex[i+2][j]}}, 1.0);
            if (j < pointsPerDimension.y - 2)
                addBendConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i][j+1]},
                        {.object = objectIndex, .vertex = gridToIndex[i][j+2]}}, 1.0);
            if (i < pointsPerDimension.x - 1 && j < pointsPerDimension.y - 1)
                addBendConstraint(constraints, objects, {
                        {.object = objectIndex, .vertex = gridToIndex[i][j+1]},
                        {.object = objectIndex, .vertex = centreIndex},
                        {.object = objectIndex, .vertex = gridToIndex[i+1][j]}}, 1.0);
        }
    }

}

BoundingBox polygonBoundingBox(vector<Point> &points)
{
    vector<float> xs, ys;
    for (Point point : points) {
        xs.push_back(point.pos.x);
        ys.push_back(point.pos.y);
    }
    auto xMinMax = minmax_element(xs.begin(), xs.end());
    auto yMinMax = minmax_element(ys.begin(), ys.end());
    BoundingBox box = {
        .minX = *xMinMax.first,
        .minY = *yMinMax.first,
        .maxX = *xMinMax.second,
        .maxY = *yMinMax.second
    };
    return box;
}

bool pointInPolygon(glm::vec3 &point, vector<Point> &points, int n)
{
    bool inside = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        if ((((points[i].pos.y <= point.y) && (points[j].pos.y > point.y)) || // check if point is between y levels of edge
             ((points[j].pos.y <= point.y) && (points[i].pos.y > point.y))) &&
             (point.x < (points[j].pos.x - points[i].pos.x) * (point.y - points[i].pos.y) / // check if horizontal ray crosses edge
             (points[j].pos.y - points[i].pos.y) + points[i].pos.x)) {
                inside = !inside;
        }
    }
    return inside;
}

glm::vec3 findSurfaceNormal(glm::vec3 &a, glm::vec3 &b)
{
    return glm::normalize(glm::vec3{ (b.y - a.y), -(b.x - a.x)}); // rotated 90 clockwise, for clockwise ordering of points
}

void closestPointOnEdge(glm::vec3 point, glm::vec3 a, glm::vec3 b, float &distance, glm::vec3 &closestPoint)
{
    static glm::vec3 pointDiff, edgeDiff;
    static float dot, length2, cosTheta;
    cosTheta = -1;
    pointDiff = point - a;
    edgeDiff  = b - a;
    dot = glm::dot(pointDiff, edgeDiff);
    length2 = glm::length2(edgeDiff);
    cosTheta = dot / length2;
    cosTheta = glm::clamp(cosTheta, 0.0f, 1.0f);
    closestPoint = a + cosTheta * edgeDiff;
    distance = glm::length2(point - closestPoint);
}

bool findRayCrossPoint(Point &point, glm::vec3 p1, glm::vec3 p2, float &tVal, float &bigDenominator)
{
    float t,u;
    if (glm::length2(point.pos - point.newPos) < EPSILON) {
        return true;
    }
    bigDenominator = ((point.pos.x - point.newPos.x) * (p1.y - p2.y) - (point.pos.y - point.newPos.y) * (p1.x - p2.x));
    if (abs(bigDenominator) < EPSILON) {
        return true;
    }
    t = ((point.pos.x - p1.x)           * (p1.y       - p2.y)  - (point.pos.y - p1.y)           * (p1.x       - p2.x)) /
        bigDenominator;
    u =-((point.pos.x - point.newPos.x) * (point.pos.y - p1.y) - (point.pos.y - point.newPos.y) * (point.pos.x - p1.x)) /
        bigDenominator;
    if (t <= 1 && t >= 0 && u <= 1 && u >= 0) {
        tVal = t;
        return false;
    }
    return true;
}

uint getBoundaryCount(Object &object) {
    return object.boundaryCount == 0 ? object.points.size() : object.boundaryCount;
}

void generateCollisionConstraints(Point &point, Index index, Object &object, uint objectIndex,
        vector<Constraint> &constraints, vector<pair<glm::vec3, Index>> &collisionSurfaceNormals)
{
    vector<Point> &points = object.points;
    // Quick precheck
    BoundingBox box = polygonBoundingBox(points);
    if (point.newPos.x < box.minX || point.newPos.x > box.maxX || point.newPos.y < box.minY || point.newPos.y > box.maxY)
        return;

    // Check if either pos is in the polygon
    bool posInPolygon, newPosInPolygon;
    int n = getBoundaryCount(object);
    posInPolygon    = pointInPolygon(point.pos, points, n);
    newPosInPolygon = pointInPolygon(point.newPos, points, n);

    if (!posInPolygon && !newPosInPolygon) {
        return;
    }

    int p1Index = -1, p2Index = -1;
    float distance, minDistance = numeric_limits<float>::infinity(), minT = 2, t, bigDenominator;
    glm::vec3 tempPoint, closestPoint;
    Point* p1,* p2;
    glm::vec3 surfaceNormal, entryPoint;
    bool isDynamic, collisionIsDynamic = false, found = false;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        p1 = &points[i];
        p2 = &points[j];
        if (p1->invMass == 0 && p2->invMass == 0 && !posInPolygon && newPosInPolygon) { // static edge, so static collision handling
            t = 3;
            if (findRayCrossPoint(point, p1->pos, p2->pos, t, bigDenominator)) { // continuous collision handling
                continue; // skip edge if ray doesn't cross edge
            }
            if (t < minT && t != 3) {
                collisionIsDynamic = false;
                minT = t;
                surfaceNormal = findSurfaceNormal(p1->pos, p2->pos);
                entryPoint = {
                    ((point.pos.x * point.newPos.y - point.pos.y * point.newPos.x) * (p1->pos.x - p2->pos.x) - (point.pos.x - point.newPos.x) * (p1->pos.x * p2->pos.y - p1->pos.y * p2->pos.x)) /
                    bigDenominator,
                    ((point.pos.x * point.newPos.y - point.pos.y * point.newPos.x) * (p1->pos.y - p2->pos.y) - (point.pos.y - point.newPos.y) * (p1->pos.x * p2->pos.y - p1->pos.y * p2->pos.x)) /
                    bigDenominator
                };
                found = true;
            }
        } else {
            if (p1->invMass == 0 && p2->invMass == 0 && posInPolygon && newPosInPolygon) {
                isDynamic = false; // static collision handling
            } else {
                isDynamic = true; // dynamic object collision handling
            }
            closestPointOnEdge(point.newPos, p1->newPos, p2->newPos, distance, tempPoint);
            if (distance < minDistance) {
                collisionIsDynamic = isDynamic;
                minDistance = distance;
                closestPoint = tempPoint;
                surfaceNormal = findSurfaceNormal(p1->pos, p2->pos);
                p1Index = i;
                p2Index = j;
                found = true;
            }
        }
    }
    
    if (!found) {
        return;
    }

    if (collisionIsDynamic) {
        addConstraint(constraints, {
            index, {
                .object = objectIndex,
                .vertex = (uint) p1Index
            }, {
                .object = objectIndex,
                .vertex = (uint) p2Index
            }}, 3,
            [](vector<glm::vec3> array) -> pair<float, vector<glm::vec3>> {
                glm::vec3 e = array[2] - array[1], u = array[0] - array[1];
                return {glm::cross(u, e), {-perpish(e), perpish(e) - perpish(u), perpish(u)}};
            },
            false, 1
        );
    } else {
        if (!posInPolygon && newPosInPolygon) {
            closestPoint = entryPoint;
        }
        addConstraint(constraints, {index}, 1,
            [surfaceNormal, closestPoint](vector<glm::vec3> array) -> pair<float, vector<glm::vec3>> {
                return {glm::dot(array[0] - closestPoint, surfaceNormal), {surfaceNormal}};
            },
            false, 1
        );
    }

    collisionSurfaceNormals.push_back({surfaceNormal, index});
}

void velocityUpdate(vector<Object> &objects, vector<pair<glm::vec3, Index>> &collisionSurfaceNormals)
{
    glm::vec3* pointVelocity;
    glm::vec3 velocityNormal, velocityTangential;
    for (pair<glm::vec3, Index> pair : collisionSurfaceNormals) {
        pointVelocity = &(objects[pair.second.object].points[pair.second.vertex].vel);
        velocityNormal = glm::dot(*pointVelocity, pair.first) * pair.first;
        velocityTangential = *pointVelocity - velocityNormal;
        velocityNormal *= -RESTITUTION;
        velocityTangential *= (1.0 - FRICTION);
        *pointVelocity = velocityNormal + velocityTangential;
    }
}
