#ifndef SIMULATION_PARAM_H
#define SIMULATION_PARAM_H

#include <limits>

//--------------------------------------------------------------Macros

const float inf = std::numeric_limits<float>::infinity();
//--------------------------------------------------------------ofApp.h
#define numberOfobst 20
//--------------------------------------------------------------obstracle.h
#define manual
#define obstMaxVelocity 10

//--------------------------------------------------------------Enviroment.h
#define NODE_RADIUS 3
//--------------------------------------------------------------Robot.h
#define sensorRadius 200
#define mVal 4
#define mForce 1
#define accur 1.0
//-------------------------------------------------------------Genral
#define startx 500
#define starty 500
#define goalx 250
#define goaly 200
#define converge 50.0
#define epsilon 25
#define rrtstarradius 50
#define allowedTimeRewiring 0.5
#define maxNeighbours 50
#define minDistClosestNode 5
#define alpha 0.1
#define beta 1.4

#define x_min_bound -30.0
#define x_max_bound 30.0
#define y_min_bound -30.0
#define y_max_bound 30.0

#endif