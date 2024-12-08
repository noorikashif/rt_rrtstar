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
#define sensorRadius 200 //10.0 //200
#define mVal 4
#define mForce 1
#define accur 1.0
//-------------------------------------------------------------Genral
#define startx 0 //500
#define starty 0 //500
#define goalx 13 //2 //250
#define goaly 13 //20 //200
#define converge 1.0 //50.0
#define epsilon 2.5 //25
#define rrtstarradius 2 //5 //50
#define allowedTimeRewiring 5.0 //0.5
#define maxNeighbours 50
#define minDistClosestNode 5
#define alpha 0.2
#define beta 1.4

#define x_min_bound -20.0
#define x_max_bound 20.0
#define y_min_bound -30.0
#define y_max_bound 25.0

#endif