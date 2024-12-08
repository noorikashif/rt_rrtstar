#ifndef ENVIRONMENT_H
#define ENVIRONMENT_H
#include<list>
#include <rt_rrtstar/RT-RRTstar.h>
#include <rt_rrtstar/robot.h>
//--------------------------------------------------------------class
class Enviroment
{
public:
	//--------------------------------------------------------------Function
	// Default constructor  
	Enviroment() { setup(); };
	Enviroment(Eigen::Vector2d _start) { setup(_start); };
	// Default destructor  
	~Enviroment() {};
	// Setup method
	void setup();
	void setup(Eigen::Vector2d _start);
	void update(std::shared_ptr<Robot> car, std::list<std::shared_ptr<obstacles>> obst);
	void targetSet(Eigen::Vector2d loc);
	// Update method
	void update(std::shared_ptr<Robot> car);
	// Render method draw nodes in enviroment.
	
	float numofnode() { return nodes.size(); };
	std::list<std::shared_ptr<Node>> getAllNodes() {return nodes;}
	std::list<std::shared_ptr<Node>> getPath() {return path;}
protected:
	//--------------------------------------------------------------Variables
	std::list<std::shared_ptr<Node>> nodes;
	//std::list<obstacles> obst;
	std::list<std::shared_ptr<Node>> path;
	// RRTstar rrtstar;
	// InformedRRTstar irrtstar;
	RTRRTstar rtrrtstar;
	bool rrtFlag = true;
	bool planner = false;

	Eigen::Vector2d goal;
	Eigen::Vector2d home;
	//Robot *car;

	// A list or an array of Obstacles should come here

};
#endif