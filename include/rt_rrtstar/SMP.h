// #ifndef SMP_H
// #define SMP_H

// #include <rt_rrtstar/node.h>
// #include <rt_rrtstar/obstacle.h>
// #include<set>
// #include <rt_rrtstar/RNG.h>

// class SMP
// {
// public:
// 	SMP();
// 	static void addNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>>& nodes);
// 	static std::shared_ptr<Node> nearestNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>>& nodes);
// 	// static Nodes* nearestNode(Nodes n, std::list<Nodes*>& nodes);
// 	static bool checkCollision(std::shared_ptr<Node> n1, std::shared_ptr<Node> n2, std::list<std::shared_ptr<obstacles>> &obst);
// 	static bool checkSample(std::shared_ptr<Node> n, std::list<std::shared_ptr<obstacles>> &obst);
// 	static std::shared_ptr<Node> sampler();
// 	static bool goalFound;
// 	static bool sampledInGoalRegion;
// 	static bool moveNow;
// 	static Eigen::Vector2d SMP::start;
// 	static Eigen::Vector2d goal;
// 	static std::shared_ptr<Node> SMP::root;
// 	static std::shared_ptr<Node> SMP::target;
// 	static std::shared_ptr<Node> SMP::nextTarget;
// protected:
// 	static RNG rng_;
	
// };
// #endif
#ifndef SMP_H
#define SMP_H

#include <rt_rrtstar/node.h>
#include <rt_rrtstar/obstacle.h>
#include<set>
#include <rt_rrtstar/RNG.h>

class SMP
{
public:
	SMP();
	static void addNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>>& nodes);
	static std::shared_ptr<Node> nearestNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>>& nodes);
	// static Nodes* nearestNode(Nodes n, std::list<Nodes*>& nodes);
	static bool checkCollision(std::shared_ptr<Node> n1, std::shared_ptr<Node> n2, std::list<std::shared_ptr<obstacles>> &obst);
	static bool checkSample(std::shared_ptr<Node> n, std::list<std::shared_ptr<obstacles>> &obst);
	static std::shared_ptr<Node> sampler();
	static bool goalFound;
	static bool sampledInGoalRegion;
	static bool moveNow;
	static Eigen::Vector2d start;
	static Eigen::Vector2d goal;
	static std::shared_ptr<Node> root;
	static std::shared_ptr<Node> target;
	static std::shared_ptr<Node> nextTarget;
// protected:
	static RNG rng_;
	
};
#endif