#ifndef SMP_H
#define SMP_H

#include <rt_rrtstar/node.h>
#include <rt_rrtstar/obstacle.h>
#include <set>
#include <rt_rrtstar/RNG.h>
#include <rt_rrtstar/simulationParam.h>


class SMP
{
public:
	SMP();
	~SMP();// = default;
	void setStart(const double &x, const double &y)
	{
		start.x() = x;
		start.y() = y;
	}

	void setGoal(const double &x, const double &y)
	{
		goal.x() = x;
		goal.y() = y;
		goalSet = true;
	}
	bool isGoalSet()const
	{
		return goalSet;
	}
	Eigen::Vector2d getStart() const
	{
		return start;
	}
	Eigen::Vector2d getGoal() const
	{
		return goal;
	}
	bool isGoalFound() const
	{
		return goalFound;
	}
	void setGoalFound(bool found)
	{
		goalFound = found;
	}

	void setRoot( std::shared_ptr<Node> node)
	{
		root = node;
	}
	std::shared_ptr<Node> getRoot() const
	{
		return root;
	}
	Eigen::Vector2d getRootLoc() const
	{
		return root->location;
	}
	void setTarget( std::shared_ptr<Node> node)
	{
		target = node;
		targetSet = true;
	}
	void resetTarget()
	{
		targetSet = false;
		target.reset();
	}
	bool isTargetSet() const
	{
		return targetSet;
	}
	std::shared_ptr<Node> sampler();
	bool checkCollision(const Eigen::Vector2d& n1,  const Eigen::Vector2d& n2, std::list<std::shared_ptr<obstacles>> &obst);
	
protected:
	void addNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>> &nodes);
	std::shared_ptr<Node> nearestNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>> &nodes);
	// static Nodes* nearestNode(Nodes n, std::list<Nodes*>& nodes);
	bool checkCollision(std::shared_ptr<Node> n1, std::shared_ptr<Node> n2, std::list<std::shared_ptr<obstacles>> &obst);
	bool checkSample(std::shared_ptr<Node> n, std::list<std::shared_ptr<obstacles>> &obst);
	

	bool goalFound;
	bool sampledInGoalRegion;
	bool moveNow;
	Eigen::Vector2d start;
	Eigen::Vector2d goal;
	std::shared_ptr<Node> root;
	std::shared_ptr<Node> target;
	std::shared_ptr<Node> nextTarget;
	RNG rng_;
	bool targetSet;
	bool goalSet;
};
#endif