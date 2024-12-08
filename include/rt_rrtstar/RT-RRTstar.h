#ifndef RT_RRT_STAR_H
#define RT_RRT_STAR_H
#include<queue>
#include <chrono>
#include <rt_rrtstar/InformedRRTstar.h>
// #include"Robot.h"

struct nodes_compare {
	bool operator() (const std::shared_ptr<Node> lhs, const std::shared_ptr<Node> rhs) const {
		if (lhs->location.x() != rhs->location.x())
			return lhs->location.x() < rhs->location.x();
		else
			return lhs->location.y() < rhs->location.y();
	}
};

class RTRRTstar : public InformedRRTstar
{
public:
	// void nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>>& obst,Eigen::Vector2d& agent);
	//(std::list<std::shared_ptr<Node>> &nodes,  std::list<std::shared_ptr<obstacles>>& obst, Eigen::Vector2d& agent);
	void nextIter(std::list<std::shared_ptr<Node>>& nodes,
                           std::list<std::shared_ptr<obstacles>>& obst,
                           std::shared_ptr<Node> u_ = nullptr,
                           const Eigen::VectorXd& agent = Eigen::Vector2d()) override;
	std::set<std::shared_ptr<Node>, nodes_compare> visited_set;
	bool goalDefined;
	std::list<std::shared_ptr<Node>> currPath;
private:
	void expandAndRewire(std::list<std::shared_ptr<Node>>& nodes,  std::list<std::shared_ptr<obstacles>>& obst);
	void updateNextBestPath();
	std::shared_ptr<Node> sample();
	std::shared_ptr<Node> getClosestNeighbour(std::shared_ptr<Node> u, std::list<std::shared_ptr<Node>>& nodes);
	void addNode(std::shared_ptr<Node> n, std::shared_ptr<Node> closest, std::list<std::shared_ptr<Node>>& nodes,  std::list<std::shared_ptr<obstacles>>& obst);
	void rewireRandomNode(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node> > &nodes);
	void rewireFromRoot(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node> > &nodes);
	float cost(std::shared_ptr<Node>  node);
	float getHeuristic(std::shared_ptr<Node>  u);
	void changeRoot(std::shared_ptr<Node>  nextPoint, std::list<std::shared_ptr<Node> >& nodes);
	bool isPathToGoalAvailable();
	//std::list<Nodes*> RTRRTstar::findNodesNear(Nodes u);

	std::list<std::shared_ptr<Node>> rewireRand;
	std::list<std::shared_ptr<Node>> rewireRoot;
	std::list<std::shared_ptr<Node>> closestNeighbours;

	std::list<std::shared_ptr<Node>> pushedToRewireRoot;

	// float timeKeeper;
	std::chrono::time_point<std::chrono::system_clock> timeKeeper;
	// Add a grid based indexing DS for nodes
};
#endif

