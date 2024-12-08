#ifndef INFORMED_RRT_STAR_H
#define INFORMED_RRT_STAR_H
#include <rt_rrtstar/RRTstar.h>
#include <rt_rrtstar/obstacle.h>
class InformedRRTstar : public RRTstar
{
public:
	// void nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> obst);
	void nextIter(std::list<std::shared_ptr<Node>>& nodes,
                           std::list<std::shared_ptr<obstacles>>& obst,
                           std::shared_ptr<Node> u_ = nullptr,
                           const Eigen::VectorXd& agent = Eigen::Vector2d()) override;
	std::shared_ptr<Node> sample(float c_max);
	bool usingInformedRRTstar;
protected:
	std::list<std::shared_ptr<Node>> sol_nodes;
};

#endif