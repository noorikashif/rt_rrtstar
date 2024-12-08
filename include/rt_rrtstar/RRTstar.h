#ifndef RRT_STAR_H
#define RRT_STAR_H
#include <rt_rrtstar/SMP.h>
#include <list>
class RRTstar : public SMP
{
public:
	// virtual void nextIter(std::list<std::shared_ptr<Node> > &nodes,std::list<std::shared_ptr<obstacles>>& obst, std::shared_ptr<Node>  u_ = nullptr);
	virtual void nextIter(std::list<std::shared_ptr<Node>>& nodes,
                           std::list<std::shared_ptr<obstacles>>& obst,
                           std::shared_ptr<Node> u_ = nullptr,
                           const Eigen::VectorXd& agent = Eigen::Vector2d());
	std::list<std::shared_ptr<Node> > findClosestNeighbours(std::shared_ptr<Node>  n, std::list<std::shared_ptr<Node> >& nodes);
};
#endif