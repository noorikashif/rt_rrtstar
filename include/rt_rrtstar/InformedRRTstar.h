#ifndef INFORMED_RRT_STAR_H
#define INFORMED_RRT_STAR_H
#include <rt_rrtstar/RRTstar.h>
#include <rt_rrtstar/obstacle.h>
class InformedRRTstar : public RRTstar
{
public:
	void nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> obst);
	static std::shared_ptr<Node> sample(float c_max);
	static bool usingInformedRRTstar;
protected:
	std::list<std::shared_ptr<Node>> sol_nodes;
};

#endif