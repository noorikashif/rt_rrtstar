#include <rt_rrtstar/RRTstar.h>

void RRTstar::nextIter(std::list<std::shared_ptr<Node>>& nodes,
                           std::list<std::shared_ptr<obstacles>>& obst,
                           std::shared_ptr<Node> u_,
                           const Eigen::VectorXd& agent)
//nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst, std::shared_ptr<Node> u_)
{
	std::shared_ptr<Node> u = std::make_shared<Node>();
	if (u_ == nullptr)
		u = SMP::sampler();
	else
		u = u_;

	std::shared_ptr<Node> v = SMP::nearestNode(u, nodes);
	double dist = u->distance(v->location);

	if (dist > epsilon)
	{
		float x_n = v->location.x() + (u->location.x() - v->location.x()) * epsilon / dist;
		float y_n = v->location.y() + (u->location.y() - v->location.y()) * epsilon / dist;
		u->location.x() = x_n;
		u->location.y() = y_n;
	}
	if (!SMP::checkSample(u, obst))
		return;

	std::list<std::shared_ptr<Node>> closestNeighbours;
	closestNeighbours = RRTstar::findClosestNeighbours(u, nodes);

	if (closestNeighbours.empty())
		return;

	std::list<std::shared_ptr<Node>>::iterator it = closestNeighbours.begin();
	std::list<std::shared_ptr<Node>> safeNeighbours;
	while (it != closestNeighbours.end())
	{
		if (SMP::checkCollision(u, (*it), obst))
			safeNeighbours.push_back(*it);
		it++;
	}
	if (safeNeighbours.empty())
		return;

	it = safeNeighbours.begin();

	float minDist = (*it)->costToStart + u->distance((*it)->location);
	auto index = it;

	while (it != safeNeighbours.end())
	{
		float dist = (*it)->costToStart + u->distance((*it)->location);
		if (dist < minDist)
		{
			minDist = dist;
			index = it;
		}
		it++;
	}
	u->parent = *index;
	u->costToStart = minDist;

	SMP::addNode(u, nodes);

	safeNeighbours.remove(*index);

	// Bring the iterator to initial position again
	it = safeNeighbours.begin();
	while (it != safeNeighbours.end())
	{
		float dist = u->costToStart + u->distance((*it)->location);
		if ((*it)->costToStart > dist)
		{
			(*it)->prevParent = (*it)->parent;//.lock();
			(*it)->parent = (nodes.back());
			(*it)->costToStart = dist;
		}
		it++;
	}
}

std::list<std::shared_ptr<Node>> RRTstar::findClosestNeighbours(std::shared_ptr<Node> u, std::list<std::shared_ptr<Node>> &nodes)
{
	std::list<std::shared_ptr<Node>> closestNeighbours;
	std::list<std::shared_ptr<Node>>::iterator it = nodes.begin();

	/*float rrtstarradius = std::sqrt((ofGetWindowWidth() * ofGetWindowHeight() * maxNeighbours) / (3.146 * nodes.size()));
	if (rrtstarradius < minDistClosestNode)
		rrtstarradius = minDistClosestNode;*/

	while (it != nodes.end())
	{
		float f = u->distance((*it)->location);
		if (f < rrtstarradius && f > 0.0001)
		{
			closestNeighbours.push_back((*it));
		}
		it++;
	}
	return closestNeighbours;
}
