#include <rt_rrtstar/SMP.h>
#include <rt_rrtstar/node.h>
#include <rt_rrtstar/InformedRRTstar.h>
#include <rt_rrtstar/RRTstar.h>
#include <rt_rrtstar/RT-RRTstar.h>
#include <rt_rrtstar/simulationParam.h>

bool SMP::goalFound = false;
bool SMP::sampledInGoalRegion = false;
bool SMP::moveNow = false;
bool InformedRRTstar::usingInformedRRTstar = false;
bool RTRRTstar::goalDefined = false;

Eigen::Vector2d SMP::goal;
Eigen::Vector2d SMP::start;
std::shared_ptr<Node> SMP::target = std::make_shared<Node>();//nullptr;
std::shared_ptr<Node> SMP::nextTarget = std::make_shared<Node>();//nullptr;
std::shared_ptr<Node> SMP::root = std::make_shared<Node>();//nullptr;
std::set<std::shared_ptr<Node>, nodes_compare> RTRRTstar::visited_set;

SMP::SMP()
{
}

void SMP::addNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>> &nodes)
{
	nodes.push_back(n);
	if (n->distance(goal) < converge)
	{
		goalFound = true;
		sampledInGoalRegion = true;
		target = (nodes.back());
	}
}

std::shared_ptr<Node> SMP::nearestNode(std::shared_ptr<Node> n, std::list<std::shared_ptr<Node>> &nodes)
{
	double min_dist = n->squareDistance(nodes.front()->location);
	std::shared_ptr<Node> near_node = nodes.front();
	if (!nodes.empty())
	{
		std::list<std::shared_ptr<Node>>::iterator it = nodes.begin();
		while (it != nodes.end())
		{
			if (n->squareDistance((*it)->location) < min_dist)
			{
				min_dist = n->squareDistance((*it)->location);
				near_node = *it;
			}
			it++;
		}
		return near_node;
	}
	else
		return nullptr;
}

std::shared_ptr<Node> SMP::sampler()
{
	double x = rng_.uniformReal(x_min_bound, x_max_bound);
	double y = rng_.uniformReal(y_min_bound, y_max_bound);
	Eigen::Vector2d rand_(x, y);
	std::shared_ptr<Node> new_node = std::make_shared<Node>();
	new_node->location = rand_;

	return new_node;
}

bool SMP::checkCollision(std::shared_ptr<Node> n1, std::shared_ptr<Node> n2, std::list<std::shared_ptr<obstacles>> &obst)
{
	for (auto i : obst)
	{
		if (i->isCollide(n1->location, n2->location))
			return false;
	}
	return true;
}

bool SMP::checkSample(std::shared_ptr<Node> n, std::list<std::shared_ptr<obstacles>> &obst)
{
	for (auto i : obst)
	{
		if (i->isInside(n->location))
			return false;
	}
	return true;
}

void RRTstar::nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst, std::shared_ptr<Node> u_)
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
			(*it)->prevParent = (*it)->parent.lock();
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

void InformedRRTstar::nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> obst)
{
	if (sol_nodes.empty())
	{
		RRTstar::nextIter(nodes, obst);
	}
	else
	{
		float min_cost = sol_nodes.front()->costToStart;
		std::list<std::shared_ptr<Node>>::iterator it = sol_nodes.begin();
		while (it != sol_nodes.end())
		{
			if ((*it)->costToStart < min_cost)
			{
				min_cost = (*it)->costToStart;
				SMP::target = *it;
			}
			it++;
		}

		RRTstar::nextIter(nodes, obst, InformedRRTstar::sample(min_cost));
	}
	if (SMP::sampledInGoalRegion)
		sol_nodes.push_back(nodes.back());
}

std::shared_ptr<Node> InformedRRTstar::sample(float c_max)
{
	float c_min = (SMP::goal - SMP::start).norm();

	if (std::abs(c_max - c_min) < 100 && usingInformedRRTstar) // Putting a dummy value for now - Robot might not move for some configurations with this value
		SMP::moveNow = true;								   // TODO: The flag will be associated with time. Should turn on when the spcified time lapses

	Eigen::Vector2d x_centre = (SMP::start + SMP::goal) / 2;
	Eigen::Vector2d dir = SMP::goal - SMP::start;
	dir = dir.normalized();						 // getNormalized();
	float angle = std::atan2(-dir.y(), dir.x()); // Frame is with y pointing downwards
	float r1 = c_max / 2;
	float r2 = std::sqrt(std::pow(c_max, 2) - std::pow(c_min, 2)) / 2;

	float x = rng_.uniformReal(-1, 1); // ofRandom(-1, 1);
	float y = rng_.uniformReal(-1, 1); // ofRandom(-1, 1);

	float x2 = x * r1 * std::cos(angle) + y * r2 * std::sin(angle);
	float y2 = -x * r1 * std::sin(angle) + y * r2 * std::cos(angle);

	Eigen::Vector2d rot_sample(x2, y2);
	Eigen::Vector2d rot_trans_sample;
	// rot_sample.set(x2, y2);
	rot_trans_sample = rot_sample + x_centre;

	std::shared_ptr<Node> n = std::make_shared<Node>();
	n->location = rot_trans_sample;
	// n.location.y = rot_trans_sample.y;

	return n;
}

void RTRRTstar::nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst, Eigen::Vector2d &agent)
{
	timeKeeper = std::chrono::system_clock::now(); // ofGetElapsedTimef();
	expandAndRewire(nodes, obst);
	if (SMP::goalFound)
		updateNextBestPath();
	if (currPath.size() > 1 && (agent - SMP::root->location).norm() < 0.1)
	{
		// We have to pre-increment rather than post-increment
		std::shared_ptr<Node> nextPoint = *((++currPath.begin())); // Change the DS for path to vector?
		changeRoot(nextPoint, nodes);

		RTRRTstar::visited_set.clear();
		pushedToRewireRoot.clear();
		rewireRoot.clear();
	}
	closestNeighbours.clear();
}

void RTRRTstar::changeRoot(std::shared_ptr<Node> nextPoint, std::list<std::shared_ptr<Node>> &nodes)
{
	nextPoint->children.push_back(SMP::root);
	nextPoint->parent.lock() = nullptr; // std::make_shared<Node>();
	nextPoint->prevParent = nullptr;
	nextPoint->costToStart = 0;

	SMP::root->parent = nextPoint;
	SMP::root->costToStart = SMP::root->distance(nextPoint->location);
	SMP::root = nextPoint;
}

void RTRRTstar::expandAndRewire(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst)
{
	std::shared_ptr<Node> u = sample();
	std::shared_ptr<Node> v = RTRRTstar::getClosestNeighbour(u, nodes);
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
	if (SMP::checkCollision(u, v, obst))
	{
		if (this->closestNeighbours.size() < maxNeighbours) // u.location.distance(v->location) > minDistClosestNode)
		{
			this->addNode(u, v, nodes, obst);
		}
		else
		{
			this->rewireRand.push_front(v);
		}
		rewireRandomNode(obst, nodes);
	}
	rewireFromRoot(obst, nodes);
}

void RTRRTstar::updateNextBestPath()
{
	std::list<std::shared_ptr<Node>> updatedPath;
	std::shared_ptr<Node> pathNode = target;
	if (SMP::goalFound)
	{
		do
		{
			currPath.push_back(pathNode);
			pathNode = pathNode->parent.lock();
		} while (pathNode != nullptr);
		currPath.reverse();
		return;
	}
	else
	{
		if (!goalDefined)
			return;
		std::shared_ptr<Node> curr_node = SMP::root;
		while (!curr_node->children.empty())
		{
			std::list<std::shared_ptr<Node>>::iterator it = curr_node->children.begin();
			std::shared_ptr<Node> tempNode = curr_node->children.front();
			float cost_ = cost(tempNode);
			float minCost = cost_ + getHeuristic(*it);
			while (it != curr_node->children.end())
			{
				cost_ = cost(*it);
				float cost_new = cost_ + getHeuristic(*it);
				if (cost_new < minCost)
				{
					minCost = cost_new;
					tempNode = *it;
				}
				it++;
			}
			updatedPath.push_back(tempNode);
			if (tempNode->children.empty() || cost(tempNode) == inf)
			{
				visited_set.insert(tempNode);
				break;
			}
			curr_node = tempNode;
		}
		if (currPath.size() == 0)
			currPath.push_back(SMP::root);

		if (updatedPath.back()->distance(SMP::goal) < currPath.back()->distance(SMP::goal))
			currPath = updatedPath;
	}
}

std::shared_ptr<Node> RTRRTstar::sample()
{
	float rand_num = rng_.uniform01(); // ofRandom(0, 1);

	if (rand_num > 1 - alpha && SMP::target != nullptr)
	{
		float x = rng_.uniformReal(SMP::root->location.x(), SMP::target->location.x());
		float y = rng_.uniformReal(SMP::root->location.y(), SMP::target->location.y());
		std::shared_ptr<Node> new_node;
		new_node->location.x() = x;
		new_node->location.y() = y;
		return new_node;
	}
	else if (rand_num >= (1 - alpha) / beta && SMP::goalFound)
	{
		return InformedRRTstar::sample(cost(SMP::target));
	}
	else
	{
		return SMP::sampler();
	}
}

std::shared_ptr<Node> RTRRTstar::getClosestNeighbour(std::shared_ptr<Node> u, std::list<std::shared_ptr<Node>> &nodes) // Using all the nodes for the time being
{
	double min_dist = u->squareDistance(nodes.front()->location);
	std::shared_ptr<Node> near_node = (nodes.front());
	std::list<std::shared_ptr<Node>>::iterator it = nodes.begin();

	/*float rrtstarradius = std::sqrt((ofGetWindowWidth() * ofGetWindowHeight() * maxNeighbours) / (3.146 * nodes.size()));
	if (rrtstarradius < minDistClosestNode)
		rrtstarradius = minDistClosestNode;*/

	while (it != nodes.end())
	{
		float dist = u->squareDistance((*it)->location);
		if (dist < min_dist)
		{
			min_dist = dist;
			near_node = (*it);
		}
		if (u->distance((*it)->location) < rrtstarradius)
		{
			closestNeighbours.push_back(*it);
		}
		it++;
	}
	return near_node;
}

void RTRRTstar::addNode(std::shared_ptr<Node> n, std::shared_ptr<Node> closest, std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst)
{
	std::shared_ptr<Node> parent = closest;
	float c_min = cost(closest) + n->distance(closest->location);
	std::list<std::shared_ptr<Node>>::iterator it = (this->closestNeighbours).begin();
	float c_new;
	while (it != closestNeighbours.end())
	{
		c_new = cost(*it) + n->distance((*it)->location);
		if (c_new < c_min && SMP::checkCollision(n, (*it), obst))
		{
			c_min = c_new;
			parent = *it;
			n->costToStart = c_min;
		}
		it++;
	}
	n->parent = parent;
	nodes.push_back(n);
	parent->children.push_back((nodes.back()));

	if (n->distance(SMP::goal) < converge)
	{
		if (SMP::target == nullptr || (SMP::target != nullptr && SMP::target->costToStart > n->costToStart))
		{
			SMP::target = (nodes.back());
		}
		SMP::goalFound = true;
	}
	// TODO: Add the node to the Grid based/KD-Tree Data structure

	this->rewireRand.push_front((nodes.back()));
}

float RTRRTstar::cost(std::shared_ptr<Node> node)
{
	bool badNode = false;
	float cost_ = 0;
	std::shared_ptr<Node> curr = node;
	while (curr->parent.lock() != nullptr)
	{
		if (curr->parent.lock()->costToStart == inf)
		{
			node->costToStart = inf;
			badNode = true;
			break;
		}
		cost_ += curr->distance(curr->parent.lock()->location);
		curr = curr->parent.lock();
	}
	if (badNode)
		return inf;
	else
	{
		node->costToStart = cost_;
		return cost_;
	}
}

void RTRRTstar::rewireRandomNode(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node>> &nodes)
{
	while (!rewireRand.empty() &&
		   std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now() - timeKeeper).count() < 0.5 * allowedTimeRewiring)
	{
		std::shared_ptr<Node> Xr = rewireRand.front();
		rewireRand.pop_front();

		std::list<std::shared_ptr<Node>> nearNodes = RRTstar::findClosestNeighbours(Xr, nodes);
		std::list<std::shared_ptr<Node>>::iterator it = nearNodes.begin();
		std::list<std::shared_ptr<Node>> safeNeighbours;
		while (it != nearNodes.end())
		{
			if (SMP::checkCollision(Xr, (*it), obst))
				safeNeighbours.push_back(*it);
			it++;
		}
		if (safeNeighbours.empty())
			continue;

		it = safeNeighbours.begin();
		float cost_ = cost(Xr);
		while (it != safeNeighbours.end())
		{

			float oldCost = cost(*it);
			float newCost = cost_ + Xr->distance((*it)->location);
			if (newCost < oldCost)
			{

				(*it)->prevParent = (*it)->parent.lock();
				(*it)->parent.lock()->children.remove(*it);
				(*it)->parent = Xr;
				(*it)->costToStart = newCost;
				Xr->children.push_back(*it);
				rewireRand.push_back(*it);
			}
			it++;
		}
	}
}

void RTRRTstar::rewireFromRoot(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node>> &nodes)
{

	if (rewireRoot.empty())
	{
		rewireRoot.push_back(SMP::root);
	}

	// while (!rewireRoot.empty() && (ofGetElapsedTimef() - timeKeeper) < allowedTimeRewiring)
	while (!rewireRand.empty() &&
		   std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now() - timeKeeper).count() < 0.5 * allowedTimeRewiring)
	{
		std::shared_ptr<Node> Xs = rewireRoot.front();
		rewireRoot.pop_front();
		std::list<std::shared_ptr<Node>> nearNeighbours;
		nearNeighbours = RRTstar::findClosestNeighbours(Xs, nodes);

		std::list<std::shared_ptr<Node>>::iterator it = nearNeighbours.begin();
		std::list<std::shared_ptr<Node>> safeNeighbours;
		while (it != nearNeighbours.end())
		{
			if (SMP::checkCollision(Xs, (*it), obst))
				safeNeighbours.push_back(*it);
			it++;
		}
		if (safeNeighbours.empty())
			continue;

		safeNeighbours.remove(Xs->parent.lock());
		it = safeNeighbours.begin();
		while (it != safeNeighbours.end())
		{

			float oldCost = cost(*it);
			float newCost = cost(Xs) + Xs->distance((*it)->location);
			if (newCost < oldCost)
			{

				(*it)->prevParent = (*it)->parent.lock();
				(*it)->parent.lock()->children.remove(*it);
				(*it)->parent = Xs;
				(*it)->costToStart = newCost;
				Xs->children.push_back(*it);
			}
			// TODO: take care of restarting the queue part
			bool found = std::find(pushedToRewireRoot.begin(), pushedToRewireRoot.end(), (*it)) != pushedToRewireRoot.end();
			if (!found)
			{
				rewireRoot.push_back((*it));
				pushedToRewireRoot.push_back((*it));
			}
			it++;
		}
	}
}

float RTRRTstar::getHeuristic(std::shared_ptr<Node> u)
{
	if (visited_set.find(u) != visited_set.end())
		return inf;
	else
		return u->distance(SMP::goal);
}

// method not used
bool RTRRTstar::isPathToGoalAvailable()
{
	if (!SMP::goalFound)
		return false;

	std::list<std::shared_ptr<Node>> tempPath = currPath;
	tempPath.reverse();
	std::shared_ptr<Node>curr = tempPath.front();
	while (curr->parent.lock() != nullptr)
	{
		if (curr->parent.lock()->costToStart == inf)
		{
			return false;
		}
		curr = curr->parent.lock();
	}
	return true;
}
