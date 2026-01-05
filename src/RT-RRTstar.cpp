#include <rt_rrtstar/RT-RRTstar.h>

RTRRTstar::RTRRTstar()
{
	nh_ = std::make_shared<ros::NodeHandle>();

	edge_checker_pub_ = nh_->advertise<visualization_msgs::MarkerArray>("edge_checker", 1);
	sample_pub_ = nh_->advertise<visualization_msgs::MarkerArray>("sample_nodes", 1);
}
void RTRRTstar::nextIter(std::list<std::shared_ptr<Node>> &nodes,
						 std::list<std::shared_ptr<obstacles>> &obst,
						 std::shared_ptr<Node> u_,
						 const Eigen::VectorXd &agent)
// nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst, Eigen::Vector2d &agent)
{
	timeKeeper = std::chrono::steady_clock::now(); // std::chrono::system_clock::now(); // ofGetElapsedTimef();
	// std::cout << "Expand Node: " << nodes.size() << std::endl;
	// std::cout<<"Current Robot pose: "<<agent.transpose()<<std::endl;
	expandAndRewire(nodes, obst);
	if (SMP::goalFound)
	{
		// std::cout << "GOAL Found!!!!!\n";
		updateNextBestPath();
	}
	std::cout<<"Agent: "<<agent.transpose()<<std::endl;
	std::cout<<"Distance between agent and root: "<<(agent - SMP::root->location).norm()<<std::endl;
	// std::cout<<"Current Path siuze: "<<currPath.size()<<std::endl;
	if (currPath.size() > 1 && (agent - SMP::root->location).norm() < rootChangeDist)
	{
		// We have to pre-increment rather than post-increment
		std::shared_ptr<Node> nextPoint = *((++currPath.begin())); // Change the DS for path to vector?
		std::cout << "reached Root: Chaing to: " << nextPoint->location.transpose() << std::endl;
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
	nextPoint->parent = nullptr; //.lock() = nullptr; // std::make_shared<Node>();
	nextPoint->prevParent = nullptr;
	nextPoint->costToStart = 0;

	SMP::root->parent = nextPoint;
	SMP::root->costToStart = SMP::root->distance(nextPoint->location);
	SMP::root = nextPoint;
	// std::cout << "Root changed...........\n";
}

void RTRRTstar::expandAndRewire(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst)
{
	std::shared_ptr<Node> u = sample();

	std::shared_ptr<Node> v = RTRRTstar::getClosestNeighbour(u, nodes);
	double dist = u->distance(v->location);
	// std::cout<<"Sampled New node: \n";
	// u->printInfo();
	// std::cout<<"Sampled Nearest node: \n";
	// v->printInfo();

	if (dist > epsilon)
	{
		float x_n = v->location.x() + (u->location.x() - v->location.x()) * epsilon / dist;
		float y_n = v->location.y() + (u->location.y() - v->location.y()) * epsilon / dist;
		u->location.x() = x_n;
		u->location.y() = y_n;
	}
	visualization_msgs::MarkerArray obs_edge_msg;

	// std::cout<<"Checking for Obst: ["<<obst.front()->loc().transpose()<<"] "<<std::endl;
	if (!SMP::checkSample(u, obst))
	{
		// std::cerr << "Smapled node inside Obstacle returing.. Node is :" << u->location.transpose() << std::endl;
		return;
	}
	if (SMP::checkCollision(u, v, obst))
	{
		// std::cout << "Edge Collision is free... for nodes: [" << u->location.transpose() << "] -->[" << v->location.transpose() << "] " << std::endl;
		// obs_edge_msg = getSample(u->location, v->location,obst.front()->loc(), false);
		obs_edge_msg = getSampleMarker(u->location, v->location, false);

		if (this->closestNeighbours.size() < maxNeighbours) // u.location.distance(v->location) > minDistClosestNode)
		{
			// std::cout << "Adding node!\n";
			this->addNode(u, v, nodes, obst);
		}
		else
		{
			// std::cout << "Not added node!\n";
			this->rewireRand.push_front(v);
		}
		rewireRandomNode(obst, nodes);
	}
	else
		// obs_edge_msg = getEdge(u->location, v->location,obst.front()->loc(), true);
		obs_edge_msg = getSampleMarker(u->location, v->location, true);
	sample_pub_.publish(obs_edge_msg);
	rewireFromRoot(obst, nodes);
}

void RTRRTstar::updateNextBestPath()
{
	std::list<std::shared_ptr<Node>> updatedPath;
	std::shared_ptr<Node> pathNode = target;
	if (SMP::goalFound)
	{
		// std::cout << "Starting Pathnode reversal...\n";
		// // do
		// // {
		// // 	currPath.push_back(pathNode);
		// // 	auto parent_node = pathNode->parent;//.lock();
		// // 	pathNode = parent_node; //pathNode->parent.lock();
		// // } while (pathNode != nullptr);
		// while (pathNode != nullptr)
		// {
		// 	currPath.push_back(pathNode);
		// 	pathNode = pathNode->parent;
		// }
		// currPath.reverse();
		if (!SMP::goalFound || target == nullptr)
			return;

		std::list<std::shared_ptr<Node>> newPath;
		std::shared_ptr<Node> pathNode = target;

		while (pathNode != nullptr)
		{
			// Additional safety check
			if (!pathNode)
				break;

			newPath.push_back(pathNode);
			pathNode = pathNode->parent;
		}

		// Reverse and swap instead of directly modifying currPath
		newPath.reverse();
		currPath = std::move(newPath);
		// std::cout << " Done reverse!\n";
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
	// std::cout<<"Rand: "<<rand_num<<" | "<<(1-alpha)<<" | TargetSet: "<<(SMP::target != nullptr)<<std::endl;
	if (rand_num > (1 - alpha) && SMP::target != nullptr)
	{
		float x_min = std::min(SMP::root->location.x(), SMP::target->location.x());
		float x_max = std::max(SMP::root->location.x(), SMP::target->location.x());
		float x = rng_.uniformReal(x_min, x_max);

		float y_min = std::min(SMP::root->location.y(), SMP::target->location.y());
		float y_max = std::max(SMP::root->location.y(), SMP::target->location.y());
		float y = rng_.uniformReal(y_min, y_max);
		// float x = rng_.uniformReal(SMP::root->location.x(), SMP::target->location.x());
		// float y = rng_.uniformReal(std::min(SMP::root->location.y(), SMP::target->location.y()), std::max(SMP::root->location.y(), SMP::target->location.y()));
		std::shared_ptr<Node> new_node = std::make_shared<Node>();
		new_node->location(0) = x;
		new_node->location(1) = y;
		// std::cout << "Send RTRRT NODE!\n";
		return new_node;
	}
	else if (rand_num >= (1 - alpha) / beta && SMP::goalFound)
	{
		// std::cout << "Sent Informed RRT NODE!\n";
		// return InformedRRTstar::sample(cost(SMP::target));
		std::shared_ptr<Node> informed_node = InformedRRTstar::sample(cost(SMP::target));
		if (informed_node == nullptr)
		{
			// std::cerr << "Informed RRT* sampling failed. Falling back to SMP sampler." << std::endl;
			return SMP::sampler();
		}
		return informed_node;
	}
	else
	{
		// std::cout << "Send SMP NODE!\n";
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
	// std::cout<<"Adding node: With goal dist: "<<n->distance(SMP::goal)<<std::endl;
	// n->printInfo();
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
	while (curr->parent != nullptr) //.lock() != nullptr)
	{
		if (curr->parent->costToStart == inf)
		{
			node->costToStart = inf;
			badNode = true;
			break;
		}
		cost_ += curr->parentDistance(); // distance(curr->parent.lock()->location);
		curr = curr->parent;			 //.lock();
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
		   std::chrono::duration<double>(std::chrono::steady_clock::now() - timeKeeper).count() < (0.5 * allowedTimeRewiring))
	{
		std::cout << "Random Rewire dt: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - timeKeeper).count()
				  << " | " << (0.5 * allowedTimeRewiring) << " | size: " << rewireRand.size() << std::endl;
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

				(*it)->prevParent = (*it)->parent; //.lock();
				(*it)->parent->children.remove(*it);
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
	while (!rewireRoot.empty() &&
		   std::chrono::duration<double>(std::chrono::steady_clock::now() - timeKeeper).count() < 0.5 * allowedTimeRewiring)
	{
		std::cout << "<Random Root> dt: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - timeKeeper).count() << " | " << (0.5 * allowedTimeRewiring) << " | Size: " << rewireRoot.size() << std::endl;
		std::shared_ptr<Node> Xs = rewireRoot.front();
		rewireRoot.pop_front();
		std::list<std::shared_ptr<Node>> nearNeighbours;
		nearNeighbours = RRTstar::findClosestNeighbours(Xs, nodes);

		std::list<std::shared_ptr<Node>>::iterator it = nearNeighbours.begin();
		std::list<std::shared_ptr<Node>> safeNeighbours;
		visualization_msgs::MarkerArray obs_edge_msg;

		while (it != nearNeighbours.end())
		{
			if (SMP::checkCollision(Xs, (*it), obst))
			{
				obs_edge_msg = getEdge(Xs->location, (*it)->location, obst.front()->loc(), false);

				safeNeighbours.push_back(*it);
			}
			else
			{
				obs_edge_msg = getEdge(Xs->location, (*it)->location, obst.front()->loc(), true);
			}
			it++;
			edge_checker_pub_.publish(obs_edge_msg);
		}
		if (safeNeighbours.empty())
			continue;

		safeNeighbours.remove(Xs->parent);
		it = safeNeighbours.begin();
		while (it != safeNeighbours.end())
		{

			float oldCost = cost(*it);
			float newCost = cost(Xs) + Xs->distance((*it)->location);
			if (newCost < oldCost)
			{

				(*it)->prevParent = (*it)->parent;
				(*it)->parent->children.remove(*it);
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
	std::shared_ptr<Node> curr = tempPath.front();
	while (curr->parent != nullptr)
	{
		if (curr->parent->costToStart == inf)
		{
			return false;
		}
		curr = curr->parent;
	}
	return true;
}
