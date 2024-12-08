#include <rt_rrtstar/InformedRRTstar.h>

void InformedRRTstar::nextIter(std::list<std::shared_ptr<Node>>& nodes,
                           std::list<std::shared_ptr<obstacles>>& obst,
                           std::shared_ptr<Node> u_,
                           const Eigen::VectorXd& agent)
//nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> obst)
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
	 if (c_max < c_min)
    {
        std::cerr << "Error: c_max (" << c_max << ") is less than c_min (" << c_min << "). Adjusting c_max to c_min." << std::endl;
        c_max = c_min;
    }
	if (std::abs(c_max - c_min) < 1e-6 && usingInformedRRTstar) // Putting a dummy value for now - Robot might not move for some configurations with this value
		SMP::moveNow = true;								   // TODO: The flag will be associated with time. Should turn on when the spcified time lapses

	Eigen::Vector2d x_centre = (SMP::start + SMP::goal) / 2;
	Eigen::Vector2d dir = SMP::goal - SMP::start;
	if (dir.norm() == 0)
    {
        std::cerr << "Error: Start and Goal are the same. Cannot normalize direction vector." << std::endl;
        return nullptr; // or handle appropriately
    }
	dir = dir.normalized();						 // getNormalized();
	float angle = std::atan2(-dir.y(), dir.x()); // Frame is with y pointing downwards
	float r1 = c_max / 2;
	// Ensure the argument of sqrt is non-negative
    float sqrt_arg = std::pow(c_max, 2) - std::pow(c_min, 2);
    if (sqrt_arg < 0)
    {
        std::cerr << "Warning: sqrt argument is negative (" << sqrt_arg << "). Setting r2 to 0." << std::endl;
        sqrt_arg = 0;
    }
    float r2 = std::sqrt(sqrt_arg) / 2;
	// float r2 = std::sqrt(std::pow(c_max, 2) - std::pow(c_min, 2)) / 2;

	float x = rng_.uniformReal(-1.0, 1.0); // ofRandom(-1, 1);
	float y = rng_.uniformReal(-1.0, 1.0); // ofRandom(-1, 1);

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
