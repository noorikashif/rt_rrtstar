#include <rt_rrtstar/SMP.h>

SMP::SMP()
{

    goalFound = false;
    sampledInGoalRegion = false;
    moveNow = false;
    targetSet = false;
    goal = Eigen::Vector2d::Zero();
    start = Eigen::Vector2d::Zero();

    target = std::make_shared<Node>();     // nullptr;
    nextTarget = std::make_shared<Node>(); // nullptr;
    root = std::make_shared<Node>();       // nullptr;

    //  target = nullptr;
    // nextTarget = nullptr;
    // root = nullptr;

}
SMP::~SMP()
{
    std::cout<<"destructed all shared ptrs..\n";
     // Explicitly clear all nodes
    // created_nodes.clear();
    target.reset();
    nextTarget.reset();
    root.reset();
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

// std::shared_ptr<Node> SMP::sampler()
// {
//     double x = rng_.uniformReal(x_min_bound, x_max_bound);
//     double y = rng_.uniformReal(y_min_bound, y_max_bound);
//     Eigen::Vector2d rand_(x, y);
//     std::shared_ptr<Node> new_node = std::make_shared<Node>();
//     new_node->location = rand_;

//     return new_node;
// }
std::shared_ptr<Node> SMP::sampler()
{
    try {
        // Use bounded sampling to prevent excessive memory allocation
        static int sample_count = 0;
        // if (sample_count > 1000) {  // Prevent potential memory exhaustion
        //     return nullptr;
        // }

        // Generate random coordinates within bounds
        double x = rng_.uniformReal(x_min_bound, x_max_bound);
        double y = rng_.uniformReal(y_min_bound, y_max_bound);
        
        // Create the new node explicitly
        auto new_node = std::make_shared<Node>();
        new_node->location = Eigen::Vector2d(x, y);
        
        sample_count++;
        return new_node;
    }
    catch (const std::exception& e) {
        std::cerr << "Error in sampler: " << e.what() << std::endl;
        return nullptr;
    }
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

bool SMP::checkCollision(const Eigen::Vector2d& n1,  const Eigen::Vector2d& n2, std::list<std::shared_ptr<obstacles>> &obst)
{
    for (auto i : obst)
    {
        if (i->isCollide(n1, n2))
            return false;
    }
    return true;
}

bool SMP::checkSample(std::shared_ptr<Node> n, std::list<std::shared_ptr<obstacles>> &obst)
{
    // if(n->location.x()>4.0 &&n->location.x()<7.0)
    for (auto i : obst)
    {
        if (i->isInside(n->location))
            return false;
    }
    return true;
}