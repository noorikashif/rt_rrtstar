#ifndef NODE_H // Check if NODE_H is not defined
#define NODE_H // Define NODE_H

#include <Eigen/Dense>
#include <memory>
#include <list>
#include <iostream>

class Node : public std::enable_shared_from_this<Node>
{
public:
    // Using Eigen for 2D vector representation
    Eigen::Vector2d location;

    // Using weak_ptr for parent to avoid circular references
    std::shared_ptr<Node> parent;
    std::shared_ptr<Node> prevParent;

    bool alive = true;

    double costToStart;
    std::list<std::shared_ptr<Node>> children;

    // Default constructor
    Node() : location(Eigen::Vector2d::Zero()), costToStart(0.0), prevParent(nullptr) {}

    virtual ~Node()
    {
        // Clear children to prevent circular references
        children.clear();

        // Reset weak_ptr to avoid dangling references
        // if (!parent.expired())
        // {
        //     parent.reset();
        // }
        // std::cout << "Node destructor called" << std::endl;
    }

    // Parameterized constructor
    Node(float x_, float y_, float costToStart_, std::shared_ptr<Node> p_ = nullptr)
        : location(x_, y_), costToStart(costToStart_), parent(p_), prevParent(nullptr) {}

    // Function to add a child node
    void addChild(std::shared_ptr<Node> child)
    {
        if (auto self = shared_from_this())
        {
            children.push_back(child);
            child->parent = self; // Set the parent of the child
        }
    }

    double distance(const Eigen::Vector2d &vec)
    {
        return (location - vec).norm();
    }
    double parentDistance()
    {
        //!parent.expired() && 
        if(parent!=nullptr)
        {
            return (location - parent->location).norm();
        }
        return 0.0;
    }
    double squareDistance(const Eigen::Vector2d &vec)
    {
        
        return (location - vec).squaredNorm();
    }
    // Function to print node information (for debugging)
    void printInfo() const
    {
        std::cout << "Node Location: (" << location.x() << ", " << location.y() << ")\n"
                  << "Cost to Start: " << costToStart << "\n"
                  << "Alive: " << (alive ? "Yes" : "No") << "\n";
    }
};

#endif // NODE_H  // End of include guard