#include "gtest/gtest.h"
#include <rt_rrtstar/node.h>
#include <rt_rrtstar/obstacle.h>
#include <rt_rrtstar/RNG.h>
#include <rt_rrtstar/SMP.h>
#include <rt_rrtstar/InformedRRTstar.h>
#include<rt_rrtstar/RRTstar.h>
#include <rt_rrtstar/RT-RRTstar.h>

TEST(BasicNode, node_creation) {
    auto root = std::make_shared<Node>(0.0, 0.0, 0.0);
    auto child1 = std::make_shared<Node>(1.0, 1.0, 1.0);
    root->addChild(child1);

    // Create another child node
    auto child2 = std::make_shared<Node>(2.0, 2.0, 2.0);
    root->addChild(child2);

    // Assertions to check node properties
    EXPECT_EQ(root->location.x(), 0.0f);
    EXPECT_EQ(root->location.y(), 0.0f);
    EXPECT_EQ(child1->location.x(), 1.0f);
    EXPECT_EQ(child1->location.y(), 1.0f);
    EXPECT_EQ(child2->location.x(), 2.0f);
    EXPECT_EQ(child2->location.y(), 2.0f);

    // Check parent-child relationships
    EXPECT_TRUE(child1->parent.lock() == root);
    EXPECT_TRUE(child2->parent.lock() == root);

    // Print all child nodes of the root using printInfo
    std::cout << "Children of root node:" << std::endl;
    for (const auto& child : root->children) {
        child->printInfo();  // Use printInfo to display child node information
    }

    // Print the parent of child1 using printInfo
    if (auto parent = child1->parent.lock()) {
        std::cout << "Parent of Child 1:" << std::endl;
        parent->printInfo();  // Use printInfo to display parent node information
    } else {
        std::cout << "Child 1 has no valid parent." << std::endl;
    }
}

TEST(BasicObstacle, obstacle_creation) {
    // Create an obstacle
    Eigen::Vector2d location(1.0, 1.0);
    Eigen::Vector2d size(2.0, 2.0);
    obstacles obs(1, location, size);

    // Check properties of the obstacle
    EXPECT_EQ(obs.loc().x(), 1.0)<<"Obstacle X location not satisfied";
    EXPECT_EQ(obs.loc().y(), 1.0)<<"Obstacle Y location not satisfied";
    // EXPECT_EQ(obs.size_.x(), 2.0);
    // EXPECT_EQ(obs.size_.y(), 2.0);

    // Check if a point is inside the obstacle
    Eigen::Vector2d pointInside(1.5, 1.5);
    EXPECT_TRUE(obs.isInside(pointInside));

    // Check if a point is outside the obstacle
    Eigen::Vector2d pointOutside(3.5, 3.0);
    EXPECT_FALSE(obs.isInside(pointOutside));

    // Check collision with a segment that intersects the obstacle
    Eigen::Vector2d n1(0.0, 0.0);
    Eigen::Vector2d n2(2.0, 2.0);
    EXPECT_TRUE(obs.isCollide(n1, n2));

    // Check collision with a segment that does not intersect the obstacle
    Eigen::Vector2d n3(3.5, 3.0);
    Eigen::Vector2d n4(4.0, 4.0);
    EXPECT_FALSE(obs.isCollide(n3, n4));
}

TEST(RandomRange, random_range_test)
{
    RNG rng_;
    double x = rng_.uniform01();
    std::cout<<" Random BEtween 0&1: "<<x<<std::endl;
    EXPECT_LE(x,1.0);
    EXPECT_GE(x,0.0);
    double y_min_bound = -15.5;
    double y_max_bound = 15.5;
    double y = rng_.uniformReal(y_min_bound, y_max_bound);
    std::cout<<" Random BEtween [-15.5, 15.5]: "<<y<<std::endl;
    EXPECT_LE(y,y_max_bound);
    EXPECT_GE(y,y_min_bound);
}

// TEST(SMP, sampling_new_node)
// {
//     SMP smp_;

//     // auto new_node = smp_.sampler();
//     // ASSERT_NE(new_node, nullptr) << "Error: new_node is nullptr!";
//     std::cout<<" New NOde---------:: "<< smp_.goalFound<<std::endl;
//     // new_node->printInfo();

//     // double x = smp_.rng_.uniform01();
//     // EXPECT_LE(x,1.0);
//     // EXPECT_GE(x,0.0);

//     ASSERT_TRUE(true);

    
// }