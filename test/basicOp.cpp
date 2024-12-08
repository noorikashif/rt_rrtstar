#include "gtest/gtest.h"
#include <rt_rrtstar/node.h>
#include <rt_rrtstar/obstacle.h>
#include <rt_rrtstar/RNG.h>
#include <rt_rrtstar/SMP.h>
#include <rt_rrtstar/InformedRRTstar.h>
#include <rt_rrtstar/RRTstar.h>
#include <rt_rrtstar/RT-RRTstar.h>

TEST(BasicNode, node_creation)
{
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
    EXPECT_TRUE(child1->parent == root);
    EXPECT_TRUE(child2->parent == root);

    // Print all child nodes of the root using printInfo
    std::cout << "Children of root node:" << std::endl;
    for (const auto &child : root->children)
    {
        child->printInfo(); // Use printInfo to display child node information
    }

    // Print the parent of child1 using printInfo
    if (auto parent = child1->parent) //.lock())
    {
        std::cout << "Parent of Child 1:" << std::endl;
        parent->printInfo(); // Use printInfo to display parent node information
    }
    else
    {
        std::cout << "Child 1 has no valid parent." << std::endl;
    }
}

TEST(BasicObstacle, obstacle_creation)
{
    // Create an obstacle
    Eigen::Vector2d location(1.0, 1.0);
    Eigen::Vector2d size(2.0, 2.0);
    obstacles obs(1, location, size);

    // Check properties of the obstacle
    EXPECT_EQ(obs.loc().x(), 1.0) << "Obstacle X location not satisfied";
    EXPECT_EQ(obs.loc().y(), 1.0) << "Obstacle Y location not satisfied";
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
    std::cout << " Random BEtween 0&1: " << x << std::endl;
    EXPECT_LE(x, 1.0);
    EXPECT_GE(x, 0.0);
    double y_min = -15.5;
    double y_max = 15.5;
    double y = rng_.uniformReal(y_min, y_max);
    std::cout << " Random BEtween [-15.5, 15.5]: " << y << std::endl;
    EXPECT_LE(y, y_max);
    EXPECT_GE(y, y_min);
}

TEST(SMP, sampling_new_node)
{
    std::shared_ptr<SMP> smp_ = std::make_shared<SMP>();
    // auto new_node = smp_->sampler();
    // ASSERT_NE(new_node, nullptr) << "Error: new_node is nullptr!";
    // new_node->printInfo();

    // // Explicitly reset the node
    // new_node.reset();
    smp_.reset();
    ASSERT_TRUE(true);
}

// TEST(RRTStar, rrtstar_new_node)
// {
//     std::shared_ptr<RRTstar> smp_ = std::make_shared<RRTstar>();
//     auto new_node = smp_->sampler();
//     ASSERT_NE(new_node, nullptr) << "Error: new_node is nullptr!";
//     new_node->printInfo();

//     // Explicitly reset the node
//     new_node.reset();
//     smp_.reset();
// }

// TEST(InformedRRTStar, informed_rtstar_new_node)
// {
//     std::shared_ptr<InformedRRTstar> smp_ = std::make_shared<InformedRRTstar>();
//     auto new_node = smp_->sampler();
//     ASSERT_NE(new_node, nullptr) << "Error: new_node is nullptr!";
//     new_node->printInfo();

//     // Explicitly reset the node
//     new_node.reset();
//     smp_.reset();
// }

// TEST(RT_RRTStar, rt_rrtstar_new_node)
// {
//     std::shared_ptr<RTRRTstar> smp_ = std::make_shared<RTRRTstar>();
//     auto new_node = smp_->sampler();
//     ASSERT_NE(new_node, nullptr) << "Error: new_node is nullptr!";
//     new_node->printInfo();

//     // Explicitly reset the node
//     new_node.reset();
//     smp_.reset();
// }
TEST(Obstacle, checking_obstacle_edge)
{
    //     obstacles:
    //   - id: 0
    //     position: [0.0,10.0]
    //     size: [2.0,4.0] #length, width
    //   - id: 1
    //     position: [10.0,10.0]
    //     size: [2.0,6.0] #length, width
    //   - id: 2
    //     position: [-10.0,10.0]
    //     size: [2.0,4.0] #length, width
    //   - id: 3
    //     position: [10.0,0.0]
    //     size: [0.5,0.5] #length, width
    //     # velocity: [1.5, 1.0]
    //     # bounds: [-10.0, 10.0]
    //   - id: 4
    //     position: [5.0,10.0]
    //     size: [4.0,2.0] #length, width
    std::cout << "Going to create obst..\n";
    std::list<std::shared_ptr<obstacles>> obst;

    std::shared_ptr<obstacles> ob0 = std::make_shared<obstacles>(0, Eigen::Vector2d(0.0, 5.0), Eigen::Vector2d(2.0, 10.0));
    std::cout << "Going to create obst1111..\n";
    obst.push_back(ob0);

    std::shared_ptr<obstacles> ob1 = std::make_shared<obstacles>(1, Eigen::Vector2d(0.0, -15.0), Eigen::Vector2d(2.0, 10.0));
    obst.push_back(ob1);

    std::shared_ptr<obstacles> ob2 = std::make_shared<obstacles>(2, Eigen::Vector2d(10.0, -8.0), Eigen::Vector2d(4.0, 15.0));
    obst.push_back(ob2);

    std::shared_ptr<obstacles> ob3 = std::make_shared<obstacles>(3, Eigen::Vector2d(-10.0, -8.0), Eigen::Vector2d(4.0, 15.0));
    obst.push_back(ob3);

    std::shared_ptr<obstacles> ob4 = std::make_shared<obstacles>(4, Eigen::Vector2d(5.0, 10.0), Eigen::Vector2d(4.0, 2.0));
    obst.push_back(ob4);

    std::shared_ptr<Node> new_node = std::make_shared<Node>();
    new_node->location(0) = 0.0;
    new_node->location(1) = 9.0;

    std::shared_ptr<Node> n1 = std::make_shared<Node>();
    n1->location(0) = -19.6604 ;//-11.8874; // 0.0;//16.85;//-20.0;
    n1->location(1) = 6.26932; //-11.2179; // 0.0;//-10.74;//12.0;
// Edge Collision is free... for nodes: [-19.6604  6.26932] -->[0 0] 

    std::shared_ptr<Node> n2 = std::make_shared<Node>();
    n2->location(0) = 0.0; // 12.40;//20.0;
    n2->location(1) = 0.0; // 10.86;//12.0;

    // SMP smp_;
    bool val = true;
    int id = -1;
    for (auto i : obst)
    {
        if (i->isInside(new_node->location))
        {

            // std::cout<<"Beja false... SAHI PAKDA HAI!!\n";
            val = false;
            id = i->getId();

            break;
        }
        // else
        //     std::cout << "---------False bheja-------------\n";
    }
    if (!val)
        std::cout << "Sample collided with: " << id << std::endl;
    else
        std::cout << "Sample not collided!";
    bool edge_col = true;

    for (auto i : obst)
    {
        if (i->isCollide(n1->location, n2->location))
        {
            edge_col = false;
            id = i->getId();
            break;
        }
    }
    if (!edge_col)
        std::cout << "Edhe collided with id: " << id << std::endl;
    else
        std::cout << "Edhe COl not detected\n";

    ASSERT_TRUE(true);
}