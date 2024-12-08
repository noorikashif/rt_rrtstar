#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Path.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <custom_sim/ObstacleArray.h>
#include <rt_rrtstar/Environment.h>
#include <rt_rrtstar/robot.h>
#include <visualization_msgs/MarkerArray.h>
#include <mutex>

class PlannerNode
{
public:
    PlannerNode()
    {
        nh = std::make_shared<ros::NodeHandle>();
        obsSub = nh->subscribe("/obstacles", 10, &PlannerNode::obsCallback, this);
        tree_pub = nh->advertise<visualization_msgs::MarkerArray>("current_tree", 10);
        current_path_pub = nh->advertise<nav_msgs::Path>("current_path", 10);
        initialPoseSub = nh->subscribe("/initialpose", 10, &PlannerNode::initialPoseCallback, this);
        map = std::make_shared<Enviroment>();
        car = std::make_shared<Robot>();
    }
    ~PlannerNode() = default;
    void publish()
    {
        {
            std::lock_guard<std::mutex> lock(obst_mutex); // Lock the mutex
            // ROS_INFO("[%ld] Updated Car!! with Obs Size: %ld", i, obst.size());
            // std::cout << "[" << i << "] Updated Car!! with obs size: " << obst.size() << std::endl;
            if (obst.size() != 0)
                last_obst = obst;
        }

        if (last_obst.size() > 0)
            map->update(car, last_obst);

        tree_msg = convertNodesToMarkerArray(map->getAllNodes());
        current_path = convertNodesToPath(map->getPath());
        if (!current_path.poses.empty())
            current_path_pub.publish(current_path);
        tree_pub.publish(tree_msg);
    }

private:
    std::mutex obst_mutex;
    custom_sim::ObstacleArray obs;
    std::list<std::shared_ptr<obstacles>> obst;

    std::shared_ptr<ros::NodeHandle> nh;
    ros::Subscriber obsSub;
    ros::Publisher tree_pub;
    ros::Publisher current_path_pub;
    ros::Subscriber initialPoseSub;
    // std::shared_ptr<Enviroment> map = std::make_shared<Enviroment>();
    std::shared_ptr<Enviroment> map;
    std::shared_ptr<Robot> car;

    visualization_msgs::MarkerArray tree_msg;
    std::list<std::shared_ptr<obstacles>> last_obst;
    nav_msgs::Path current_path;

    visualization_msgs::MarkerArray convertNodesToMarkerArray(
        const std::list<std::shared_ptr<Node>> &nodes,
        const std::string &frame_id = "map")
    {
        visualization_msgs::MarkerArray marker_array;
        int marker_id = 0;
        ros::Time current_time = ros::Time::now();
        // Iterate through nodes to create point and line markers
        for (const auto &node : nodes)
        {
            if (node->location.array().isNaN().any())
            {
                // Location contains NaN
                // std::cout << "NaN detected in location" << std::endl;
                continue; // Skip this node
            }
            // Node point marker
            visualization_msgs::Marker point_marker;
            point_marker.header.frame_id = frame_id;
            point_marker.header.stamp = current_time; // ros::Time::now();
            point_marker.ns = "nodes";
            point_marker.id = marker_id++;
            point_marker.type = visualization_msgs::Marker::SPHERE;
            point_marker.action = visualization_msgs::Marker::ADD;

            // Set node point properties
            point_marker.pose.position.x = node->location.x();
            point_marker.pose.position.y = node->location.y();
            point_marker.pose.position.z = 0.0;

            point_marker.scale.x = 0.2; // Sphere radius
            point_marker.scale.y = 0.2;
            point_marker.scale.z = 0.2;

            // Color based on node status
            point_marker.color.a = node->alive ? 1.0 : 0.5; // Transparency
            if (node->costToStart == std::numeric_limits<double>::infinity())
            {
                // Red for infinite cost nodes
                point_marker.color.r = 1.0;
                point_marker.color.g = 1.0;
                point_marker.color.b = 0.0;
            }
            else
            {
                // Default bluish color
                point_marker.color.r = 0.0;
                point_marker.color.g = 0.0;
                point_marker.color.b = 1.0;
            }

            marker_array.markers.push_back(point_marker);

            // Line marker to parent (if parent exists)
            if (node->parent != nullptr) //.expired())
            {
                auto parent = node->parent; //.lock();
                if (parent)
                {
                    visualization_msgs::Marker line_marker;
                    line_marker.header.frame_id = frame_id;
                    line_marker.header.stamp = current_time; // ros::Time::now();
                    line_marker.ns = "node_connections";
                    line_marker.id = marker_id++;
                    line_marker.type = visualization_msgs::Marker::LINE_STRIP;
                    line_marker.action = visualization_msgs::Marker::ADD;

                    // Line points
                    geometry_msgs::Point p1, p2;
                    p1.x = node->location.x();
                    p1.y = node->location.y();
                    p1.z = 0.0;

                    p2.x = parent->location.x();
                    p2.y = parent->location.y();
                    p2.z = 0.0;

                    line_marker.points.push_back(p1);
                    line_marker.points.push_back(p2);

                    // Line properties
                    line_marker.scale.x = 0.05; // Line width
                    line_marker.color.a = 1.0;
                    line_marker.color.r = 0.5;
                    line_marker.color.g = 0.5;
                    line_marker.color.b = 0.5;

                    marker_array.markers.push_back(line_marker);
                }
            }
        }

        return marker_array;
    }

    nav_msgs::Path convertNodesToPath(
        const std::list<std::shared_ptr<Node>> &nodes,
        const std::string &frame_id = "map")
    {
        Eigen::Vector2d diff;
        std::shared_ptr<Node> prev_node = nullptr;
        geometry_msgs::PoseStamped pose;
        nav_msgs::Path path_msg;

        path_msg.header.frame_id = frame_id;

        path_msg.header.stamp = ros::Time::now();
        pose.header = path_msg.header;

        for (const auto &node : nodes)
        {
            if (node->location.array().isNaN().any())
            {
                // Skip invalid nodes
                continue;
            }

            pose.pose.position.x = node->location.x();
            pose.pose.position.y = node->location.y();
            pose.pose.position.z = 0.0;

            if (node->parent != nullptr)
            {
                diff = (node->parent->location - node->location);
                double yaw = atan2(diff.y(), diff.x());
                tf2::Quaternion quat;
                quat.setRPY(0.0, 0.0, yaw);
                quat.normalize();
                pose.pose.orientation = tf2::toMsg(quat);

                prev_node = node;
            }
            else if (prev_node != nullptr)
            {
                diff = (node->location - prev_node->location);
                double yaw = atan2(diff.y(), diff.x());
                tf2::Quaternion quat;
                quat.setRPY(0.0, 0.0, yaw);
                quat.normalize();
                pose.pose.orientation = tf2::toMsg(quat);
            }
            else
            {
                // Default orientation (identity quaternion)
                pose.pose.orientation.w = 1.0;
                pose.pose.orientation.x = 0.0;
                pose.pose.orientation.y = 0.0;
                pose.pose.orientation.z = 0.0;
            }

            path_msg.poses.push_back(pose);
        }

        return path_msg;
    }
    void obsCallback(const custom_sim::ObstacleArray::ConstPtr &msg)
    {
        std::lock_guard<std::mutex> lock(obst_mutex); // Lock the mutex

        obst.clear();
        for (const auto &single_obs : msg->obstacles)
        {
            std::shared_ptr<obstacles> ob = std::make_shared<obstacles>(
                single_obs.id,
                Eigen::Vector2d(single_obs.position.x, single_obs.position.y),
                Eigen::Vector2d(single_obs.size.x, single_obs.size.y));

            obst.push_back(ob);
        }
    }
    void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
    {
        // Extract x and y from the message
        Eigen::Vector2d target_pose(msg->pose.pose.position.x, msg->pose.pose.position.y);

        // Update the planner's target pose
        map->targetSet(target_pose);

        ROS_INFO("[initialPoseCallback] Received initial pose: [%.2f, %.2f]", target_pose.x(), target_pose.y());
    }
};
int main(int argc, char **argv)
{
    ros::init(argc, argv, "main_rtrrtstart_node");
    // ros::NodeHandle nh;
    // ros::Subscriber obsSub = nh.subscribe("/obstacles", 10, obsCallback);
    // ros::Publisher tree_pub = nh.advertise<visualization_msgs::MarkerArray>("current_tree", 10);
    // ros::Publisher current_path_pub = nh.advertise<nav_msgs::Path>("current_path", 10);
    // ros::Subscriber initialPoseSub = nh.subscribe("/initialpose", 10, initialPoseCallback);
    // std::shared_ptr<Enviroment> map = std::make_shared<Enviroment>();
    // std::shared_ptr<Robot> car = std::make_shared<Robot>();
    std::shared_ptr<PlannerNode> planner = std::make_shared<PlannerNode>();
    unsigned long int i = 0;
    ros::Rate r(20);
    // visualization_msgs::MarkerArray tree_msg;
    // std::list<std::shared_ptr<obstacles>> last_obst;
    // nav_msgs::Path current_path;
    while (ros::ok())
    {

        ros::spinOnce(); // Process callbacks first

        // {
        //     std::lock_guard<std::mutex> lock(obst_mutex); // Lock the mutex
        //     // ROS_INFO("[%ld] Updated Car!! with Obs Size: %ld", i, obst.size());
        //     // std::cout << "[" << i << "] Updated Car!! with obs size: " << obst.size() << std::endl;
        //     if (obst.size() != 0)
        //         last_obst = obst;
        // }

        // if (last_obst.size() > 0)
        //     map->update(car, last_obst);

        // tree_msg = convertNodesToMarkerArray(map->getAllNodes());
        // current_path = convertNodesToPath(map->getPath());
        // if (!current_path.poses.empty())
        //     current_path_pub.publish(current_path);
        // tree_pub.publish(tree_msg);
        planner->publish();
        r.sleep();
        i++;
    }
    return 0;
}