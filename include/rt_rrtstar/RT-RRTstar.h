#ifndef RT_RRT_STAR_H
#define RT_RRT_STAR_H
#include <queue>
#include <chrono>
#include <rt_rrtstar/InformedRRTstar.h>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
// #include"Robot.h"

struct nodes_compare
{
	bool operator()(const std::shared_ptr<Node> lhs, const std::shared_ptr<Node> rhs) const
	{
		if (lhs->location.x() != rhs->location.x())
			return lhs->location.x() < rhs->location.x();
		else
			return lhs->location.y() < rhs->location.y();
	}
};

class RTRRTstar : public InformedRRTstar
{
public:
	RTRRTstar();
	~RTRRTstar() = default;
	// void nextIter(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>>& obst,Eigen::Vector2d& agent);
	//(std::list<std::shared_ptr<Node>> &nodes,  std::list<std::shared_ptr<obstacles>>& obst, Eigen::Vector2d& agent);
	void nextIter(std::list<std::shared_ptr<Node>> &nodes,
				  std::list<std::shared_ptr<obstacles>> &obst,
				  std::shared_ptr<Node> u_ = nullptr,
				  const Eigen::VectorXd &agent = Eigen::Vector2d()) override;
	std::set<std::shared_ptr<Node>, nodes_compare> visited_set;
	bool goalDefined;
	std::list<std::shared_ptr<Node>> currPath;

private:
	void expandAndRewire(std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst);
	void updateNextBestPath();
	std::shared_ptr<Node> sample();
	std::shared_ptr<Node> getClosestNeighbour(std::shared_ptr<Node> u, std::list<std::shared_ptr<Node>> &nodes);
	void addNode(std::shared_ptr<Node> n, std::shared_ptr<Node> closest, std::list<std::shared_ptr<Node>> &nodes, std::list<std::shared_ptr<obstacles>> &obst);
	void rewireRandomNode(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node>> &nodes);
	void rewireFromRoot(std::list<std::shared_ptr<obstacles>> &obst, std::list<std::shared_ptr<Node>> &nodes);
	float cost(std::shared_ptr<Node> node);
	float getHeuristic(std::shared_ptr<Node> u);
	void changeRoot(std::shared_ptr<Node> nextPoint, std::list<std::shared_ptr<Node>> &nodes);
	bool isPathToGoalAvailable();
	// std::list<Nodes*> RTRRTstar::findNodesNear(Nodes u);

	std::list<std::shared_ptr<Node>> rewireRand;
	std::list<std::shared_ptr<Node>> rewireRoot;
	std::list<std::shared_ptr<Node>> closestNeighbours;

	std::list<std::shared_ptr<Node>> pushedToRewireRoot;

	// float timeKeeper;
	// std::chrono::time_point<std::chrono::system_clock> timeKeeper;
	std::chrono::time_point<std::chrono::steady_clock> timeKeeper;
	// Add a grid based indexing DS for nodes
	std::shared_ptr<ros::NodeHandle> nh_;
	ros::Publisher edge_checker_pub_;
	ros::Publisher sample_pub_;

	visualization_msgs::MarkerArray getEdge(const Eigen::Vector2d &n1, const Eigen::Vector2d &n2, const Eigen::Vector2d &obs, bool iscollided, const std::string &frame_id = "map")
	{
		visualization_msgs::MarkerArray marker_array;
		int marker_id = 0;
		ros::Time current_time = ros::Time::now();
		// Iterate through nodes to create point and line markers

		if (n1.array().isNaN().any() || n2.array().isNaN().any())
		{
			// Location contains NaN
			std::cout << "NaN detected in Edge" << std::endl;
			return marker_array; // Skip this node
		}
		// Node point marker
		visualization_msgs::Marker point_marker;
		point_marker.header.frame_id = frame_id;
		point_marker.header.stamp = current_time; // ros::Time::now();
		point_marker.ns = "col_nodes";
		point_marker.id = marker_id++;
		point_marker.type = visualization_msgs::Marker::SPHERE;
		point_marker.action = visualization_msgs::Marker::ADD;

		// Set node point properties
		point_marker.pose.position.x = n1.x();
		point_marker.pose.position.y = n1.y();
		point_marker.pose.position.z = 0.0;

		point_marker.scale.x = 0.5; // Sphere radius
		point_marker.scale.y = 0.5;
		point_marker.scale.z = 0.5;

		// Color based on node status
		point_marker.color.a = 0.5; // Transparency

		// Red for infinite cost nodes
		point_marker.color.r = 1.0;
		point_marker.color.g = 0.0;
		point_marker.color.b = 0.0;

		marker_array.markers.push_back(point_marker);
		// Set node point properties
		point_marker.pose.position.x = n2.x();
		point_marker.pose.position.y = n2.y();
		point_marker.pose.position.z = 0.0;
		marker_array.markers.push_back(point_marker);
		// obs
		point_marker.pose.position.x = obs.x();
		point_marker.pose.position.y = obs.y();
		point_marker.pose.position.z = 0.0;
		point_marker.color.r = 1.0;
		point_marker.color.g = 1.0;
		point_marker.color.b = 0.0;
		marker_array.markers.push_back(point_marker);

		// Line marker to parent (if parent exists)

		visualization_msgs::Marker line_marker;
		line_marker.header.frame_id = frame_id;
		line_marker.header.stamp = current_time; // ros::Time::now();
		line_marker.ns = "edge_connections";
		line_marker.id = marker_id++;
		line_marker.type = visualization_msgs::Marker::LINE_STRIP;
		line_marker.action = visualization_msgs::Marker::ADD;

		// Line points
		geometry_msgs::Point p1, p2;
		p1.x = n1.x();
		p1.y = n1.y();
		p1.z = 0.0;

		p2.x = n2.x();
		p2.y = n2.y();
		p2.z = 0.0;

		line_marker.points.push_back(p1);
		line_marker.points.push_back(p2);

		// Line properties
		line_marker.scale.x = 0.1; // Line width
		line_marker.color.a = 0.7;
		if (iscollided)
		{
			line_marker.color.r = 1.0;
			line_marker.color.g = 0.0;
			line_marker.color.b = 0.0;
		}
		else
		{
			line_marker.color.r = 0.0;
			line_marker.color.g = 1.0;
			line_marker.color.b = 0.0;
		}

		marker_array.markers.push_back(line_marker);

		return marker_array;
	}
	visualization_msgs::MarkerArray getSampleMarker(const Eigen::Vector2d &n1, const Eigen::Vector2d &n2, bool iscollided, const std::string &frame_id = "map")
	{
		visualization_msgs::MarkerArray marker_array;
		int marker_id = 0;
		ros::Time current_time = ros::Time::now();
		// Iterate through nodes to create point and line markers

		if (n1.array().isNaN().any() || n2.array().isNaN().any())
		{
			// Location contains NaN
			// std::cout << "NaN detected in Edge" << std::endl;
			return marker_array; // Skip this node
		}
		// Node point marker
		visualization_msgs::Marker point_marker;
		point_marker.header.frame_id = frame_id;
		point_marker.header.stamp = current_time; // ros::Time::now();
		point_marker.ns = "sample_nodes";
		point_marker.id = marker_id++;
		point_marker.type = visualization_msgs::Marker::SPHERE;
		point_marker.action = visualization_msgs::Marker::ADD;

		// Set node point properties
		point_marker.pose.position.x = n1.x();
		point_marker.pose.position.y = n1.y();
		point_marker.pose.position.z = 0.0;

		point_marker.scale.x = 0.5; // Sphere radius
		point_marker.scale.y = 0.5;
		point_marker.scale.z = 0.5;

		// Color based on node status
		point_marker.color.a = 1.0; // Transparency

		// Red for infinite cost nodes
		point_marker.color.r = 0.0;
		point_marker.color.g = 1.0;
		point_marker.color.b = 1.0;

		marker_array.markers.push_back(point_marker);
		// Set node point properties
		point_marker.id = marker_id++;
		point_marker.pose.position.x = n2.x();
		point_marker.pose.position.y = n2.y();
		point_marker.pose.position.z = 0.0;
		marker_array.markers.push_back(point_marker);

		if (SMP::isGoalSet())
		{
			// Set node point properties
			point_marker.pose.position.x = SMP::getGoal().x(); // n2.x();
			point_marker.pose.position.y = SMP::getGoal().y();
			point_marker.pose.position.z = 0.0;

			point_marker.scale.x = 0.5; // converge; // Sphere radius
			point_marker.scale.y = 0.5; // converge;
			point_marker.scale.z = 0.5;

			// Color based on node status
			point_marker.color.a = 1.0; // Transparency

			// Red for infinite cost nodes
			point_marker.color.r = 1.0;
			point_marker.color.g = 0.0;
			point_marker.color.b = 0.0;
			point_marker.id = marker_id++;
			marker_array.markers.push_back(point_marker);

			point_marker.id = marker_id++;
			point_marker.type = visualization_msgs::Marker::CYLINDER;
			point_marker.action = visualization_msgs::Marker::ADD;
			point_marker.scale.x = converge; // Sphere radius
			point_marker.scale.y = converge;
			point_marker.scale.z = 0.5;

			// Color based on node status
			point_marker.color.a = 0.8; // Transparency

			// Red for infinite cost nodes
			point_marker.color.r = 1.0;
			point_marker.color.g = 1.0;
			point_marker.color.b = 1.0;
			marker_array.markers.push_back(point_marker);
		}
		if (SMP::isTargetSet())
		{
			// Set node point properties
			point_marker.pose.position.x = SMP::target->location.x(); // n2.x();
			point_marker.pose.position.y = SMP::target->location.y();
			point_marker.pose.position.z = 0.0;

			point_marker.scale.x = 0.5; // converge; // Sphere radius
			point_marker.scale.y = 0.5; // converge;
			point_marker.scale.z = 0.5;

			// Color based on node status
			point_marker.color.a = 1.0; // Transparency

			// Red for infinite cost nodes
			point_marker.color.r = 1.0;
			point_marker.color.g = 0.0;
			point_marker.color.b = 0.0;
			point_marker.id = marker_id++;
			point_marker.type = visualization_msgs::Marker::SPHERE;
			point_marker.action = visualization_msgs::Marker::ADD;
			marker_array.markers.push_back(point_marker);

			point_marker.id = marker_id++;
			point_marker.type = visualization_msgs::Marker::CYLINDER;
			point_marker.action = visualization_msgs::Marker::ADD;
			point_marker.scale.x = converge; // Sphere radius
			point_marker.scale.y = converge;
			point_marker.scale.z = 0.5;

			// Color based on node status
			point_marker.color.a = 0.8; // Transparency

			// Red for infinite cost nodes
			point_marker.color.r = 1.0;
			point_marker.color.g = 0.0;
			point_marker.color.b = 1.0;
			marker_array.markers.push_back(point_marker);
		}
		// Line marker to parent (if parent exists)

		visualization_msgs::Marker line_marker;
		line_marker.header.frame_id = frame_id;
		line_marker.header.stamp = current_time; // ros::Time::now();
		line_marker.ns = "sample_connections";
		line_marker.id = marker_id++;
		line_marker.type = visualization_msgs::Marker::LINE_STRIP;
		line_marker.action = visualization_msgs::Marker::ADD;

		// Line points
		geometry_msgs::Point p1, p2;
		p1.x = n1.x();
		p1.y = n1.y();
		p1.z = 0.0;

		p2.x = n2.x();
		p2.y = n2.y();
		p2.z = 0.0;

		line_marker.points.push_back(p1);
		line_marker.points.push_back(p2);

		// Line properties
		line_marker.scale.x = 0.2; // Line width
		line_marker.color.a = 0.8;
		if (iscollided)
		{
			line_marker.color.r = 1.0;
			line_marker.color.g = 0.0;
			line_marker.color.b = 0.0;
		}
		else
		{
			line_marker.color.r = 0.0;
			line_marker.color.g = 1.0;
			line_marker.color.b = 0.0;
		}

		marker_array.markers.push_back(line_marker);

		return marker_array;
	}
};
#endif
