#ifndef ROBOT_H
#define ROBOT_H

#include <rt_rrtstar/node.h>
#include <rt_rrtstar/obstacle.h>

#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>

#include <rt_rrtstar/simulationParam.h>
class Robot
{
public:
	//--------------------------------------------------------------Function
	// Default constructor  
	Robot() { setup(); }
	Robot(Eigen::Vector2d loc) { setup(loc);}
	// Default destructor  
	~Robot() {};
	void setup();
	void setup(Eigen::Vector2d loc);
	//Controller genrate force toward target
	void controller(Eigen::Vector2d target);
	//Find Path from assign node
	//void fly(Nodes *&nodes);
	// Return state of Robot
	bool isAlive() { return alive; }
	// Return X cordinate
	float x() { return location.x(); }
	// Return Y cordinate
	float y() { return location.y(); }
	// Return scanning accuracy of Robot
	float accu() { return accuracy; }
	// Return scanning radius of Robot
	float getScanRadius() { return scanRadius; }
	// Return Location of Robot
	Eigen::Vector2d getLocation() { return location; }
	//Return Color of Robot
	void fillEnviroment(std::list<std::shared_ptr<obstacles>> obst,std::list<std::shared_ptr<Node>> &node);
	void updateEnviroment(std::list<std::shared_ptr<Node>> &node, std::shared_ptr<obstacles>& obst);

    double distance(const Eigen::Vector2d& vec) const
    {
		// std::cout<<"calculating Car distance: "<<(this->location-vec).norm()<<std::endl;
        return (this->location-vec).norm();
    }
	//--------------------------------------------------------------Variables
private:
	bool alive;
	float scanRadius, mass, accuracy;
	Eigen::Vector2d location;
    std::shared_ptr<ros::NodeHandle> nh_;
    ros::Subscriber pose_sub_;
    ros::Publisher target_pose_pub_;

    void currentPoseCB(const geometry_msgs::PoseStampedConstPtr &msg);
	
};
#endif
