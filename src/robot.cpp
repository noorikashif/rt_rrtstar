
#include <rt_rrtstar/robot.h>

void Robot::setup()
{
    Eigen::Vector2d dummy = Eigen::Vector2d::Zero();
    this->setup(dummy);
}

void Robot::setup(Eigen::Vector2d loc)
{
    alive = false;
    scanRadius = sensorRadius;
    accuracy = accur;
    location = loc;

    nh_ = std::make_shared<ros::NodeHandle>();

    target_pose_pub_ = nh_->advertise<geometry_msgs::Point>("target_pose", 1);
    pose_sub_ = nh_->subscribe("/current_pose", 10, &Robot::currentPoseCB, this);

}
void Robot::currentPoseCB(const geometry_msgs::PoseStampedConstPtr &msg)
{
    location(0) = msg->pose.position.x;//point.x;
    location(1) = msg->pose.position.y;
    alive = true;
}

void Robot::controller(Eigen::Vector2d target)
{
    geometry_msgs::Point target_point;
    target_point.x = target.x();
    target_point.y = target.y();
    target_point.z = 0.0;

    target_pose_pub_.publish(target_point);
    // ROS_INFO("Published TaregtPose AS");
    // std::cout << "Published Target Pose : [" << target_point.x << ", " << target_point.y << "]\n";
}

void Robot::fillEnviroment(std::list<std::shared_ptr<obstacles>> obst, std::list<std::shared_ptr<Node>> &node)
{
    // check for enviroment
    for (auto index : obst)
    {
        float dist = index->getDistance(location);//this->distance(index->loc());
        if (dist <= this->scanRadius )//+ index->rad())
        {
            // std::cout<<"Obstacle in range: "<<index->getId()<<"| Dist: "<<dist<<std::endl;
            this->updateEnviroment(node, index);
        }
    }
}

void Robot::updateEnviroment(std::list<std::shared_ptr<Node>> &node, std::shared_ptr<obstacles>& obst)
{
    std::list<std::shared_ptr<Node>>::iterator it = node.begin();
    // std::cout<<"Updating Robot ENvoronment for: "<<node.size()<<" Nodes!!\n";
    while (it != node.end())
    {   
        if(obst->isInside((*it)->location))
        {
            // std::cout<<" Node inside Obstacle["<<obst->getId()<<"]:  "<<(*it)->location.transpose()<<std::endl;
            (*it)->costToStart = inf;
            (*it)->alive = false;
        }
        // else
        //     std::cout<<" Node NOT inside Obstacle["<<obst->getId()<<"]:  "<<(*it)->location.transpose()<<std::endl;

        // float dist = (*it)->distance(obst->loc());
        // if (dist <= obst->rad())
        // {
            
        //     (*it)->costToStart = inf;
        //     (*it)->alive = false;
        // }
        it++;
    }
    
}