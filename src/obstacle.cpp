#include <rt_rrtstar/obstacle.h>
#include <iostream>
obstacles::obstacles()
{
	location_ = Eigen::Vector2d::Zero();
	size_ = Eigen::Vector2d::Zero();
	id_ = 0;
	monitor_obs_id_ = 4;
}

obstacles::obstacles(const int &id, const Eigen::Vector2d &loc, const Eigen::Vector2d &size)
{
	this->location_ = loc;
	this->size_ = size;
	this->id_ = id;
	double min_x = location_.x();
	double max_x = location_.x() + size_.x();
	double min_y = location_.y();
	double max_y = location_.y() + size_.y();
	sides_.clear();
	sides_.push_back(Segment(min_x, min_y, max_x, min_y));
	sides_.push_back(Segment(max_x, min_y, max_x, max_y));
	sides_.push_back(Segment(max_x, max_y, min_x, max_y));
	sides_.push_back(Segment(min_x, max_y, min_x, min_y));
}

// obstacles::~obstacles()
// {
// }
void obstacles::update(const Eigen::Vector2d &loc, const Eigen::Vector2d &size)
{
	this->location_ = loc;
	this->size_ = size;

	double min_x = location_.x();
	double max_x = location_.x() + size_.x();
	double min_y = location_.y();
	double max_y = location_.y() + size_.y();
	sides_[0].update(min_x, min_y, max_x, min_y);
	sides_[1].update(max_x, min_y, max_x, max_y);
	sides_[2].update(max_x, max_y, min_x, max_y);
	sides_[3].update(min_x, max_y, min_x, min_y);
}
bool obstacles::isCollide(const Eigen::Vector2d &n1, const Eigen::Vector2d &n2)
{
	Segment node(n1.x(), n1.y(), n2.x(), n2.y());
	for (const auto &segs : sides_)
	{
		if (intersectionTest(segs, node))
		{
			return true;
		}
	}

	return false;
}
double obstacles::getDistance(Eigen::Vector2d& n)
{
	double  min_dist =  std::numeric_limits<double>::infinity();
	for(const auto& seg: sides_)
	{	double dist =(n-Eigen::Vector2d(seg.x0, seg.y0)).norm();
		if(dist<min_dist)
			min_dist = dist;
	}
	return min_dist;
}
bool obstacles::isInside(Eigen::Vector2d &n)
{
	double min_x = location_.x();
	double max_x = location_.x() + size_.x();
	double min_y = location_.y();
	double max_y = location_.y() + size_.y();
	
	// std::cout<<"Obstacle check loc: ["<<location_.transpose()<<"]"<<std::endl;
	// printf("Minx: %f, MaxX: %f | ObjX: %f\n", min_x,max_x,n.x());
	// printf("MinY: %f, MaxY: %f | ObjY: %f\n", min_y,max_y,n.y());
	if ((n.x() >= min_x) && (n.x() <= max_x) && (n.y() >= min_y) && (n.y() <= max_y))
	{
		return true;
		// if (id_ == 5)
		// 	std::cout << "Collision detected for Node: [" << n.transpose() <<"]"<< std::endl;
	}
	// if(id_==monitor_obs_id_)
	// 	std::cout<<"Not Collided for Node: ["<<n.transpose()<<"]"<<std::endl;
	return false;
}

bool obstacles::intersectionTest(const Segment &s0, const Segment &s1)
{
	// adopted from:
	// http://stackoverflow.com/questions/563198/how-do-you-detect-where-two-line-segments-intersect/1201356#1201356
	double s10_x = s0.x1 - s0.x0;
	double s10_y = s0.y1 - s0.y0;
	double s32_x = s1.x1 - s1.x0;
	double s32_y = s1.y1 - s1.y0;
	double denom = s10_x * s32_y - s32_x * s10_y;
	if (fabs(denom) < std::numeric_limits<double>::epsilon())
		return false; // Collinear
	bool denomPositive = denom > 0;

	double s02_x = s0.x0 - s1.x0;
	double s02_y = s0.y0 - s1.y0;
	double s_numer = s10_x * s02_y - s10_y * s02_x;
	if ((s_numer < std::numeric_limits<float>::epsilon()) == denomPositive)
		return false; // No collision
	double t_numer = s32_x * s02_y - s32_y * s02_x;
	if ((t_numer < std::numeric_limits<float>::epsilon()) == denomPositive)
		return false; // No collision
	if (((s_numer - denom > -std::numeric_limits<float>::epsilon()) == denomPositive) ||
		((t_numer - denom > std::numeric_limits<float>::epsilon()) == denomPositive))
		return false; // No collision
	// if(id_==monitor_obs_id_)
	// 	printf("Collided Edge for: Node [%f,%f]---> [%f,%f]\n",s0.x1,s0.y1,s1.x0,s1.y0);
	return true;
}