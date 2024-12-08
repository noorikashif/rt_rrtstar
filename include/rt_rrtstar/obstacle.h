#ifndef OBSTACLE_H  // Check if NODE_H is not defined
#define OBSTACLE_H  // Define NODE_H

#include <Eigen/Dense>
#include <memory>
#include <list>
#include <vector>

struct Segment
{
    Segment(double p0_x, double p0_y, double p1_x, double p1_y) : x0(p0_x), y0(p0_y), x1(p1_x), y1(p1_y)
    {
    }
	void update(double p0_x, double p0_y, double p1_x, double p1_y)
	{
		x0= p0_x; 
		y0=p0_y; 
		x1=p1_x;
		y1=p1_y;
	}
    double x0, y0, x1, y1;
};

class obstacles
{
public:
	obstacles();
	obstacles(const int& id, const Eigen::Vector2d& loc, const Eigen::Vector2d& size);
	~obstacles() = default;
	void update(const Eigen::Vector2d& loc, const Eigen::Vector2d& size);
	Eigen::Vector2d loc() const 
	{ 
		return location_; 
	}

	Eigen::Vector2d getSize() const 
	{ 
		return size_; 
	}
	
	double getX() { return location_.x();}
	double getY() { return location_.y();}
	double rad() { return size_.maxCoeff(); }
	double getDistance(Eigen::Vector2d& n);
	bool isCollide(const Eigen::Vector2d& n1, const Eigen::Vector2d& n2) ;

	bool isInside(Eigen::Vector2d&);
	int getId() const
	{
		return id_;
	}
private:
	Eigen::Vector2d location_;//,velocity,accelaration;
	Eigen::Vector2d size_;
	int id_;
	bool intersectionTest(const Segment &s0, const Segment &s1);
	std::vector<Segment> sides_;
	int monitor_obs_id_;
	
};
#endif