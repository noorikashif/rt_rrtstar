#include<rt_rrtstar/Environment.h>

void Enviroment::setup()
{
    home = Eigen::Vector2d(startx, starty);
	// home.set(startx, starty);
	std::shared_ptr<Node> start = std::make_shared<Node>(startx, starty, 0);
	this->nodes.push_back(start);
	rtrrtstar.setRoot(this->nodes.front());

	goal=Eigen::Vector2d(goalx, goaly);
    rtrrtstar.setStart(startx, starty);
	// SMP::setStart(startx, starty);
	targetSet(goal);
    rtrrtstar.setGoalFound(false);
	std::cout <<  "Env setup default\n";
	// SMP::goalFound = false;
}


void Enviroment::setup(Eigen::Vector2d _start)
{
	// gui.setup();
	// gui.add(guiRad.setup("Radius", rrtstarradius, 10, 200));
	// gui.add(guiEpsilon.setup("Epsilon",epsilon , 5, 150));
	home = _start;

	std::shared_ptr<Node> start = std::make_shared<Node>(home.x(), home.y(), 0);
	this->nodes.push_back(start);
    rtrrtstar.setRoot(this->nodes.front());
	// SMP::root = &(this->nodes.front());
	goal=Eigen::Vector2d(goalx, goaly);
	
	// SMP::start.set(startx, starty);
    rtrrtstar.setStart(startx, starty);
	// rtrrtstar.setGoal(goalx,goaly);
	targetSet(goal);
	// SMP::goalFound = false;
    rtrrtstar.setGoalFound(false);
	std::cout <<  "Env setup start\n";
}

void Enviroment::update(std::shared_ptr<Robot> car, std::list<std::shared_ptr<obstacles>> obst)
{
	//RRTstar - 
	//rrtstar.nextIter(nodes, obst);

	//Informed RRT*-
	//irrtstar.nextIter(nodes, obst);
	//InformedRRTstar::usingInformedRRTstar = true;

	//RTRRTstar-
	// std::cout<<"I am in ENv Update!\n";
	if (car->distance(rtrrtstar.getGoal()) < converge)
		planner = false;
	// std::cout<<"Planner is: "<<planner<<std::endl;
	if (planner)
	{
		// std::cout<<"Moving car now!\n";
		car->fillEnviroment(obst, nodes);
		
		if(!rtrrtstar.checkCollision(rtrrtstar.getRootLoc(), car->getLocation(),obst))
		{
			rtrrtstar.setStart(car->getLocation().x(),car->getLocation().y());
			std::cout<<"Coolisiong from start detected!\n";
		}
		car->controller(rtrrtstar.getRootLoc());
		// car->update();
	}
	else
	{
		car->controller(car->getLocation());
	}

	// std::cout<<"Going for RRT Next Iter now!\n";
	// if(rtrrtstar.isTargetSet())
		rtrrtstar.nextIter(nodes, obst, nullptr,car->getLocation());

	if (planner && rtrrtstar.isGoalFound())//.isTargetSet())
	{
		path = rtrrtstar.currPath;
		// std::cout<<"Got path of size: "<<path.size()<<std::endl;
		rtrrtstar.currPath.clear();
	}
	
	//Following is Informed RRT-star stuff
	/*
	if (SMP::sampledInGoalRegion)
		SMP::sampledInGoalRegion = false;

	if (SMP::target != NULL && !SMP::moveNow && InformedRRTstar::usingInformedRRTstar)
	{
		path.clear();
		Nodes *pathNode = SMP::target;
		do
		{
			path.push_back(pathNode);
			pathNode = pathNode->parent;
		} while (pathNode->parent != NULL);
		//planner = !planner;
		path.reverse();
	}
	if (SMP::moveNow && InformedRRTstar::usingInformedRRTstar) {
		std::list<Nodes*>::iterator pathIt = path.begin();

		while(pathIt !=path.end()){
			if ((*pathIt)->alive) {
				car->controller((*pathIt)->location);
				float dist= (*pathIt)->location.distance(car->getLocation());
				if (dist < 2.0) (*pathIt)->alive = false;
				break;
			}
			pathIt++;
		}
		if(pathIt!=path.end())
		car->update();

	}*/
}

void Enviroment::targetSet(Eigen::Vector2d loc)
{
	goal = loc;
	// SMP::goal = goal;
    rtrrtstar.setGoal(goal.x(),goal.y());

	rtrrtstar.goalDefined = true;
	
	planner = true;
	std::list<std::shared_ptr<Node>>::iterator it = nodes.begin();
	while (it != nodes.end())
	{
		if ((*it)->distance(loc) < converge)
		{
			rtrrtstar.setTarget(*it);
			// rtrrtstar.setGoalFound(false);
			// path.clear();
			std::cout<<"GOING HERE@: | goal FOund: "<<rtrrtstar.isGoalFound()<<std::endl;
			return;
		}
		it++;
	}
	rtrrtstar.setGoalFound(false);
    rtrrtstar.resetTarget();
	// SMP::target = NULL;
	path.clear();
	// goalin = true;
	std::cout<<"===============Target Set======| goal FOund: "<<rtrrtstar.isGoalFound()<<std::endl;
}