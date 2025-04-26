#include <csignal>

#include "MapManager.h"
#include "FrontierDetector.h"
#include "NavigationController.h"
#include "VisualizationManager.h"
#include "SensorProcessor.h"
#include "FrontierExplorer.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "frontier_exploration_node");
    FrontierExplorer explorer;
    signal(SIGINT, explorer.stop_robot_move);
    explorer.mainLoop();
    return 0;
}


