/**
 * *********************************************************
 *
 * @file: graph_planner.cpp
 * @brief: Contains the graph planner ROS wrapper class
 * @author: Yang Haodong
 * @date: 2023-10-26
 * @version: 1.0
 *
 * Copyright (c) 2024, Yang Haodong.
 * All rights reserved.
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */
#include <pluginlib/class_list_macros.h>
#include <std_msgs/Float64.h>
#include <tf2/utils.h>

#include "graph_planner.h"
#include "fm_escape.h"
#include "a_star_my.h"
#include "a_star.h"
#include "jump_point_search.h"
#include "d_star.h"
#include "lpa_star.h"
#include "d_star_lite.h"
#include "voronoi.h"
#include "theta_star.h"
#include "lazy_theta_star.h"
#include "s_theta_star.h"
#include "hybrid_a_star.h"
#include "fm2_planner.h"
#include "fm2star_planner.h"

PLUGINLIB_EXPORT_CLASS(graph_planner::GraphPlanner, nav_core::BaseGlobalPlanner)

namespace graph_planner
{
/**
 * @brief Construct a new Graph Planner object
 */
GraphPlanner::GraphPlanner() : initialized_(false), g_planner_(nullptr)
{
}

/**
 * @brief Construct a new Graph Planner object
 * @param name        planner name
 * @param costmap_ros the cost map to use for assigning costs to trajectories
 */
GraphPlanner::GraphPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros) : GraphPlanner()
{
  initialize(name, costmap_ros);
}

/**
 * @brief Planner initialization
 * @param name       planner name
 * @param costmapRos costmap ROS wrapper
 */
void GraphPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmapRos)
{
  costmap_ros_ = costmapRos;
  initialize(name);
}

/**
 * @brief Planner initialization
 * @param name     planner name
 * @param costmap  costmap pointer
 * @param frame_id costmap frame ID
 */
void GraphPlanner::initialize(std::string name)
{
  if (!initialized_)
  {
    initialized_ = true;

    // initialize ROS node
    ros::NodeHandle private_nh("~/" + name);

    // costmap frame ID
    frame_id_ = costmap_ros_->getGlobalFrameID();

    private_nh.param("obstacle_factor", factor_, 0.5);        // obstacle factor
    private_nh.param("default_tolerance", tolerance_, 0.0);   // error tolerance
    private_nh.param("outline_map", is_outline_, false);      // whether outline the map or not
    private_nh.param("expand_zone", is_expand_, false);       // whether publish expand zone or not
    private_nh.param("voronoi_map", is_voronoi_map_, false);  // whether to store Voronoi map or not

    private_nh.param("fm2/adaptive_escape", adaptive_escape_, false);
    private_nh.param("fm2/escape_min_radius", escape_floor_, 0.0);
    // planner name
    private_nh.param("planner_name", planner_name_, std::string("a_star"));

    auto costmap = costmap_ros_->getCostmap();

    if (planner_name_ == "a_star")
      g_planner_ = std::make_shared<global_planner::AStar>(costmap);
    else if (planner_name_ == "a_star_my")
      g_planner_ = std::make_shared<global_planner::AStar_M>(costmap);
    else if (planner_name_ == "fm2")
      g_planner_ = std::make_shared<global_planner::FM2_Planner>(costmap_ros_, costmap, private_nh);
    else if (planner_name_ == "fm2star")
      g_planner_ = std::make_shared<global_planner::FM2Star_Planner>(costmap_ros_, costmap, private_nh);
    else if (planner_name_ == "dijkstra")
      g_planner_ = std::make_shared<global_planner::AStar>(costmap, true);
    else if (planner_name_ == "gbfs")
      g_planner_ = std::make_shared<global_planner::AStar>(costmap, false, true);
    else if (planner_name_ == "jps")
      g_planner_ = std::make_shared<global_planner::JumpPointSearch>(costmap);
    else if (planner_name_ == "d_star")
      g_planner_ = std::make_shared<global_planner::DStar>(costmap);
    else if (planner_name_ == "lpa_star")
      g_planner_ = std::make_shared<global_planner::LPAStar>(costmap);
    else if (planner_name_ == "d_star_lite")
      g_planner_ = std::make_shared<global_planner::DStarLite>(costmap);
    else if (planner_name_ == "voronoi")
      g_planner_ = std::make_shared<global_planner::VoronoiPlanner>(
          costmap, costmap_ros_->getLayeredCostmap()->getCircumscribedRadius());
    else if (planner_name_ == "theta_star")
      g_planner_ = std::make_shared<global_planner::ThetaStar>(costmap);
    else if (planner_name_ == "lazy_theta_star")
      g_planner_ = std::make_shared<global_planner::LazyThetaStar>(costmap);
    else if (planner_name_ == "s_theta_star")
      g_planner_ = std::make_shared<global_planner::SThetaStar>(costmap);
    else if (planner_name_ == "hybrid_a_star")
    {
      bool is_reverse;  // whether reverse operation is allowed
      double max_curv;  // maximum curvature of model
      private_nh.param("is_reverse", is_reverse, false);
      private_nh.param("max_curv", max_curv, 1.0);
      g_planner_ = std::make_shared<global_planner::HybridAStar>(costmap, is_reverse, max_curv);
    }
    else
      ROS_ERROR("Unknown planner name: %s", planner_name_.c_str());

    g_planner_->setFactor(factor_);

    ROS_INFO("Using global graph planner: %s", planner_name_.c_str());

    // register planning publisher
    plan_pub_ = private_nh.advertise<nav_msgs::Path>("plan", 1);
    arrival_time_pub_ = private_nh.advertise<std_msgs::Float64>("arrival_time", 1);

    // register explorer visualization publisher
    expand_pub_ = private_nh.advertise<nav_msgs::OccupancyGrid>("expand", 1);

    // register planning service
    make_plan_srv_ = private_nh.advertiseService("make_plan", &GraphPlanner::makePlanService, this);
  }
  else
  {
    ROS_WARN("This planner has already been initialized, you can't call it twice, doing nothing");
  }
}

/**
 * @brief plan a path given start and goal in world map
 * @param start start in world map
 * @param goal  goal in world map
 * @param plan  plan
 * @return true if find a path successfully, else false
 */
bool GraphPlanner::makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                            std::vector<geometry_msgs::PoseStamped>& plan)
{
  return makePlan(start, goal, tolerance_, plan);
}

/**
 * @brief Plan a path given start and goal in world map
 * @param start     start in world map
 * @param goal      goal in world map
 * @param plan      plan
 * @param tolerance error tolerance
 * @return true if find a path successfully, else false
 */
bool GraphPlanner::makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                            double tolerance, std::vector<geometry_msgs::PoseStamped>& plan)
{
  // start thread mutex
  std::unique_lock<costmap_2d::Costmap2D::mutex_t> lock(*g_planner_->getCostMap()->getMutex());
  if (!initialized_)
  {
    ROS_ERROR("This planner has not been initialized yet, but it is being used, please call initialize() before use");
    return false;
  }

  // clear existing plan
  plan.clear();

  // judege whether start and goal node in costmap frame or not
  if (start.header.frame_id != frame_id_ || goal.header.frame_id != frame_id_)
  {
    ROS_ERROR("The start or goal pose passed to this planner must be in %s frame. It is instead in %s and %s frame.",
              frame_id_.c_str(), start.header.frame_id.c_str(), goal.header.frame_id.c_str());
    return false;
  }

  // get goal and start node coordinate tranform from world to costmap
  unsigned int g_start_x, g_start_y, g_goal_x, g_goal_y;
  double wx, wy;

  wx = start.pose.position.x, wy = start.pose.position.y;
  if (!g_planner_->world2Map(wx, wy, g_start_x, g_start_y))
  {
    ROS_WARN(
        "The robot's start position is off the global costmap. Planning will always fail, are you sure the robot has "
        "been properly localized?");
    return false;
  }

  wx = goal.pose.position.x, wy = goal.pose.position.y;
  if (!g_planner_->world2Map(wx, wy, g_goal_x, g_goal_y))
  {
    ROS_WARN_THROTTLE(1.0,
                      "The goal sent to the global planner is off the global costmap. Planning will always fail to "
                      "this goal.");
    return false;
  }

  // outline the map
  if (is_outline_)
    g_planner_->outlineMap();

  // calculate voronoi map
  bool voronoi_layer_exist = false;
  if (is_voronoi_map_)
  {
    for (auto layer = costmap_ros_->getLayeredCostmap()->getPlugins()->begin();
         layer != costmap_ros_->getLayeredCostmap()->getPlugins()->end(); ++layer)
    {
      boost::shared_ptr<costmap_2d::VoronoiLayer> voronoi_layer =
          boost::dynamic_pointer_cast<costmap_2d::VoronoiLayer>(*layer);
      if (voronoi_layer)
      {
        voronoi_layer_exist = true;
        boost::unique_lock<boost::mutex> lock(voronoi_layer->getMutex());
        voronoi_ = voronoi_layer->getVoronoi();
        break;
      }
    }
    if (!voronoi_layer_exist)
      ROS_WARN("Failed to get a Voronoi layer for potentional application.");
  }

  // calculate path
  std::vector<Node> path;
  std::vector<Node> expand;
  bool path_found = false;

  // init start and goal
  Node start_node(g_start_x, g_start_y, 0, 0, g_planner_->grid2Index(g_start_x, g_start_y), -1);
  Node goal_node(g_goal_x, g_goal_y, 0, 0, g_planner_->grid2Index(g_goal_x, g_goal_y), -1);

  // planning
  if (planner_name_ == "voronoi")
  {
    if (!voronoi_layer_exist)
      ROS_ERROR("Failed to get a Voronoi layer for Voronoi planner.");
    path_found = std::dynamic_pointer_cast<global_planner::VoronoiPlanner>(g_planner_)
                     ->plan(voronoi_, start_node, goal_node, path);
  }
  else if (planner_name_ == "hybrid_a_star")
  {
    // using world frame
    global_planner::HybridAStar::HybridNode h_start(start.pose.position.x, start.pose.position.y,
                                                    tf2::getYaw(start.pose.orientation));
    global_planner::HybridAStar::HybridNode h_goal(goal.pose.position.x, goal.pose.position.y,
                                                   tf2::getYaw(goal.pose.orientation));
    path_found =
        std::dynamic_pointer_cast<global_planner::HybridAStar>(g_planner_)->plan(h_start, h_goal, path, expand);
  }
  else if (planner_name_ == "fm2" || planner_name_ == "fm2star")
  {
    auto* map = costmap_ros_->getCostmap();
    auto fm = std::dynamic_pointer_cast<global_planner::FM2_Planner>(g_planner_);
    auto star = std::dynamic_pointer_cast<global_planner::FM2Star_Planner>(g_planner_);
    auto solve = [&](const Node& from) {
      return fm ? fm->plan(map, from, goal_node, path, expand) : star->plan(map, from, goal_node, path, expand);
    };
    path_found = solve(start_node);
    const double normal = fm ? fm->planningRadius() : star->planningRadius();
    // Marching may seed a zero-speed start and step into a free neighbour.
    // Check the actual pose, not just the rounded cell or solver status.
    const auto& origin = start.pose.position;
    if (adaptive_escape_ && normal > 0 && std::isfinite(normal) &&
        escape::clearance(*map, origin.x, origin.y, normal + map->getResolution()) <= normal)
      path_found = false;
    geometry_msgs::PoseStamped current_pose;
    if (!path_found && adaptive_escape_ && costmap_ros_->getRobotPose(current_pose) && costmap_ros_->isCurrent())
    {
      auto free_cell = [&](unsigned x, unsigned y) {
        const int index = g_planner_->grid2Index(x, y);
        return fm ? fm->hasBaseVelocity(index) : star->hasBaseVelocity(index);
      };
      unsigned x = 0, y = 0;
      if (free_cell(g_goal_x, g_goal_y) && escape::findExit(*map, start, escape_floor_, normal, free_cell, x, y))
      {
        Node exit_node(x, y, 0, 0, g_planner_->grid2Index(x, y), -1);
        if (solve(exit_node) && !path.empty() && _getPlanFromPath(path, plan))
        {
          auto exit_pose = start;
          map->mapToWorld(x, y, exit_pose.pose.position.x, exit_pose.pose.position.y);
          plan.insert(plan.begin(), exit_pose);
          plan.insert(plan.begin(), start);
          plan.push_back(goal);
          for (size_t i = 1; i < plan.size(); ++i)
          {
            if (!escape::segment(*map, plan[i - 1].pose.position, plan[i].pose.position, escape_floor_, normal, i == 1))
            {
              plan.clear();
              break;
            }
          }
          // MyPlanner can skip the connector when selecting its first lookahead point.
          for (size_t i = 1; i < plan.size(); ++i)
          {
            const auto& p = plan[i].pose.position;
            if (std::hypot(p.x - start.pose.position.x, p.y - start.pose.position.y) > 0.20)
            {
              if (!escape::segment(*map, start.pose.position, p, escape_floor_, normal, true))
                plan.clear();
              break;
            }
          }
          if (!plan.empty() && costmap_ros_->isCurrent() && costmap_ros_->getRobotPose(current_pose))
          {
            ROS_WARN_THROTTLE(1.0, "FM escape: start clearance %.3f m, floor %.3f m, normal %.3f m",
                              escape::clearance(*map, start.pose.position.x, start.pose.position.y, normal),
                              escape_floor_, normal);
            publishPlan(plan);
            return true;
          }
          plan.clear();
        }
      }
    }
  }
  else
    path_found = g_planner_->plan(start_node, goal_node, path, expand);

  // convert path to ros plan
  if (path_found)
  {
    if (_getPlanFromPath(path, plan))
    {
      geometry_msgs::PoseStamped goalCopy = goal;
      goalCopy.header.stamp = ros::Time::now();
      plan.push_back(goalCopy);
    }
    else
      ROS_ERROR("Failed to get a plan from path when a legal path was found. This shouldn't happen.");
  }
  else
    ROS_ERROR("Failed to get a path.");

  // publish expand zone
  if (is_expand_)
    _publishExpand(expand);

  // publish visulization plan
  publishPlan(plan);

  if (planner_name_ == "fm2" && !plan.empty())
  {
    auto fm2_planner = std::dynamic_pointer_cast<global_planner::FM2_Planner>(g_planner_);
    double arrival_time = 0.0;
    if (fm2_planner && fm2_planner->getLastArrivalTime(arrival_time))
    {
      std_msgs::Float64 msg;
      msg.data = arrival_time;
      arrival_time_pub_.publish(msg);
    }
  }

  return !plan.empty();
}

/**
 * @brief publish planning path
 * @param path planning path
 */
void GraphPlanner::publishPlan(const std::vector<geometry_msgs::PoseStamped>& plan)
{
  if (!initialized_)
  {
    ROS_ERROR("This planner has not been initialized yet, but it is being used, please call initialize() before use");
    return;
  }

  // create visulized path plan
  nav_msgs::Path gui_plan;
  gui_plan.poses.resize(plan.size());
  gui_plan.header.frame_id = frame_id_;
  gui_plan.header.stamp = ros::Time::now();
  for (int i = 0; i < plan.size(); i++)
    gui_plan.poses[i] = plan[i];

  // publish plan to rviz
  plan_pub_.publish(gui_plan);
}

/**
 * @brief Regeister planning service
 * @param req  request from client
 * @param resp response from server
 * @return true
 */
bool GraphPlanner::makePlanService(nav_msgs::GetPlan::Request& req, nav_msgs::GetPlan::Response& resp)
{
  makePlan(req.start, req.goal, resp.plan.poses);
  resp.plan.header.stamp = ros::Time::now();
  resp.plan.header.frame_id = frame_id_;

  return true;
}

/**
 * @brief publish expand zone
 * @param expand set of expand nodes
 */
void GraphPlanner::_publishExpand(std::vector<Node>& expand)
{
  ROS_DEBUG("Expand Zone Size: %ld", expand.size());

  nav_msgs::OccupancyGrid grid;
  float resolution = g_planner_->getCostMap()->getResolution();

  // build expand
  grid.header.frame_id = frame_id_;
  grid.header.stamp = ros::Time::now();
  grid.info.resolution = resolution;
  grid.info.width = g_planner_->getCostMap()->getSizeInCellsX();
  grid.info.height = g_planner_->getCostMap()->getSizeInCellsY();

  double wx, wy;
  g_planner_->getCostMap()->mapToWorld(0, 0, wx, wy);
  grid.info.origin.position.x = wx - resolution / 2;
  grid.info.origin.position.y = wy - resolution / 2;
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;
  grid.data.resize(g_planner_->getMapSize());

  for (unsigned int i = 0; i < grid.data.size(); i++)
    grid.data[i] = 0;
  for (unsigned int i = 0; i < expand.size(); i++)
    grid.data[expand[i].id()] = 50;

  expand_pub_.publish(grid);
}

/**
 * @brief Calculate plan from planning path
 * @param path path generated by global planner
 * @param plan plan transfromed from path, i.e. [start, ..., goal]
 * @return bool true if successful, else false
 */
bool GraphPlanner::_getPlanFromPath(std::vector<Node>& path, std::vector<geometry_msgs::PoseStamped>& plan)
{
  if (!initialized_)
  {
    ROS_ERROR("This planner has not been initialized yet, but it is being used, please call initialize() before use");
    return false;
  }

  ros::Time planTime = ros::Time::now();
  plan.clear();

  for (int i = path.size() - 1; i >= 0; i--)
  {
    double wx, wy;
    g_planner_->map2World(path[i].x(), path[i].y(), wx, wy);

    // coding as message type
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = ros::Time::now();
    pose.header.frame_id = frame_id_;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;
    plan.push_back(pose);
  }

  return !plan.empty();
}
}  // namespace graph_planner
