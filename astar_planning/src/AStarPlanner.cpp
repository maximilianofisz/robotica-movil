#include "AStarPlanner.h"
#include <angles/angles.h>
#include <queue>
#include <map>
#include <vector>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

#define COST_BETWEEN_CELLS 1

robmovil_planning::AStarPlanner::AStarPlanner()
: GridPlanner()
{ }

std::vector<robmovil_planning::AStarPlanner::Cell> robmovil_planning::AStarPlanner::neighbors(const Cell& c)
{
  /* COMPLETAR: Calcular un vector de vecinos (distintos de c).
   * IMPORTANTE: Tener en cuenta los limites de la grilla (utilizar grid_->info.width y grid_->info.heigh)
   *             y aquellas celdas ocupadas */
  
  std::vector<Cell> neighbors;
  uint32_t i = c.i;
  uint32_t j = c.j;

  uint32_t grid_width = grid_->info.width;
  uint32_t grid_height = grid_->info.height;

  // Verticales y horizontales

  if(i + 1 < grid_width && !isANeighborCellOccupy(i + 1, j)) {
    neighbors.push_back(Cell(i + 1, j));
  }

  if(i >= 1 && !isANeighborCellOccupy(i - 1, j)) {
    neighbors.push_back(Cell(i - 1, j));
  }

  if(j + 1 < grid_height && !isANeighborCellOccupy(i, j + 1)) {
    neighbors.push_back(Cell(i, j + 1));
  }

  if(j >= 1 && !isANeighborCellOccupy(i, j - 1)) {
    neighbors.push_back(Cell(i, j - 1));
  }

  // Diagonales

  if(i + 1 < grid_width && j + 1 < grid_height && !isANeighborCellOccupy(i + 1, j + 1)) {
    neighbors.push_back(Cell(i + 1, j + 1));
  }

  if(i >= 1 && j >= 1 < grid_height && !isANeighborCellOccupy(i - 1, j - 1)) {
    neighbors.push_back(Cell(i - 1, j - 1));
  }

  if(i + 1 < grid_width && j >= 1 && !isANeighborCellOccupy(i + 1, j - 1)) {
    neighbors.push_back(Cell(i + 1, j - 1));
  }

  if(i >= 1 && j + 1 < grid_height && !isANeighborCellOccupy(i - 1, j + 1)) {
    neighbors.push_back(Cell(i - 1, j + 1));
  }

   /* ... */

  return neighbors;
}

double robmovil_planning::AStarPlanner::heuristic_cost(const Cell& start, const Cell& goal, const Cell& current)
{  
  /* COMPLETAR: Funcion de heuristica de costo */

  double heuristic = 0.0;

  /* ... */

  heuristic = std::max(std::abs(int(current.i) - int(goal.i)), std::abs(int(current.j) - int(goal.j))); // permitimos movimientos diagonales asi que cambia el calculo

  return heuristic;
}

bool robmovil_planning::AStarPlanner::do_planning(robmovil_msgs::msg::Trajectory& result_trajectory)
{
  uint start_i, start_j;
  uint goal_i, goal_j;
  
  getCellOfPosition(starting_pose_.pose.position.x, starting_pose_.pose.position.y, start_i, start_j);
  getCellOfPosition(goal_pose_.pose.position.x, goal_pose_.pose.position.y, goal_i, goal_j);
  
  /* Celdas de inicio y destino */
  Cell start = Cell(start_i, start_j);
  Cell goal = Cell(goal_i, goal_j);
  
  /* Contenedores auxiliares recomendados para completar el algoritmo */
  std::priority_queue<CellWithPriority, std::vector<CellWithPriority>, PriorityCompare> frontier;
  std::map<Cell, Cell> came_from;
  std::map<Cell, double> cost_so_far;
  
  bool path_found = false;
  
  /* Inicializacion de los contenedores (start comienza con costo 0) */
  frontier.push(CellWithPriority(start, 0));
  cost_so_far[start] = 0;
  
  /* COMPLETAR: Utilizar los contenedores auxiliares para la implementacion del algoritmo A*
   * NOTA: Pueden utilizar las funciones neighbors(const Cell& c) y heuristic_cost(const Cell& start, const Cell& goal, const Cell& current)
   *       para la resolucion */
  // cost_so_far es g, heuristic_cost es la funcion h, f es g + h

  while(!frontier.empty()) {
    CellWithPriority current = frontier.top(); // get lowest priority cell from queue
    frontier.pop();

    if(current.i == goal.i && current.j == goal.j) {
      path_found = true;
      break;
    }


    std::vector<Cell> _neighbors = neighbors(Cell(current.i, current.j)); // Get its neighbors

    // Cycle through neighbors and assign them their new g and f
    for (size_t i = 0; i < _neighbors.size(); i++){
      double cost = cost_so_far.at(Cell(current.i, current.j)) + 1; // calculate the cost of visiting each neighbor through current cell
      
      if (!cost_so_far.count(_neighbors[i]) || cost < cost_so_far[_neighbors[i]]) {
        came_from[_neighbors[i]] = Cell(current.i, current.j);
        cost_so_far[_neighbors[i]] = cost;
        frontier.push(CellWithPriority(_neighbors[i], cost + heuristic_cost(start, goal, _neighbors[i])));
      }
      else { 
        continue;
      }
    }
  }

  /* ... */

  if(not path_found)
    return false;
  
  /* Construccion y notificacion de la trajectoria.
   * NOTA: Se espera que came_from sea un diccionario representando un grafo de forma que:
   *       goal -> intermedio2 -> intermedio1 -> start */
  notifyTrajectory(result_trajectory, start, goal, came_from);

  return true;
}

void robmovil_planning::AStarPlanner::notifyTrajectory(robmovil_msgs::msg::Trajectory& result_trajectory, const Cell& start, const Cell& goal, 
                                                       std::map<Cell, Cell>& came_from)
{
  std::vector<Cell> path;
  Cell current = goal;
  
  path.push_back(current);
  
  while(current != start)
  {
    current = came_from[current];
    path.push_back(current);
  }

  /* Se recorre de atras para adelante */
  for (auto it = path.rbegin(); it != path.rend(); ++it) {
    //ROS_INFO_STREAM("Path " << it->i << ", " << it->j);
    RCLCPP_INFO(this->get_logger(), "Path: %u, %u", it->i, it->j);
    
    double cell_x, cell_y;
    
    getCenterOfCell(it->i, it->j, cell_x, cell_y);
    
    // Se crean los waypoints de la trajectoria
    robmovil_msgs::msg::TrajectoryPoint point_msg;

    point_msg.transform.translation.x = cell_x;
    point_msg.transform.translation.y = cell_y;
    point_msg.transform.translation.z = 0;
    
    if(it != path.rend()-1){
      double delta_x, delta_y;
      getCenterOfCell((it+1)->i, (it+1)->j, delta_x, delta_y);
      delta_x = delta_x - cell_x;
      delta_y = delta_y - cell_y;
      tf2::Quaternion delta_q;
      delta_q.setRPY(0, 0, angles::normalize_angle(atan2(delta_y, delta_x)));
      point_msg.transform.rotation = tf2::toMsg(delta_q);
      //point_msg.transform.rotation = tf::createQuaternionMsgFromYaw( angles::normalize_angle(atan2(delta_y, delta_x)) );
    } else {
      tf2::Quaternion delta_q;
      delta_q.setRPY(0, 0, angles::normalize_angle(atan2(cell_y, cell_x)));
      point_msg.transform.rotation = tf2::toMsg(delta_q);
      //point_msg.transform.rotation = tf::createQuaternionMsgFromYaw( angles::normalize_angle(atan2(cell_y, cell_x)) );
    }
    
    result_trajectory.points.push_back( point_msg );
  }
}
