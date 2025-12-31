import heapq
from math import sqrt, atan2, sin, pi
import math
import rclpy
from rclpy.node import Node

class AStarNode(Node):
    def __init__(self):
        super().__init__('node_astar')
        self.get_logger().info('A* node started')

class NodeAStar:
    def __init__(self, parent=None, position=None):
        self.parent = parent
        self.position = position
        self.g = 0
        self.h = 0
        self.f = 0

    def __eq__(self, other):
        return self.position == other.position
    
    def __lt__(self, other):
        return self.f < other.f

def run_astar(map_data, start, end, width, height):
    if not (0 <= start[0] < height and 0 <= start[1] < width): return None
    if not (0 <= end[0] < height and 0 <= end[1] < width): return None

    start_node = NodeAStar(None, start)
    end_node = NodeAStar(None, end)
    
    open_list = []
    heapq.heappush(open_list, start_node)
    visited = set()

    moves = [(0,1), (0,-1), (1,0), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]

    while open_list:
        current_node = heapq.heappop(open_list)
        visited.add(current_node.position)

        if current_node.position == end_node.position:
            path = []
            current = current_node
            while current:
                path.append(current.position)
                current = current.parent
            return path[::-1]
	
        for move in moves:
            ny, nx = current_node.position[0] + move[0], current_node.position[1] + move[1]
            
            if not (0 <= ny < height and 0 <= nx < width):
                continue
            
            if map_data[ny][nx] != 0:
                continue
            
            if (ny, nx) in visited:
                continue

            new_node = NodeAStar(current_node, (ny, nx))
            new_node.g = current_node.g + 1
            new_node.h = math.sqrt((ny - end[0])**2 + (nx - end[1])**2)
            new_node.f = new_node.g + new_node.h
            
            heapq.heappush(open_list, new_node)
            
    return None
    
def calculate_velocity(current_pose, current_yaw, target_point, linear_vel):
    dx = target_point[0] - current_pose[0]
    dy = target_point[1] - current_pose[1]
    
    distance = sqrt(dx**2 + dy**2)
    
    target_angle = atan2(dy, dx)
    alpha = target_angle - current_yaw
    
    if alpha > pi: alpha -= 2 * pi
    elif alpha < -pi: alpha += 2 * pi
    
    angular_vel = linear_vel * (2.0 * sin(alpha)) / distance
    
    return angular_vel

def main(args=None):
    rclpy.init(args=args)
    node = AStarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()