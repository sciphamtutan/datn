#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import cv2
import yaml
import os
import numpy as np
from shapely.geometry import Polygon, LineString
import time
import math

#==============================================================================================================================================

MAP_YAML_PATH = '/home/datn/auto_map_cleaned.yaml'
HOME_POSE = [0.0, 0.0, 0, 1]
CLEANING_STEP_DISTANCE = 0.2
WALL_FOLLOWING_DISTANCE = 0.15
RESAMPLE_DISTANCE = 0.15
RETURN_PLANNER_ID = 'GridBased'

#==============================================================================================================================================


class CleaningManager(Node):
    def __init__(self):
        super().__init__('cleaning_manager_node')
        self.get_logger().info("🤖 Cleaning Manager is starting...")
        self.navigator = BasicNavigator()
        
        self.path_publisher = self.create_publisher(Path, 'full_contour_path', 10)

        self.navigator.waitUntilNav2Active()
        self.get_logger().info("✅ Nav2 is active. Starting cleaning cycle.")

        self.run_cleaning_cycle()

    #==============================================================================================================================================

    def get_cleaning_polygon_from_map(self):
        self.get_logger().info(f"Loading map from '{MAP_YAML_PATH}' to find cleaning area...")
        try:
            with open(MAP_YAML_PATH, 'r') as f:
                map_info = yaml.safe_load(f)
            img_path = os.path.join(os.path.dirname(MAP_YAML_PATH), map_info['image'])
            map_image = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
            if map_image is None:
                self.get_logger().error(f"Could not read map image at: {img_path}")
                return None
            _, thresh = cv2.threshold(map_image, 250, 255, cv2.THRESH_BINARY)
            contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                self.get_logger().error("No contours found in the map image.")
                return None
            largest_contour = max(contours, key=cv2.contourArea)
            resolution = map_info['resolution']
            origin = map_info['origin']
            height = map_image.shape[0]
            polygon_world_coords = []
            for point in largest_contour:
                pixel_x, pixel_y = point[0]
                world_x = origin[0] + pixel_x * resolution
                world_y = origin[1] + (height - pixel_y) * resolution
                polygon_world_coords.append((world_x, world_y))
            self.get_logger().info(f"Found cleaning area with {len(polygon_world_coords)} vertices (High Detail).")
            return polygon_world_coords
        except Exception as e:
            self.get_logger().error(f"Failed to process map file: {e}")
            return None
            
    #==============================================================================================================================================

    def generate_contour_path(self, polygon_points, wall_distance, step_distance, buffer_resolution=32):
        if not polygon_points or len(polygon_points) < 3:
            return []
        self.get_logger().info(f"Generating raw contour path with resolution: {buffer_resolution}...")
        try:
            original_polygon = Polygon(polygon_points)
        except Exception as e:
            self.get_logger().error(f"Failed to create initial polygon: {e}")
            return []
        list_of_rings = []
        current_polygon = original_polygon.buffer(-wall_distance, resolution=buffer_resolution)
        while not current_polygon.is_empty and isinstance(current_polygon, Polygon):
            current_ring_points = list(current_polygon.exterior.coords)
            list_of_rings.append(current_ring_points)
            current_polygon = current_polygon.buffer(-step_distance, resolution=buffer_resolution)
        if not list_of_rings:
            self.get_logger().warn("Could not generate any raw path, maybe the area is too small.")
            return []
        self.get_logger().info(f"✅ Raw contour path generated with {len(list_of_rings)} rings.")
        return list_of_rings

    #==============================================================================================================================================
    
    def resample_path(self, path_points, step_length):
        if not path_points or len(path_points) < 2 or step_length <= 0:
            return path_points
        try:
            original_line = LineString(path_points)
            new_points = []
            current_dist = 0.0
            while current_dist < original_line.length:
                point = original_line.interpolate(current_dist)
                new_points.append((point.x, point.y))
                current_dist += step_length
            if original_line.coords:
                last_original_point = original_line.coords[-1]
                if not new_points or new_points[-1] != last_original_point:
                    new_points.append(last_original_point)
            return new_points
        except Exception as e:
            self.get_logger().error(f"Failed to resample path: {e}")
            return []

    #==============================================================================================================================================

    def run_cleaning_cycle(self):
        cleaning_polygon = self.get_cleaning_polygon_from_map()
        if not cleaning_polygon:
            self.get_logger().error("Could not determine cleaning area. Aborting mission.")
            return

        list_of_rings = self.generate_contour_path(cleaning_polygon,
                                                     WALL_FOLLOWING_DISTANCE,
                                                     CLEANING_STEP_DISTANCE)
        if not list_of_rings:
            self.get_logger().error("Could not generate raw contour rings. Aborting.")
            return

        self.get_logger().info("Assembling final path for FULL AREA COVERAGE...")
        path_points = []
        home_point = (HOME_POSE[0], HOME_POSE[1])
        last_point = home_point

        self.get_logger().info("Processing the first ring (from HOME)...")
        first_ring = list_of_rings[0]

        min_dist_sq = float('inf')
        closest_index = -1
        for i, point in enumerate(first_ring):
            dist_sq = (point[0] - home_point[0])**2 + (point[1] - home_point[1])**2
            if dist_sq < min_dist_sq:
                min_dist_sq = dist_sq
                closest_index = i
        
        first_ring = first_ring[closest_index:] + first_ring[:closest_index]
        first_ring.append(first_ring[0]) 

        
        connector = self.resample_path([last_point, first_ring[0]], RESAMPLE_DISTANCE)
        path_points.extend(connector[:-1]) 
        
       
        resampled_ring = self.resample_path(first_ring, RESAMPLE_DISTANCE)
        path_points.extend(resampled_ring)

        last_point = path_points[-1]
        self.get_logger().info(f"First ring processed. Path has {len(path_points)} points.")

        for i in range(1, len(list_of_rings)):
            self.get_logger().info(f"Processing ring {i+1}/{len(list_of_rings)}...")
            current_ring = list_of_rings[i]

           
            if i % 2 == 1:
                current_ring.reverse()
            
            min_dist_sq = float('inf')
            closest_index = -1
            min_distance_required_sq = 0.1**2
            for i, point in enumerate(first_ring):
                dist_sq = (point[0] - home_point[0])**2 + (point[1] - home_point[1])**2
                if dist_sq < min_dist_sq and dist_sq >= min_distance_required_sq:
                    min_dist_sq = dist_sq
                    closest_index = i
            
            current_ring = current_ring[closest_index:] + current_ring[:closest_index]
            current_ring.append(current_ring[0]) 

            connector = self.resample_path([last_point, current_ring[0]], RESAMPLE_DISTANCE)
            path_points.extend(connector[:-1])

            resampled_ring = self.resample_path(current_ring, RESAMPLE_DISTANCE)
            path_points.extend(resampled_ring)

            last_point = path_points[-1]
            self.get_logger().info(f"Ring {i+1} processed. Path now has {len(path_points)} points.")
        
        self.get_logger().info(f"✅ Final path for full coverage assembled with {len(path_points)} points.")


        if not path_points:
            self.get_logger().error("Final path is empty. Aborting.")
            return

        self.get_logger().info("Calculating orientations for all waypoints...")
        coverage_waypoints = []
        total_points = len(path_points)
        for i in range(total_points):
            current_point = path_points[i]
            if i < total_points - 1:
                next_point = path_points[i+1]
                dx = next_point[0] - current_point[0]
                dy = next_point[1] - current_point[1]
                yaw = math.atan2(dy, dx)
                orientation_z = math.sin(yaw / 2.0)
                orientation_w = math.cos(yaw / 2.0)
                pose = self.create_pose_stamped(current_point[0], current_point[1], orientation_z, orientation_w)
            else: 
                if len(coverage_waypoints) > 0:
                    last_orientation = coverage_waypoints[-1].pose.orientation
                    pose = self.create_pose_stamped(current_point[0], current_point[1], last_orientation.z, last_orientation.w)
                else: 
                    pose = self.create_pose_stamped(current_point[0], current_point[1])
            coverage_waypoints.append(pose)


        full_path_msg = Path()
        full_path_msg.header.frame_id = 'map'
        full_path_msg.header.stamp = self.navigator.get_clock().now().to_msg()
        full_path_msg.poses = coverage_waypoints
        time.sleep(1)
        self.path_publisher.publish(full_path_msg)
        self.get_logger().info("Published full coverage path for visualization.")


        
        self.get_logger().info("--- STAGE 1: Starting Resilient Coverage Cleaning ---")
        failed_waypoints = []
        total_waypoints = len(coverage_waypoints)

        for i, waypoint in enumerate(coverage_waypoints):
            self.get_logger().info(f"Going to waypoint {i+1}/{total_waypoints}...")
            
            self.navigator.goToPose(waypoint)

            j = 0
            while not self.navigator.isTaskComplete():
                j += 1
                feedback = self.navigator.getFeedback()
                if feedback and j % 5 == 0:
                    self.get_logger().info(f'Executing waypoint {i+1}: ' +
                                           f'Est. time remaining: {int(feedback.estimated_time_remaining.sec)} seconds.')
                time.sleep(1)

            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info(f"✅ Waypoint {i+1} reached successfully!")
            elif result == TaskResult.CANCELED:
                self.get_logger().warn(f"⚠️ Waypoint {i+1} was canceled. Stopping cleaning cycle.")
                break 
            elif result == TaskResult.FAILED:
                self.get_logger().error(f"❌ Failed to reach waypoint {i+1}. Skipping to next.")
                failed_waypoints.append(i+1)


        self.get_logger().info("--- STAGE 1: Coverage cleaning finished. ---")
        if not failed_waypoints:
            self.get_logger().info("✅ All waypoints were reached successfully!")
        else:
            self.get_logger().warn(f"⚠️ Completed with {len(failed_waypoints)} failed waypoints: {failed_waypoints}")




        self.get_logger().info("--- STAGE 2: Returning to Home ---")
        home_pose_goal = self.create_pose_stamped(HOME_POSE[0], HOME_POSE[1], HOME_POSE[2], HOME_POSE[3])
        self.navigator.goToPose(home_pose_goal)

        while not self.navigator.isTaskComplete():
            time.sleep(1)

        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info("STAGE 2: Successfully returned to home!")
        else:
            self.get_logger().error(f"STAGE 2: Failed to return home with status: {result.name}")

        self.get_logger().info("====== MISSION COMPLETE ======")
        rclpy.shutdown()
        
    #==============================================================================================================================================

    def create_pose_stamped(self, x, y, z_quat=0.0, w_quat=1.0):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.navigator.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = float(z_quat)
        pose.pose.orientation.w = float(w_quat)
        return pose
    
#==============================================================================================================================================

def main(args=None):
    rclpy.init(args=args)
    cleaning_manager = CleaningManager()
    
if __name__ == '__main__':
    main()