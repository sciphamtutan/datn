import rclpy
from rclpy.node import Node
import os
import subprocess
import time
import signal

class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.get_logger().info("🚀 Mission Manager is starting...")
        
        self.map_yaml_path = '/home/datn/auto_map_cleaned.yaml'
        self.current_process = None

        signal.signal(signal.SIGINT, self.shutdown_handler)
        signal.signal(signal.SIGTERM, self.shutdown_handler)

        self.run_mission()

    def check_map_exists(self):
        return os.path.exists(self.map_yaml_path)

    def launch_process(self, launch_file_name):
        command = ['ros2', 'launch', 'my_datn_pkg', launch_file_name]
        try:
            self.get_logger().info(f"Executing command: {' '.join(command)}")
            process = subprocess.Popen(command)
            return process
        except Exception as e:
            self.get_logger().error(f"Failed to launch {launch_file_name}: {e}")
            return None

    def run_mission(self):
        if not self.check_map_exists():
            self.get_logger().info("🗺️ Map not found. Starting Auto-Mapping mode.")
            
            mapping_process = self.launch_process('mapping.launch.py')
            if mapping_process:
                self.current_process = mapping_process
                self.get_logger().info("⏳ Waiting for mapping process to complete...")
                
                mapping_process.wait() 
                
                if self.check_map_exists():
                    self.get_logger().info("✅ Mapping completed successfully and map is generated.")
                else:
                    self.get_logger().error("❗️ Mapping process finished, but the map file was not created. Aborting.")
                    rclpy.shutdown()
                    return

            else:
                self.get_logger().error("Could not start mapping process. Shutting down.")
                rclpy.shutdown()
                return

        self.get_logger().info("🧹 Map found. Starting Cleaning mode.")
        cleaning_process = self.launch_process('cleaning.launch.py')
        if cleaning_process:
            self.current_process = cleaning_process
            cleaning_process.wait()
            self.get_logger().info("✅ Cleaning mission finished.")
        else:
            self.get_logger().error("Could not start cleaning process.")
        
        self.get_logger().info("====== ALL MISSIONS COMPLETE ======")
        rclpy.shutdown()

    def shutdown_handler(self, signum, frame):
        self.get_logger().warn("Shutdown signal received. Terminating child processes.")
        if self.current_process and self.current_process.poll() is None:
            self.current_process.terminate()
            self.current_process.wait() 
        
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    mission_manager = MissionManager()

    
if __name__ == '__main__':
    main()