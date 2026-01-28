import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
import cv2
from cv_bridge import CvBridge
import numpy as np

class ImageProcessingNode(Node):
    def __init__(self):
        super().__init__('image_processing_node')
        
        # Parameters
        self.declare_parameter('camera_topic', '/image_raw')
        self.declare_parameter('threshold_val', 200) # For white lines
        self.declare_parameter('debug_mode', True)
        
        topic_name = self.get_parameter('camera_topic').get_parameter_value().string_value
        self.threshold_val = self.get_parameter('threshold_val').get_parameter_value().integer_value
        self.debug_mode = self.get_parameter('debug_mode').get_parameter_value().bool_value
        
        # Subscriber & Publisher
        self.subscription = self.create_subscription(
            Image,
            topic_name,
            self.image_callback,
            10)
        self.error_pub = self.create_publisher(Float32, '/lane_error', 10)
        
        self.bridge = CvBridge()
        self.get_logger().info(f'Image Processing Node Started. Listening on {topic_name}')

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'CV Bridge Error: {e}')
            return

        # 1. Region of Interest (ROI) - Focus on the bottom half
        height, width, _ = cv_image.shape
        roi_img = cv_image[int(height/2):, :]
        
        # 2. Grayscale & Threshold
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, self.threshold_val, 255, cv2.THRESH_BINARY)
        
        # 3. Find Contours
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 4. Filter and Find Lanes
        # We assume the two largest contours are the lanes
        sorted_contours = sorted(contours, key=cv2.contourArea, reverse=True)
        valid_contours = [c for c in sorted_contours if cv2.contourArea(c) > 100][:2]
        
        center_x = width // 2
        target_point = center_x
        
        if len(valid_contours) >= 2:
            # Found 2 lanes, navigate between them
            M1 = cv2.moments(valid_contours[0])
            M2 = cv2.moments(valid_contours[1])
            
            if M1['m00'] > 0 and M2['m00'] > 0:
                cx1 = int(M1['m10']/M1['m00'])
                cx2 = int(M2['m10']/M2['m00'])
                roi_midpoint = (cx1 + cx2) // 2
                target_point = roi_midpoint
                
                if self.debug_mode:
                    cv2.drawContours(roi_img, valid_contours, -1, (0, 255, 0), 2)
                    cv2.circle(roi_img, (cx1, 50), 5, (255, 0, 0), -1)
                    cv2.circle(roi_img, (cx2, 50), 5, (255, 0, 0), -1)
                    
        elif len(valid_contours) == 1:
            # Only 1 lane found - DANGER ZONE
            # We need to guess which lane it is based on its position
            c = valid_contours[0]
            M = cv2.moments(c)
            if M['m00'] > 0:
                cx = int(M['m10']/M['m00'])
                
                # ESTIMATED TRACK WIDTH (px) - Needs tuning!
                # If we are 640 wide, and lanes are near edges, maybe 400px apart?
                lane_offset = 200 
                
                if cx < width // 2:
                    # Found LEFT lane -> Target is to the RIGHT
                    target_point = cx + lane_offset
                    side = "LEFT"
                else:
                    # Found RIGHT lane -> Target is to the LEFT
                    target_point = cx - lane_offset
                    side = "RIGHT"

                if self.debug_mode:
                     cv2.drawContours(roi_img, [c], -1, (0, 0, 255), 2)
                     cv2.circle(roi_img, (cx, 50), 5, (0, 0, 255), -1)
                     cv2.putText(roi_img, f'One Lane: {side}', (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        
        # Calculate Error (Deviation from Center)
        # Error > 0 means we are to the Right of track center (need to turn Left)
        # Error < 0 means we are to the Left of track center (need to turn Right)
        error = float(center_x - target_point)
        
        msg = Float32()
        msg.data = error
        self.error_pub.publish(msg)
        
        if self.debug_mode:
            if not hasattr(self, 'video_writer'):
                 # MJPG is more compatible with Windows players than XVID
                 fourcc = cv2.VideoWriter_fourcc(*'MJPG')
                 # Save to home directory so it's easy to find
                 # BUG FIX: Use ROI height (not original image height)
                 self.video_writer = cv2.VideoWriter('/home/pi/debug_run.avi', fourcc, 20.0, (width, roi_img.shape[0]))
            
            # Draw debug info
            cv2.circle(roi_img, (target_point, 50), 10, (0, 255, 255), -1)
            cv2.line(roi_img, (center_x, 0), (center_x, height), (255, 255, 255), 1)
            cv2.putText(roi_img, f'Err: {error:.2f}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            
            # Write the frame to video
            self.video_writer.write(roi_img)
            
            # Still show if possible (optional)
            # cv2.imshow("Lane Detection", roi_img)
            # cv2.waitKey(1)

    def destroy_node(self):
        if hasattr(self, 'video_writer'):
            self.video_writer.release()
            self.get_logger().info('Video saved to /home/pi/debug_run.avi')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = ImageProcessingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
    