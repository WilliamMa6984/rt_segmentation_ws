#!/usr/bin/env python3

import math

import cv2
import numpy as np

import rclpy
from cv_bridge import CvBridge, CvBridgeError
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rclpy.qos
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from px4_msgs.msg import VehicleLocalPosition
from geographic_msgs.msg import GeoPoint

import matplotlib.pyplot as plt
from ament_index_python.packages import get_package_share_directory
import os

MAP_SZ_M = 60.0
MAP_RESOLUTION = 0.25
DETECTION_SZ = int(MAP_SZ_M / MAP_RESOLUTION)

# WGS-84 Earth radius (metres)
EARTH_RADIUS = 6371000.0

# Gz origin in lon/lat
REF_LAT = -66.28223056
REF_LON = 110.53892500

PUB_TIME = 0.5
DETECT_BIAS = 0.2

CAM_W = 1280
CAM_H = 960

class OCGridAdvertiser(Node):
    def __init__(self):
        super().__init__('ocgrid_advertiser')

        # Configure QoS profile for publishing and subscribing
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # self.occupancy_grid_publisher = self.create_publisher(
        #     OccupancyGrid, '/moss_occ_grid', 10
        # )
        self.occupancy_grid_publisher = self.create_publisher(
            Image, '/moss_occ_grid', 10
        )
        self.prediction_subscriber = self.create_subscription(
            Image, '/predictor/image', self.predictor_callback,
            qos_profile_sensor_data
        )
        self.pose_subscriber = self.create_subscription(
            Float32MultiArray, '/predictor/robot_pose', self.pose_callback,
            qos_profile_sensor_data
        )
        self.position_subscription = self.create_subscription(
            VehicleLocalPosition, 
            '/fmu/out/vehicle_local_position_v1', 
            self.position_callback, 
            qos_profile)
        self.ugv_position_sub = self.create_subscription(GeoPoint, "/ugv/global_position",
      		self.ugv_callback, qos_profile);

        self.ugv_live = False
        self.north = 0.0
        self.east = 0.0
        self.down = 0.0
        self.pitch = 0.0
        self.maxPitch = 0.0
        self.yaw = 0.0
        self.roll = 0.0
        self.maxRoll = 0.0
        self.origin_north = 0.0
        self.origin_east = 0.0
        self.detection_map_img = np.zeros(
            (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        )
        self.detection_map_img_historic = np.zeros(
            (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        )
        self.detection_map_mask = np.zeros(
            (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        )
        self.detection_map_prob_mask = np.zeros(
            (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        )
        # self.detection_map_mask_historic = np.zeros(
        #     (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        # )
        self.detection_map_img_topublish = np.zeros(
            (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
        )
        self.detection_pose = np.zeros((3,1))
        self.detection_pose_countup = 0
        self.bridge = CvBridge()
        self.timer = self.create_timer(PUB_TIME, self.publish_occupancy_grid)

        # self.map = cv2.imread(os.path.join(get_package_share_directory('vision'), 'map.png'))
        self.map = cv2.imread(os.path.join(get_package_share_directory('vision'), 'map_mask.png'))
        self.map = cv2.resize(self.map, (DETECTION_SZ, DETECTION_SZ))
        # mask_map = cv2.imread(os.path.join(get_package_share_directory('vision'), 'map_mask_10malt.jpg'))
        # mask_map = cv2.cvtColor(mask_map, cv2.COLOR_BGR2GRAY)
        self.map[:, :, 2] = 0  # Blue = 0
        self.map[:, :, 1] = 0  # Green = 0

        # if mask_map is None:
        #     self.get_logger().error("Image failed to load! Check the file path.")

        # kernel = np.ones((2, 2), np.uint8)
        # dilated = cv2.dilate(mask_map, kernel, iterations=1)
        # self.detection_map_img_historic = dilated

        self.get_logger().info('coord_advertiser node')

        # if self.map is None:
        #     self.get_logger().error("Image failed to load! Check the file path.")

# @brief Subscribe vehicle local position
# @param 
    def position_callback(self, msg):
        if (msg is not None):
            self.origin_north = math.radians(msg.ref_lon - REF_LON) * \
                EARTH_RADIUS * math.cos(math.radians(REF_LAT))
            self.origin_east = math.radians(msg.ref_lat - REF_LAT) * EARTH_RADIUS
            self.get_logger().info(
                f'Target received: ENU ({self.origin_east:.2f}, {self.origin_north:.2f}) '
            )

            self.destroy_subscription(self.position_subscription)
            self.position_subscription = None

# @brief Subscribe UGV global position
# @param 
    def ugv_callback(self, msg):
        if (msg is not None):
            self.ugv_live = True
            self.destroy_subscription(self.ugv_position_sub)

# Get robot pose (NED) and orientation (RPY)
    def pose_callback(self, msg):
        if len(msg.data) < 6:
            self.get_logger().warning('robot pose must contain six values')
            return

        self.north, self.east, self.down = msg.data[:3]
        self.roll, self.pitch, self.yaw = msg.data[3:6]

        self.maxPitch = max(self.maxPitch, self.pitch)
        self.maxRoll = max(self.maxRoll, self.roll)

# Get predictor image, transform it, and store it for publishing as an occupancy grid
    def predictor_callback(self, msg):
        print("============")

        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        except CvBridgeError:
            self.get_logger().info('cv_bridge exception')
            return

        # Ignore if empty detection or inf dist to ground (out of map)
        if (np.isinf(self.down) or self.down==0 or np.max(image) == 0):
            self.detection_map_mask = np.zeros(
                (DETECTION_SZ, DETECTION_SZ), dtype=np.uint8
            )
            print("Empty or inf dist, ignore")
            return

        # Process (rotate + translate) moss seg. image
        self.detection_map_img, self.detection_map_prob_mask = self.rotate_image(
            image,
            -math.degrees(self.yaw),
            self.down,
            self.east+self.origin_east,
            self.north+self.origin_north,
        )
        self.detection_map_mask = self.detection_map_prob_mask>0

# Rotate and translate the image based on robot pose and lidar distance
    def rotate_image(self, image, angle, dist_from_gnd, tx, ty):
        image_height, image_width = image.shape[:2]
        image_center = (image_width / 2.0, image_height / 2.0)

        hfov = 1.74
        vfov = 2*math.atan2(math.tan(hfov/2),(CAM_W/CAM_H))
        focal_length = (image_width * 0.5) / math.tan(vfov * 0.5)
        theta = math.atan2(image_width, focal_length)
        projected_width = dist_from_gnd * math.tan(theta)
        scale_factor = projected_width / image_width / MAP_RESOLUTION

        # ======= Probability mask =======
        center_x, center_y = image_width // 2, image_height // 2
        radius = image_width / 2.5
        # Create a coordinate grid of the image
        y, x = np.ogrid[:image_height, :image_width]
        # Calculate the distance of every pixel from the center
        distance = np.sqrt((x - center_x)**2 + (y - center_y)**2)

        # limit distance to radius
        distance[distance > radius] = radius
        # adjust distribution
        distance = distance**3

        # Normalize the distance to a range of 0 to 1
            # distance(0,0) == max distance from centre
        prob_mask = np.abs(distance - distance[0,0])/distance[0,0] * DETECT_BIAS

        # ======= Denoise =========
        kernel = np.ones((3, 3), np.uint8) # erode by 2px radius, open small openings, remove small noise
        image_ = cv2.erode(image.astype(np.uint8), kernel, iterations=1)
        kernel = np.ones((4, 4), np.uint8) # dilate by 1px radius
        image_ = cv2.dilate(image_.astype(np.uint8), kernel, iterations=1)

        # ======= Transform =======
        # Rotate and scale image based on yaw and distance from ground
        rotation_matrix = cv2.getRotationMatrix2D(
            image_center, angle, scale_factor
        )
        rotated_image = cv2.warpAffine(
            image_,
            rotation_matrix,
            (image_width, image_height),
            flags=cv2.INTER_LINEAR,
        )
        # Same with mask
        prob_mask = cv2.warpAffine(
            prob_mask,
            rotation_matrix,
            (image_width, image_height),
            flags=cv2.INTER_LINEAR,
        )

        # Translate to map location
        center_x = (DETECTION_SZ - image_width) / 2.0
        center_y = (DETECTION_SZ - image_height) / 2.0
        translation_matrix = np.float32([
            [1, 0, center_x + tx / MAP_RESOLUTION],
            [0, 1, center_y - ty / MAP_RESOLUTION],
        ])
        rotated_image = cv2.warpAffine(
            rotated_image,
            translation_matrix,
            (DETECTION_SZ, DETECTION_SZ),
            flags=cv2.INTER_LINEAR,
        )
        # Same with mask
        prob_mask = cv2.warpAffine(
            prob_mask,
            translation_matrix,
            (DETECTION_SZ, DETECTION_SZ),
            flags=cv2.INTER_LINEAR,
        )

        return rotated_image, prob_mask

# Publish the occupancy grid based on the transformed predictor image
    def publish_occupancy_grid(self):
        # Weighted sum of historic and current image
        # kernel = np.ones((2, 2), np.uint8)
        # dilated = cv2.dilate(self.detection_map_img, kernel, iterations=1)
        blended =   self.detection_map_img*self.detection_map_prob_mask + \
                    self.detection_map_img_historic*(1-self.detection_map_prob_mask)

        # Set image to map
        self.detection_map_img_historic[self.detection_map_mask] = blended[self.detection_map_mask]
        # self.detection_map_mask_historic[self.detection_map_mask] = self.detection_map_mask[self.detection_map_mask]

        # Publish message if too different from previous
        if (not self.ugv_live or
            not self.is_similar(
                self.detection_map_img_topublish[self.detection_map_mask],
                self.detection_map_img_historic[self.detection_map_mask])):
        # occ_img_msg = self.bridge.cv2_to_imgmsg((self.detection_map_img_historic>20).astype('uint8')*255, encoding="mono8")
            self.detection_map_img_topublish = self.detection_map_img_historic.copy()
            occ_img_msg = self.bridge.cv2_to_imgmsg(self.detection_map_img_historic, encoding="mono8")
            self.occupancy_grid_publisher.publish(occ_img_msg)

            # occ_img_msg = self.bridge.cv2_to_imgmsg(self.detection_map_img_historic, encoding="mono8")
            # self.occupancy_grid_publisher.publish(occ_img_msg)

            # plt.imshow(self.detection_map_mask_historic)
            # plt.pause(0.05)

            # Verify against precompute map
            detection_map_img_ = cv2.cvtColor((self.detection_map_img_historic>10).astype(np.uint8)*255, cv2.COLOR_GRAY2BGR)
            detection_map_img_[:, :, 0] = 0  # Blue = 0
            detection_map_img_[:, :, 2] = 0  # Red = 0

            blended = cv2.addWeighted(self.map, 0.5, (detection_map_img_).astype(np.uint8), 0.5, 0)
            plt.imshow(blended)
            plt.pause(0.05)

        self.get_logger().info(
            f'Pos (NED): {self.north} {self.east} {self.down}\n'
            f'RPY: {self.roll} {self.pitch} {self.yaw}\n'
            f'Ref north/east: {self.origin_north} {self.origin_east}\n'
            f'Max tilts (RP): {self.maxRoll} {self.maxPitch}'
        )

# Source - https://stackoverflow.com/a/70112625
# Posted by B-L
# Retrieved 2026-09-24, License - CC BY-SA 4.0
    def is_similar(self, img1, img2):
        #--- take the absolute difference of the images ---
        res = cv2.absdiff(img1.astype(np.uint8),img2.astype(np.uint8))

        #--- convert the result to integer type ---
        res = res.astype(np.uint8)

        #--- find percentage difference based on number of pixels that are not zero ---
        percentage = (np.count_nonzero(res))/ res.size

        print('previous img similarity %: ', percentage)
        
        return percentage < 0.3

def main(args=None):
    rclpy.init(args=args)
    node = OCGridAdvertiser()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()