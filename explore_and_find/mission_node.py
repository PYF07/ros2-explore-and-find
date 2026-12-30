"""Explore an unknown place, find the object, mark it on the map and drive back."""

import csv
import math
import os

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import Point, PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray

from explore_and_find.exploration import (
    CameraCoverage,
    find_regions,
    frontier_cells,
    GridMap,
    unseen_cells,
)

PARAMETERS = {
    'image_width': 416,
    'horizontal_fov': 1.085595,
    'image_height': 312,
    'camera_tilt': 0.26,
    'camera_min_range': 0.9,
    'camera_range': 3.0,
    'clearance': 0.32,
    'min_frontier': 0.5,
    'min_unseen': 0.25,
    'size_gain': 0.5,
    'goal_timeout': 60.0,
    'object_radius': 0.12,
    'sightings_needed': 8,
    'sighting_radius': 0.4,
    'approach_distance': 1.5,
    'results_name': 'mission_result',
}


def yaw_of(rotation):
    """Return the rotation about the z axis."""
    return math.atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                      1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))


class MissionNode(Node):
    """Run the states WAITING, EXPLORING, APPROACHING, RETURNING and FINISHED."""

    def __init__(self):
        super().__init__('mission_node')
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)

        self.state = 'WAITING'
        self.grid = None
        self.coverage = CameraCoverage(
            self.horizontal_fov, self.camera_min_range, self.camera_range)
        self.home = None
        self.pose = None
        self.start_time = None
        self.found_time = None
        self.driven = 0.0
        self.path = Path()
        self.path.header.frame_id = 'map'

        self.region = None         # where the robot is driving to while exploring
        self.tried = []            # places that did not work, given up after two tries
        self.goal_number = 0       # results of older goals are ignored
        self.goal_time = None
        self.goals_sent = 0
        self.empty_checks = 0

        self.scan_points = None    # LiDAR points in the map frame
        self.sightings = []
        self.object = None

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state_client = self.create_client(GetState, 'bt_navigator/get_state')
        self.state_request = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, 'object_detections', self.on_detections, 1)
        self.status_pub = self.create_publisher(String, 'mission_status', 10)
        self.path_pub = self.create_publisher(Path, 'travelled_path', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'mission_markers', latched)
        self.create_timer(0.2, self.update)
        self.create_timer(1.0, self.plan)
        self.get_logger().info('Waiting for the map and Nav2...')

    # ------------------------------------------------------------------ inputs

    def now(self):
        """Return the current time in seconds."""
        return self.get_clock().now().nanoseconds / 1e9

    def on_map(self, message):
        """Store the newest map from SLAM."""
        info = message.info
        data = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
        self.grid = GridMap(data, info.resolution, info.origin.position.x, info.origin.position.y)

    def lookup(self, frame, stamp=None):
        """Return (x, y, yaw) of a frame on the map, or None."""
        try:
            tf = self.tf_buffer.lookup_transform('map', frame, stamp or Time()).transform
        except TransformException:
            return None
        return tf.translation.x, tf.translation.y, yaw_of(tf.rotation)

    def on_scan(self, scan):
        """Convert the LiDAR points to the map frame."""
        pose = self.lookup(scan.header.frame_id, Time.from_msg(scan.header.stamp))
        if pose is None:
            return
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment + pose[2]
        valid = (ranges > scan.range_min) & (ranges < scan.range_max)
        self.scan_points = np.column_stack((
            pose[0] + ranges[valid] * np.cos(angles[valid]),
            pose[1] + ranges[valid] * np.sin(angles[valid])))

    def on_detections(self, message):
        """Combine the camera direction with the LiDAR distance."""
        if self.state not in ('EXPLORING', 'APPROACHING') or self.scan_points is None:
            return
        camera = self.lookup('camera_link', Time.from_msg(message.header.stamp))
        if camera is None:
            return
        focal = self.image_width / (2.0 * math.tan(self.horizontal_fov / 2.0))
        for detection in message.detections:
            left = self.image_width / 2.0 - detection.bbox.center.position.x
            up = self.image_height / 2.0 - detection.bbox.center.position.y
            # The camera looks up a little, so rotate the viewing ray back.
            forward = focal * math.cos(self.camera_tilt) - up * math.sin(self.camera_tilt)
            direction = camera[2] + math.atan2(left, forward)
            half_width = math.atan(0.35 * detection.bbox.size_x / focal)
            position = self.locate(camera, direction, max(half_width, 0.02))
            if position is not None:
                self.sightings.append(position)
        self.check_sightings()

    def locate(self, camera, direction, half_width):
        """Return the position of the object seen in this direction."""
        delta = self.scan_points - np.array(camera[:2])
        ranges = np.hypot(delta[:, 0], delta[:, 1])
        angles = np.arctan2(delta[:, 1], delta[:, 0]) - direction
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
        hits = ranges[np.abs(angles) < half_width]
        if hits.size == 0 or hits.min() > self.camera_range:
            return None
        range_ = np.median(hits[hits < hits.min() + 0.15]) + self.object_radius
        return camera[0] + range_ * math.cos(direction), camera[1] + range_ * math.sin(direction)

    def check_sightings(self):
        """Accept the object when it was seen often enough at one place."""
        if not self.sightings:
            return
        points = np.array(self.sightings)
        gaps = np.hypot(*(points - points[-1]).T)
        group = points[gaps < self.sighting_radius]
        if len(group) < self.sightings_needed:
            return
        self.object = tuple(np.median(group, axis=0))
        if self.state == 'EXPLORING':
            self.found_time = self.now() - self.start_time
            self.get_logger().info(
                f'Object found at x={self.object[0]:.2f}, y={self.object[1]:.2f}. Going closer.')
            self.state = 'APPROACHING'
            self.region = None
            self.approach()

    # ----------------------------------------------------------------- mission

    def update(self):
        """Track the robot and publish the status five times per second."""
        pose = self.lookup('base_footprint')
        if pose is None or self.grid is None or self.state == 'FINISHED':
            return
        if self.pose is None or math.dist(pose[:2], self.pose[:2]) > 0.03:
            if self.pose is not None:
                self.driven += math.dist(pose[:2], self.pose[:2])
            stamped = PoseStamped()
            stamped.header.frame_id = 'map'
            stamped.pose.position.x, stamped.pose.position.y = pose[:2]
            stamped.pose.orientation.w = 1.0
            self.path.poses.append(stamped)
            self.path_pub.publish(self.path)
            self.pose = pose
        self.pose = (*self.pose[:2], pose[2])

        camera = self.lookup('camera_link')
        if camera is not None:
            self.coverage.update(self.grid, *camera)
        self.status_pub.publish(String(data=f'{self.state}  {self.area():.0f} m2 mapped'))

        if self.state == 'WAITING' and self.nav2_ready():
            self.home = self.pose
            self.start_time = self.now()
            self.state = 'EXPLORING'
            self.get_logger().info('Mission started. Exploring.')

    def area(self):
        """Return the free area on the map in square metres."""
        return self.grid.free.sum() * self.grid.resolution ** 2

    def nav2_ready(self):
        """Ask the Nav2 lifecycle node whether it is active yet."""
        if self.state_request is None:
            if self.state_client.service_is_ready() and self.nav_client.server_is_ready():
                self.state_request = self.state_client.call_async(GetState.Request())
            return False
        if not self.state_request.done():
            return False
        active = self.state_request.result().current_state.id == State.PRIMARY_STATE_ACTIVE
        self.state_request = None
        return active

    def plan(self):
        """Choose the next place to explore, once per second."""
        if self.grid is None or self.pose is None:
            return
        self.publish_markers()
        if self.goal_time is not None and self.now() - self.goal_time > self.goal_timeout:
            self.get_logger().warn('This goal takes too long.')
            self.goal_done(False)
            return
        if self.state != 'EXPLORING' or not self.region_is_done():
            return

        regions = find_regions(
            self.grid, self.coverage, self.pose[:2], self.clearance,
            self.min_frontier, self.min_unseen, self.size_gain)
        regions = [r for r in regions if self.tries_at(r.x, r.y) < 2]
        if not regions:
            self.empty_checks += 1
            if self.empty_checks >= 3:  # the map may still be updating
                self.get_logger().warn('Everything explored, but the object was not found.')
                self.go_home()
            return
        self.empty_checks = 0
        self.region = regions[0]
        what = 'open edge of the map' if self.region.kind == 'frontier' else 'unseen corner'
        self.get_logger().info(
            f'Next: {what} at x={self.region.x:.1f}, y={self.region.y:.1f}')
        self.drive_to(self.region.goal_x, self.region.goal_y, self.region.goal_yaw)

    def tries_at(self, x, y):
        """Count how often this place did not work."""
        return sum(math.dist((x, y), place) < 0.3 for place in self.tried)

    def region_is_done(self):
        """Tell if the current target has nothing new to show any more."""
        if self.region is None:
            return True
        if self.region.kind == 'frontier':
            mask = frontier_cells(self.grid)
        else:
            mask = unseen_cells(self.grid, self.coverage)
        row, column = self.grid.to_cell(self.region.x, self.region.y)
        reach = int(0.3 / self.grid.resolution)
        window = mask[max(row - reach, 0):row + reach + 1,
                      max(column - reach, 0):column + reach + 1]
        return not window.any()

    def approach(self):
        """Drive to a free place in front of the object and look at it."""
        safe = self.grid.safe(self.clearance)
        rows, columns = np.nonzero(safe)
        x = self.grid.origin_x + (columns + 0.5) * self.grid.resolution
        y = self.grid.origin_y + (rows + 0.5) * self.grid.resolution
        gap = np.abs(np.hypot(x - self.object[0], y - self.object[1]) - self.approach_distance)
        travel = np.hypot(x - self.pose[0], y - self.pose[1])
        for i in np.argsort(5.0 * gap + travel)[:200]:
            if self.grid.line_is_clear(
                    x[i], y[i],
                    x[i] + 0.7 * (self.object[0] - x[i]), y[i] + 0.7 * (self.object[1] - y[i])):
                self.drive_to(x[i], y[i], math.atan2(self.object[1] - y[i], self.object[0] - x[i]))
                return
        self.go_home()

    def go_home(self):
        """Drive back to the start."""
        self.state = 'RETURNING'
        self.region = None
        self.get_logger().info('Driving back to the start.')
        self.drive_to(*self.home)

    # -------------------------------------------------------------- navigation

    def drive_to(self, x, y, yaw):
        """Send a goal to Nav2. It replaces the goal before."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_number += 1
        self.goals_sent += 1
        self.goal_time = self.now()
        number = self.goal_number
        self.nav_client.send_goal_async(goal).add_done_callback(
            lambda future: self.on_goal_response(future, number))

    def on_goal_response(self, future, number):
        """Wait for the result of an accepted goal."""
        handle = future.result()
        if not handle.accepted:
            if number == self.goal_number:
                self.goal_done(False)
            return
        handle.get_result_async().add_done_callback(
            lambda result: self.on_result(result.result().status, number))

    def on_result(self, status, number):
        """Handle the end of a goal, unless a newer goal has replaced it."""
        if number == self.goal_number:
            self.goal_done(status == GoalStatus.STATUS_SUCCEEDED)

    def goal_done(self, reached):
        """Decide what happens after a goal."""
        self.goal_time = None
        self.goal_number += 1
        if self.state == 'EXPLORING':
            if self.region is not None and (not reached or not self.region_is_done()):
                self.tried.append((self.region.x, self.region.y))
            self.region = None
        elif self.state == 'APPROACHING':
            self.go_home()
        elif self.state == 'RETURNING':
            self.finish(reached)

    # ----------------------------------------------------------------- outputs

    def publish_markers(self):
        """Show the open edges, unseen places, the goal and the object in RViz."""
        array = MarkerArray()
        exploring = self.state == 'EXPLORING'
        layers = (('frontiers', frontier_cells(self.grid), (0.1, 0.4, 1.0)),
                  ('unseen', unseen_cells(self.grid, self.coverage), (1.0, 0.75, 0.3)))
        for name, mask, color in layers:
            marker = self.make_marker(name, Marker.CUBE_LIST, 0, 0, 0.01, color)
            marker.scale.x = marker.scale.y = self.grid.resolution
            marker.scale.z = 0.01
            if exploring:
                for row, column in zip(*np.nonzero(mask)):
                    x, y = self.grid.to_point(row, column)
                    marker.points.append(Point(x=float(x), y=float(y)))
            if not marker.points:
                marker.action = Marker.DELETE
            array.markers.append(marker)
        if self.object is not None:
            marker = self.make_marker(
                'object', Marker.CYLINDER, *self.object, 0.35, (0.9, 0.1, 0.1))
            marker.scale.x = marker.scale.y = 0.35
            marker.scale.z = 0.7
            array.markers.append(marker)
            text = self.make_marker(
                'object_name', Marker.TEXT_VIEW_FACING,
                self.object[0], self.object[1] - 0.45, 1.0, (0.7, 0.0, 0.0))
            text.text = 'OBJECT'
            text.scale.z = 0.35
            array.markers.append(text)
        self.marker_pub.publish(array)

    @staticmethod
    def make_marker(name, kind, x, y, z, color):
        """Create a marker in the map frame."""
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = name
        marker.type = kind
        marker.pose.position.x, marker.pose.position.y = float(x), float(y)
        marker.pose.position.z = float(z)
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker

    def draw_map(self, path, scale=8):
        """Save the map with the driven path, the start and the object."""
        image = np.full((*self.grid.data.shape, 3), 200, dtype=np.uint8)
        image[self.grid.free] = 255
        image[self.grid.occupied] = 0
        image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

        def pixel(x, y):
            return (int((x - self.grid.origin_x) / self.grid.resolution * scale),
                    int((y - self.grid.origin_y) / self.grid.resolution * scale))

        points = [pixel(p.pose.position.x, p.pose.position.y) for p in self.path.poses]
        cv2.polylines(image, [np.array(points)], False, (200, 60, 150), 3, cv2.LINE_AA)
        labels = [('START', self.home[:2], (60, 150, 40))]
        if self.object is not None:
            labels.append(('OBJECT', self.object, (30, 30, 220)))
        for _, position, color in labels:
            cv2.circle(image, pixel(*position), 14, color, -1, cv2.LINE_AA)
        image = cv2.flip(image, 0)  # the map starts at the bottom, an image at the top
        for text, position, color in labels:
            x, y = pixel(*position)
            cv2.putText(image, text, (x - 45, image.shape[0] - y - 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2, cv2.LINE_AA)
        cv2.imwrite(path, image)

    def finish(self, home_reached):
        """Print a summary and save the results."""
        self.state = 'FINISHED'
        self.status_pub.publish(String(data='FINISHED'))
        self.publish_markers()
        base = os.path.abspath(self.results_name)
        found = self.object is not None
        result = {
            'found': found,
            'object_x': round(self.object[0], 2) if found else '',
            'object_y': round(self.object[1], 2) if found else '',
            'found_after_s': round(self.found_time) if found else '',
            'mission_s': round(self.now() - self.start_time),
            'driven_m': round(self.driven, 1),
            'area_m2': round(self.area(), 1),
            'goals': self.goals_sent,
            'returned': home_reached,
        }
        with open(base + '.csv', 'w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=result.keys())
            writer.writeheader()
            writer.writerow(result)
        self.draw_map(base + '.png')

        place = (f'yes, at x={result["object_x"]}, y={result["object_y"]} '
                 f'after {result["found_after_s"]} s') if found else 'no'
        self.get_logger().info('\n'.join([
            '', '========== MISSION FINISHED ==========',
            f'Object found:   {place}',
            f'Back at start:  {"yes" if home_reached else "no"}',
            f'Mission time:   {result["mission_s"]} s',
            f'Driven:         {result["driven_m"]} m',
            f'Area mapped:    {result["area_m2"]} m2',
            f'Saved to:       {base}.csv and .png',
            '======================================']))


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and node.state != 'FINISHED':
            executor.spin_once(timeout_sec=0.5)
        if rclpy.ok():
            node.get_logger().info('Press Ctrl+C to exit.')
            executor.spin()  # keep the result visible in RViz
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
