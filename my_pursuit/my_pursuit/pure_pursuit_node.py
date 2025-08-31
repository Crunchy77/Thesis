# #!/usr/bin/env python3
# import math, csv
# import numpy as np
# import rclpy
# from rclpy.node import Node
# from numba import njit
# from nav_msgs.msg import Odometry
# from ackermann_msgs.msg import AckermannDriveStamped
# from visualization_msgs.msg import Marker
# from geometry_msgs.msg import TransformStamped
# import tf2_ros

# def to_rad(deg): return deg * math.pi / 180.0
# def to_deg(rad): return rad * 180.0 / math.pi


# # @njit( cache=True)
# # def nearest_point_numba(point, trajectory):
# #     """
# #     Return the nearest point along the given piecewise linear trajectory.

# #     Args:
# #         point (numpy.ndarray, (2, )): (x, y) of current pose
# #         trajectory (numpy.ndarray, (N, 2)): array of (x, y) trajectory waypoints
# #             NOTE: points in trajectory must be unique. If they are not unique, a divide by 0 error will destroy the world

# #     Returns:
# #         nearest_point (numpy.ndarray, (2, )): nearest point on the trajectory to the point
# #         nearest_dist (float): distance to the nearest point
# #         t (float): nearest point's location as a segment between 0 and 1 on the vector formed by the closest two points on the trajectory. (p_i---*-------p_i+1)
# #         i (int): index of nearest point in the array of trajectory waypoints
# #     """
# #     diffs = trajectory[1:,:] - trajectory[:-1,:]
# #     l2s   = diffs[:,0]**2 + diffs[:,1]**2
# #     dots = np.empty((trajectory.shape[0]-1, ))
# #     for i in range(dots.shape[0]):
# #         dots[i] = np.dot((point - trajectory[i, :]), diffs[i, :])
# #     t = dots / l2s
# #     t[t<0.0] = 0.0
# #     t[t>1.0] = 1.0
# #     projections = trajectory[:-1,:] + (t*diffs.T).T
# #     dists = np.empty((projections.shape[0],))
# #     for i in range(dists.shape[0]):
# #         temp = point - projections[i]
# #         dists[i] = np.sqrt(np.sum(temp*temp))
# #     min_dist_segment = np.argmin(dists)
# #     return projections[min_dist_segment], dists[min_dist_segment], t[min_dist_segment], min_dist_segment

# # @njit(cache=True)
# # def intersect_point_numba(point, radius, trajectory, t=0.0, wrap=False):
# #     """
# #     starts at beginning of trajectory, and find the first point one radius away from the given point along the trajectory.

# #     Assumes that the first segment passes within a single radius of the point

# #     http://codereview.stackexchange.com/questions/86421/line-segment-to-circle-collision-algorithm
# #     """
# #     start_i = int(t)
# #     start_t = t % 1.0
# #     first_t = None
# #     first_i = None
# #     first_p = None
# #     trajectory = np.ascontiguousarray(trajectory)
# #     for i in range(start_i, trajectory.shape[0]-1):
# #         start = trajectory[i,:]
# #         end = trajectory[i+1,:]+1e-6
# #         V = np.ascontiguousarray(end - start)

# #         a = np.dot(V,V)
# #         b = 2.0*np.dot(V, start - point)
# #         c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
# #         discriminant = b*b-4*a*c

# #         if discriminant < 0:
# #             continue
# #         #   print "NO INTERSECTION"
# #         # else:
# #         # if discriminant >= 0.0:
# #         discriminant = np.sqrt(discriminant)
# #         t1 = (-b - discriminant) / (2.0*a)
# #         t2 = (-b + discriminant) / (2.0*a)
# #         if i == start_i:
# #             if t1 >= 0.0 and t1 <= 1.0 and t1 >= start_t:
# #                 first_t = t1
# #                 first_i = i
# #                 first_p = start + t1 * V
# #                 break
# #             if t2 >= 0.0 and t2 <= 1.0 and t2 >= start_t:
# #                 first_t = t2
# #                 first_i = i
# #                 first_p = start + t2 * V
# #                 break
# #         elif t1 >= 0.0 and t1 <= 1.0:
# #             first_t = t1
# #             first_i = i
# #             first_p = start + t1 * V
# #             break
# #         elif t2 >= 0.0 and t2 <= 1.0:
# #             first_t = t2
# #             first_i = i
# #             first_p = start + t2 * V
# #             break
# #     # wrap around to the beginning of the trajectory if no intersection is found1
# #     if wrap and first_p is None:
# #         for i in range(-1, start_i):
# #             start = trajectory[i % trajectory.shape[0],:]
# #             end = trajectory[(i+1) % trajectory.shape[0],:]+1e-6
# #             V = end - start

# #             a = np.dot(V,V)
# #             b = 2.0*np.dot(V, start - point)
# #             c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
# #             discriminant = b*b-4*a*c

# #             if discriminant < 0:
# #                 continue
# #             discriminant = np.sqrt(discriminant)
# #             t1 = (-b - discriminant) / (2.0*a)
# #             t2 = (-b + discriminant) / (2.0*a)
# #             if t1 >= 0.0 and t1 <= 1.0:
# #                 first_t = t1
# #                 first_i = i
# #                 first_p = start + t1 * V
# #                 break
# #             elif t2 >= 0.0 and t2 <= 1.0:
# #                 first_t = t2
# #                 first_i = i
# #                 first_p = start + t2 * V
# #                 break

# #     return first_p, first_i, first_t

# # @njit(cache=True)
# # def get_actuation_numba(pose_theta, lookahead_point, position, lookahead_distance, wheelbase):
# #     waypoint_y = np.dot(np.array([np.sin(-pose_theta), np.cos(-pose_theta)]), lookahead_point[0:2]-position)
# #     speed = lookahead_point[2]
# #     if np.abs(waypoint_y) < 1e-6:
# #         return speed, 0.
# #     radius = 1/(2.0*waypoint_y/lookahead_distance**2)
# #     steering_angle = np.arctan(wheelbase/radius)
# #     return speed, steering_angle

# # @njit(fastmath = False, cache=True)
# # def get_wrapped_pose_theta_numba(qx, qy, qz, qw):
# #     # Quaternion to yaw
# #     siny_cosp = 2.0 * (qw * qz + qx * qy)
# #     cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
# #     yaw = math.atan2(siny_cosp, cosy_cosp)

# #     # Wrap yaw into [0, 2*pi)
# #     if yaw < 0:
# #         yaw += 2 * math.pi

# #     return yaw


# class PurePursuit(Node):
#     def __init__(self):
#         super().__init__('pure_pursuit')

#         # Parameters (same names as your C++)
#         self.declare_parameter('waypoints_path', '/sim_ws/src/my_pursuit/racelines/example.csv')
#         self.declare_parameter('odom_topic', '/ego_racecar/odom')
#         self.declare_parameter('car_refFrame', 'ego_racecar/base_link')
#         self.declare_parameter('global_refFrame', 'map')
#         self.declare_parameter('drive_topic', '/drive')
#         self.declare_parameter('rviz_current_waypoint_topic', '/current_waypoint')
#         self.declare_parameter('rviz_lookahead_waypoint_topic', '/lookahead_waypoint')
#         self.declare_parameter('min_lookahead', 0.5)
#         self.declare_parameter('max_lookahead', 3.0)
#         self.declare_parameter('lookahead_ratio', 8.0)
#         self.declare_parameter('K_p', 0.5)
#         self.declare_parameter('steering_limit', 25.0)
#         self.declare_parameter('velocity_percentage', 1.0)

#         # Read params
#         self.waypoints_path = self.get_parameter('waypoints_path').get_parameter_value().string_value
#         self.odom_topic     = self.get_parameter('odom_topic').get_parameter_value().string_value
#         self.car_ref        = self.get_parameter('car_refFrame').get_parameter_value().string_value
#         self.global_ref     = self.get_parameter('global_refFrame').get_parameter_value().string_value
#         self.drive_topic    = self.get_parameter('drive_topic').get_parameter_value().string_value
#         self.cur_pt_topic   = self.get_parameter('rviz_current_waypoint_topic').get_parameter_value().string_value
#         self.lh_pt_topic    = self.get_parameter('rviz_lookahead_waypoint_topic').get_parameter_value().string_value

#         self.min_L = self.get_parameter('min_lookahead').value
#         self.max_L = self.get_parameter('max_lookahead').value
#         self.L_ratio = self.get_parameter('lookahead_ratio').value
#         self.Kp = self.get_parameter('K_p').value
#         self.steer_lim_deg = self.get_parameter('steering_limit').value
#         self.vel_pct = self.get_parameter('velocity_percentage').value
#         self.max_reacquire = 20.
#         self.wheelbase = 0.3302
#         self.waypoints = np.loadtxt('/sim_ws/src/my_pursuit/racelines/example.csv', delimiter=',')

#         # State
#         self.x = 0.0
#         self.y = 0.0
#         self.theta = 0.0
#         self.curr_velocity = 0.0
#         self.idx = 0        # search starting index
#         self.v_idx = 0      # closest wp (for velocity)
#         self.X, self.Y, self.V = [], [], []  # waypoints

#         # IO
#         self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 25)
#         self.pub_drive = self.create_publisher(AckermannDriveStamped, self.drive_topic, 25)
#         self.pub_cur   = self.create_publisher(Marker, self.cur_pt_topic, 10)
#         self.pub_lh    = self.create_publisher(Marker, self.lh_pt_topic, 10)

#         # TF
#         self.tf_buffer = tf2_ros.Buffer()
#         self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

#         # Timer to refresh dynamic params
#         self.create_timer(2.0, self.param_tick)

#         # Load waypoints
#         self.load_waypoints(self.waypoints_path)
#         self.get_logger().info('✅ Pure Pursuit Python node launched')

#     def param_tick(self):
#         # Hot-reload tunables
#         self.Kp       = self.get_parameter('K_p').value
#         self.vel_pct  = self.get_parameter('velocity_percentage').value
#         self.min_L    = self.get_parameter('min_lookahead').value
#         self.max_L    = self.get_parameter('max_lookahead').value
#         self.L_ratio  = self.get_parameter('lookahead_ratio').value
#         self.steer_lim_deg = self.get_parameter('steering_limit').value

#     def nearest_point(self,point, trajectory):
#         """
#         Return the nearest point along the given piecewise linear trajectory.

#         Args:
#             point (numpy.ndarray, (2, )): (x, y) of current pose
#             trajectory (numpy.ndarray, (N, 2)): array of (x, y) trajectory waypoints
#                 NOTE: points in trajectory must be unique. If they are not unique, a divide by 0 error will destroy the world

#         Returns:
#             nearest_point (numpy.ndarray, (2, )): nearest point on the trajectory to the point
#             nearest_dist (float): distance to the nearest point
#             t (float): nearest point's location as a segment between 0 and 1 on the vector formed by the closest two points on the trajectory. (p_i---*-------p_i+1)
#             i (int): index of nearest point in the array of trajectory waypoints
#         """
#         diffs = trajectory[1:,:] - trajectory[:-1,:]
#         l2s   = diffs[:,0]**2 + diffs[:,1]**2
#         dots = np.empty((trajectory.shape[0]-1, ))
#         for i in range(dots.shape[0]):
#             dots[i] = np.dot((point - trajectory[i, :]), diffs[i, :])
#         t = dots / l2s
#         t[t<0.0] = 0.0
#         t[t>1.0] = 1.0
#         projections = trajectory[:-1,:] + (t*diffs.T).T
#         dists = np.empty((projections.shape[0],))
#         for i in range(dists.shape[0]):
#             temp = point - projections[i]
#             dists[i] = np.sqrt(np.sum(temp*temp))
#         min_dist_segment = np.argmin(dists)
#         return projections[min_dist_segment], dists[min_dist_segment], t[min_dist_segment], min_dist_segment
#         # return nearest_point_numba(point, trajectory)

#     def intersect_point(self,point, radius, trajectory, t=0.0, wrap=False):
#         """
#         starts at beginning of trajectory, and find the first point one radius away from the given point along the trajectory.

#         Assumes that the first segment passes within a single radius of the point

#         http://codereview.stackexchange.com/questions/86421/line-segment-to-circle-collision-algorithm
#         """
#         start_i = int(t)
#         start_t = t % 1.0
#         first_t = None
#         first_i = None
#         first_p = None
#         trajectory = np.ascontiguousarray(trajectory)
#         for i in range(start_i, trajectory.shape[0]-1):
#             start = trajectory[i,:]
#             end = trajectory[i+1,:]+1e-6
#             V = np.ascontiguousarray(end - start)

#             a = np.dot(V,V)
#             b = 2.0*np.dot(V, start - point)
#             c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
#             discriminant = b*b-4*a*c

#             if discriminant < 0:
#                 continue
#             #   print "NO INTERSECTION"
#             # else:
#             # if discriminant >= 0.0:
#             discriminant = np.sqrt(discriminant)
#             t1 = (-b - discriminant) / (2.0*a)
#             t2 = (-b + discriminant) / (2.0*a)
#             if i == start_i:
#                 if t1 >= 0.0 and t1 <= 1.0 and t1 >= start_t:
#                     first_t = t1
#                     first_i = i
#                     first_p = start + t1 * V
#                     break
#                 if t2 >= 0.0 and t2 <= 1.0 and t2 >= start_t:
#                     first_t = t2
#                     first_i = i
#                     first_p = start + t2 * V
#                     break
#             elif t1 >= 0.0 and t1 <= 1.0:
#                 first_t = t1
#                 first_i = i
#                 first_p = start + t1 * V
#                 break
#             elif t2 >= 0.0 and t2 <= 1.0:
#                 first_t = t2
#                 first_i = i
#                 first_p = start + t2 * V
#                 break
#         # wrap around to the beginning of the trajectory if no intersection is found1
#         if wrap and first_p is None:
#             for i in range(-1, start_i):
#                 start = trajectory[i % trajectory.shape[0],:]
#                 end = trajectory[(i+1) % trajectory.shape[0],:]+1e-6
#                 V = end - start

#                 a = np.dot(V,V)
#                 b = 2.0*np.dot(V, start - point)
#                 c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
#                 discriminant = b*b-4*a*c

#                 if discriminant < 0:
#                     continue
#                 discriminant = np.sqrt(discriminant)
#                 t1 = (-b - discriminant) / (2.0*a)
#                 t2 = (-b + discriminant) / (2.0*a)
#                 if t1 >= 0.0 and t1 <= 1.0:
#                     first_t = t1
#                     first_i = i
#                     first_p = start + t1 * V
#                     break
#                 elif t2 >= 0.0 and t2 <= 1.0:
#                     first_t = t2
#                     first_i = i
#                     first_p = start + t2 * V
#                     break

#         return first_p, first_i, first_t
#         # return intersect_point_numba(point, radius, trajectory, t=0.0, wrap=False)

#     def get_actuation(self,pose_theta, lookahead_point, position, lookahead_distance, wheelbase):
#         waypoint_y = np.dot(np.array([np.sin(-pose_theta), np.cos(-pose_theta)]), lookahead_point[0:2]-position)
#         speed = lookahead_point[2]
#         if np.abs(waypoint_y) < 1e-6:
#             return speed, 0.
#         radius = 1/(2.0*waypoint_y/lookahead_distance**2)
#         steering_angle = np.arctan(wheelbase/radius)
#         return speed, steering_angle
#         # return get_actuation_numba(pose_theta, lookahead_point, position, lookahead_distance, wheelbase)

#     def get_current_waypoint(self, lookahead_distance, position, theta):
#         """
#         Finds the current waypoint on the look ahead circle intersection

#         Args:
#             lookahead_distance (float): lookahead distance to find next point to track
#             position (numpy.ndarray (2, )): current position of the vehicle (x, y)
#             theta (float): current vehicle heading

#         Returns:
#             current_waypoint (numpy.ndarray (3, )): selected waypoint (x, y, velocity), None if no point is found
#         """

#         nearest_p, nearest_dist, t, i = self.nearest_point(position, self.waypoints[:, 0:2])
#         if nearest_dist < lookahead_distance:
#             lookahead_point, i2, t2 = self.intersect_point(position,
#                                                       lookahead_distance,
#                                                       self.waypoints[:, 0:2],
#                                                       i + t,
#                                                       wrap=True)
#             if i2 is None:
#                 return None
#             current_waypoint = np.array([self.waypoints[i2, 0], self.waypoints[i2, 1], self.waypoints[i, 2]])
#             return current_waypoint
#         elif nearest_dist < self.max_reacquire:
#             return self.waypoints[i, :]
#         else:
#             return None
    
#     def get_wrapped_pose_theta(self,qx, qy, qz, qw):
#         # Quaternion to yaw
#         siny_cosp = 2.0 * (qw * qz + qx * qy)
#         cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
#         yaw = math.atan2(siny_cosp, cosy_cosp)

#         # Wrap yaw into [0, 2*pi)
#         if yaw < 0:
#             yaw += 2 * math.pi

#         return yaw
#         # return get_wrapped_pose_theta_numba(qx,qy,qz,qw)

#     def load_waypoints(self, path):
#         try:
#             with open(path, 'r') as f:
#                 r = csv.reader(f)
#                 for row in r:
#                     if not row: continue
#                     x = float(row[0]); y = float(row[1])
#                     self.X.append(x); self.Y.append(y)
#                     if len(row) >= 3 and row[2] != '':
#                         self.V.append(float(row[2]))
#                     else:
#                         self.V.append(0.0)
#             self.n = len(self.X)
#             # # average spacing (info only)
#             # if self.n > 1:
#             #     avg = sum(math.hypot(self.X[i+1]-self.X[i], self.Y[i+1]-self.Y[i]) for i in range(self.n-1)) / (self.n-1)
#             #     self.get_logger().info(f'Loaded {self.n} waypoints from {path} (avg spacing ~ {avg:.3f} m)')
#             # else:
#             #     self.get_logger().warn('Waypoint file has < 2 points.')
#         except Exception as e:
#             self.get_logger().error(f'Failed to load waypoints: {e}')
#             self.n = 0

#     def plan(self, pose_x, pose_y, pose_theta, lookahead_distance, waypoints = None):
#         """
#         Planner plan function overload for Pure Pursuit, returns acutation based on current state

#         Args:
#             pose_x (float): current vehicle x position
#             pose_y (float): current vehicle y position
#             pose_theta (float): current vehicle heading angle
#             lookahead_distance (float): lookahead distance to find next waypoint to track
#             waypoints (numpy.ndarray [N x 4], optional): list of dynamic waypoints to track, columns are [x, y, velocity, heading]

#         Returns:
#             speed (float): commanded vehicle longitudinal velocity
#             steering_angle (float):  commanded vehicle steering angle
#         """
#         if waypoints is not None:
#             if waypoints.shape[1] < 3 or len(waypoints.shape) != 2:
#                 raise ValueError('Waypoints needs to be a (Nxm), m >= 3, numpy array!')
#             self.waypoints = waypoints
#         else:
#             if self.waypoints is None:
#                 raise ValueError('Please set waypoints to track during planner instantiation or when calling plan()')
#         position = np.array([pose_x, pose_y])
#         lookahead_point = self.get_current_waypoint(lookahead_distance,
#                                                      position,
#                                                      pose_theta)

#         if lookahead_point is None:
#             warnings.warn('Cannot find lookahead point, stopping...')
#             return 0.0, 0.0

#         speed, steering_angle = self.get_actuation(pose_theta,
#                                               lookahead_point,
#                                               position,
#                                               lookahead_distance,
#                                               self.wheelbase)

#         return steering_angle, speed

#     def odom_cb(self, msg: Odometry):
#         # if self.n == 0: return
#         self.x = msg.pose.pose.position.x
#         self.y = msg.pose.pose.position.y
#         qx = msg.pose.pose.orientation.x
#         qy = msg.pose.pose.orientation.y
#         qz = msg.pose.pose.orientation.z
#         qw = msg.pose.pose.orientation.w
#         self.theta = self.get_wrapped_pose_theta(qx,qy,qz,qw)

#         # # dynamic lookahead
#         L = min(max(self.min_L, self.max_L * max(self.curr_velocity, 0.0) / self.L_ratio), self.max_L)
#         L = 0.8
#         steer, v= self.plan(self.x,self.y,self.theta,L,self.waypoints)
#         # # choose wp within next 500 indices that is <= L and farthest (like C++)
#         # final_i = -1
#         # best_d = 0.0
#         # start = self.idx
#         # end = (self.idx + 500) % self.n

#         # def consider_range(a, b):
#         #     nonlocal final_i, best_d
#         #     for i in range(a, b):
#         #         dx = self.X[i] - self.x
#         #         dy = self.Y[i] - self.y
#         #         d = math.hypot(dx, dy)
#         #         if d <= L and d >= best_d:
#         #             best_d = d
#         #             final_i = i

#         # if end < start:
#         #     consider_range(start, self.n)
#         #     consider_range(0, end)
#         # else:
#         #     consider_range(start, end)

#         # if final_i == -1:
#         #     # fallback: scan all
#         #     for i in range(self.n):
#         #         d = math.hypot(self.X[i]-self.x, self.Y[i]-self.y)
#         #         if d <= L and d >= best_d:
#         #             best_d = d; final_i = i

#         # # velocity index = closest wp to car
#         # closest_d = float('inf'); vel_i = 0
#         # for i in range(self.n):
#         #     d = math.hypot(self.X[i]-self.x, self.Y[i]-self.y)
#         #     if d <= closest_d:
#         #         closest_d = d; vel_i = i

#         # self.idx = 0 if final_i == -1 else final_i
#         # self.v_idx = vel_i

#         # # TF: transform lookahead point from map -> car frame
#         # try:
#         #     tf: TransformStamped = self.tf_buffer.lookup_transform(self.car_ref, self.global_ref, rclpy.time.Time())
#         #     tx, ty, tz = tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z
#         #     q = tf.transform.rotation
#         #     # rotation matrix from quaternion (same as your C++)
#         #     r00 = 2*(q.w*q.w + q.x*q.x)-1.0
#         #     r01 = 2*(q.x*q.y - q.w*q.z)
#         #     r02 = 2*(q.x*q.z + q.w*q.y)
#         #     r10 = 2*(q.x*q.y + q.w*q.z)
#         #     r11 = 2*(q.w*q.w + q.y*q.y)-1.0
#         #     r12 = 2*(q.y*q.z - q.w*q.x)
#         #     r20 = 2*(q.x*q.z - q.w*q.y)
#         #     r21 = 2*(q.y*q.z + q.w*q.x)
#         #     r22 = 2*(q.w*q.w + q.z*q.z)-1.0
#         #     R = np.array([[r00,r01,r02],[r10,r11,r12],[r20,r21,r22]])
#         # p_w = np.array([self.X[self.idx], self.Y[self.idx], 0.0])
#         #     t = np.array([tx, ty, tz])
#         #     p_car = R @ p_w + t
#         # except Exception as e:
#         #     self.get_logger().warn(f'TF lookup failed: {e}')
#         #     return

#         # # Pure pursuit steering: angle = Kp * 2*y / r^2
#         # r = float(np.linalg.norm(p_car))
#         # if r < 1e-6: return
#         # y = float(p_car[1])
#         # steer = self.Kp * 2.0 * y / (r*r)

#         # # velocity selection
#         # if self.V[self.v_idx] > 0.0:
#         #     v = self.V[self.v_idx] * self.vel_pct
#         # else:
#         #     a = abs(steer)
#         #     if a < to_rad(10.0): v = 6.0 * self.vel_pct
#         #     elif a <= to_rad(20.0): v = 2.5 * self.vel_pct
#         #     else: v = 2.0 * self.vel_pct

#         # steering saturation (deg -> rad)
#         # lim = to_rad(self.steer_lim_deg)
#         # steer = max(-lim, min(lim, steer))
#         self.curr_velocity = v

#         # Publish drive
#         msg_out = AckermannDriveStamped()
#         msg_out.drive.steering_angle = steer
#         msg_out.drive.speed = 1.3*v
#         self.pub_drive.publish(msg_out)

#         # RViz markers
#         # self.publish_marker(self.pub_lh, p_w[0], p_w[1], 0.25, 1.0,0.0,0.0, 1)  # lookahead (red)
#         # self.publish_marker(self.pub_cur, self.X[self.idx], self.Y[self.idx], 0.25, 0.0,0.0,1.0, 2)  # current (blue)

#         # self.get_logger().info(
#         #     f"idx {self.idx} dist {best_d:.2f}m v {v:.2f} m/s steer {to_deg(steer):.2f} deg Kp {self.Kp:.2f} vpct {self.vel_pct:.2f}"
#         # )
#         cur = msg.twist.twist.linear.x
#         self.get_logger().info(
#             f"speed {cur:.2f} m/s throttle {v:.2f} steer {steer:.2f} position {self.x},{self.y}"
#         )

#     def publish_marker(self, pub, x, y, scale, r,g,b, marker_id):
#         m = Marker()
#         m.header.frame_id = "map"
#         m.header.stamp = self.get_clock().now().to_msg()
#         m.type = Marker.SPHERE
#         m.action = Marker.ADD
#         m.scale.x = m.scale.y = m.scale.z = scale
#         m.color.a = 1.0; m.color.r = r; m.color.g = g; m.color.b = b
#         m.pose.position.x = float(x)
#         m.pose.position.y = float(y)
#         m.id = marker_id
#         pub.publish(m)

# def main():
#     rclpy.init()
#     node = PurePursuit()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()



################################################################################

#!/usr/bin/env python3
import math, csv
import numpy as np
import rclpy
from rclpy.node import Node
from numba import njit
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker
from geometry_msgs.msg import TransformStamped
import tf2_ros

# Utilities
def to_rad(deg): return deg * math.pi / 180.0
def to_deg(rad): return rad * 180.0 / math.pi

EPS = 1e-12

# ---------------------- NUMBA/PURE MATH IMPLEMENTATIONS ----------------------
@njit(cache=True)
def nearest_point_numba(point, trajectory):
    diffs = trajectory[1:, :] - trajectory[:-1, :]
    l2s = diffs[:, 0] * diffs[:, 0] + diffs[:, 1] * diffs[:, 1]

    nseg = l2s.shape[0]
    dots = np.empty((nseg,))
    for i in range(nseg):
        dx = point[0] - trajectory[i, 0]
        dy = point[1] - trajectory[i, 1]
        dots[i] = dx * diffs[i, 0] + dy * diffs[i, 1]

    t = np.empty_like(dots)
    for i in range(nseg):
        denom = l2s[i]
        if denom <= EPS:
            t[i] = 0.0
        else:
            t[i] = dots[i] / denom
            if t[i] < 0.0:
                t[i] = 0.0
            elif t[i] > 1.0:
                t[i] = 1.0

    projections = np.empty((nseg, 2))
    for i in range(nseg):
        projections[i, 0] = trajectory[i, 0] + t[i] * diffs[i, 0]
        projections[i, 1] = trajectory[i, 1] + t[i] * diffs[i, 1]

    dists = np.empty((nseg,))
    for i in range(nseg):
        dx = point[0] - projections[i, 0]
        dy = point[1] - projections[i, 1]
        dists[i] = math.sqrt(dx*dx + dy*dy)

    min_idx = 0
    min_val = dists[0]
    for i in range(1, nseg):
        if dists[i] < min_val:
            min_val = dists[i]
            min_idx = i
    return projections[min_idx], dists[min_idx], t[min_idx], min_idx


@njit(cache=True)
def intersect_point_numba(point, radius, trajectory, t_in=0.0, wrap=False):
    start_i = int(t_in)
    start_t = t_in % 1.0
    n = trajectory.shape[0]
    for i in range(start_i, n-1):
        start = trajectory[i, :]
        end = trajectory[i+1, :] + 1e-6
        Vx = end[0] - start[0]
        Vy = end[1] - start[1]
        a = Vx*Vx + Vy*Vy
        b = 2.0 * (Vx*(start[0]-point[0]) + Vy*(start[1]-point[1]))
        c = (start[0]*start[0] + start[1]*start[1] + point[0]*point[0] + point[1]*point[1]
             - 2.0*(start[0]*point[0] + start[1]*point[1]) - radius*radius)
        disc = b*b - 4.0*a*c
        if disc < -EPS:
            continue
        if disc < 0.0:
            disc = 0.0
        disc = math.sqrt(disc)
        denom = 2.0 * a if a > EPS else 1.0
        t1 = (-b - disc) / denom
        t2 = (-b + disc) / denom

        if i == start_i:
            if t1 >= 0.0 and t1 <= 1.0 and t1 >= start_t:
                px = start[0] + t1*Vx; py = start[1] + t1*Vy
                return np.array([px, py]), i, t1
            if t2 >= 0.0 and t2 <= 1.0 and t2 >= start_t:
                px = start[0] + t2*Vx; py = start[1] + t2*Vy
                return np.array([px, py]), i, t2
        else:
            if t1 >= 0.0 and t1 <= 1.0:
                px = start[0] + t1*Vx; py = start[1] + t1*Vy
                return np.array([px, py]), i, t1
            if t2 >= 0.0 and t2 <= 1.0:
                px = start[0] + t2*Vx; py = start[1] + t2*Vy
                return np.array([px, py]), i, t2

    if wrap:
        for ii in range(-1, start_i):
            i = ii % n
            start = trajectory[i, :]
            end = trajectory[(i+1) % n, :] + 1e-6
            Vx = end[0] - start[0]
            Vy = end[1] - start[1]
            a = Vx*Vx + Vy*Vy
            b = 2.0 * (Vx*(start[0]-point[0]) + Vy*(start[1]-point[1]))
            c = (start[0]*start[0] + start[1]*start[1] + point[0]*point[0] + point[1]*point[1]
                 - 2.0*(start[0]*point[0] + start[1]*point[1]) - radius*radius)
            disc = b*b - 4.0*a*c
            if disc < -EPS:
                continue
            if disc < 0.0:
                disc = 0.0
            disc = math.sqrt(disc)
            denom = 2.0 * a if a > EPS else 1.0
            t1 = (-b - disc) / denom
            t2 = (-b + disc) / denom
            if t1 >= 0.0 and t1 <= 1.0:
                px = start[0] + t1*Vx; py = start[1] + t1*Vy
                return np.array([px, py]), i, t1
            if t2 >= 0.0 and t2 <= 1.0:
                px = start[0] + t2*Vx; py = start[1] + t2*Vy
                return np.array([px, py]), i, t2

    return np.array([0.0, 0.0]), -1, -1.0


@njit(cache=True)
def get_actuation_numba(pose_theta, lookahead_point, position, lookahead_distance, wheelbase):
    lx = lookahead_point[0] - position[0]
    ly = lookahead_point[1] - position[1]
    s = math.sin(-pose_theta)
    c = math.cos(-pose_theta)
    waypoint_y = s * lx + c * ly
    speed = lookahead_point[2]
    if abs(waypoint_y) < 1e-9:
        return speed, 0.0
    denom = 2.0 * waypoint_y / (lookahead_distance * lookahead_distance)
    if abs(denom) < EPS:
        return speed, 0.0
    radius = 1.0 / denom
    steering_angle = math.atan(wheelbase / radius)
    return speed, steering_angle


@njit(cache=True)
def get_wrapped_pose_theta_numba(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    if yaw < 0.0:
        yaw += 2.0 * math.pi
    return yaw


# --------------------------- PURE PURSUIT NODE -------------------------------
class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')

        # Parameters (same names as your C++)
        self.declare_parameter('waypoints_path', '/sim_ws/src/my_pursuit/racelines/example.csv')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('car_refFrame', 'ego_racecar/base_link')
        self.declare_parameter('global_refFrame', 'map')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('rviz_current_waypoint_topic', '/current_waypoint')
        self.declare_parameter('rviz_lookahead_waypoint_topic', '/lookahead_waypoint')
        self.declare_parameter('min_lookahead', 0.5)
        self.declare_parameter('max_lookahead', 3.0)
        self.declare_parameter('lookahead_ratio', 8.0)
        self.declare_parameter('K_p', 0.5)
        self.declare_parameter('steering_limit', 25.0)
        self.declare_parameter('velocity_percentage', 1.0)

        # Read params
        self.waypoints_path = self.get_parameter('waypoints_path').get_parameter_value().string_value
        self.odom_topic     = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.car_ref        = self.get_parameter('car_refFrame').get_parameter_value().string_value
        self.global_ref     = self.get_parameter('global_refFrame').get_parameter_value().string_value
        self.drive_topic    = self.get_parameter('drive_topic').get_parameter_value().string_value
        self.cur_pt_topic   = self.get_parameter('rviz_current_waypoint_topic').get_parameter_value().string_value
        self.lh_pt_topic    = self.get_parameter('rviz_lookahead_waypoint_topic').get_parameter_value().string_value

        self.min_L = self.get_parameter('min_lookahead').value
        self.max_L = self.get_parameter('max_lookahead').value
        self.L_ratio = self.get_parameter('lookahead_ratio').value
        self.Kp = self.get_parameter('K_p').value
        self.steer_lim_deg = self.get_parameter('steering_limit').value
        self.vel_pct = self.get_parameter('velocity_percentage').value
        self.max_reacquire = 20.0
        self.wheelbase = 0.3302
        self.waypoints = np.loadtxt(self.waypoints_path, delimiter=',',skiprows = 1)

        # State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.curr_velocity = 0.0
        self.idx = 0        # search starting index
        self.v_idx = 0      # closest wp (for velocity)
        self.X, self.Y, self.V = [], [], []  # waypoints

        # IO
        self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 25)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, self.drive_topic, 25)
        self.pub_cur   = self.create_publisher(Marker, self.cur_pt_topic, 10)
        self.pub_lh    = self.create_publisher(Marker, self.lh_pt_topic, 10)

        # TF
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Timer to refresh dynamic params
        self.create_timer(2.0, self.param_tick)

        # Load waypoints
        self.load_waypoints(self.waypoints_path)

        # Prepare & warmup numba + self-test
        try:
            self._prepare_and_test_numba()
        except Exception as e:
            self.get_logger().warn(f"Numba warmup/test raised: {e}")

        self.get_logger().info('✅ Pure Pursuit Python node launched')

    def param_tick(self):
        # Hot-reload tunables
        self.Kp       = self.get_parameter('K_p').value
        self.vel_pct  = self.get_parameter('velocity_percentage').value
        self.min_L    = self.get_parameter('min_lookahead').value
        self.max_L    = self.get_parameter('max_lookahead').value
        self.L_ratio  = self.get_parameter('lookahead_ratio').value
        self.steer_lim_deg = self.get_parameter('steering_limit').value

    # class wrappers that ensure correct dtype/contiguity when calling numba funcs
    def nearest_point(self, point, trajectory):
        p = np.ascontiguousarray(point, dtype=np.float64)
        traj = np.ascontiguousarray(trajectory, dtype=np.float64)
        return nearest_point_numba(p, traj)

    def intersect_point(self, point, radius, trajectory, t=0.0, wrap=False):
        p = np.ascontiguousarray(point, dtype=np.float64)
        traj = np.ascontiguousarray(trajectory, dtype=np.float64)
        return intersect_point_numba(p, float(radius), traj, float(t), bool(wrap))

    def get_actuation(self, pose_theta, lookahead_point, position, lookahead_distance, wheelbase):
        lp = np.ascontiguousarray(lookahead_point, dtype=np.float64)
        pos = np.ascontiguousarray(position, dtype=np.float64)
        return get_actuation_numba(float(pose_theta), lp, pos, float(lookahead_distance), float(wheelbase))

    def get_wrapped_pose_theta(self, qx, qy, qz, qw):
        return get_wrapped_pose_theta_numba(float(qx), float(qy), float(qz), float(qw))

    def load_waypoints(self, path):
        try:
            with open(path, 'r') as f:
                r = csv.reader(f)
                for row in r:
                    if not row or row[0].startswith('#'): continue
                    x = float(row[0]); y = float(row[1])
                    self.X.append(x); self.Y.append(y)
                    if len(row) >= 3 and row[2] != '':
                        self.V.append(float(row[2]))
                    else:
                        self.V.append(0.0)
            self.n = len(self.X)
            # create numpy waypoints array Nx3
            if self.n > 0:
                self.waypoints = np.empty((self.n, 3), dtype=np.float64)
                for i in range(self.n):
                    self.waypoints[i, 0] = self.X[i]
                    self.waypoints[i, 1] = self.Y[i]
                    self.waypoints[i, 2] = self.V[i]
        except Exception as e:
            self.get_logger().error(f'Failed to load waypoints: {e}')
            self.n = 0

    def plan(self, pose_x, pose_y, pose_theta, lookahead_distance, waypoints = None):
        if waypoints is not None:
            if waypoints.shape[1] < 3 or len(waypoints.shape) != 2:
                raise ValueError('Waypoints needs to be a (Nxm), m >= 3, numpy array!')
            self.waypoints = waypoints
        else:
            if self.waypoints is None:
                raise ValueError('Please set waypoints to track during planner instantiation or when calling plan()')
        position = np.array([pose_x, pose_y], dtype=np.float64)
        lookahead_point = self.get_current_waypoint(lookahead_distance, position, pose_theta)

        if lookahead_point is None:
            return 0.0, 0.0

        speed, steering_angle = self.get_actuation(pose_theta, lookahead_point, position, lookahead_distance, self.wheelbase)
        return steering_angle, speed

    def get_current_waypoint(self, lookahead_distance, position, theta):
        nearest_p, nearest_dist, t, i = self.nearest_point(position, self.waypoints[:, 0:2])
        if nearest_dist < lookahead_distance:
            lookahead_point, i2, t2 = self.intersect_point(position, lookahead_distance, self.waypoints[:, 0:2], i + t, wrap=True)
            if i2 is None or i2 < 0:
                return None
            current_waypoint = np.array([self.waypoints[i2, 0], self.waypoints[i2, 1], self.waypoints[i, 2]], dtype=np.float64)
            return current_waypoint
        elif nearest_dist < self.max_reacquire:
            return self.waypoints[i, :]
        else:
            return None

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        self.theta = self.get_wrapped_pose_theta(qx,qy,qz,qw)

        L = min(max(self.min_L, self.max_L * max(self.curr_velocity, 0.0) / self.L_ratio), self.max_L)
        L = 0.8
        steer, v= self.plan(self.x,self.y,self.theta,L,self.waypoints)
        self.curr_velocity = v

        msg_out = AckermannDriveStamped()
        msg_out.drive.steering_angle = steer
        msg_out.drive.speed = 1.3*v
        self.pub_drive.publish(msg_out)

        cur = msg.twist.twist.linear.x
        self.get_logger().info(
            f"speed {cur:.2f} m/s throttle {v:.2f} steer {steer:.2f} position {self.x},{self.y}"
        )

    def publish_marker(self, pub, x, y, scale, r,g,b, marker_id):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = scale
        m.color.a = 1.0; m.color.r = r; m.color.g = g; m.color.b = b
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.id = marker_id
        pub.publish(m)

    def _prepare_and_test_numba(self):
        # ensure waypoints array is contiguous float64
        if self.waypoints is None or self.n == 0:
            return
        self.waypoints = np.ascontiguousarray(self.waypoints, dtype=np.float64)

        dummy_point = np.array([self.x, self.y], dtype=np.float64)
        try:
            # Warmup / compile
            _ = nearest_point_numba(dummy_point, self.waypoints[:, 0:2])
            _ = intersect_point_numba(dummy_point, 1.0, self.waypoints[:, 0:2], 0.0, True)
            _ = get_actuation_numba(self.theta, np.array([self.waypoints[0,0], self.waypoints[0,1], self.waypoints[0,2]], dtype=np.float64),
                                    dummy_point, 1.0, float(self.wheelbase))
            _ = get_wrapped_pose_theta_numba(0.0,0.0,0.0,1.0)
        except Exception as e:
            self.get_logger().warn(f"Numba warmup/compile raised: {e}")

        # perform numeric comparison tests
        import random
        max_diff_nearest = 0.0
        max_diff_intersect = 0.0
        for _ in range(20):
            idx = random.randrange(0, max(1, self.waypoints.shape[0]-1))
            px = self.waypoints[idx, 0] + 0.001 * random.random()
            py = self.waypoints[idx, 1] + 0.001 * random.random()
            pt = np.array([px, py], dtype=np.float64)

            p_py, d_py, t_py, i_py = self.nearest_point_python(pt, self.waypoints[:, 0:2])
            p_nb, d_nb, t_nb, i_nb = nearest_point_numba(pt, self.waypoints[:, 0:2])
            max_diff_nearest = max(max_diff_nearest, abs(d_py - d_nb), abs(p_py[0]-p_nb[0]), abs(p_py[1]-p_nb[1]), abs(t_py - t_nb), abs(float(i_py) - float(i_nb)))

            p2_py, i2_py, t2_py = self.intersect_point_python(pt, 1.0, self.waypoints[:, 0:2], float(idx), True)
            p2_nb, i2_nb, t2_nb = intersect_point_numba(pt, 1.0, self.waypoints[:, 0:2], float(idx), True)
            if t2_py != -1.0 and t2_nb != -1.0:
                max_diff_intersect = max(max_diff_intersect, abs(t2_py - t2_nb))

        self.get_logger().info(f"Numba test: max nearest diff = {max_diff_nearest:.6e}, max intersect t-diff = {max_diff_intersect:.6e}")
        if max_diff_nearest > 1e-6 or max_diff_intersect > 1e-6:
            self.get_logger().warn("Significant numeric differences between Python and Numba functions detected. See logs.")

    # fallback pure-python versions used only for testing comparisons
    def nearest_point_python(self, point, trajectory):
        diffs = trajectory[1:,:] - trajectory[:-1,:]
        l2s   = diffs[:,0]**2 + diffs[:,1]**2
        dots = np.empty((trajectory.shape[0]-1, ))
        for i in range(dots.shape[0]):
            dots[i] = np.dot((point - trajectory[i, :]), diffs[i, :])
        t = dots / l2s
        t[t<0.0] = 0.0
        t[t>1.0] = 1.0
        projections = trajectory[:-1,:] + (t*diffs.T).T
        dists = np.empty((projections.shape[0],))
        for i in range(dists.shape[0]):
            temp = point - projections[i]
            dists[i] = np.sqrt(np.sum(temp*temp))
        min_dist_segment = np.argmin(dists)
        return projections[min_dist_segment], dists[min_dist_segment], t[min_dist_segment], min_dist_segment

    def intersect_point_python(self, point, radius, trajectory, t=0.0, wrap=False):
        start_i = int(t)
        start_t = t % 1.0
        first_t = None
        first_i = None
        first_p = None
        trajectory = np.ascontiguousarray(trajectory)
        for i in range(start_i, trajectory.shape[0]-1):
            start = trajectory[i,:]
            end = trajectory[i+1,:]+1e-6
            V = np.ascontiguousarray(end - start)

            a = np.dot(V,V)
            b = 2.0*np.dot(V, start - point)
            c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
            discriminant = b*b-4*a*c

            if discriminant < 0:
                continue
            discriminant = np.sqrt(discriminant)
            t1 = (-b - discriminant) / (2.0*a)
            t2 = (-b + discriminant) / (2.0*a)
            if i == start_i:
                if t1 >= 0.0 and t1 <= 1.0 and t1 >= start_t:
                    first_t = t1
                    first_i = i
                    first_p = start + t1 * V
                    break
                if t2 >= 0.0 and t2 <= 1.0 and t2 >= start_t:
                    first_t = t2
                    first_i = i
                    first_p = start + t2 * V
                    break
            elif t1 >= 0.0 and t1 <= 1.0:
                first_t = t1
                first_i = i
                first_p = start + t1 * V
                break
            elif t2 >= 0.0 and t2 <= 1.0:
                first_t = t2
                first_i = i
                first_p = start + t2 * V
                break
        if wrap and first_p is None:
            for i in range(-1, start_i):
                start = trajectory[i % trajectory.shape[0],:]
                end = trajectory[(i+1) % trajectory.shape[0],:]+1e-6
                V = end - start

                a = np.dot(V,V)
                b = 2.0*np.dot(V, start - point)
                c = np.dot(start, start) + np.dot(point,point) - 2.0*np.dot(start, point) - radius*radius
                discriminant = b*b-4*a*c

                if discriminant < 0:
                    continue
                discriminant = np.sqrt(discriminant)
                t1 = (-b - discriminant) / (2.0*a)
                t2 = (-b + discriminant) / (2.0*a)
                if t1 >= 0.0 and t1 <= 1.0:
                    first_t = t1
                    first_i = i
                    first_p = start + t1 * V
                    break
                elif t2 >= 0.0 and t2 <= 1.0:
                    first_t = t2
                    first_i = i
                    first_p = start + t2 * V
                    break

        return first_p, first_i, first_t


def main():
    rclpy.init()
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
