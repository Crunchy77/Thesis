#!/usr/bin/env python3
import math, csv
import numpy as np
import rclpy
from rclpy.node import Node
from numba import njit
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
import tf2_ros


# ==============================
# Numba-accelerated helper functions
# ==============================

@njit(cache=True)
def solve_lqr_numba(A, B, Q, R, tolerance, max_num_iteration):
    """
    Solve the discrete-time LQR problem using an iterative Riccati equation solver.

    Args:
        A (ndarray): State transition matrix.
        B (ndarray): Control input matrix.
        Q (ndarray): State cost matrix.
        R (ndarray): Control cost matrix.
        tolerance (float): Convergence threshold.
        max_num_iteration (int): Maximum number of iterations allowed.

    Returns:
        ndarray: Optimal feedback gain matrix K.
    """
    M = np.zeros((Q.shape[0], R.shape[1]))  # Cross-weight matrix (unused here)
    AT = A.T
    BT = B.T
    MT = M.T

    P = Q  # Initialize cost-to-go matrix
    num_iteration = 0
    diff = math.inf

    # Iterate Riccati equation until convergence
    while num_iteration < max_num_iteration and diff > tolerance:
        num_iteration += 1
        P_next = AT @ P @ A - (AT @ P @ B + M) @ \
                 np.linalg.pinv(R + BT @ P @ B) @ (BT @ P @ A + MT) + Q
        diff = np.abs(np.max(P_next - P))
        P = P_next

    # Compute optimal gain matrix
    K = np.linalg.pinv(BT @ P @ B + R) @ (BT @ P @ A + MT)
    return K


@njit(cache=True)
def update_matrix_numba(vehicle_state, state_size, timestep, wheelbase):
    """
    Construct linearized system matrices (A, B) for bicycle model dynamics.

    Args:
        vehicle_state (ndarray): [x, y, yaw, velocity].
        state_size (int): Size of the state vector.
        timestep (float): Simulation/control timestep.
        wheelbase (float): Vehicle wheelbase.

    Returns:
        tuple: (A, B) matrices.
    """
    v = vehicle_state[3]
    A = np.zeros((state_size, state_size))
   
    A[0][0] = 1.0
    A[0][1] = timestep
    A[1][2] = v
    A[2][2] = 1.0
    A[2][3] = timestep

    B = np.zeros((state_size, 1))
    B[3][0] = v / wheelbase
    return A, B


@njit(cache=True)
def nearest_point_numba(point, trajectory):
    """
    Find the nearest point on a piecewise-linear trajectory to a given point.

    Args:
        point (ndarray): [x, y] position of the query point.
        trajectory (ndarray): Array of waypoints (N x 2).

    Returns:
        tuple: (nearest_point, distance, projection_factor, segment_index)
    """
    # Differences between consecutive trajectory points
    diffs = trajectory[1:,:] - trajectory[:-1,:]
    l2s   = diffs[:,0]**2 + diffs[:,1]**2

    # Dot products for projection
    dots = np.empty((trajectory.shape[0]-1, ))
    for i in range(dots.shape[0]):
        dots[i] = np.dot((point - trajectory[i, :]), diffs[i, :])

    # Normalize projection factors to [0,1]
    t = dots / l2s
    t[t<0.0] = 0.0
    t[t>1.0] = 1.0

    # Project point onto each segment
    projections = trajectory[:-1,:] + (t*diffs.T).T

    # Compute distances to each projection
    dists = np.empty((projections.shape[0],))
    for i in range(dists.shape[0]):
        temp = point - projections[i]
        dists[i] = np.sqrt(np.sum(temp*temp))

    # Select the closest segment
    min_dist_segment = np.argmin(dists)
    return projections[min_dist_segment], dists[min_dist_segment], t[min_dist_segment], min_dist_segment


@njit(cache=True)
def pi_2_pi_numba(angle):
    """
    Wrap an angle to the range [-pi, pi].

    Args:
        angle (float): Input angle in radians.

    Returns:
        float: Wrapped angle.
    """
    if angle > math.pi:
        return angle - 2.0 * math.pi
    if angle < -math.pi:
        return angle + 2.0 * math.pi
    return angle


@njit(cache=True)
def get_wrapped_pose_theta_numba(qx, qy, qz, qw):
    """
    Extract yaw (heading) angle from a quaternion and wrap to [0, 2π].

    Args:
        qx, qy, qz, qw (float): Quaternion components.

    Returns:
        float: Wrapped yaw angle in radians.
    """
    # Compute yaw from quaternion
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    # Ensure yaw is positive
    if yaw < 0.0:
        yaw += 2.0 * math.pi
    return yaw


# ==============================
# LQR Controller Node
# ==============================

class LQR(Node):
    """
    ROS2 Node implementing an LQR-based controller for trajectory tracking.
    Subscribes to odometry, computes control commands using LQR,
    and publishes Ackermann drive messages.
    """

    def __init__(self):
        super().__init__('LQR')

        # ==============================
        # Declare configurable ROS parameters
        # ==============================
        self.declare_parameter('waypoints_path', '/sim_ws/src/lqr_controller/racelines/example.csv')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('car_refFrame', 'ego_racecar/base_link')
        self.declare_parameter('global_refFrame', 'map')
        self.declare_parameter('drive_topic', '/drive')
        
        # ==============================
        # Read parameters
        # ==============================
        self.waypoints_path = self.get_parameter('waypoints_path').get_parameter_value().string_value
        self.odom_topic     = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.drive_topic    = self.get_parameter('drive_topic').get_parameter_value().string_value

        # Vehicle properties
        self.wheelbase = 0.3302  # [m]

        # Load waypoints from CSV
        self.waypoints = np.loadtxt(self.waypoints_path, delimiter=',', skiprows = 1)

        # ==============================
        # Initialize vehicle state variables
        # ==============================
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.curr_velocity = 0.0
        self.vehicle_control_e_cog = 0.0
        self.vehicle_control_theta_e = 0.0

        # ==============================
        # ROS2 I/O
        # ==============================
        self.sub_odom = self.create_subscription(
            Odometry, self.odom_topic, self.odom_cb, 25
        )
        self.pub_drive = self.create_publisher(
            AckermannDriveStamped, self.drive_topic, 25
        )

        # TF listener for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ==============================
        # Warmup Numba functions
        # ==============================
        dummy_point = np.ascontiguousarray(np.array([0.0, 0.0]), dtype=np.float64)
        dummy_traj = np.ascontiguousarray(np.array([[0.0, 0.0],[1.0, 1.0]]), dtype=np.float64)
        _ = nearest_point_numba(dummy_point, dummy_traj)

        dummy_state = np.ascontiguousarray(np.array([0.0,0.0,0.0,1.0]), dtype=np.float64)
        _ = update_matrix_numba(dummy_state, 4, 0.01, self.wheelbase)

        A = np.eye(4)
        B = np.ones((4,1))
        Q = np.eye(4)
        R = np.eye(1)
        _ = solve_lqr_numba(A,B,Q,R,1e-3,10)

        _ = pi_2_pi_numba(3.5)
        _ = get_wrapped_pose_theta_numba(0.0,0.0,0.0,1.0)

        self.get_logger().info("Numba warmup done ✅ LQR ready")


   # ===================== Wrappers =====================
    def nearest_point(self, point, trajectory):
        """
        Find the nearest point on the given trajectory to the provided point.

        Args:
            point (np.ndarray): [x, y] point in global coordinates.
            trajectory (np.ndarray): Array of trajectory points [[x1, y1], [x2, y2], ...].

        Returns:
            tuple: (nearest_point, nearest_distance, t, index)
                nearest_point (np.ndarray): Closest point on the trajectory.
                nearest_distance (float): Euclidean distance to the point.
                t (float): Parametric position along trajectory.
                index (int): Index of the nearest trajectory point.
        """
        p = np.ascontiguousarray(point, dtype=np.float64)     # Ensure contiguous memory layout
        traj = np.ascontiguousarray(trajectory, dtype=np.float64)
        return nearest_point_numba(p, traj)


    def update_matrix(self, vehicle_state, state_size, timestep, wheelbase):
        """
        Update vehicle linearized state-space matrices (A, B).

        Args:
            vehicle_state (np.ndarray): Current vehicle state [x, y, yaw, velocity].
            state_size (int): Number of states.
            timestep (float): Sampling time in seconds.
            wheelbase (float): Distance between front and rear axles.

        Returns:
            tuple: (A, B)
                A (np.ndarray): State transition matrix.
                B (np.ndarray): Control input matrix.
        """
        v = np.ascontiguousarray(vehicle_state, dtype=np.float64)
        return update_matrix_numba(v, state_size, timestep, wheelbase)


    def solve_lqr(self, A, B, Q, R, eps, max_iter):
        """
        Solve the discrete-time LQR problem.

        Args:
            A (np.ndarray): State transition matrix.
            B (np.ndarray): Input matrix.
            Q (np.ndarray): State cost matrix.
            R (np.ndarray): Input cost matrix.
            eps (float): Convergence tolerance.
            max_iter (int): Maximum number of iterations.

        Returns:
            np.ndarray: Optimal feedback gain matrix K.
        """
        return solve_lqr_numba(A, B, Q, R, eps, max_iter)


    def get_wrapped_pose_theta(self, qx, qy, qz, qw):
        """
        Convert quaternion orientation to yaw angle, wrapped to [-pi, pi].

        Args:
            qx, qy, qz, qw (float): Quaternion components.

        Returns:
            float: Wrapped yaw angle (theta).
        """
        return get_wrapped_pose_theta_numba(qx, qy, qz, qw)


# ===================== Controller Pieces =====================
    def calc_control_points(self, vehicle_state, waypoints):
        """
        Compute error states relative to the reference trajectory.

        Args:
            vehicle_state (np.ndarray): Current state [x, y, yaw, velocity].
            waypoints (np.ndarray): Trajectory with columns [x, y, v_ref, yaw_ref, kappa].

        Returns:
            tuple: (theta_error, lateral_error, theta_raceline, curvature_ref, velocity_ref)
        """
        # Compute front axle position (control point for bicycle model)
        fx = vehicle_state[0] + self.wheelbase * math.cos(vehicle_state[2])
        fy = vehicle_state[1] + self.wheelbase * math.sin(vehicle_state[2])
        position_front_axle = np.array([fx, fy])

        # Find nearest point on reference path
        nearest_point_front, nearest_dist, t, target_index = self.nearest_point(
            position_front_axle, self.waypoints[:, 0:2]
        )

        # Compute lateral error (cross-track error) in vehicle coordinates
        vec_dist_nearest_point = position_front_axle - nearest_point_front
        front_axle_vec_rot_90 = np.array([
            [math.cos(vehicle_state[2] - math.pi / 2.0)],
            [math.sin(vehicle_state[2] - math.pi / 2.0)]
        ])
        ef = np.dot(vec_dist_nearest_point.T, front_axle_vec_rot_90)

        # Compute heading error
        theta_raceline = waypoints[target_index, 3] + np.pi/2
        theta_e = pi_2_pi_numba(theta_raceline - vehicle_state[2])

        # Extract reference speed and curvature from trajectory
        goal_velocity = waypoints[target_index, 2]
        kappa_ref = self.waypoints[target_index, 4]

        # Save errors for later use in derivative calculation
        self.vehicle_control_e_cog = ef[0]
        self.vehicle_control_theta_e = theta_e

        return theta_e, ef[0], theta_raceline, kappa_ref, goal_velocity


    def controller(self, vehicle_state, waypoints, ts, matrix_q, matrix_r, max_iteration, eps):
        """
        LQR-based controller for computing steering and velocity commands.

        Args:
            vehicle_state (np.ndarray): Current vehicle state [x, y, yaw, velocity].
            waypoints (np.ndarray): Reference trajectory.
            ts (float): Time step.
            matrix_q (list): Q diagonal elements (state weighting).
            matrix_r (list): R diagonal elements (input weighting).
            max_iteration (int): Max iterations for LQR solver.
            eps (float): Convergence threshold.

        Returns:
            tuple: (steering_angle, reference_velocity)
        """
        state_size = 4  # [lateral_error, lateral_error_rate, heading_error, heading_error_rate]

        # Store previous errors for derivative calculations
        e_cog_old = self.vehicle_control_e_cog
        theta_e_old = self.vehicle_control_theta_e

        # Compute current control point errors relative to reference
        theta_e, e_cg, yaw_ref, k_ref, v_ref = self.calc_control_points(vehicle_state, waypoints)

        # Linearize dynamics around current operating point
        A, B = self.update_matrix(vehicle_state, state_size, ts, self.wheelbase)

        # Define LQR cost matrices
        Q = np.diag(matrix_q)
        R = np.diag(matrix_r)

        # Solve LQR for optimal feedback gain
        K = self.solve_lqr(A, B, Q, R, eps, max_iteration)

        # Construct state error vector
        matrix_state_ = np.zeros((state_size, 1))
        matrix_state_[0][0] = e_cg
        matrix_state_[1][0] = (e_cg - e_cog_old) / ts
        matrix_state_[2][0] = theta_e
        matrix_state_[3][0] = (theta_e - theta_e_old) / ts

        # Compute feedback + feedforward steering
        steer_angle_feedback = (K @ matrix_state_)[0][0]
        steer_angle_feedforward = k_ref * self.wheelbase
        steer_angle = steer_angle_feedback + steer_angle_feedforward

        return steer_angle, v_ref


    def plan(self, pose_x, pose_y, pose_theta, velocity, timestep=0.01,
             matrix_q_1=0.999, matrix_q_2=0.00, matrix_q_3=0.0066, matrix_q_4=0.0,
             matrix_r=0.78, iterations=50, eps=0.001):
        """
        Plan control action given current vehicle state.

        Args:
            pose_x (float): Vehicle x position.
            pose_y (float): Vehicle y position.
            pose_theta (float): Vehicle yaw angle.
            velocity (float): Current velocity.
            timestep (float): Control timestep (default 0.01).
            matrix_q_i (float): Diagonal elements of Q (state cost).
            matrix_r (float): Input cost.
            iterations (int): Max LQR iterations.
            eps (float): Convergence threshold.

        Returns:
            tuple: (steering_angle, target_speed)
        """
        # Build weighting matrices
        matrix_q = [matrix_q_1, matrix_q_2, matrix_q_3, matrix_q_4]
        matrix_r = [matrix_r]

        # Build current vehicle state vector
        vehicle_state = np.array([pose_x, pose_y, pose_theta, velocity])

        # Compute optimal steering and speed
        steering_angle, speed = self.controller(
            vehicle_state, self.waypoints, timestep, matrix_q, matrix_r, iterations, eps
        )
        return steering_angle, speed


    def odom_cb(self, msg: Odometry):
        """
        ROS2 Odometry callback to update vehicle state and publish control command.

        Args:
            msg (Odometry): Incoming odometry message.
        """
        # Extract position
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # Convert orientation quaternion to yaw
        qx, qy, qz, qw = msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, \
                         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w
        self.theta = self.get_wrapped_pose_theta(qx, qy, qz, qw)

        # Extract velocity
        self.curr_velocity = msg.twist.twist.linear.x

        # Compute control plan
        steer, v = self.plan(self.x, self.y, self.theta, self.curr_velocity)

        # Build Ackermann control message
        msg_out = AckermannDriveStamped()
        msg_out.drive.steering_angle = steer
        msg_out.drive.speed = 1.0 * v   # scale reference speed
        self.pub_drive.publish(msg_out)

        # Log debug info
        self.get_logger().info(
            f"speed {self.curr_velocity:.2f} throttle {v:.2f} steer {steer:.2f} position {self.x:.2f},{self.y:.2f}"
        )


# ===================== ROS Entry Point =====================
def main():
    """ROS2 node entry point."""
    rclpy.init()
    node = LQR()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
