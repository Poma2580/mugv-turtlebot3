"""Piecewise-linear, constant-speed waypoint trajectory generation."""

import numpy as np


class WaypointLinear:
    """Generate a sampled local trajectory and transform it into the odom frame."""

    def __init__(self, hz, rotation_matrix, init_offset, waypoints, path_speed):
        self.hz = float(hz)
        self.rotation_matrix = np.asarray(rotation_matrix, dtype=float)
        self.init_offset = np.asarray(init_offset, dtype=float)
        self.waypoints = [[float(point[0]), float(point[1])] for point in waypoints]
        self.path_speed = float(path_speed)

        if self.hz <= 0.0:
            raise ValueError('hz must be greater than zero')
        if self.path_speed <= 0.0:
            raise ValueError('path_speed must be greater than zero')
        if not self.waypoints:
            raise ValueError('at least one waypoint is required')

        self.local_positions = []
        self.local_velocities = []
        self.waypoint_sample_indices = []
        self.compute_trajectory()

    def compute_trajectory(self):
        """Sample each segment, retaining exactly one copy of shared endpoints."""
        first_point = np.asarray(self.waypoints[0], dtype=float)
        self.local_positions = [first_point]
        self.local_velocities = [np.zeros(2, dtype=float)]
        self.waypoint_sample_indices = [0]

        for index in range(len(self.waypoints) - 1):
            start = np.asarray(self.waypoints[index], dtype=float)
            end = np.asarray(self.waypoints[index + 1], dtype=float)
            delta = end - start
            distance = float(np.linalg.norm(delta))

            if distance == 0.0:
                # There is no sample to add, but retain an index for this waypoint.
                self.waypoint_sample_indices.append(len(self.local_positions) - 1)
                continue

            direction = delta / distance
            period = distance / self.path_speed
            time_steps = np.arange(0.0, period + (1.0 / self.hz), 1.0 / self.hz)
            time_steps[-1] = period
            velocity = self.path_speed * direction

            # The segment's start is already present as the previous endpoint.
            if index == 0:
                self.local_velocities[0] = velocity
            for elapsed in time_steps[1:]:
                self.local_positions.append(start + elapsed * self.path_speed * direction)
                self.local_velocities.append(velocity.copy())

            self.waypoint_sample_indices.append(len(self.local_positions) - 1)

    def to_global_frame(self):
        """Return positions and velocity feed-forward vectors in the odom frame."""
        positions = []
        velocities = []
        for position, velocity in zip(self.local_positions, self.local_velocities):
            positions.append(self.rotation_matrix.dot(position) + self.init_offset)
            velocities.append(self.rotation_matrix.dot(velocity))
        return positions, velocities, self.waypoint_sample_indices
