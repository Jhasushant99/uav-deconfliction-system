import numpy as np # type: ignore
from typing import List, Tuple, Optional
from models import Mission, Waypoint
class TrajectorySimulator:
    def __init__(self, mission: Mission):
        """
         Initialize simulator with a mission.
        
        Args:
            mission: Mission object containing waypoints and time window
        """
        self.mission = mission
        self.waypoint_times = mission.get_segment_times()
    def get_position_at_time(self, t: float, use_3d: bool = True) -> np.ndarray:
        # P(t) = P₁ + (P₂ - P₁) * [(t - t₁)/(t₂ - t₁)]
        waypoints = self.mission.waypoints
        times = self.waypoint_times
        if t <= times[0]:
            return waypoints[0].to_array(use_3d)
        if t >= times[-1]:
            return waypoints[-1].to_array(use_3d)
        for i in range(len(times) - 1):
            if times[i] <= t <= times[i + 1]:
                return self._interpolate_segment(
                    waypoints[i], waypoints[i + 1],
                    t, times[i], times[i + 1],
                    use_3d
                )
        
        # Fallback (shouldn't reach here)
        return waypoints[-1].to_array(use_3d)
    
    def _interpolate_segment(self, 
                            wp1: Waypoint, 
                            wp2: Waypoint,
                            t: float,
                            t1: float, 
                            t2: float,
                            use_3d: bool) -> np.ndarray:
        """
        Interpolate position between two waypoints.
        
        alpha = (t - t₁) / (t₂ - t₁)
        P(t) = P₁ + alpha * (P₂ - P₁)
        
        Args:
            wp1, wp2: Start and end waypoints
            t: Current time
            t1, t2: Times at wp1 and wp2
            use_3d: Include z-coordinate
            
        Returns:
            Interpolated position
        """
        p1 = wp1.to_array(use_3d)
        p2 = wp2.to_array(use_3d)
        
        # Calculate interpolation factor (alpha)
        # alpha ranges from 0 (at t1) to 1 (at t2)
        if t2 == t1:
            return p1
        
        alpha = (t - t1) / (t2 - t1)
        
        # Clamp alpha to [0, 1] for safety
        alpha = np.clip(alpha, 0.0, 1.0)
        
        # Linear interpolation
        position = p1 + alpha * (p2 - p1)
        
        return position
    
    def get_velocity_at_time(self, t: float, use_3d: bool = True) -> np.ndarray:
        """
        Calculate velocity vector at time t.
        
        v= (P₂ - P₁) / (t₂ - t₁)
        
            t: Time in seconds
            use_3d: Include z-component
            
        Returns:
            Velocity vector in m/s
        """
        waypoints = self.mission.waypoints
        times = self.waypoint_times
        
        # Find which segment we're in
        for i in range(len(times) - 1):
            if times[i] <= t <= times[i + 1]:
                p1 = waypoints[i].to_array(use_3d)
                p2 = waypoints[i + 1].to_array(use_3d)
                dt = times[i + 1] - times[i]
                
                if dt == 0:
                    return np.zeros(3 if use_3d else 2)
                
                velocity = (p2 - p1) / dt
                return velocity
        
        # Outside mission time
        return np.zeros(3 if use_3d else 2)
    
    def get_speed_at_time(self, t: float, use_3d: bool = True) -> float:
        """
        Calculate speed (magnitude of velocity) at time t.
        
         speed = |v| = √(vₓ² + vᵧ² + vᵤ²)
        
        Args:
            t: Time in seconds
            use_3d: Include z-component
            
        Returns:
            Speed in m/s
        """
        velocity = self.get_velocity_at_time(t, use_3d)
        return np.linalg.norm(velocity)
    
    def generate_trajectory(self, 
                          time_step: float = 0.1,
                          use_3d: bool = True) -> Tuple[np.ndarray, np.ndarray]:
        """
        Generate complete trajectory as time series.
        
        Args:
            time_step: Time interval between samples (seconds)
            use_3d: Include z-coordinate
            
        Returns:
            (times, positions) where positions is array of shape (n, 2) or (n, 3)
        """
        start_time = self.mission.start_time
        end_time = self.mission.end_time
        
        # Generate time samples
        times = np.arange(start_time, end_time + time_step, time_step)
        
        # Calculate position at each time
        positions = []
        for t in times:
            pos = self.get_position_at_time(t, use_3d)
            positions.append(pos)
        
        positions = np.array(positions)
        
        return times, positions
    
    def get_trajectory_bounds(self, use_3d: bool = True) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get bounding box of trajectory.
        
        Returns:
            (min_coords, max_coords) - minimum and maximum coordinates
        """
        waypoints = self.mission.waypoints
        positions = np.array([wp.to_array(use_3d) for wp in waypoints])
        
        min_coords = np.min(positions, axis=0)
        max_coords = np.max(positions, axis=0)
        
        return min_coords, max_coords


class MultiDroneSimulator:
    """
    Manages simulation of multiple drones simultaneously.
    """
    
    def __init__(self):
        self.simulators = {}  # drone_id -> TrajectorySimulator
    
    def add_mission(self, mission: Mission):
        """Add a mission to the simulation."""
        simulator = TrajectorySimulator(mission)
        self.simulators[mission.drone_id] = simulator
    
    def get_positions_at_time(self, t: float, use_3d: bool = True) -> dict:
        """
        Get positions of all drones at time t.
        
        Returns:
            Dictionary: {drone_id: position_array}
        """
        positions = {}
        for drone_id, sim in self.simulators.items():
            # Check if drone is active at time t
            if sim.mission.start_time <= t <= sim.mission.end_time:
                positions[drone_id] = sim.get_position_at_time(t, use_3d)
        
        return positions
    
    def get_active_drones(self, t: float) -> List[str]:
        """Get list of drone IDs active at time t."""
        active = []
        for drone_id, sim in self.simulators.items():
            if sim.mission.start_time <= t <= sim.mission.end_time:
                active.append(drone_id)
        return active
    
    def get_time_range(self) -> Tuple[float, float]:
        """Get overall time range covering all missions."""
        if not self.simulators:
            return (0.0, 0.0)
        
        start_times = [sim.mission.start_time for sim in self.simulators.values()]
        end_times = [sim.mission.end_time for sim in self.simulators.values()]
        
        return (min(start_times), max(end_times))
    
    def get_spatial_bounds(self, use_3d: bool = True) -> Tuple[np.ndarray, np.ndarray]:
        """Get bounding box containing all trajectories."""
        all_min = []
        all_max = []
        
        for sim in self.simulators.values():
            min_coords, max_coords = sim.get_trajectory_bounds(use_3d)
            all_min.append(min_coords)
            all_max.append(max_coords)
        
        if not all_min:
            dim = 3 if use_3d else 2
            return (np.zeros(dim), np.zeros(dim))
        
        overall_min = np.min(all_min, axis=0)
        overall_max = np.max(all_max, axis=0)
        
        return overall_min, overall_max


# Utility functions

def calculate_distance(pos1: np.ndarray, pos2: np.ndarray) -> float:
    """
    Calculate Euclidean distance between two positions.
    
    MATH: d = √[(x₂-x₁)² + (y₂-y₁)² + (z₂-z₁)²]
    
    Works for 2D or 3D positions.
    """
    return np.linalg.norm(pos2 - pos1)


def check_temporal_overlap(start1: float, end1: float,
                          start2: float, end2: float) -> Tuple[bool, float, float]:
    """
    Check if two time windows overlap.
    
    MATH: overlap exists if max(start₁, start₂) < min(end₁, end₂)
    
    Returns:
        (has_overlap, overlap_start, overlap_end)
    """
    overlap_start = max(start1, start2)
    overlap_end = min(end1, end2)
    
    has_overlap = overlap_start < overlap_end
    
    return has_overlap, overlap_start, overlap_end