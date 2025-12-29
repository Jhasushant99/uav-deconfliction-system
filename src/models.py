from dataclasses import dataclass
from typing import List, Optional, Tuple
import numpy as np # type: ignore


@dataclass
class Waypoint:
    """
    Represents a single waypoint in 3D space.
    
    Attributes:
        x: X-coordinate (meters)
        y: Y-coordinate (meters)
        z: Z-coordinate/altitude (meters), optional for 2D missions
        timestamp: Optional timestamp when drone reaches this waypoint
    """
    x: float
    y: float
    z: float = 0.0  # Default to 0 for 2D missions
    timestamp: Optional[float] = None
    
    def to_array(self, include_z: bool = True) -> np.ndarray:
        """Convert waypoint to numpy array for calculations."""
        if include_z:
            return np.array([self.x, self.y, self.z])
        return np.array([self.x, self.y])
    
    def distance_to(self, other: 'Waypoint', use_3d: bool = True) -> float:
        """
        Calculate Euclidean distance to another waypoint.
        MATH: d = √[(x₂-x₁)² + (y₂-y₁)² + (z₂-z₁)²]
        """
        if use_3d:
            return np.linalg.norm(self.to_array(True) - other.to_array(True))
        return np.linalg.norm(self.to_array(False) - other.to_array(False))
    
    def __repr__(self) -> str:
        return f"Waypoint(x={self.x:.2f}, y={self.y:.2f}, z={self.z:.2f})"


@dataclass
class Mission:
    """
    Represents a drone's mission consisting of multiple waypoints.
    
    Attributes:
        waypoints: List of waypoints defining the flight path
        start_time: Mission start time (seconds)
        end_time: Mission end time (seconds)
        drone_id: Identifier for the drone executing this mission
    """
    waypoints: List[Waypoint]
    start_time: float
    end_time: float
    drone_id: str = "primary"
    
    def __post_init__(self):
        """Validate mission parameters."""
        if len(self.waypoints) < 2:
            raise ValueError("Mission must have at least 2 waypoints")
        if self.start_time >= self.end_time:
            raise ValueError("Start time must be before end time")
    
    @property
    def duration(self) -> float:
        """Total mission duration in seconds."""
        return self.end_time - self.start_time
    
    @property
    def total_distance(self) -> float:
        """Total distance of the mission path."""
        distance = 0.0
        for i in range(len(self.waypoints) - 1):
            distance += self.waypoints[i].distance_to(self.waypoints[i + 1])
        return distance
    
    def get_segment_times(self) -> List[float]:
        """
        Calculate the time allocation for each segment based on distance.
        MATH: time_i = total_time × (distance_i / total_distance)
        
        Returns cumulative times for each waypoint.
        """
        if not self.waypoints:
            return []
        
        # Calculate distances for each segment
        distances = []
        for i in range(len(self.waypoints) - 1):
            dist = self.waypoints[i].distance_to(self.waypoints[i + 1])
            distances.append(dist)
        
        total_dist = sum(distances)
        if total_dist == 0:
            # All waypoints at same location, distribute time equally
            time_per_waypoint = self.duration / (len(self.waypoints) - 1)
            return [self.start_time + i * time_per_waypoint 
                    for i in range(len(self.waypoints))]
        
        # Allocate time proportional to distance
        cumulative_times = [self.start_time]
        cumulative_dist = 0
        
        for dist in distances:
            cumulative_dist += dist
            time_ratio = cumulative_dist / total_dist
            waypoint_time = self.start_time + (time_ratio * self.duration)
            cumulative_times.append(waypoint_time)
        
        return cumulative_times
    
    def __repr__(self) -> str:
        return (f"Mission(drone_id={self.drone_id}, "
                f"waypoints={len(self.waypoints)}, "
                f"time=[{self.start_time:.1f}-{self.end_time:.1f}]s)")


@dataclass
class Conflict:
    """
    Represents a detected conflict between drones.
    
    Attributes:
        time: Time when conflict occurs (seconds)
        location: Position where conflict occurs
        drone1_id: ID of first drone involved
        drone2_id: ID of second drone involved
        distance: Actual distance between drones at conflict time
        safety_buffer: Minimum required distance
    """
    time: float
    location: np.ndarray
    drone1_id: str
    drone2_id: str
    distance: float
    safety_buffer: float
    
    @property
    def severity(self) -> float:
        """
        Calculate conflict severity (0-1).
        MATH: severity = 1 - (distance / safety_buffer)
        
        1.0 = collision, 0.0 = at safety buffer boundary
        """
        if self.distance >= self.safety_buffer:
            return 0.0
        return 1.0 - (self.distance / self.safety_buffer)
    
    def __repr__(self) -> str:
        return (f"Conflict(time={self.time:.1f}s, "
                f"drones=[{self.drone1_id}, {self.drone2_id}], "
                f"distance={self.distance:.2f}m, "
                f"severity={self.severity:.2%})")


class FlightSchedule:
    """
    Container for multiple drone missions.
    Represents the complete flight schedule in the airspace.
    """
    
    def __init__(self):
        self.missions: List[Mission] = []
    
    def add_mission(self, mission: Mission):
        """Add a mission to the schedule."""
        if any(m.drone_id == mission.drone_id for m in self.missions):
            raise ValueError(f"Drone {mission.drone_id} already has a mission")
        self.missions.append(mission)
    
    def get_mission(self, drone_id: str) -> Optional[Mission]:
        """Retrieve a mission by drone ID."""
        for mission in self.missions:
            if mission.drone_id == drone_id:
                return mission
        return None
    
    def get_active_missions(self, time: float) -> List[Mission]:
        """Get all missions active at a given time."""
        return [m for m in self.missions 
                if m.start_time <= time <= m.end_time]
    
    @property
    def time_range(self) -> Tuple[float, float]:
        """Get the overall time range covering all missions."""
        if not self.missions:
            return (0.0, 0.0)
        start = min(m.start_time for m in self.missions)
        end = max(m.end_time for m in self.missions)
        return (start, end)
    
    def __len__(self) -> int:
        return len(self.missions)
    
    def __repr__(self) -> str:
        return f"FlightSchedule(missions={len(self.missions)})"