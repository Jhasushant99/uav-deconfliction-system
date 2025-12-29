import numpy as np # type: ignore
from typing import List, Dict
from dataclasses import dataclass
from models import Mission, Conflict
from simulation import TrajectorySimulator, calculate_distance, check_temporal_overlap


@dataclass
class DeconflictionResult:
    """
    Result of deconfliction check.
    
    Attributes:
        is_clear: True if no conflicts detected
        conflicts: List of detected conflicts
        summary: Human-readable summary
    """
    is_clear: bool
    conflicts: List[Conflict]
    summary: str
    
    def to_dict(self) -> dict:
        """Convert to dictionary for JSON serialization."""
        return {
            'status': 'clear' if self.is_clear else 'conflict_detected',
            'num_conflicts': len(self.conflicts),
            'conflicts': [
                {
                    'time': c.time,
                    'location': c.location.tolist(),
                    'drone1': c.drone1_id,
                    'drone2': c.drone2_id,
                    'distance': c.distance,
                    'severity': c.severity
                }
                for c in self.conflicts
            ],
            'summary': self.summary
        }


class DeconflictionSystem:
    """
    Strategic deconfliction system - final authority for mission safety.
    
    This system checks if a primary mission conflicts with existing flights.
    """
    
    def __init__(self, safety_buffer: float = 10.0, time_step: float = 0.1):
        """
        Initialize deconfliction system.
        
        Args:
            safety_buffer: Minimum safe distance between drones (meters)
            time_step: Time resolution for conflict checking (seconds)
        """
        self.safety_buffer = safety_buffer
        self.time_step = time_step
        self.existing_missions: List[Mission] = []
    
    def add_existing_mission(self, mission: Mission):
        """
        Add an existing/scheduled mission to the airspace.
        
        Args:
            mission: A mission that's already approved/scheduled
        """
        self.existing_missions.append(mission)
    
    def check_mission(self, 
                     primary_mission: Mission,
                     use_3d: bool = True,
                     verbose: bool = False) -> DeconflictionResult:
        """
        Check if primary mission is safe to execute.
        
        1. Create simulators for primary and all existing missions
        2. For each existing mission:
           a. Check temporal overlap
           b. If overlap, check spatial conflicts at each time step
        3. Compile all conflicts and return result
        

            primary_mission: Mission to validate
            use_3d: Use 3D distance calculation
            verbose: Print detailed checking info
            
        Returns:
            DeconflictionResult with status and conflict details
        """
        if verbose:
            print(f"\n{'='*60}")
            print(f"CHECKING MISSION: {primary_mission.drone_id}")
            print(f"Time window: [{primary_mission.start_time}, {primary_mission.end_time}]")
            print(f"Safety buffer: {self.safety_buffer}m")
            print(f"{'='*60}\n")
        
        all_conflicts = []
        
        # Create simulator for primary mission
        primary_sim = TrajectorySimulator(primary_mission)
        
        # Check against each existing mission
        for existing_mission in self.existing_missions:
            if verbose:
                print(f"Checking against: {existing_mission.drone_id}")
            
            conflicts = self._check_mission_pair(
                primary_sim, 
                existing_mission,
                use_3d,
                verbose
            )
            
            all_conflicts.extend(conflicts)
            
            if verbose:
                if conflicts:
                    print(f"  ⚠ Found {len(conflicts)} conflict(s)")
                else:
                    print(f"  ✓ No conflicts")
                print()
        
        # Generate result
        is_clear = len(all_conflicts) == 0
        summary = self._generate_summary(primary_mission, all_conflicts)
        
        return DeconflictionResult(
            is_clear=is_clear,
            conflicts=all_conflicts,
            summary=summary
        )
    
    def _check_mission_pair(self,
                           primary_sim: TrajectorySimulator,
                           existing_mission: Mission,
                           use_3d: bool,
                           verbose: bool) -> List[Conflict]:
        """
        Check conflicts between primary mission and one existing mission.
        
        1. Check temporal overlap (MATH: max(s1,s2) < min(e1,e2))
        2. If no temporal overlap, return empty (no conflicts possible)
        3. Sample at time_step intervals during overlap
        4. At each time t:
           - Calculate position of both drones (MATH: linear interpolation)
           - Calculate distance (MATH: Euclidean distance)
           - If distance < safety_buffer, record conflict
        
        Returns:
            List of Conflict objects
        """
        conflicts = []
        
        primary = primary_sim.mission
        
        # Step 1: Check temporal overlap
        has_overlap, overlap_start, overlap_end = check_temporal_overlap(
            primary.start_time, primary.end_time,
            existing_mission.start_time, existing_mission.end_time
        )
        
        if not has_overlap:
            if verbose:
                print(f"  No temporal overlap - missions at different times")
            return conflicts
        
        if verbose:
            print(f"  Temporal overlap: [{overlap_start:.1f}, {overlap_end:.1f}]s")
        
        # Step 2: Create simulator for existing mission
        existing_sim = TrajectorySimulator(existing_mission)
        
        # Step 3: Sample through overlapping time window
        t = overlap_start
        conflict_count = 0
        
        while t <= overlap_end:
            # Get positions at time t (MATH: linear interpolation)
            pos_primary = primary_sim.get_position_at_time(t, use_3d)
            pos_existing = existing_sim.get_position_at_time(t, use_3d)
            
            # Calculate distance (MATH: Euclidean distance)
            distance = calculate_distance(pos_primary, pos_existing)
            
            # Check for conflict (MATH: distance < buffer)
            if distance < self.safety_buffer:
                # Create conflict record
                conflict = Conflict(
                    time=t,
                    location=pos_primary,
                    drone1_id=primary.drone_id,
                    drone2_id=existing_mission.drone_id,
                    distance=distance,
                    safety_buffer=self.safety_buffer
                )
                
                conflicts.append(conflict)
                conflict_count += 1
                
                if verbose and conflict_count <= 3:
                    print(f"  ⚠ Conflict at t={t:.1f}s: distance={distance:.2f}m "
                          f"(severity={conflict.severity:.1%})")
            
            t += self.time_step
        
        # Remove duplicate/consecutive conflicts
        conflicts = self._consolidate_conflicts(conflicts)
        
        return conflicts
    
    def _consolidate_conflicts(self, conflicts: List[Conflict]) -> List[Conflict]:
        """
        Consolidate consecutive conflicts into representative samples.
        """
        if len(conflicts) <= 1:
            return conflicts
        
        consolidated = [conflicts[0]]
        
        for i in range(1, len(conflicts)):
            prev = consolidated[-1]
            curr = conflicts[i]
            
            # Keep if time gap > 1 second
            if curr.time - prev.time > 1.0:
                consolidated.append(curr)
            # Keep if severity changed significantly
            elif abs(curr.severity - prev.severity) > 0.2:
                consolidated.append(curr)
        
        return consolidated
    
    def _generate_summary(self, 
                         primary_mission: Mission,
                         conflicts: List[Conflict]) -> str:
        """
        Generate human-readable summary of deconfliction check.
        """
        if not conflicts:
            return (f"✓ Mission {primary_mission.drone_id} is CLEAR for execution. "
                   f"No conflicts detected with {len(self.existing_missions)} "
                   f"existing mission(s).")
        
        # Group conflicts by opposing drone
        conflicts_by_drone = {}
        for c in conflicts:
            other_drone = c.drone2_id
            if other_drone not in conflicts_by_drone:
                conflicts_by_drone[other_drone] = []
            conflicts_by_drone[other_drone].append(c)
        
        summary_lines = [
            f"⚠ CONFLICT DETECTED for mission {primary_mission.drone_id}",
            f"Total conflicts: {len(conflicts)}",
            f"Conflicting with {len(conflicts_by_drone)} other drone(s):",
            ""
        ]
        
        for drone_id, drone_conflicts in conflicts_by_drone.items():
            times = [c.time for c in drone_conflicts]
            severities = [c.severity for c in drone_conflicts]
            distances = [c.distance for c in drone_conflicts]
            
            summary_lines.append(
                f"  • {drone_id}: {len(drone_conflicts)} conflict(s) "
                f"between t={min(times):.1f}s and t={max(times):.1f}s"
            )
            summary_lines.append(
                f"    Min distance: {min(distances):.2f}m, "
                f"Max severity: {max(severities):.1%}"
            )
        
        return "\n".join(summary_lines)
    
    def find_all_conflicts(self, use_3d: bool = True) -> List[Conflict]:
        """
        Find all conflicts between all pairs of existing missions.
        """
        all_conflicts = []
        
        n = len(self.existing_missions)
        
        for i in range(n):
            for j in range(i + 1, n):
                mission1 = self.existing_missions[i]
                mission2 = self.existing_missions[j]
                
                sim1 = TrajectorySimulator(mission1)
                conflicts = self._check_mission_pair(sim1, mission2, use_3d, False)
                
                all_conflicts.extend(conflicts)
        
        return all_conflicts


def quick_check(primary_mission: Mission,
               existing_missions: List[Mission],
               safety_buffer: float = 10.0) -> DeconflictionResult:
    """
    Convenience function for quick deconfliction check.
    
    Usage:
        result = quick_check(my_mission, other_missions)
        if result.is_clear:
            print("Safe to fly!")
    """
    system = DeconflictionSystem(safety_buffer=safety_buffer)
    
    for mission in existing_missions:
        system.add_existing_mission(mission)
    
    return system.check_mission(primary_mission)