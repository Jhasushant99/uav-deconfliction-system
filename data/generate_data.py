import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

import json
import numpy as np # type: ignore
from models import Waypoint, Mission
from deconfliction import DeconflictionSystem


def generate_conflict_scenario():
    """
    Scenario 1: Two drones on collision course
    """
    print("\n" + "="*70)
    print("SCENARIO 1: COLLISION COURSE")
    print("="*70)
    
    # Primary mission: West to East
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=50, z=100),
            Waypoint(x=100, y=50, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_PRIMARY"
    )
    
    # Conflicting mission: South to North (crosses primary's path)
    conflict_drone = Mission(
        waypoints=[
            Waypoint(x=50, y=0, z=100),
            Waypoint(x=50, y=100, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_CONFLICT"
    )
    
    print(f"Primary: {primary.drone_id} going East")
    print(f"Conflict: {conflict_drone.drone_id} going North")
    print(f"Both cross at (50, 50) around t=10s")
    
    # Check for conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(conflict_drone)
    result = system.check_mission(primary, verbose=True)
    
    print("\n" + result.summary)
    
    return {
        'scenario': 'collision_course',
        'primary': mission_to_dict(primary),
        'existing': [mission_to_dict(conflict_drone)],
        'result': result.to_dict()
    }


def generate_safe_scenario():
    """
    Scenario 2: Missions at different times (safe)
    """
    print("\n" + "="*70)
    print("SCENARIO 2: TIME-SEPARATED MISSIONS (SAFE)")
    print("="*70)
    
    # Primary mission
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=100, y=100, z=100)
        ],
        start_time=0,
        end_time=30,
        drone_id="DRONE_EARLY"
    )
    
    # Mission that happens later (no temporal overlap)
    later_drone = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=100, y=100, z=100)
        ],
        start_time=40,  # After primary ends
        end_time=70,
        drone_id="DRONE_LATE"
    )
    
    print(f"Primary: {primary.drone_id} at t=[0, 30]")
    print(f"Later: {later_drone.drone_id} at t=[40, 70]")
    print(f"Same path, different times = SAFE")
    
    # Check for conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(later_drone)
    result = system.check_mission(primary, verbose=True)
    
    print("\n" + result.summary)
    
    return {
        'scenario': 'time_separated',
        'primary': mission_to_dict(primary),
        'existing': [mission_to_dict(later_drone)],
        'result': result.to_dict()
    }


def generate_altitude_separation():
    """
    Scenario 3: Drones at different altitudes (safe in 3D)
    """
    print("\n" + "="*70)
    print("SCENARIO 3: ALTITUDE SEPARATION")
    print("="*70)
    
    # Primary mission at 100m altitude
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=100, y=0, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_LOW"
    )
    
    # Mission at higher altitude
    high_drone = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=150),  # 50m higher
            Waypoint(x=100, y=0, z=150)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_HIGH"
    )
    
    print(f"Primary: {primary.drone_id} at z=100m")
    print(f"Other: {high_drone.drone_id} at z=150m")
    print(f"Same XY path, different altitude")
    
    # Check for conflicts (3D mode)
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(high_drone)
    result = system.check_mission(primary, use_3d=True, verbose=True)
    
    print("\n" + result.summary)
    
    return {
        'scenario': 'altitude_separation',
        'primary': mission_to_dict(primary),
        'existing': [mission_to_dict(high_drone)],
        'result': result.to_dict()
    }


def generate_multi_drone_scenario():
    """
    Scenario 4: Multiple drones in shared airspace
    """
    print("\n" + "="*70)
    print("SCENARIO 4: MULTIPLE DRONES")
    print("="*70)
    
    # Primary mission: diagonal
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=50, y=50, z=100),
            Waypoint(x=100, y=100, z=100)
        ],
        start_time=0,
        end_time=40,
        drone_id="DRONE_PRIMARY"
    )
    
    # Other drones
    drone_a = Mission(
        waypoints=[
            Waypoint(x=0, y=100, z=100),
            Waypoint(x=100, y=0, z=100)
        ],
        start_time=0,
        end_time=40,
        drone_id="DRONE_A"
    )
    
    drone_b = Mission(
        waypoints=[
            Waypoint(x=20, y=0, z=100),
            Waypoint(x=20, y=100, z=100)
        ],
        start_time=10,
        end_time=50,
        drone_id="DRONE_B"
    )
    
    drone_c = Mission(
        waypoints=[
            Waypoint(x=80, y=0, z=100),
            Waypoint(x=80, y=100, z=100)
        ],
        start_time=5,
        end_time=45,
        drone_id="DRONE_C"
    )
    
    print(f"Primary: {primary.drone_id} (diagonal)")
    print(f"Drone A: {drone_a.drone_id} (crossing diagonal)")
    print(f"Drone B: {drone_b.drone_id} (vertical at x=20)")
    print(f"Drone C: {drone_c.drone_id} (vertical at x=80)")
    
    # Check for conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(drone_a)
    system.add_existing_mission(drone_b)
    system.add_existing_mission(drone_c)
    
    result = system.check_mission(primary, verbose=True)
    
    print("\n" + result.summary)
    
    return {
        'scenario': 'multi_drone',
        'primary': mission_to_dict(primary),
        'existing': [
            mission_to_dict(drone_a),
            mission_to_dict(drone_b),
            mission_to_dict(drone_c)
        ],
        'result': result.to_dict()
    }


def generate_edge_case_near_miss():
    """
    Scenario 5: Near miss - just outside safety buffer
    """
    print("\n" + "="*70)
    print("SCENARIO 5: NEAR MISS (EDGE CASE)")
    print("="*70)
    
    # Primary mission
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=100, y=0, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_PRIMARY"
    )
    
    # Drone passes 11m away (just outside 10m buffer)
    near_miss = Mission(
        waypoints=[
            Waypoint(x=50, y=-11, z=100),  # 11m away
            Waypoint(x=50, y=11, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DRONE_NEAR_MISS"
    )
    
    print(f"Primary: {primary.drone_id} at y=0")
    print(f"Near miss: {near_miss.drone_id} passes at y=±11m")
    print(f"Safety buffer: 10m → Should be SAFE (just barely)")
    
    # Check for conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(near_miss)
    result = system.check_mission(primary, verbose=True)
    
    print("\n" + result.summary)
    
    return {
        'scenario': 'near_miss',
        'primary': mission_to_dict(primary),
        'existing': [mission_to_dict(near_miss)],
        'result': result.to_dict()
    }


def mission_to_dict(mission):
    """Convert Mission object to dictionary for JSON export"""
    return {
        'drone_id': mission.drone_id,
        'waypoints': [
            {'x': wp.x, 'y': wp.y, 'z': wp.z}
            for wp in mission.waypoints
        ],
        'start_time': mission.start_time,
        'end_time': mission.end_time,
        'total_distance': mission.total_distance
    }


def save_scenarios(scenarios):
    """Save all scenarios to JSON file"""
    output_file = 'data/test_scenarios.json'
    
    with open(output_file, 'w') as f:
        json.dump(scenarios, f, indent=2)
    
    print(f"\n✓ Saved {len(scenarios)} scenarios to {output_file}")


def main():
    """Generate all test scenarios"""
    print("\n" + "="*70)
    print("GENERATING SAMPLE DRONE MISSION DATA")
    print("="*70)
    
    scenarios = []
    
    # Generate each scenario
    scenarios.append(generate_conflict_scenario())
    scenarios.append(generate_safe_scenario())
    scenarios.append(generate_altitude_separation())
    scenarios.append(generate_multi_drone_scenario())
    scenarios.append(generate_edge_case_near_miss())
    
    # Save to file
    save_scenarios(scenarios)
    
    # Summary
    print("\n" + "="*70)
    print("SUMMARY")
    print("="*70)
    
    for i, scenario in enumerate(scenarios, 1):
        status = "✓ CLEAR" if scenario['result']['status'] == 'clear' else "⚠ CONFLICT"
        conflicts = scenario['result']['num_conflicts']
        print(f"{i}. {scenario['scenario']}: {status} ({conflicts} conflicts)")
    
    print("\n" + "="*70)
    print("Data generation complete!")
    print("Next step: Create visualizations of these scenarios")
    print("="*70 + "\n")


if __name__ == "__main__":
    main()