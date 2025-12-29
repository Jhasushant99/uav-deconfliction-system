import numpy as np # type: ignore
from models import Waypoint, Mission
from simulation import TrajectorySimulator
from deconfliction import DeconflictionSystem, quick_check


def create_sample_missions():
    """Create sample missions for testing."""
    
    # PRIMARY MISSION
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=50, y=50, z=100),
            Waypoint(x=100, y=100, z=100)
        ],
        start_time=0,
        end_time=50,
        drone_id="PRIMARY"
    )
    
    # EXISTING MISSION 1 - No conflict (different time)
    existing_1 = Mission(
        waypoints=[
            Waypoint(x=0, y=100, z=100),
            Waypoint(x=100, y=0, z=100)
        ],
        start_time=60,
        end_time=100,
        drone_id="DRONE_A"
    )
    
    # EXISTING MISSION 2 - CONFLICT (crosses path)
    existing_2 = Mission(
        waypoints=[
            Waypoint(x=0, y=100, z=100),
            Waypoint(x=50, y=50, z=100),
            Waypoint(x=100, y=0, z=100)
        ],
        start_time=0,
        end_time=50,
        drone_id="DRONE_B"
    )
    
    # EXISTING MISSION 3 - Close approach
    existing_3 = Mission(
        waypoints=[
            Waypoint(x=20, y=0, z=100),
            Waypoint(x=20, y=100, z=100)
        ],
        start_time=0,
        end_time=50,
        drone_id="DRONE_C"
    )
    
    return primary, [existing_1, existing_2, existing_3]


def demo_trajectory_simulation():
    print("="*70)
    print("DEMO 1: TRAJECTORY SIMULATION")
    print("="*70)
    
    mission = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=100),
            Waypoint(x=100, y=0, z=100),
            Waypoint(x=100, y=100, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="DEMO"
    )
    
    print(f"\nMission: {mission}")
    print(f"Total distance: {mission.total_distance:.2f}m")
    
    sim = TrajectorySimulator(mission)
    
    print("\nWaypoint Times:")
    for i, (wp, t) in enumerate(zip(mission.waypoints, sim.waypoint_times)):
        print(f"  WP{i}: ({wp.x:.0f}, {wp.y:.0f}) at t={t:.2f}s")
    
    print("\nInterpolated Positions:")
    for t in [0, 5, 10, 15, 20]:
        pos = sim.get_position_at_time(t)
        speed = sim.get_speed_at_time(t)
        print(f"  t={t:2d}s: pos=({pos[0]:6.2f}, {pos[1]:6.2f}) speed={speed:.2f}m/s")
    
    print()


def demo_conflict_detection():
    print("="*70)
    print("DEMO 2: CONFLICT DETECTION")
    print("="*70)
    
    primary, existing = create_sample_missions()
    
    print(f"\nPRIMARY: {primary.drone_id} [{primary.start_time}, {primary.end_time}]")
    print(f"EXISTING: {len(existing)} missions")
    
    system = DeconflictionSystem(safety_buffer=10.0, time_step=0.5)
    
    for mission in existing:
        system.add_existing_mission(mission)
    
    print("\n" + "-"*70)
    result = system.check_mission(primary, verbose=True)
    
    print("\n" + "="*70)
    print("RESULT")
    print("="*70)
    print(result.summary)
    
    if not result.is_clear:
        print("\nSample Conflicts:")
        for i, c in enumerate(result.conflicts[:3], 1):
            print(f"\n  {i}. Time: {c.time:.1f}s")
            print(f"     Distance: {c.distance:.2f}m")
            print(f"     Severity: {c.severity:.0%}")
    
    print()


def demo_quick_api():
    print("="*70)
    print("DEMO 3: QUICK CHECK API")
    print("="*70)
    
    primary, existing = create_sample_missions()
    
    result = quick_check(primary, existing, safety_buffer=10.0)
    
    print(f"\nStatus: {'✓ CLEAR' if result.is_clear else '⚠ CONFLICT'}")
    print(f"Conflicts: {len(result.conflicts)}")
    
    import json
    print("\nJSON Output:")
    print(json.dumps(result.to_dict(), indent=2))
    
    print()


def main():
    """Run all demonstrations"""
    print("\n" + "="*70)
    print("UAV STRATEGIC DECONFLICTION SYSTEM")
    print("="*70 + "\n")
    
    demo_trajectory_simulation()
    input("Press Enter to continue...")
    
    demo_conflict_detection()
    input("Press Enter to continue...")
    
    demo_quick_api()
    
    print("\n" + "="*70)
    print("Demonstrations complete!")
    print("="*70 + "\n")


if __name__ == "__main__":
    main()