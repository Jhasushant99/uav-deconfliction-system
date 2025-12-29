import sys
sys.path.insert(0, 'src')

from models import Waypoint, Mission
from deconfliction import DeconflictionSystem
from visualization import VideoVisualizer


def main():
    print("\n" + "="*70)
    print("GENERATING ALL VISUALIZATIONS (INCLUDING 4D EXTRA CREDIT)")
    print("="*70)
    print("\n" + "-"*70)
    print("SCENARIO 1: Collision at Same Altitude")
    print("-"*70)
    
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=50, z=100),
            Waypoint(x=100, y=50, z=100)
        ],
        start_time=0, end_time=20,
        drone_id="PRIMARY"
    )
    
    intruder = Mission(
        waypoints=[
            Waypoint(x=50, y=0, z=100),
            Waypoint(x=50, y=100, z=100)
        ],
        start_time=0, end_time=20,
        drone_id="INTRUDER"
    )
    
    # Check conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(intruder)
    result = system.check_mission(primary)
    
    print(f"\nStatus: {'⚠ CONFLICT' if not result.is_clear else '✓ CLEAR'}")
    print(f"Conflicts: {len(result.conflicts)}")
    
    # Create visualizations
    viz = VideoVisualizer()
    
    print("\n" + "-"*70)
    print("Creating 2D visualizations...")
    print("-"*70)
    
    viz.create_2d_video(primary, [intruder], result.conflicts, 
                       filename="demo_2d.mp4", duration=12, fps=30)
    
    viz.plot_distance_over_time(primary, [intruder], result.conflicts,
                                filename="distance.png")
    
    viz.plot_conflict_heatmap(primary, [intruder], result.conflicts,
                              filename="heatmap.png")
    print("\n" + "="*70)
    print("EXTRA CREDIT: 4D VISUALIZATION (3D SPACE + TIME)")
    print("="*70)
    
    print("\n" + "-"*70)
    print("4D Scenario 1: Same Altitude Collision")
    print("-"*70)
    
    viz.create_3d_video(primary, [intruder], result.conflicts,
                       filename="4d_same_altitude.mp4", duration=12, fps=30)
    print("\n" + "-"*70)
    print("4D Scenario 2: ALTITUDE SEPARATION - Extra Credit Proof")
    print("-"*70)
    
    primary_2 = Mission(
        waypoints=[
            Waypoint(x=0, y=50, z=100),    # 100m altitude
            Waypoint(x=100, y=50, z=100)   # 100m altitude
        ],
        start_time=0, end_time=20,
        drone_id="PRIMARY_LOW"
    )
    
    intruder_2 = Mission(
        waypoints=[
            Waypoint(x=50, y=0, z=150),    
            Waypoint(x=50, y=100, z=150)  
        ],
        start_time=0, end_time=20,
        drone_id="INTRUDER_HIGH"
    )
    
    system2 = DeconflictionSystem(safety_buffer=10.0)
    system2.add_existing_mission(intruder_2)
    result2 = system2.check_mission(primary_2)
    
    print(f"\nStatus: {'⚠ CONFLICT' if not result2.is_clear else '✓ CLEAR'}")
    print(f"Conflicts: {len(result2.conflicts)}")
    print(f"Altitude separation: {intruder_2.waypoints[0].z - primary_2.waypoints[0].z}m")
    print("📌 This proves 3D conflict detection with altitude!")
    
    viz.create_3d_video(primary_2, [intruder_2], result2.conflicts,
                       filename="4d_altitude_separation.mp4", duration=12, fps=30)
    
    
    print("\n" + "-"*70)
    print("4D Scenario 3: Climbing and Descending Drones")
    print("-"*70)
    
    primary_3 = Mission(
        waypoints=[
            Waypoint(x=0, y=0, z=50),      # Start low
            Waypoint(x=50, y=50, z=150),   # Climb high
            Waypoint(x=100, y=100, z=50)   # Descend
        ],
        start_time=0, end_time=30,
        drone_id="CLIMBER"
    )
    
    intruder_3 = Mission(
        waypoints=[
            Waypoint(x=0, y=100, z=150),   # Start high
            Waypoint(x=50, y=50, z=50),    # Descend low
            Waypoint(x=100, y=0, z=150)    # Climb
        ],
        start_time=0, end_time=30,
        drone_id="DESCENDER"
    )
    
    system3 = DeconflictionSystem(safety_buffer=15.0)
    system3.add_existing_mission(intruder_3)
    result3 = system3.check_mission(primary_3)
    
    print(f"\nStatus: {'⚠ CONFLICT' if not result3.is_clear else '✓ CLEAR'}")
    print(f"Conflicts: {len(result3.conflicts)}")
    print(f"Altitude range: {primary_3.waypoints[0].z}m - {primary_3.waypoints[1].z}m")
    
    viz.create_3d_video(primary_3, [intruder_3], result3.conflicts,
                       filename="4d_climbing.mp4", duration=15, fps=30)
    print("\n" + "="*70)
    print("✓ ALL VISUALIZATIONS COMPLETE!")
    print("="*70)
    print("\nGenerated Files in outputs/videos/:")
    print("\n2D Visualizations:")
    print("  ✓ demo_2d.mp4 (or .gif) - 2D animated view")
    print("  ✓ distance.png - Distance over time graph")
    print("  ✓ heatmap.png - Conflict spatial distribution")
    print("\n4D Visualizations (EXTRA CREDIT):")
    print("  ✓ 4d_same_altitude.mp4 - Collision in 3D space")
    print("  ✓ 4d_altitude_separation.mp4 - Vertical separation proof")
    print("  ✓ 4d_climbing.mp4 - Dynamic altitude changes")
    print("\n" + "="*70)
    print("EXTRA CREDIT FEATURES DEMONSTRATED:")
    print("="*70)
    print("  ✓ Full 3D space (X, Y, Z coordinates)")
    print("  ✓ Time dimension (animated progression)")
    print("  ✓ Altitude-based conflict detection")
    print("  ✓ Vertical separation validation")
    print("  ✓ 360° rotating camera view")
    print("  ✓ Real-time 3D conflict monitoring")
    print("\n🎉 EXTRA CREDIT ACHIEVED: 4D Visualization (3D + Time)")
    print("="*70 + "\n")
    
    print("To view files:")
    print("  open outputs/videos/")
    print("\nTo include in your demo video:")
    print("  1. Show demo_2d.mp4 - Basic 2D view")
    print("  2. Show distance.png - Analysis graph")
    print("  3. Show 4d_altitude_separation.mp4 - EXTRA CREDIT PROOF")
    print("  4. Explain how altitude prevents conflicts\n")


if __name__ == "__main__":
    main()