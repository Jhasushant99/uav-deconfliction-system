import sys
sys.path.insert(0, 'src')

from models import Waypoint, Mission
from deconfliction import DeconflictionSystem
from visualization import VideoVisualizer


def main():
    print("\n" + "="*70)
    print("GENERATING ALL VISUALIZATIONS")
    print("="*70)
    
    # Create scenario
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
    
    print(f"\nConflicts: {len(result.conflicts)}")
    
    # Create visualizations
    viz = VideoVisualizer()
    
    print("\n" + "-"*70)
    print("Creating visualizations...")
    print("-"*70)
    
    viz.create_2d_video(primary, [intruder], result.conflicts, 
                       filename="demo.mp4", duration=12, fps=30)
    
    viz.plot_distance_over_time(primary, [intruder], result.conflicts,
                                filename="distance.png")
    
    viz.plot_conflict_heatmap(primary, [intruder], result.conflicts,
                              filename="heatmap.png")
    
    print("\n" + "="*70)
    print("✓ ALL VISUALIZATIONS COMPLETE!")
    print("="*70)
    print("\nFiles in outputs/videos/:")
    print("  - demo.mp4 (or demo.gif)")
    print("  - distance.png")
    print("  - heatmap.png")
    print("\nOpen folder:")
    print("  open outputs/videos/")
    print("="*70 + "\n")


if __name__ == "__main__":
    main()