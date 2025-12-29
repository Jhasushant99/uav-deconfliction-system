import sys
sys.path.insert(0, 'src')

from models import Waypoint, Mission
from deconfliction import DeconflictionSystem
from visualization import VideoVisualizer


def create_collision_video():
    """Create collision scenario video"""
    
    print("\n" + "="*70)
    print("CREATING COLLISION SCENARIO VIDEO")
    print("="*70)
    
    # Primary mission: West to East
    primary = Mission(
        waypoints=[
            Waypoint(x=0, y=50, z=100),
            Waypoint(x=100, y=50, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="PRIMARY"
    )
    
    # Conflicting mission: South to North
    conflict = Mission(
        waypoints=[
            Waypoint(x=50, y=0, z=100),
            Waypoint(x=50, y=100, z=100)
        ],
        start_time=0,
        end_time=20,
        drone_id="INTRUDER"
    )
    
    # Check for conflicts
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(conflict)
    result = system.check_mission(primary)
    
    print(f"\nDeconfliction Result:")
    print(f"  Status: {'✓ CLEAR' if result.is_clear else '⚠ CONFLICT'}")
    print(f"  Conflicts: {len(result.conflicts)}")
    
    # Create video
    viz = VideoVisualizer()
    viz.create_2d_video(
        primary, 
        [conflict], 
        result.conflicts,
        filename="collision_demo.mp4",
        duration=12,
        fps=30
    )


def main():
    print("\n" + "="*70)
    print("DRONE DECONFLICTION VIDEO GENERATOR")
    print("="*70)
    
    try:
        create_collision_video()
        
        print("\n" + "="*70)
        print("✓ VIDEO CREATED!")
        print("="*70)
        print("\nVideo saved in: outputs/videos/collision_demo.mp4")
        print("\nYou can now use this video in your demonstration!")
        print("="*70 + "\n")
        
    except Exception as e:
        print(f"\n❌ Error creating video: {e}")
        print("\nMake sure:")
        print("  1. FFmpeg is installed (or video will be saved as GIF)")
        print("  2. VideoVisualizer class is in src/visualization.py")
        print("  3. All dependencies are installed")


if __name__ == "__main__":
    main()