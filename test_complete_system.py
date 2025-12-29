
import sys
import os

# Add src to path so we can import modules
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

import numpy as np # type: ignore

from models import Waypoint, Mission, Conflict
from simulation import TrajectorySimulator, calculate_distance, check_temporal_overlap
from deconfliction import DeconflictionSystem


def test_1_distance():
    """Test MATH: Euclidean distance d = √[(x₂-x₁)² + (y₂-y₁)²]"""
    print("\nTest 1: Euclidean Distance")
    print("-" * 50)
    
    wp1 = Waypoint(0, 0, 0)
    wp2 = Waypoint(3, 4, 0)
    distance = wp1.distance_to(wp2, use_3d=False)
    
    print(f"  Point A: (0, 0)")
    print(f"  Point B: (3, 4)")
    print(f"  Expected: 5.0m (3-4-5 triangle)")
    print(f"  Calculated: {distance:.2f}m")
    
    assert np.isclose(distance, 5.0), f"Expected 5.0, got {distance}"
    print("  ✓ PASS")


def test_2_time_allocation():
    """Test MATH: time_i = total_time × (distance_i / total_distance)"""
    print("\nTest 2: Time Allocation")
    print("-" * 50)
    
    mission = Mission(
        waypoints=[
            Waypoint(0, 0),
            Waypoint(100, 0),   # 100m segment
            Waypoint(100, 50),  # 50m segment
        ],
        start_time=0,
        end_time=150,  # 150 seconds total
        drone_id="test"
    )
    
    times = mission.get_segment_times()
    
    print(f"  Segment 1: 100m → should take 100s")
    print(f"  Segment 2: 50m → should take 50s")
    print(f"  Calculated times: {[f'{t:.1f}' for t in times]}")
    print(f"  Expected: [0.0, 100.0, 150.0]")
    
    assert np.isclose(times[0], 0.0), f"Expected 0.0, got {times[0]}"
    assert np.isclose(times[1], 100.0), f"Expected 100.0, got {times[1]}"
    assert np.isclose(times[2], 150.0), f"Expected 150.0, got {times[2]}"
    print("  ✓ PASS")


def test_3_interpolation():
    """Test MATH: P(t) = P₁ + (P₂ - P₁) × [(t - t₁)/(t₂ - t₁)]"""
    print("\nTest 3: Linear Interpolation")
    print("-" * 50)
    
    mission = Mission(
        waypoints=[Waypoint(0, 0), Waypoint(100, 0)],
        start_time=0,
        end_time=10,
        drone_id="test"
    )
    
    sim = TrajectorySimulator(mission)
    
    # Test at t=5 (halfway)
    pos = sim.get_position_at_time(5.0)
    
    print(f"  Start: (0, 0) at t=0s")
    print(f"  End: (100, 0) at t=10s")
    print(f"  At t=5s (50%): Expected (50, 0)")
    print(f"  Calculated: ({pos[0]:.1f}, {pos[1]:.1f})")
    
    assert np.isclose(pos[0], 50.0), f"Expected x=50, got {pos[0]}"
    assert np.isclose(pos[1], 0.0), f"Expected y=0, got {pos[1]}"
    print("  ✓ PASS")


def test_4_velocity():
    """Test MATH: v⃗ = (P₂ - P₁) / Δt and speed = |v⃗|"""
    print("\nTest 4: Velocity Calculation")
    print("-" * 50)
    
    mission = Mission(
        waypoints=[Waypoint(0, 0, 100), Waypoint(30, 40, 100)],
        start_time=0,
        end_time=10,
        drone_id="test"
    )
    
    sim = TrajectorySimulator(mission)
    velocity = sim.get_velocity_at_time(5.0)
    speed = sim.get_speed_at_time(5.0)
    
    print(f"  Distance: √(30² + 40²) = 50m")
    print(f"  Time: 10s")
    print(f"  Expected speed: 5.0 m/s")
    print(f"  Calculated velocity: ({velocity[0]:.1f}, {velocity[1]:.1f}) m/s")
    print(f"  Calculated speed: {speed:.2f} m/s")
    
    assert np.isclose(speed, 5.0), f"Expected 5.0 m/s, got {speed}"
    print("  ✓ PASS")


def test_5_temporal_overlap():
    """Test MATH: overlap if max(start₁, start₂) < min(end₁, end₂)"""
    print("\nTest 5: Temporal Overlap")
    print("-" * 50)
    
    # Test case 1: Overlap exists
    has_overlap, start, end = check_temporal_overlap(0, 50, 30, 80)
    print(f"  Mission 1: [0, 50]")
    print(f"  Mission 2: [30, 80]")
    print(f"  Expected overlap: [30, 50]")
    print(f"  Calculated: [{start}, {end}]")
    assert has_overlap and start == 30 and end == 50
    print("  ✓ Overlap detected correctly")
    
    # Test case 2: No overlap
    has_overlap2, _, _ = check_temporal_overlap(0, 50, 60, 100)
    print(f"  Mission 1: [0, 50]")
    print(f"  Mission 2: [60, 100]")
    print(f"  Expected: No overlap")
    assert not has_overlap2
    print("  ✓ No overlap detected correctly")
    print("  ✓ PASS")


def test_6_conflict_detection():
    """Test MATH: conflict if distance < safety_buffer"""
    print("\nTest 6: Conflict Detection")
    print("-" * 50)
    
    # Mission 1: Straight line (0,0) to (100,0)
    mission1 = Mission(
        waypoints=[Waypoint(0, 0, 100), Waypoint(100, 0, 100)],
        start_time=0,
        end_time=10,
        drone_id="drone_1"
    )
    
    # Mission 2: Crosses path at (50, 0)
    mission2 = Mission(
        waypoints=[Waypoint(50, -5, 100), Waypoint(50, 5, 100)],
        start_time=0,
        end_time=10,
        drone_id="drone_2"
    )
    
    system = DeconflictionSystem(safety_buffer=10.0, time_step=0.5)
    system.add_existing_mission(mission2)
    
    result = system.check_mission(mission1, verbose=False)
    
    print(f"  Drone 1 path: (0,0) → (100,0)")
    print(f"  Drone 2 path: (50,-5) → (50,5)")
    print(f"  Safety buffer: 10m")
    print(f"  Expected: CONFLICT (paths cross)")
    print(f"  Result: {'CONFLICT' if not result.is_clear else 'CLEAR'}")
    print(f"  Conflicts found: {len(result.conflicts)}")
    
    assert not result.is_clear, "Expected conflict but got clear"
    assert len(result.conflicts) > 0, "Expected conflicts to be detected"
    print("  ✓ PASS")


def test_7_severity():
    """Test MATH: severity = 1 - (distance / safety_buffer)"""
    print("\nTest 7: Severity Calculation")
    print("-" * 50)
    
    safety_buffer = 10.0
    
    test_cases = [
        (0.0, 1.0, "Collision"),
        (5.0, 0.5, "50% severity"),
        (9.0, 0.1, "10% severity"),
        (10.0, 0.0, "At buffer edge"),
    ]
    
    all_passed = True
    for distance, expected_severity, label in test_cases:
        conflict = Conflict(
            time=0,
            location=np.array([0, 0, 0]),
            drone1_id="A",
            drone2_id="B",
            distance=distance,
            safety_buffer=safety_buffer
        )
        
        print(f"  {label}:")
        print(f"    Distance: {distance}m")
        print(f"    Expected severity: {expected_severity:.1%}")
        print(f"    Calculated: {conflict.severity:.1%}")
        
        if not np.isclose(conflict.severity, expected_severity):
            print(f"    ✗ FAIL")
            all_passed = False
        else:
            print(f"    ✓")
    
    assert all_passed, "Some severity calculations failed"
    print("  ✓ PASS")


def test_8_no_conflict():
    """Test that missions at different times don't conflict"""
    print("\nTest 8: No Conflict (Different Times)")
    print("-" * 50)
    
    # Same path, different times
    mission1 = Mission(
        waypoints=[Waypoint(0, 0, 100), Waypoint(100, 100, 100)],
        start_time=0,
        end_time=50,
        drone_id="drone_1"
    )
    
    mission2 = Mission(
        waypoints=[Waypoint(0, 0, 100), Waypoint(100, 100, 100)],
        start_time=60,  # After mission1 ends
        end_time=110,
        drone_id="drone_2"
    )
    
    system = DeconflictionSystem(safety_buffer=10.0)
    system.add_existing_mission(mission2)
    
    result = system.check_mission(mission1, verbose=False)
    
    print(f"  Mission 1: t=[0, 50]")
    print(f"  Mission 2: t=[60, 110]")
    print(f"  Same path, different times")
    print(f"  Expected: CLEAR (no temporal overlap)")
    print(f"  Result: {'CLEAR' if result.is_clear else 'CONFLICT'}")
    
    assert result.is_clear, "Expected clear but got conflict"
    print("  ✓ PASS")


def run_all_tests():
    """Run all math integration tests"""
    print("\n" + "="*70)
    print("COMPLETE SYSTEM TEST - MATH INTEGRATION")
    print("Testing all mathematical concepts in the deconfliction system")
    print("="*70)
    
    tests = [
        test_1_distance,
        test_2_time_allocation,
        test_3_interpolation,
        test_4_velocity,
        test_5_temporal_overlap,
        test_6_conflict_detection,
        test_7_severity,
        test_8_no_conflict,
    ]
    
    passed = 0
    failed = 0
    
    for test_func in tests:
        try:
            test_func()
            passed += 1
        except AssertionError as e:
            print(f"  ✗ FAIL: {e}")
            failed += 1
        except Exception as e:
            print(f"  ✗ ERROR: {e}")
            import traceback
            traceback.print_exc()
            failed += 1
    
    print("\n" + "="*70)
    print(f"RESULTS: {passed} passed, {failed} failed out of {len(tests)} tests")
    print("="*70)
    
    if failed == 0:
        print("\n🎉 ALL TESTS PASSED! All math is working correctly!")
        print("\nNext steps:")
        print("  1. Run main demo: python src/main.py")
        print("  2. Generate test data: python data/generate_data.py")
        print("  3. Create visualizations")
    else:
        print(f"\n⚠️  {failed} test(s) failed. Check the errors above.")
    
    return failed == 0


if __name__ == "__main__":
    success = run_all_tests()
    sys.exit(0 if success else 1)