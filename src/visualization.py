import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d import Axes3D
from typing import List, Tuple
import os

from models import Mission, Conflict
from simulation import TrajectorySimulator


class DroneVisualizer:
    """
    Creates static visualizations of drone trajectories.
    """
    
    def __init__(self, output_dir: str = "outputs/plots"):
        """Initialize visualizer."""
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)
        
        self.colors = {
            'primary': '#2E86DE',
            'existing': '#EE5A6F',
            'conflict': '#FF0000',
            'safe': '#10AC84',
            'waypoint': '#FFC312',
        }
    
    def plot_2d_trajectories(self, 
                            primary_mission: Mission,
                            existing_missions: List[Mission],
                            conflicts: List[Conflict],
                            filename: str = "trajectories_2d.png",
                            show: bool = False):
        """Create 2D plot of trajectories."""
        
        fig, ax = plt.subplots(figsize=(12, 10))
        
        # Plot primary mission
        primary_sim = TrajectorySimulator(primary_mission)
        times, positions = primary_sim.generate_trajectory(time_step=0.1, use_3d=False)
        
        ax.plot(positions[:, 0], positions[:, 1], 
               color=self.colors['primary'], linewidth=3, 
               label=f'{primary_mission.drone_id} (Primary)', zorder=3)
        
        # Plot waypoints
        for wp in primary_mission.waypoints:
            ax.plot(wp.x, wp.y, 'o', color=self.colors['waypoint'], 
                   markersize=10, zorder=4)
        
        # Plot existing missions
        for mission in existing_missions:
            sim = TrajectorySimulator(mission)
            times, positions = sim.generate_trajectory(time_step=0.1, use_3d=False)
            
            ax.plot(positions[:, 0], positions[:, 1], 
                   color=self.colors['existing'], linewidth=2, 
                   label=mission.drone_id, alpha=0.7, linestyle='--', zorder=2)
        
        # Highlight conflicts
        if conflicts:
            conflict_positions = np.array([c.location[:2] for c in conflicts])
            ax.scatter(conflict_positions[:, 0], conflict_positions[:, 1],
                      color=self.colors['conflict'], s=200, alpha=0.3,
                      label=f'Conflicts ({len(conflicts)})', zorder=5, marker='x')
        
        # Formatting
        ax.set_xlabel('X Position (m)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Y Position (m)', fontsize=12, fontweight='bold')
        ax.set_title('Drone Trajectories - 2D View', fontsize=14, fontweight='bold')
        ax.grid(True, alpha=0.3)
        ax.legend(loc='best', fontsize=10)
        ax.set_aspect('equal')
        
        # Add status
        status = "✓ CLEAR" if not conflicts else f"⚠ {len(conflicts)} CONFLICTS"
        status_color = self.colors['safe'] if not conflicts else self.colors['conflict']
        ax.text(0.02, 0.98, status, transform=ax.transAxes,
               fontsize=14, fontweight='bold', verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor=status_color, alpha=0.3))
        
        plt.tight_layout()
        
        # Save
        filepath = os.path.join(self.output_dir, filename)
        plt.savefig(filepath, dpi=150, bbox_inches='tight')
        print(f"✓ Saved 2D plot: {filepath}")
        
        if show:
            plt.show()
        else:
            plt.close()


class VideoVisualizer:
    """
    Creates video animations of drone trajectories.
    """
    
    def __init__(self, output_dir: str = "outputs/videos"):
        """Initialize video visualizer."""
        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)
        
        self.colors = {
            'primary': '#2E86DE',
            'existing': ['#EE5A6F', '#48C774', '#FF9F43'],
            'conflict': '#FF0000',
            'safe': '#10AC84',
            'waypoint': '#FFC312',
        }
    
    def create_2d_video(self,
                       primary_mission: Mission,
                       existing_missions: List[Mission],
                       conflicts: List[Conflict],
                       filename: str = "mission.mp4",
                       duration: int = 12,
                       fps: int = 30):
        """
        Create 2D video animation.
        """
        print(f"\n🎬 Creating video: {filename}")
        print(f"   Duration: {duration}s @ {fps} FPS")
        
        fig, ax = plt.subplots(figsize=(14, 10))
        
        # Setup
        all_missions = [primary_mission] + existing_missions
        simulators = [TrajectorySimulator(m) for m in all_missions]
        
        # Time range
        start_time = min(m.start_time for m in all_missions)
        end_time = max(m.end_time for m in all_missions)
        total_frames = duration * fps
        time_step = (end_time - start_time) / total_frames
        
        # Pre-draw full paths (faded)
        for i, (mission, sim) in enumerate(zip(all_missions, simulators)):
            _, positions = sim.generate_trajectory(time_step=0.1, use_3d=False)
            color = self.colors['primary'] if i == 0 else self.colors['existing'][i % len(self.colors['existing'])]
            ax.plot(positions[:, 0], positions[:, 1], 
                   color=color, linewidth=1, alpha=0.2, linestyle=':')
            
            # Draw waypoints
            for wp in mission.waypoints:
                marker = 'o' if i == 0 else 's'
                ax.plot(wp.x, wp.y, marker, color=color, 
                       markersize=10, alpha=0.4)
        
        # Set axis limits
        all_positions = []
        for sim in simulators:
            _, positions = sim.generate_trajectory(use_3d=False)
            all_positions.extend(positions)
        
        all_positions = np.array(all_positions)
        margin = 20
        ax.set_xlim(all_positions[:, 0].min() - margin, 
                   all_positions[:, 0].max() + margin)
        ax.set_ylim(all_positions[:, 1].min() - margin,
                   all_positions[:, 1].max() + margin)
        
        ax.set_xlabel('X Position (m)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Y Position (m)', fontsize=12, fontweight='bold')
        ax.set_title('Drone Deconfliction System - Live Monitoring', 
                    fontsize=14, fontweight='bold')
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_facecolor('#F8F9FA')
        
        # Initialize animated elements
        drone_markers = []
        drone_trails = []
        
        for i, mission in enumerate(all_missions):
            color = self.colors['primary'] if i == 0 else self.colors['existing'][i % len(self.colors['existing'])]
            
            # Drone marker
            size = 18 if i == 0 else 14
            marker, = ax.plot([], [], 'o', color=color, markersize=size, 
                            markeredgecolor='white', markeredgewidth=2, zorder=10)
            drone_markers.append(marker)
            
            # Trail
            trail, = ax.plot([], [], color=color, linewidth=2.5, alpha=0.7, zorder=5)
            drone_trails.append(trail)
        
        # Conflict markers
        conflict_markers = ax.scatter([], [], color=self.colors['conflict'],
                                     s=300, alpha=0.6, marker='x', 
                                     linewidths=3, zorder=9)
        
        # Info box
        info_box = ax.text(0.02, 0.98, '', transform=ax.transAxes,
                          fontsize=11, verticalalignment='top',
                          bbox=dict(boxstyle='round', facecolor='white', 
                                  alpha=0.9, edgecolor='gray'),
                          family='monospace')
        
        # Status box
        status_box = ax.text(0.98, 0.98, '', transform=ax.transAxes,
                            fontsize=12, verticalalignment='top',
                            horizontalalignment='right',
                            bbox=dict(boxstyle='round', facecolor='white', alpha=0.9),
                            fontweight='bold')
        
        # Trail storage
        trail_data = [[] for _ in all_missions]
        trail_length = 80
        
        def init():
            for marker, trail in zip(drone_markers, drone_trails):
                marker.set_data([], [])
                trail.set_data([], [])
            conflict_markers.set_offsets(np.empty((0, 2)))
            info_box.set_text('')
            status_box.set_text('')
            return drone_markers + drone_trails + [conflict_markers, info_box, status_box]
        
        def animate(frame):
            current_time = start_time + frame * time_step
            
            active_drones = 0
            
            # Update each drone
            for i, (sim, marker, trail, mission) in enumerate(
                zip(simulators, drone_markers, drone_trails, all_missions)):
                
                if mission.start_time <= current_time <= mission.end_time:
                    pos = sim.get_position_at_time(current_time, use_3d=False)
                    active_drones += 1
                    
                    # Update marker
                    marker.set_data([pos[0]], [pos[1]])
                    
                    # Update trail
                    trail_data[i].append(pos)
                    if len(trail_data[i]) > trail_length:
                        trail_data[i] = trail_data[i][-trail_length:]
                    
                    if len(trail_data[i]) > 1:
                        trail_positions = np.array(trail_data[i])
                        trail.set_data(trail_positions[:, 0], trail_positions[:, 1])
                else:
                    marker.set_data([], [])
                    trail.set_data([], [])
            
            # Update conflicts
            current_conflicts = [c for c in conflicts 
                               if abs(c.time - current_time) < 0.5]
            
            if current_conflicts:
                conflict_positions = np.array([c.location[:2] for c in current_conflicts])
                conflict_markers.set_offsets(conflict_positions)
            else:
                conflict_markers.set_offsets(np.empty((0, 2)))
            
   
            progress = (current_time - start_time) / (end_time - start_time) * 100
            info_text = (f"Time: {current_time:.1f}s / {end_time:.1f}s\n"
                        f"Progress: {progress:.0f}%\n"
                        f"Active: {active_drones}/{len(all_missions)}\n"
                        f"Buffer: 10m")
            info_box.set_text(info_text)
            
            # Update status
            if current_conflicts:
                status_text = f"⚠ CONFLICT\n{len(current_conflicts)} detected"
                status_box.set_text(status_text)
                status_box.get_bbox_patch().set_facecolor(self.colors['conflict'])
                status_box.set_color('white')
            else:
                status_text = "✓ CLEAR\nNo conflicts"
                status_box.set_text(status_text)
                status_box.get_bbox_patch().set_facecolor(self.colors['safe'])
                status_box.set_color('white')
            
            return drone_markers + drone_trails + [conflict_markers, info_box, status_box]
        
        # Create animation
        anim = FuncAnimation(fig, animate, init_func=init,
                           frames=total_frames, interval=1000/fps,
                           blit=True, repeat=True)
        
        # Save
        filepath = os.path.join(self.output_dir, filename)
        
        try:
            # Try FFmpeg first (better quality)
            from matplotlib.animation import FFMpegWriter
            writer = FFMpegWriter(fps=fps, bitrate=3000)
            anim.save(filepath, writer=writer, dpi=100)
            print(f"✓ Saved MP4 video: {filepath}")
        except Exception as e:
            print(f"  ⚠ FFmpeg not available, saving as GIF instead")
            # Fallback to GIF
            gif_path = filepath.replace('.mp4', '.gif')
            writer = PillowWriter(fps=fps)
            anim.save(gif_path, writer=writer, dpi=80)
            print(f"✓ Saved GIF: {gif_path}")
        
        plt.close()
        print(f"✓ Video creation complete!\n")
    
    def plot_distance_over_time(self, primary_mission, existing_missions, conflicts, filename="distance.png"):
        """Plot distance between drones over time."""
        print(f"\n📊 Creating distance plot: {filename}")
        
        fig, ax = plt.subplots(figsize=(14, 8))
        primary_sim = TrajectorySimulator(primary_mission)
        
        for mission in existing_missions:
            existing_sim = TrajectorySimulator(mission)
            start = max(primary_mission.start_time, mission.start_time)
            end = min(primary_mission.end_time, mission.end_time)
            
            if start >= end:
                continue
            
            times = np.arange(start, end, 0.1)
            distances = []
            
            for t in times:
                pos1 = primary_sim.get_position_at_time(t)
                pos2 = existing_sim.get_position_at_time(t)
                dist = np.linalg.norm(pos2 - pos1)
                distances.append(dist)
            
            ax.plot(times, distances, linewidth=2.5, label=mission.drone_id, alpha=0.8)
        
        # Safety buffer line
        if conflicts:
            ax.axhline(y=10, color='red', linestyle='--', linewidth=2, label='Safety Buffer (10m)')
            ax.fill_between([primary_mission.start_time, primary_mission.end_time],
                           0, 10, color='red', alpha=0.1)
        
        ax.set_xlabel('Time (seconds)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Distance (meters)', fontsize=12, fontweight='bold')
        ax.set_title('Inter-Drone Distance Over Time', fontsize=14, fontweight='bold')
        ax.legend(loc='best', fontsize=11)
        ax.grid(True, alpha=0.3)
        ax.set_facecolor('#F8F9FA')
        
        plt.tight_layout()
        filepath = os.path.join(self.output_dir, filename)
        plt.savefig(filepath, dpi=150, bbox_inches='tight')
        print(f"✓ Saved distance plot: {filepath}")
        plt.close()
    
    def plot_conflict_heatmap(self, primary_mission, existing_missions, conflicts, filename="heatmap.png"):
        """Create conflict heatmap."""
        print(f"\n🗺️  Creating conflict heatmap: {filename}")
        
        if not conflicts:
            print("  No conflicts to visualize")
            return
        
        fig, ax = plt.subplots(figsize=(14, 10))
        
        # Plot primary path
        primary_sim = TrajectorySimulator(primary_mission)
        _, positions = primary_sim.generate_trajectory(time_step=0.1, use_3d=False)
        ax.plot(positions[:, 0], positions[:, 1], 'b-', linewidth=2, alpha=0.5, label='Primary Path')
        
        # Plot existing paths
        for mission in existing_missions:
            sim = TrajectorySimulator(mission)
            _, positions = sim.generate_trajectory(time_step=0.1, use_3d=False)
            ax.plot(positions[:, 0], positions[:, 1], 'gray', linewidth=2, alpha=0.3, label=mission.drone_id)
        
        # Plot conflict heatmap
        conflict_x = [c.location[0] for c in conflicts]
        conflict_y = [c.location[1] for c in conflicts]
        conflict_severity = [c.severity for c in conflicts]
        
        scatter = ax.scatter(conflict_x, conflict_y, c=conflict_severity, cmap='YlOrRd',
                            s=300, alpha=0.6, edgecolors='black', linewidths=1.5, vmin=0, vmax=1)
        
        plt.colorbar(scatter, ax=ax, label='Conflict Severity (0=Safe, 1=Collision)')
        
        ax.set_xlabel('X Position (m)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Y Position (m)', fontsize=12, fontweight='bold')
        ax.set_title(f'Conflict Heatmap - {len(conflicts)} Conflicts Detected', fontsize=14, fontweight='bold')
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.legend(loc='best', fontsize=10)
        
        plt.tight_layout()
        filepath = os.path.join(self.output_dir, filename)
        plt.savefig(filepath, dpi=150, bbox_inches='tight')
        print(f"✓ Saved heatmap: {filepath}")
        plt.close()
    def create_3d_video(self,
                       primary_mission: Mission,
                       existing_missions: List[Mission],
                       conflicts: List[Conflict],
                       filename: str = "mission_3d.mp4",
                       duration: int = 15,
                       fps: int = 30):
        """
        Create 4D visualization: 3D space (X, Y, Z) + Time
        This is the EXTRA CREDIT requirement!
        """
        print(f"\n🎬 Creating 4D visualization (3D + Time): {filename}")
        print(f"   Duration: {duration}s @ {fps} FPS")
        
        from mpl_toolkits.mplot3d import Axes3D
        
        fig = plt.figure(figsize=(16, 12))
        ax = fig.add_subplot(111, projection='3d')
        
        # Setup
        all_missions = [primary_mission] + existing_missions
        simulators = [TrajectorySimulator(m) for m in all_missions]
        
        # Time range
        start_time = min(m.start_time for m in all_missions)
        end_time = max(m.end_time for m in all_missions)
        total_frames = duration * fps
        time_step = (end_time - start_time) / total_frames
        
        # Pre-draw full 3D paths (faded)
        for i, (mission, sim) in enumerate(zip(all_missions, simulators)):
            _, positions = sim.generate_trajectory(time_step=0.1, use_3d=True)
            color = self.colors['primary'] if i == 0 else self.colors['existing'][i % len(self.colors['existing'])]
            ax.plot(positions[:, 0], positions[:, 1], positions[:, 2],
                   color=color, linewidth=1, alpha=0.2, linestyle=':')
            
            # Draw waypoints
            for wp in mission.waypoints:
                marker = 'o' if i == 0 else 's'
                ax.scatter(wp.x, wp.y, wp.z, color=color, s=100, alpha=0.4, marker=marker)
        
        # Set axis limits
        all_positions = []
        for sim in simulators:
            _, positions = sim.generate_trajectory(use_3d=True)
            all_positions.extend(positions)
        
        all_positions = np.array(all_positions)
        margin = 20
        ax.set_xlim(all_positions[:, 0].min() - margin, all_positions[:, 0].max() + margin)
        ax.set_ylim(all_positions[:, 1].min() - margin, all_positions[:, 1].max() + margin)
        ax.set_zlim(all_positions[:, 2].min() - margin, all_positions[:, 2].max() + margin)
        
        ax.set_xlabel('X Position (m)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Y Position (m)', fontsize=12, fontweight='bold')
        ax.set_zlabel('Altitude (m)', fontsize=12, fontweight='bold')
        ax.set_title('4D Visualization: 3D Space + Time\n(Extra Credit)', 
                    fontsize=14, fontweight='bold')
        
        # Initialize animated elements
        drone_markers = []
        drone_trails = []
        
        for i, mission in enumerate(all_missions):
            color = self.colors['primary'] if i == 0 else self.colors['existing'][i % len(self.colors['existing'])]
            
            # Drone marker (3D)
            marker = ax.scatter([], [], [], color=color, s=300, marker='o', 
                               edgecolors='white', linewidths=2, alpha=1.0)
            drone_markers.append(marker)
            
            # Trail (3D line)
            trail, = ax.plot([], [], [], color=color, linewidth=2.5, alpha=0.7)
            drone_trails.append(trail)
        
        # Conflict markers (3D)
        conflict_scatter = ax.scatter([], [], [], color=self.colors['conflict'],
                                     s=500, alpha=0.6, marker='x', linewidths=3)
        
        # Info box (2D overlay)
        info_text = ax.text2D(0.02, 0.98, '', transform=ax.transAxes,
                             fontsize=11, verticalalignment='top',
                             bbox=dict(boxstyle='round', facecolor='white', 
                                     alpha=0.9, edgecolor='gray'),
                             family='monospace')
        
        # Status box
        status_text = ax.text2D(0.98, 0.98, '', transform=ax.transAxes,
                               fontsize=12, verticalalignment='top',
                               horizontalalignment='right',
                               bbox=dict(boxstyle='round', facecolor='white', alpha=0.9),
                               fontweight='bold')
        
        # Trail storage
        trail_data = [[] for _ in all_missions]
        trail_length = 80
        
        # Camera rotation
        elevation = 20
        azimuth_start = 45
        
        def init():
            for marker, trail in zip(drone_markers, drone_trails):
                marker._offsets3d = ([], [], [])
                trail.set_data([], [])
                trail.set_3d_properties([])
            conflict_scatter._offsets3d = ([], [], [])
            info_text.set_text('')
            status_text.set_text('')
            return drone_markers + drone_trails + [conflict_scatter, info_text, status_text]
        
        def animate(frame):
            current_time = start_time + frame * time_step
            
            # Rotate camera slowly
            azimuth = azimuth_start + (frame / total_frames) * 360
            ax.view_init(elev=elevation, azim=azimuth)
            
            active_drones = 0
            
            # Update each drone
            for i, (sim, marker, trail, mission) in enumerate(
                zip(simulators, drone_markers, drone_trails, all_missions)):
                
                if mission.start_time <= current_time <= mission.end_time:
                    pos = sim.get_position_at_time(current_time, use_3d=True)
                    active_drones += 1
                    
                    # Update marker (3D position)
                    marker._offsets3d = ([pos[0]], [pos[1]], [pos[2]])
                    
                    # Update trail
                    trail_data[i].append(pos)
                    if len(trail_data[i]) > trail_length:
                        trail_data[i] = trail_data[i][-trail_length:]
                    
                    if len(trail_data[i]) > 1:
                        trail_positions = np.array(trail_data[i])
                        trail.set_data(trail_positions[:, 0], trail_positions[:, 1])
                        trail.set_3d_properties(trail_positions[:, 2])
                else:
                    marker._offsets3d = ([], [], [])
                    trail.set_data([], [])
                    trail.set_3d_properties([])
            
            # Update conflicts (3D)
            current_conflicts = [c for c in conflicts 
                               if abs(c.time - current_time) < 0.5]
            
            if current_conflicts:
                conf_x = [c.location[0] for c in current_conflicts]
                conf_y = [c.location[1] for c in current_conflicts]
                conf_z = [c.location[2] for c in current_conflicts]
                conflict_scatter._offsets3d = (conf_x, conf_y, conf_z)
            else:
                conflict_scatter._offsets3d = ([], [], [])
            
            # Update info box
            progress = (current_time - start_time) / (end_time - start_time) * 100
            
            # Calculate altitude for primary drone
            if primary_mission.start_time <= current_time <= primary_mission.end_time:
                primary_pos = simulators[0].get_position_at_time(current_time, use_3d=True)
                altitude_info = f"Altitude: {primary_pos[2]:.1f}m\n"
            else:
                altitude_info = ""
            
            info = (f"Time: {current_time:.1f}s / {end_time:.1f}s\n"
                   f"Progress: {progress:.0f}%\n"
                   f"{altitude_info}"
                   f"Active: {active_drones}/{len(all_missions)}\n"
                   f"View: {azimuth:.0f}°")
            info_text.set_text(info)
            
            # Update status
            if current_conflicts:
                status = f"⚠ CONFLICT\n{len(current_conflicts)} detected"
                status_text.set_text(status)
                status_text.get_bbox_patch().set_facecolor(self.colors['conflict'])
                status_text.set_color('white')
            else:
                status = "✓ CLEAR\n3D Separation"
                status_text.set_text(status)
                status_text.get_bbox_patch().set_facecolor(self.colors['safe'])
                status_text.set_color('white')
            
            return drone_markers + drone_trails + [conflict_scatter, info_text, status_text]
        
        # Create animation
        anim = FuncAnimation(fig, animate, init_func=init,
                           frames=total_frames, interval=1000/fps,
                           blit=False, repeat=True)  # blit=False for 3D
        
        # Save
        filepath = os.path.join(self.output_dir, filename)
        
        try:
            from matplotlib.animation import FFMpegWriter
            writer = FFMpegWriter(fps=fps, bitrate=4000)
            anim.save(filepath, writer=writer, dpi=100)
            print(f"✓ Saved 4D video (3D + Time): {filepath}")
        except Exception as e:
            print(f"  ⚠ FFmpeg not available, saving as GIF instead")
            gif_path = filepath.replace('.mp4', '.gif')
            writer = PillowWriter(fps=fps)
            anim.save(gif_path, writer=writer, dpi=80)
            print(f"✓ Saved 4D GIF: {gif_path}")
        
        plt.close()
        print(f"✓ 4D visualization complete!\n")