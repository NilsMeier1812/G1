from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'corvis'

def expand(patterns):
    files = []
    for p in patterns:
        files.extend(glob(p, recursive=True))
    return files

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test', 'start_gui', 'start_gui.*']),  # start_gui = Host-Startmenue
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),

        # Launch Files
        (f'share/{package_name}/launch', [
            'launch/robot_state_launcher.launch.py',
            'launch/teleoperation_launcher.launch.py',
            'launch/navigation_launcher.launch.py',
            'launch/manipulation_launcher.launch.py',
            'launch/hand_launcher.launch.py',

            'launch/bringup_sim.launch.py',
            'launch/bringup_real.launch.py',
        ]),

        # Inspire-FTP-Hand HTML-GUIs (Controller/Viewer) – im Browser zu oeffnen.
        (f'share/{package_name}/teleoperation/phone/web',
            expand(['corvis/teleoperation/phone/web/*'])),

        # URDF / XML
        (f'share/{package_name}/description_files/urdf',
         expand([ 'description_files/urdf/*.urdf', 'description_files/urdf/*.xacro' ])),
        (f'share/{package_name}/description_files/xml',
         expand([ 'description_files/xml/*.xml' ])),

        # Meshes
        (f'share/{package_name}/description_files/meshes',
         expand([
            'description_files/meshes/**/*.STL',
         ])),

        # Configuration Files (YAML + RViz both live in config/)
        (f'share/{package_name}/config',
            expand(['config/*.yaml', 'config/*.rviz'])),

        # Fenster-Icons (Dock/Taskleiste), siehe corvis/utils/window_style.py
        (f'share/{package_name}/resource/icons',
            expand(['resource/icons/*.png', 'resource/icons/*.svg'])),
        # Bedien-Icons (Lucide, ISC) statt Emojis, siehe corvis/utils/ui_icons.py
        (f'share/{package_name}/resource/icons/ui',
            expand(['resource/icons/ui/*.svg', 'resource/icons/ui/LICENSE'])),

        # Lauf-Policy fuer loco_sim (Default): NVIDIA WBC-AGILE Velocity-G1-History.
        (f'share/{package_name}/policies/agile_velocity_g1',
            expand(['policies/agile_velocity_g1/*.onnx', 'policies/agile_velocity_g1/*.yaml',
                    'policies/agile_velocity_g1/*.md', 'policies/agile_velocity_g1/LICENSE'])),
        # Alternative: NVIDIA WBC-AGILE Velocity-Height-G1-History (gleichmaessiger Gang).
        (f'share/{package_name}/policies/agile_velocity_height_g1',
            expand(['policies/agile_velocity_height_g1/*.onnx',
                    'policies/agile_velocity_height_g1/*.yaml',
                    'policies/agile_velocity_height_g1/*.md',
                    'policies/agile_velocity_height_g1/LICENSE'])),
        # Legacy-Lauf-Policy (unitree_rl_mjlab G1 Velocity), per loco_sim policy:=g1_wholebody.
        (f'share/{package_name}/policies/g1_wholebody',
            expand(['policies/g1_wholebody/*.onnx', 'policies/g1_wholebody/*.yaml',
                    'policies/g1_wholebody/*.md', 'policies/g1_wholebody/LICENSE'])),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Clemente Donoso',
    maintainer_email='clemente.donoso@inria.fr',
    description='ROS 2 package to control the G1 robot',
    license='BSD 3',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # States Nodes
            'robot_state = corvis.state.robot_state:main',

            # Manipulation Nodes
            'interactive_marker = corvis.manipulation.interactive_marker:main',
            'arm_controller = corvis.manipulation.arm_controller:main',
            # Inspire-FTP-Hand: ROS-Bridge + DDS-/Modbus-Backend (rt/inspire/cmd|state).
            'inspire_hand = corvis.manipulation.inspire_ftp.bridge:main',
            # Live-Pose-Schnittstelle: HTTP-JSON -> /corvis/arm_command (corvis/docs/21-T-Arm-API.md).
            'arm_api = corvis.manipulation.arm_api:main',

            # Teleoperation Nodes
            'joystick = corvis.teleoperation.joystick:main',
            'joy_mux = corvis.teleoperation.joy_mux:main',
            # Bedienoberflaeche (einzige GUI, die Streamdeck-GUI ist entfernt).
            'demo_gui = corvis.teleoperation.demo_gui:main',
            # PS4-Controller fuer den Oberkoerper (nur Arme/Haende, kein Laufen):
            # evdev -> /corvis/ps4/joy (feste Belegung) -> Hand-Ziele/Hand-Aktionen.
            # Siehe corvis/docs/11-A-Controller.md, Start via G1_PS4_ARMS=1.
            'ps4_joystick = corvis.teleoperation.ps4_joystick:main',
            'ps4_arm_teleop = corvis.teleoperation.ps4_arm_teleop:main',
            'ps4_walk = corvis.teleoperation.ps4_walk:main',

            # Navigation Nodes
            'loco_client = corvis.navigation.loco_client:main',
            'loco_sim = corvis.navigation.loco_sim:main',
            'dijkstra_planner = corvis.navigation.dijkstra_planner:main',
            'nav2point = corvis.navigation.nav2point:main',
            'create_map = corvis.navigation.create_map:main',
            # Umgebungs-Objekte (Hindernisse + Greif-Objekte) aus der MuJoCo-Sim
            # -> /scene_markers (RViz + Nav + IK-Kollision). Siehe corvis/docs/31-T-Navigation.md.
            'scene_bridge = corvis.navigation.scene_bridge:main',
            # Sim-Nav-Glue (nur Sim): Pose aus rt/sportmodestate
            # und Joy->cmd_vel-Bruecke fuer den Nav-Stack in MuJoCo.
            'sim_localization = corvis.navigation.sim_localization:main',
            'joy_to_cmdvel = corvis.navigation.joy_to_cmdvel:main',

            # Diagnostics / sim tools
            'sim_dds_check = corvis.tools.sim_dds_check:main',
            # Alias: dasselbe Tool ist mode-agnostisch (resolve_dds) und dient
            # auf real als erster Verbindungstest zum G1 (s. corvis/docs/50-A-Echter-Roboter.md):
            #   G1_SIM_MODE=false ros2 run corvis dds_check --interface <NIC>
            'dds_check = corvis.tools.sim_dds_check:main',
            'sim_arm_wiggle = corvis.tools.sim_arm_wiggle:main',
            'sim_goal_probe = corvis.tools.sim_goal_probe:main',
            'sim_arm_monitor = corvis.tools.sim_arm_monitor:main',
            'sim_leg_hold = corvis.tools.sim_leg_hold:main',
        ],
    },
)
